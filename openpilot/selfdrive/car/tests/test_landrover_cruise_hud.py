import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.pandad import can_capnp_to_list
from opendbc.car import Bus
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.values import CAR, LandroverFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE


DEFENDER_CAN0 = [(addr, bytes(8), 0) for addr in (
  0x11, 0x24, 0x2E, 0x32, 0x56, 0x84, 0xBF, 0xE6, 0xED, 0xF0, 0x102, 0x108, 0x189, 0x18F, 0x28F,
)]


def decode_can(timestamp_ns, frames):
  event = messaging.new_message('can', size=len(frames), logMonoTime=timestamp_ns)
  for msg, (address, data, bus) in zip(event.can, frames, strict=True):
    msg.address, msg.dat, msg.src = address, data, bus
  return can_capnp_to_list([event.to_bytes()])


def hud(flags, mode, counter, set_speed=0, gap=0, metadata=0x12):
  payload = bytes([flags | counter, mode | (gap << 3), set_speed, metadata, 0, 0, 0])
  return bytes([defender_crc(payload[:4])]) + payload


def test_defender_cruise_hud_accepts_card_can_batches(monkeypatch):
  monkeypatch.delenv('LANDROVER_CRUISE_HUD_BENCH', raising=False)
  monkeypatch.setenv('REPLAY', '1')
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  assert cp.flags & LandroverFlags.CRUISE_HUD_BENCH
  interface = CarInterface(cp, cp_sp)
  assert interface.can_parsers[Bus.adas].bus == 1
  assert interface.can_parsers[Bus.adas].addresses == {0x1FB}
  normal_can = DEFENDER_CAN0

  state, _ = interface.update(decode_can(1_000_000_000, normal_can))
  assert not state.cruiseState.enabled
  assert state.blockPcmEnable
  assert not state.canValid
  assert state.canTimeout

  off, on = hud(0x80, 0, 15, 82), hud(0x30, 3, 0, 82)
  state, _ = interface.update(decode_can(1_050_000_000, normal_can + [(0x1FB, off, 1)]))
  assert not state.cruiseState.enabled
  assert state.cruiseState.speed == 0
  state, _ = interface.update(decode_can(1_100_000_000, normal_can + [(0x1FB, on, 0)]))
  assert not state.cruiseState.enabled
  state, _ = interface.update(decode_can(1_150_000_000, normal_can + [(0x1FB, on, 1)]))
  assert state.cruiseState.enabled
  assert state.cruiseState.speed == pytest.approx(82 / 3.6)
  assert state.cruiseState.speedCluster == state.cruiseState.speed
  assert state.cruiseState.speed != state.vEgoRaw
  assert not state.blockPcmEnable
  assert state.canValid
  assert not state.canTimeout


@pytest.mark.parametrize('flags,mode,expected', [(0x30, 3, 'on'), (0xC0, 6, 'off'), (0, 0, 'lateralHold')])
def test_classified_hud_evidence_survives_card_conversion_and_expires(monkeypatch, flags, mode, expected):
  monkeypatch.setenv('REPLAY', '1')
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  interface = CarInterface(cp, cp_sp)
  interface.update(decode_can(950_000_000, DEFENDER_CAN0))
  state, extension = interface.update(decode_can(1_000_000_000, DEFENDER_CAN0 + [(0x1FB, hud(flags, mode, 0), 1)]))
  message = convert_to_capnp(extension)
  assert message.defenderHud.state == expected
  assert message.defenderHud.transportValid and message.defenderHud.receivedMonoTime == 1_000_000_000
  assert state.cruiseState.enabled == (expected == 'on')
  _, extension = interface.update(decode_can(1_210_000_000, DEFENDER_CAN0))
  message = convert_to_capnp(extension)
  assert not message.defenderHud.transportValid and message.defenderHud.state == 'unknown'


@pytest.mark.parametrize("bad_input", ["missing", "other_can1", "wrong_bus", "short_dlc", "bad_crc", "duplicate"])
def test_defender_requires_fresh_valid_can1_hud(monkeypatch, bad_input):
  monkeypatch.delenv('LANDROVER_CRUISE_HUD_BENCH', raising=False)
  monkeypatch.setenv('REPLAY', '1')
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  interface = CarInterface(cp, cp_sp)
  pt = DEFENDER_CAN0
  interface.update(decode_can(950_000_000, pt))
  data = hud(0x30, 3, 15, 82)
  state, _ = interface.update(decode_can(1_000_000_000, pt + [(0x1FB, data, 1)]))
  assert state.canValid
  assert state.cruiseState.speed == pytest.approx(82 / 3.6)
  next_data = hud(0x30, 3, 0, 90)
  inputs = {
    "missing": [],
    "other_can1": [(0x1FA, bytes(8), 1)],
    "wrong_bus": [(0x1FB, next_data, 2)],
    "short_dlc": [(0x1FB, next_data[:-1], 1)],
    "bad_crc": [(0x1FB, bytes([next_data[0] ^ 1]) + next_data[1:], 1)],
    "duplicate": [(0x1FB, data, 1)],
  }
  for elapsed_ms in (50, 100, 150):
    interface.update(decode_can(1_000_000_000 + elapsed_ms * 1_000_000, pt + inputs[bad_input]))
  state, state_sp = interface.update(decode_can(1_200_000_000, pt))
  assert not state.canValid
  assert not state.cruiseState.enabled
  assert state.cruiseState.speed == 0
  assert state_sp.stockCruiseGap == 0
  state, _ = interface.update(decode_can(1_250_000_000, pt + [(0x1FB, next_data, 1)]))
  assert state.canValid
  assert state.cruiseState.enabled
  assert state.cruiseState.speed == pytest.approx(90 / 3.6)
  assert state.blockPcmEnable


def test_defender_legacy_cruise_does_not_require_can1(monkeypatch):
  monkeypatch.setenv('LANDROVER_CRUISE_HUD_BENCH', '0')
  monkeypatch.setenv('REPLAY', '1')
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  interface = CarInterface(cp, cp_sp)
  assert Bus.adas not in interface.can_parsers
  interface.update(decode_can(950_000_000, DEFENDER_CAN0))
  state, _ = interface.update(decode_can(1_000_000_000, DEFENDER_CAN0))
  assert state.canValid
  assert not state.canTimeout
  assert state.cruiseState.speed == state.vEgoRaw


@pytest.mark.parametrize("flags,mode,h", [(0x30, 3, 0), (0x30, 3, 255), (0xC0, 6, 80), (0x30, 4, 80)])
def test_defender_hud_does_not_publish_unavailable_set_speed(monkeypatch, flags, mode, h):
  monkeypatch.delenv('LANDROVER_CRUISE_HUD_BENCH', raising=False)
  monkeypatch.setenv('REPLAY', '1')
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  interface = CarInterface(cp, cp_sp)
  good = (0x1FB, hud(0x30, 3, 0, 82), 1)
  invalid = (0x1FB, hud(flags, mode, 1, h), 1)
  interface.update(decode_can(1_000_000_000, DEFENDER_CAN0 + [good]))
  state, _ = interface.update(decode_can(1_050_000_000, DEFENDER_CAN0 + [invalid]))
  assert state.cruiseState.speed == 0
  assert state.cruiseState.speedCluster == 0


@pytest.mark.parametrize("raw,level", [(3, 1), (1, 2), (0, 3), (2, 4)])
def test_defender_stock_gap_only_in_active_hud(monkeypatch, raw, level):
  monkeypatch.delenv('LANDROVER_CRUISE_HUD_BENCH', raising=False)
  monkeypatch.setenv('REPLAY', '1')
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  interface = CarInterface(cp, cp_sp)
  on = hud(0x30, 3, 1, 82, gap=raw)
  _, state_sp = interface.update(decode_can(1_000_000_000, DEFENDER_CAN0 + [(0x1FB, on, 1)]))
  event = messaging.new_message("carStateSP")
  event.carStateSP = convert_to_capnp(state_sp)
  assert messaging.log_from_bytes(event.to_bytes()).carStateSP.stockCruiseGap == level
  off = hud(0xC0, 6, 2, 82)
  _, state_sp = interface.update(decode_can(1_050_000_000, DEFENDER_CAN0 + [(0x1FB, off, 1)]))
  assert state_sp.stockCruiseGap == 0


def test_defender_can1_hud_and_lkas_button_keep_receive_order(monkeypatch):
  monkeypatch.delenv('LANDROVER_CRUISE_HUD_BENCH', raising=False)
  monkeypatch.setenv('REPLAY', '1')
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ENABLE_MADS
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  interface = CarInterface(cp, cp_sp)
  button_off = (0x24, bytes(8), 0)
  button_on = (0x24, bytes(7) + b'\x20', 0)
  first_hud = (0x1FB, hud(0xC0, 6, 0), 1)
  interface.update(decode_can(1_000_000_000, [button_off, first_hud, button_on]))
  assert not interface.CS.manual_lkas_on
  next_hud = (0x1FB, hud(0xC0, 6, 1), 1)
  interface.update(decode_can(1_050_000_000, [next_hud, button_off, button_on]))
  assert interface.CS.manual_lkas_on


def make_interface(monkeypatch):
  monkeypatch.setenv('REPLAY', '1')
  monkeypatch.delenv('LANDROVER_CRUISE_HUD_BENCH', raising=False)
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  interface = CarInterface(cp, cp_sp)
  interface.update(decode_can(950_000_000, DEFENDER_CAN0))
  return interface, cp, cp_sp


@pytest.mark.parametrize('raw_pedal', [0, 63, 64, 127, 128, 129, 154, 255])
def test_raw_pedal_width_does_not_replace_driver_inputs_or_cruise_state(monkeypatch, raw_pedal):
  from opendbc.can.dbc import DBC
  from opendbc.can.packer import CANPacker
  interface, _, _ = make_interface(monkeypatch)
  dbc = DBC('landrover_defender_2023')
  packer = CANPacker('landrover_defender_2023')
  overwritten = {dbc.name_to_msg[name].address for name in ('GasPedal', 'GasPedal_ON', 'StopAndGo')}
  base = [frame for frame in DEFENDER_CAN0 if frame[0] not in overwritten]
  address = dbc.name_to_msg['CRUISE_HUD_FLEXRAY_TO_OP'].address
  for counter, (gas, brake) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1))):
    frames = base + [
      packer.make_can_msg('GasPedal', 0, {'GasPedalPos': raw_pedal}),
      packer.make_can_msg('GasPedal_ON', 0, {'GasPedalDriver': gas}),
      packer.make_can_msg('StopAndGo', 0, {'BrakeDriver': brake}),
      (address, hud(0x30, 3, counter), 1),
    ]
    state, sp = interface.update(decode_can(1_000_000_000 + counter * 50_000_000, frames))
    assert state.gasPressed == bool(gas)
    assert state.brakePressed == bool(brake)
    assert state.deprecated.gas == 0  # Raw data does not define a normalized pedal value.
    assert state.cruiseState.enabled and sp.stockCruiseGap == 3


def test_normal_override_and_return_keep_selected_gap_and_active_session(monkeypatch):
  from opendbc.can.dbc import DBC
  interface, _, _ = make_interface(monkeypatch)
  address = DBC('landrover_defender_2023').name_to_msg['CRUISE_HUD_FLEXRAY_TO_OP'].address
  for counter, (flags, mode) in enumerate(((0xc0, 0), (0x30, 3), (0xb0, 6), (0x30, 3))):
    state, sp = interface.update(decode_can(1_000_000_000 + counter * 50_000_000,
                                          DEFENDER_CAN0 + [(address, hud(flags, mode, counter), 1)]))
    assert state.cruiseState.enabled == (counter > 0)
    assert sp.stockCruiseGap == (3 if counter else 0)
    assert state.blockPcmEnable == (counter != 1)


def unit_frame(imperial, bus=0):
  from opendbc.can.packer import CANPacker
  return CANPacker('landrover_defender_2023').make_can_msg('DisplayUnits', bus, {'DISPLAY_UNIT_IMPERIAL_RAW': imperial})


@pytest.mark.parametrize('metadata,imperial', [(0, False), (0, True), (0x12, False), (0x13, True)])
@pytest.mark.parametrize('metric_ui', [True, False])
def test_vehicle_unit_normalizes_all_cruise_speeds_before_ui_conversion(monkeypatch, metadata, imperial, metric_ui):
  from types import SimpleNamespace
  from openpilot.common.constants import CV
  from openpilot.selfdrive.car.cruise import VCruiseHelper
  from openpilot.selfdrive.ui.onroad import hud_renderer
  from openpilot.selfdrive.ui.ui_state import UIState
  interface, cp, cp_sp = make_interface(monkeypatch)
  data = hud(0x30, 3, 0, 35, metadata=metadata)
  frames = DEFENDER_CAN0 + [unit_frame(imperial), (0x1FB, data, 1)]
  state, sp = interface.update(decode_can(1_000_000_000, frames))
  expected = 35 * (CV.MPH_TO_MS if imperial else CV.KPH_TO_MS)
  assert state.cruiseState.enabled and state.cruiseState.speed == pytest.approx(expected)
  assert state.cruiseState.speedCluster == pytest.approx(expected)
  assert sp.stockCruiseSetSpeedKph == pytest.approx(expected * CV.MS_TO_KPH)
  assert state.vEgoRaw == 0  # The setting does not change the wheel-derived actual speed.
  state.cruiseState.available = True
  settings = SimpleNamespace(get=lambda *args, **kwargs: 1, get_bool=lambda *args: False)
  monkeypatch.setattr('openpilot.sunnypilot.selfdrive.car.cruise_ext.Params', lambda: settings)
  helper = VCruiseHelper(cp, cp_sp)
  helper.update_v_cruise(state, True, metric_ui)
  assert helper.v_cruise_cluster_kph == pytest.approx(expected * CV.MS_TO_KPH)
  state.vCruiseCluster = helper.v_cruise_cluster_kph
  controls = SimpleNamespace(deprecated=SimpleNamespace(vCruise=255))
  class Streams(dict):
    recv_frame = {'carState': 1}
  ui = SimpleNamespace(is_metric=metric_ui, started_frame=0, sm=Streams(carState=state, controlsState=controls))
  ui._started_frame = ui.started_frame
  ui.received_since_started = UIState.received_since_started.__get__(ui)
  monkeypatch.setattr(hud_renderer, 'ui_state', ui)
  renderer = hud_renderer.HudRenderer.__new__(hud_renderer.HudRenderer)
  renderer.v_ego_cluster_seen = False
  renderer._update_state()
  assert renderer.is_cruise_set
  expected_display = expected * (CV.MS_TO_KPH if metric_ui else CV.MS_TO_KPH * hud_renderer.KM_TO_MILE)
  assert renderer.set_speed == pytest.approx(expected_display)
  assert renderer.speed == 0


def test_legacy_can0_unit_change_then_h_update_corrects_setting(monkeypatch):
  from openpilot.common.constants import CV
  interface, _, _ = make_interface(monkeypatch)
  first = hud(0x30, 3, 0, 35, metadata=0)
  state, _ = interface.update(decode_can(1_000_000_000, DEFENDER_CAN0 + [unit_frame(True), (0x1FB, first, 1)]))
  assert state.cruiseState.speed == pytest.approx(35 * CV.MPH_TO_MS)
  state, _ = interface.update(decode_can(1_050_000_000, DEFENDER_CAN0 + [unit_frame(False)]))
  assert state.cruiseState.enabled and state.cruiseState.speed == pytest.approx(35 * CV.KPH_TO_MS)
  state, _ = interface.update(decode_can(1_150_000_000, DEFENDER_CAN0 + [(0x1FB, hud(0x30, 3, 1, 56, metadata=0), 1)]))
  assert state.cruiseState.enabled and state.cruiseState.speed == pytest.approx(56 * CV.KPH_TO_MS)


@pytest.mark.parametrize('metadata', [0, 0x10, 0x11, 0x23, 0xFF])
def test_unknown_unit_becomes_existing_unset_display_without_disengagement(monkeypatch, metadata):
  from types import SimpleNamespace
  from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_UNSET
  interface, cp, cp_sp = make_interface(monkeypatch)
  state, _ = interface.update(decode_can(1_000_000_000, DEFENDER_CAN0 + [(0x1FB, hud(0x30, 3, 0, 35, metadata=metadata), 1)]))
  assert state.canValid and state.cruiseState.enabled
  assert state.cruiseState.speed == state.cruiseState.speedCluster == 0
  state.cruiseState.available = True
  settings = SimpleNamespace(get=lambda *args, **kwargs: 1, get_bool=lambda *args: False)
  monkeypatch.setattr('openpilot.sunnypilot.selfdrive.car.cruise_ext.Params', lambda: settings)
  helper = VCruiseHelper(cp, cp_sp)
  helper.update_v_cruise(state, True, True)
  assert helper.v_cruise_kph == helper.v_cruise_cluster_kph == V_CRUISE_UNSET


def test_fallback_rejects_wrong_bus_and_does_not_change_cruise_availability(monkeypatch):
  interface, _, _ = make_interface(monkeypatch)
  state, _ = interface.update(decode_can(1_000_000_000, DEFENDER_CAN0 + [unit_frame(True, bus=1),
                         (0x1FB, hud(0x30, 3, 0, 35, metadata=0), 1)]))
  assert state.cruiseState.enabled and state.cruiseState.speed == 0
  assert interface.CS.cruise_hud.unit_source is None
