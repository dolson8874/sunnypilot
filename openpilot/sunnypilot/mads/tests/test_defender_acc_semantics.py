"""Exercise the Defender host, native safety and actual controlsd speed gate together."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car import structs
from opendbc.car.vehicle_model import VehicleModel
from opendbc.can.dbc import DBC
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from opendbc.safety.tests.test_landrover_acc_linked import BRAKE, ON, linked as linked
from opendbc.safety.tests.test_landrover_cruise_hud import feed, hud
from openpilot.cereal import log
from openpilot.selfdrive.controls import controlsd
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.mads.tests.test_defender_acc_linked import PandaStream, Settings, state
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


class Streams(dict):
  def all_checks(self, services):
    return False  # Do not import optional learned torque parameters into the speed-gate test.


@pytest.mark.parametrize('linked,enabled,kept', [(True, False, False), (True, True, True), (False, False, True)])
def test_low_speed_advice_requires_enabled_defender_mads_without_suppressing_other_alerts(linked, enabled, kept):
  from openpilot.sunnypilot.mads.landrover import LandroverMadsPolicy
  policy = LandroverMadsPolicy.__new__(LandroverMadsPolicy)
  policy.acc_linked = linked
  events = Events()
  events.add(log.OnroadEvent.EventName.belowSteerSpeed)
  events.add(log.OnroadEvent.EventName.canError)
  policy.filter_lateral_advice(enabled, events)
  assert events.has(log.OnroadEvent.EventName.belowSteerSpeed) is kept
  assert events.has(log.OnroadEvent.EventName.canError)


@pytest.fixture
def coupled(linked, monkeypatch, request):
  interface, safety = linked
  cp = interface.CP
  choice = getattr(request, 'param', 2)
  mode, uem = choice if isinstance(choice, tuple) else (choice, True)
  from opendbc.car.landrover.values import LandroverFlags
  if not uem:
    cp.flags |= LandroverFlags.DEFENDER_MADS_BUTTON_ONLY.value
    cp.safetyConfigs[0].safetyParam |= LandroverFlags.DEFENDER_MADS_BUTTON_ONLY.value
    assert safety.set_safety_hooks(cp.safetyConfigs[0].safetyModel.raw, cp.safetyConfigs[0].safetyParam) == 0
    safety.init_tests()
  settings = Settings(MadsSteeringMode=mode, MadsUnifiedEngagementMode=uem)
  cp.alternativeExperience = AE.ENABLE_MADS | (AE.MADS_PAUSE_LATERAL_ON_BRAKE if mode == 1 else
                                               AE.MADS_DISENGAGE_LATERAL_ON_BRAKE if mode == 2 else 0)
  safety.mads_apply_alternative_experience(cp.alternativeExperience)
  clock = SimpleNamespace(us=1)
  stream = PandaStream(cp)
  sd = SimpleNamespace(CP=cp, CP_SP=structs.CarParamsSP(), params=settings, enabled=False, initialized=True,
                       CS_prev=state(False), sm=stream, state_machine=StateMachine(), events=Events(), events_sp=EventsSP())
  monkeypatch.setattr('openpilot.sunnypilot.mads.mads.Params', lambda: settings)
  monkeypatch.setattr('openpilot.sunnypilot.mads.mads.mads_time_ns', lambda sm: clock.us * 1000)
  engine = ModularAssistiveDrivingSystem(sd)
  assert engine.steering_mode_on_brake == mode

  # Run the real controlsd state_control/get_lat_active with unrelated planners/PIDs stubbed.
  controls = controlsd.Controls.__new__(controlsd.Controls)
  controls.CP, controls.CP_SP, controls.params = cp, sd.CP_SP, settings
  controls.VM = VehicleModel(cp)
  controls.LaC = Mock()
  controls.LaC.update.return_value = (0., 0., None)
  controls.LoC = Mock(long_control_state=0)
  controls.LoC.update.return_value = 0.
  controls.CI = Mock()
  controls.CI.get_pid_accel_limits.return_value = (-1., 1.)
  controls.blinker_pause_lateral = Mock()
  controls.blinker_pause_lateral.update.return_value = False
  controls.desired_curvature = 0.
  controls.steer_limited_by_safety = False
  controls.calibrated_pose = None
  monkeypatch.setattr(controlsd, 'get_lat_delay', lambda params, value: value)
  monkeypatch.setattr(controlsd, 'select_lateral_plan', lambda *args: (0., 1))
  monkeypatch.setattr(controlsd, 'clip_curvature', lambda *args: (0., False))

  def update(us, address, bus, payload, speed=40.):
    clock.us = us
    feed(linked, us, address, bus, payload)
    cs = interface.CS.out.as_reader().as_builder()
    # The focused fixture supplies only HUD/button/brake; unrelated CAN parser presence is mocked healthy.
    cs.canValid = True
    cs.vEgo = speed / 3.6
    cs.standstill = speed == 0.
    sd.events.clear()
    sd.events_sp.clear()
    if speed <= 50.:
      sd.events.add(log.OnroadEvent.EventName.belowSteerSpeed)
    if cs.cruiseState.enabled and not sd.CS_prev.cruiseState.enabled and not cs.blockPcmEnable:
      sd.events.add(log.OnroadEvent.EventName.pcmEnable)
    stream.logMonoTime['pandaStates'] = us * 1000
    stream.panda.controlsAllowedLateral = bool(safety.get_controls_allowed_lateral())
    engine.update(cs)
    sd.CS_prev = cs
    if engine.landrover.pending_until_ns:
      # Observe the native reply on a later tick, never reuse pre-request health.
      clock.us += 1
      stream.logMonoTime['pandaStates'] = clock.us * 1000
      cs.buttonEvents = []
      sd.events.clear()
      sd.events_sp.clear()
      engine.update(cs)
    interface.CS.out = cs.as_reader()
    controls.sm = Streams(carState=cs, selfdriveState=SimpleNamespace(enabled=cs.cruiseState.enabled),
                          selfdriveStateSP=SimpleNamespace(mads=SimpleNamespace(available=True, active=engine.active)),
                          vehicleParameters=SimpleNamespace(stiffnessFactor=1., steerRatio=19., angleOffsetDeg=0., roll=0.),
                          lateralDelay=SimpleNamespace(lateralDelay=.2), lateralTorqueParameters=SimpleNamespace(useParams=False),
                          longitudinalPlan=SimpleNamespace(aTarget=0., shouldStop=False),
                          modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState=controlsd.LaneChangeState.off)),
                          onroadEvents=[])
    command, _ = controls.state_control()
    return cs, engine, command

  return update, interface, safety


@pytest.mark.parametrize('coupled', [(mode, uem) for mode in (0, 1, 2) for uem in (False, True)], indirect=True)
@pytest.mark.parametrize('flags,hud_mode', ((0x00, 0), (0x00, 6), (0x50, 6), (0xD0, 6), (0xB0, 6)))
def test_override_and_gray_hold_respect_selected_brake_mode(coupled, flags, hud_mode):
  update, interface, safety = coupled
  update(1, 0x1FB, 1, hud(0, 0xC0, 6), 55.)
  update(5_001, 0x24, 0, bytes(8), 55.)
  _, engine, command = update(10_001, 0x24, 0, ON, 55.)
  assert engine.active and command.latActive
  _, engine, command = update(50_001, 0x1FB, 1, hud(1, flags, hud_mode), 55.)
  assert engine.active and command.latActive and safety.get_controls_allowed_lateral()
  assert interface.CS.out.cruiseState.enabled == (flags == 0xB0)
  _, engine, command = update(60_001, 0x84, 0, BRAKE, 55.)
  mode = engine.steering_mode_on_brake
  assert engine.active == (mode == 0)
  assert command.latActive == (mode == 0)
  _, engine, _ = update(70_001, 0x84, 0, bytes(8), 55.)
  assert engine.active == (mode != 2)
  _, engine, command = update(80_001, 0x24, 0, bytes(8), 55.)
  if flags == 0xB0 and mode == 2:
    # This press starts disabled MADS in a valid active ACC session. A second
    # explicit toggle turns it off; returning from override must not undo it.
    assert engine.active and command.latActive
    _, engine, command = update(85_001, 0x24, 0, ON, 55.)
  assert not engine.active and not command.latActive
  _, engine, command = update(90_001, 0x1FB, 1, hud(2, 0x30, 3), 55.)
  assert not engine.active and not command.latActive


@pytest.mark.parametrize('coupled', [(mode, uem) for mode in (0, 1, 2) for uem in (False, True)], indirect=True)
@pytest.mark.parametrize('speed', (40., 55.))
def test_first_active_override_uses_uem_once_and_preserves_low_speed_gate(coupled, speed, monkeypatch):
  update, interface, safety = coupled
  reported = Mock()
  monkeypatch.setattr('openpilot.sunnypilot.mads.landrover.cloudlog.event', reported)
  update(1, 0x1FB, 1, hud(0, 0x80, 0), speed)
  _, engine, _ = update(10_001, 0x24, 0, ON, speed)
  assert not engine.active  # First button observation is initialization.
  cs, engine, command = update(50_001, 0x1FB, 1, hud(1, 0xB0, 6), speed)
  assert cs.cruiseState.enabled and not cs.blockPcmEnable
  expected = engine.landrover.uem
  assert engine.active == expected
  assert bool(safety.get_controls_allowed_lateral()) == expected
  assert command.latActive == (expected and speed > 50.)
  # Keep valid input fresh beyond both the old 249 ms and 1.56 s first phases.
  for counter in range(2, 43):
    us = 50_001+(counter-1)*50_000
    cs, engine, command = update(us, 0x1FB, 1, hud(counter & 15, 0xB0, 6), speed)
    assert cs.cruiseState.enabled and cs.blockPcmEnable
    assert engine.active == expected and command.latActive == (expected and speed > 50.)
    if counter % 2 == 0:
      update(us+1, 0x24, 0, ON, speed)
  cs, engine, command = update(us+49_000, 0x1FB, 1, hud(43 & 15, 0x30, 3), speed)
  assert cs.cruiseState.enabled and cs.blockPcmEnable and engine.active == expected
  requests = [call.kwargs for call in reported.call_args_list if call.args and call.args[0] == 'defender_mads_request'
              and call.kwargs.get('action') == 'request']
  assert len(requests) == int(expected)
  assert all(r['source'] == 'acc' for r in requests)
  assert not engine.landrover.pending_until_ns


@pytest.mark.parametrize('first_flags,first_mode', ((0x30, 3), (0xB0, 6)))
def test_active_state_return_after_explicit_lkas_off_never_reengages(coupled, first_flags, first_mode):
  update, _, safety = coupled
  update(1, 0x1FB, 1, hud(0, 0x80, 0), 55.)
  update(10_001, 0x24, 0, ON, 55.)
  _, engine, command = update(50_001, 0x1FB, 1, hud(1, first_flags, first_mode), 55.)
  assert engine.active and command.latActive
  _, engine, command = update(60_001, 0x24, 0, bytes(8), 55.)
  assert not engine.active and not command.latActive
  for counter, flags, mode in ((2, 0x30, 3), (3, 0xB0, 6), (4, 0x30, 3)):
    cs, engine, command = update(60_001+counter*20_000, 0x1FB, 1, hud(counter, flags, mode), 55.)
    assert cs.cruiseState.enabled and cs.blockPcmEnable
    assert not engine.active and not command.latActive and not safety.get_controls_allowed_lateral()


def test_unknown_recovery_needs_new_acc_then_low_speed_waits_without_losing_mads(coupled):
  update, interface, safety = coupled
  update(1, 0x1FB, 1, hud(0, 0xC0, 6))
  update(5_001, 0x24, 0, bytes(8))
  update(10_001, 0x24, 0, ON)
  _, engine, command = update(50_001, 0x1FB, 1, hud(1, 0x30, 3))
  assert engine.active and not command.latActive
  assert safety.get_controls_allowed_lateral()

  cs, engine, command = update(60_001, 0x1FB, 1, hud(2, 0xD0, 5))
  assert cs.cruiseState.available and not engine.active and not command.latActive
  assert not safety.get_controls_allowed_lateral()
  _, engine, _ = update(70_001, 0x1FB, 1, hud(3, 0x30, 3))
  assert not engine.active  # UNKNOWN -> ON is not a new request.
  update(80_001, 0x1FB, 1, hud(4, 0xC0, 6))
  _, engine, command = update(90_001, 0x1FB, 1, hud(5, 0x30, 3))
  assert engine.active and not command.latActive
  for counter, us, speed, expected in ((6, 100_001, 49., False), (7, 110_001, 50., False),
                                       (8, 120_001, 51., True), (9, 130_001, 55., True)):
    _, engine, command = update(us, 0x1FB, 1, hud(counter, 0x30, 3), speed)
    assert engine.active and command.latActive == expected
    control_sp = structs.CarControlSP()
    control_sp.mads.available = control_sp.mads.enabled = control_sp.mads.active = True
    # Two application calls include the 50 Hz Defender transmission step.
    sends = []
    for offset in (0, 1_000):
      _, batch = interface.apply(command.as_reader(), control_sp, us * 1000 + offset)
      sends.extend(data for address, data, bus in batch if address == 0x1F0 and bus == 1)
    assert sends and all(bool(data[3] & 0x80) == expected for data in sends)

  _, engine, command = update(140_001, 0x84, 0, BRAKE, 55.)
  assert not engine.active and not command.latActive
  _, engine, _ = update(150_001, 0x84, 0, bytes(8), 55.)
  assert not engine.active  # Releasing the brake cannot reuse the earlier ACC ON.
  update(160_001, 0x1FB, 1, hud(10, 0xC0, 6), 55.)
  _, engine, command = update(170_001, 0x1FB, 1, hud(11, 0x30, 3), 55.)
  assert engine.active and command.latActive
  _, engine, _ = update(180_001, 0x24, 0, bytes(8), 55.)
  assert not engine.active


@pytest.mark.parametrize('coupled', (0, 1, 2), indirect=True)
def test_real_mads_panda_and_tx_follow_each_selected_brake_mode(coupled):
  update, interface, safety = coupled
  update(1, 0x1FB, 1, hud(0, 0xC0, 6), 55.)
  update(5_001, 0x24, 0, bytes(8), 55.)
  _, engine, command = update(50_001, 0x1FB, 1, hud(1, 0x30, 3), 55.)
  assert engine.active and command.latActive
  mode = engine.steering_mode_on_brake
  _, engine, command = update(60_001, 0x84, 0, BRAKE, 55.)
  assert engine.active == (mode == 0)
  assert command.latActive == (mode == 0)
  assert engine.enabled == (mode != 2)
  _, engine, command = update(70_001, 0x1FB, 1, hud(2, 0xC0, 6), 55.)
  assert engine.active == (mode == 0) and command.latActive == (mode == 0)
  _, engine, command = update(80_001, 0x84, 0, bytes(8), 55.)
  assert engine.active == (mode != 2) and command.latActive == (mode != 2)
  _, engine, command = update(90_001, 0x1FB, 1, hud(3, 0x30, 3), 55.)
  assert engine.active and command.latActive
  # A 0->1 button change now disables, though the OEM bit becomes ON.
  _, engine, command = update(100_001, 0x24, 0, ON, 55.)
  assert not engine.active and not command.latActive and not safety.get_controls_allowed_lateral()
  _, engine, command = update(110_001, 0x24, 0, bytes(8), 55.)
  assert engine.active and command.latActive and safety.get_controls_allowed_lateral()


def test_low_speed_transmits_hud_standby_without_steering_authorization(coupled):
  update, interface, _ = coupled
  update(1, 0x1FB, 1, hud(0, 0xC0, 6))
  update(5_001, 0x24, 0, bytes(8))
  _, engine, command = update(50_001, 0x1FB, 1, hud(1, 0x30, 3), 40.)
  assert engine.enabled and engine.active and not command.latActive
  cc_sp = structs.CarControlSP()
  cc_sp.mads.available = cc_sp.mads.enabled = cc_sp.mads.active = True
  layout = DBC('landrover_defender_2023')
  lkas = layout.name_to_msg['LKAS_OP_TO_FLEXRAY']
  display = layout.name_to_msg['HUD_OP_TO_FLEXRAY']
  messages = []
  for offset in range(4):
    _, batch = interface.apply(command.as_reader(), cc_sp, 50_001_000 + offset)
    messages.extend(batch)
  steering = [dat for addr, dat, bus in messages if addr == lkas.address and bus == 1]
  hud_messages = [dat for addr, dat, bus in messages if addr == display.address and bus == 1]
  assert steering and hud_messages
  for dat in steering:
    assert lkas.sigs['EnAngle'].get_raw_value(dat) == 0
    assert lkas.sigs['ReqAngleTorque'].get_raw_value(dat) == 9000
  for dat in hud_messages:
    assert display.sigs['EnAngle'].get_raw_value(dat) == 0
    assert display.sigs['Engaged'].get_raw_value(dat) == 1


@pytest.mark.parametrize('coupled', [(2, False)], indirect=True)
def test_real_uem_off_needs_lca_action_and_never_uses_acc_edges(coupled):
  update, _, safety = coupled
  update(1, 0x1FB, 1, hud(0, 0xC0, 6), 55.)
  update(5_001, 0x24, 0, bytes(8), 55.)
  _, engine, command = update(50_001, 0x1FB, 1, hud(1, 0x30, 3), 55.)
  assert not engine.active and not command.latActive and not safety.get_controls_allowed_lateral()
  _, engine, command = update(60_001, 0x24, 0, ON, 55.)
  assert engine.active and command.latActive
  _, engine, command = update(70_001, 0x24, 0, bytes(8), 55.)
  assert not engine.active and not command.latActive
  update(80_001, 0x1FB, 1, hud(2, 0xC0, 6), 55.)
  _, engine, command = update(90_001, 0x1FB, 1, hud(3, 0x30, 3), 55.)
  assert not engine.active and not command.latActive


@pytest.mark.parametrize('coupled', [(mode, uem) for mode in (0, 1, 2) for uem in (False, True)], indirect=True)
@pytest.mark.parametrize('speed', (40., 55.))
def test_first_set_after_mode0_off_gray_respects_uem_speed_and_button(coupled, speed):
  update, _, safety = coupled
  cs, engine, command = update(1, 0x1FB, 1, hud(0, 0xC0, 0), speed)
  update(5_001, 0x24, 0, bytes(8), speed)
  assert not cs.cruiseState.enabled and not engine.enabled and not command.latActive
  assert not safety.get_controls_allowed_lateral()

  cs, engine, command = update(50_001, 0x1FB, 1, hud(1, 0x30, 3), speed)
  assert cs.cruiseState.enabled and not cs.blockPcmEnable
  uem = engine.landrover.uem
  assert engine.enabled == uem
  assert bool(safety.get_controls_allowed_lateral()) == uem
  assert command.latActive == (uem and speed > 50.)

  # The OEM bit was OFF throughout the first SET. A new button action still
  # toggles steering independently of ACC and honors the same speed limit.
  _, engine, command = update(60_001, 0x24, 0, ON, speed)
  assert engine.enabled == (not uem)
  assert bool(safety.get_controls_allowed_lateral()) == (not uem)
  assert command.latActive == (not uem and speed > 50.)


@pytest.mark.parametrize('coupled', (0, 1, 2), indirect=True)
def test_mode0_off_gray_does_not_turn_startup_or_recovery_on_into_requests(coupled):
  update, _, safety = coupled
  update(1, 0x1FB, 1, hud(0, 0x30, 3), 55.)
  update(5_001, 0x24, 0, bytes(8), 55.)
  _, engine, _ = update(50_001, 0x1FB, 1, hud(1, 0x30, 3), 55.)
  assert not engine.enabled and not safety.get_controls_allowed_lateral()

  update(60_001, 0x1FB, 1, hud(2, 0xC0, 0), 55.)
  _, engine, command = update(100_001, 0x1FB, 1, hud(3, 0x30, 3), 55.)
  assert engine.enabled and command.latActive
  _, engine, _ = update(110_001, 0x1FB, 1, bytes(8), 55.)
  assert not engine.enabled and not safety.get_controls_allowed_lateral()

  update(120_001, 0x1FB, 1, hud(4, 0x30, 3), 55.)
  update(130_001, 0x24, 0, bytes(8), 55.)
  _, engine, _ = update(150_001, 0x1FB, 1, hud(5, 0x30, 3), 55.)
  assert not engine.enabled and not safety.get_controls_allowed_lateral()
  update(160_001, 0x1FB, 1, hud(6, 0xC0, 0), 55.)
  _, engine, command = update(170_001, 0x1FB, 1, hud(7, 0x30, 3), 55.)
  assert engine.enabled and command.latActive


@pytest.mark.parametrize('coupled', [(mode, uem) for mode in (0, 1, 2) for uem in (False, True)], indirect=True)
def test_stopped_explicit_request_does_not_bypass_the_actual_control_speed_gate(coupled):
  update, _, safety = coupled
  update(1, 0x1FB, 1, hud(0, 0xC0, 6), 0.)
  update(5_001, 0x24, 0, bytes(8), 0.)
  update(10_001, 0x84, 0, BRAKE, 0.)
  cs, engine, command = update(20_001, 0x24, 0, ON, 0.)
  assert cs.standstill
  expected = engine.steering_mode_on_brake == 0
  assert engine.active == expected and bool(safety.get_controls_allowed_lateral()) == expected
  assert not command.latActive
  _, engine, command = update(30_001, 0x84, 0, bytes(8), 0.)
  assert engine.active == expected and not command.latActive
  _, engine, command = update(40_001, 0x24, 0, ON, 55.)
  assert engine.active == expected and command.latActive == expected
