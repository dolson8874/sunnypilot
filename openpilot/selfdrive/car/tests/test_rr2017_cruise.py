import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.landrover.rr2017_cruise import FRESH_NS, RR2017StockCruise


def test_stock_acc_validity_and_independent_expiry():
  decoder = RR2017StockCruise()
  packer = CANPacker('landrover_rangerover_2017')
  stamp = 1_000_000_000
  assert decoder.update([], stamp) == (0, 0)

  # CR00 raw 8695 from the recorded RR2017 90 km/h candidate.
  speed = (0x284, bytes.fromhex('00000000000021f7'), 0)
  expected_speed = 8695 * 0.01035
  for encoded, expected_gap in enumerate((3, 2, 4, 1)):
    stamp += 1
    gap = packer.make_can_msg('CR01', 0, {'GAP': encoded})
    gap = (gap[0], gap[1][:-1] + bytes([gap[1][-1] | 20]), gap[2])
    assert decoder.update([(stamp, [speed, gap])], stamp) == (expected_speed, expected_gap)

  expiry = stamp + FRESH_NS
  invalid_packets = [(speed[0], speed[1], 2), (speed[0], speed[1][:-1], 0), (gap[0], gap[1] + b'\0', 0)]
  assert decoder.update([(expiry, invalid_packets)], expiry) == (0, 0)
  assert decoder.update([(expiry, [gap])], expiry) == (0, 1)
  assert decoder.update([], expiry - 1) == (expected_speed, 0)


@pytest.mark.parametrize("reason,expected", [("brake", True), ("cancel", True), ("unknown", False)])
def test_stock_gap_standby_requires_an_observed_cancellation(reason, expected):
  decoder = RR2017StockCruise()
  packer = CANPacker('landrover_rangerover_2017')
  # CR00 raw 8695 from the recorded RR2017 90 km/h candidate.
  speed = (0x284, bytes.fromhex('00000000000021f7'), 0)
  expected_speed = 8695 * 0.01035
  gap = packer.make_can_msg('CR01', 0, {'GAP': 2})
  cancel = packer.make_can_msg('CRUISE_ACC', 0, {'CruiseCancelRequestCandidate': 1})
  start = 1_000_000_000
  dt = 50_000_000

  assert decoder.update([(start, [speed, gap])], start) == (expected_speed, 4)
  assert not decoder.standby  # Startup with a cached set speed.

  now = start + dt
  decoder.update([(now, [speed, gap])], now, cruise_active=True)
  now += dt
  frames = [speed, gap, cancel] if reason == "cancel" else [speed, gap]
  decoder.update([(now, frames)], now, brake_pressed=reason == "brake")
  assert decoder.standby is expected

  now += FRESH_NS
  assert decoder.update([(now, [gap])], now) == (0, 4)
  assert not decoder.standby
  now += dt
  assert decoder.update([(now, [speed])], now) == (expected_speed, 4)
  assert not decoder.standby  # Fresh CAN alone does not re-arm a lost standby state.


@pytest.mark.parametrize("enabled", [False, True])
@pytest.mark.parametrize("transition", ["brake", "cancel"])
def test_mads_cancel_requires_fresh_acc_off_and_new_press(enabled, transition):
  decoder = RR2017StockCruise(mads_cancel_release=enabled)
  packer = CANPacker('landrover_rangerover_2017')
  released = packer.make_can_msg('CRUISE_ACC', 0, {'CruiseCancelRequestCandidate': 0})
  pressed = packer.make_can_msg('CRUISE_ACC', 0, {'CruiseCancelRequestCandidate': 1})
  acc_on = packer.make_can_msg('CRUISE_CONTROL', 0, {'CRUISE_ON': 1})
  acc_off = packer.make_can_msg('CRUISE_CONTROL', 0, {'DRIVER_BRAKE': transition == "brake"})
  gap4 = packer.make_can_msg('CR01', 0, {'GAP': 2})
  start = 1_000_000_000
  dt = 70_000_000

  for step, frames, expected in (
    (0, [acc_on, pressed], False),  # Startup with a held button.
    (1, [acc_on, released], False),
    (2, [acc_off, gap4, pressed if transition == "cancel" else released], False),
    (3, [acc_off, pressed if transition == "cancel" else released], False),
    (4, [acc_off, released], False),
    (5, [acc_off, (pressed[0], pressed[1], 2)], False),
    (6, [acc_off, pressed], enabled),
    (7, [acc_off, pressed], False),
    (8, [acc_off, released], False),
  ):
    stamp = start + step * dt
    _, gap = decoder.update([(stamp, frames)], stamp)
    if step == 2:
      assert gap == 4
    assert decoder.lkas_release_requested is expected


@pytest.mark.parametrize("reason", ["stale_acc", "stale_button", "invalid_can"])
def test_cancel_does_not_use_stale_input(reason):
  decoder = RR2017StockCruise(mads_cancel_release=True)
  packer = CANPacker('landrover_rangerover_2017')
  released = packer.make_can_msg('CRUISE_ACC', 0, {'CruiseCancelRequestCandidate': 0})
  pressed = packer.make_can_msg('CRUISE_ACC', 0, {'CruiseCancelRequestCandidate': 1})
  off = packer.make_can_msg('CRUISE_CONTROL', 0, {'CRUISE_ON': 0})
  start = 1_000_000_000
  dt = 70_000_000
  for tick in (0, 1, 2):
    stamp = start + tick * dt
    decoder.update([(stamp, [off, released])], stamp)
  if reason == "stale_button":
    for tick in range(3, 9):
      stamp = start + tick * dt
      decoder.update([(stamp, [off])], stamp)
  elif reason == "invalid_can":
    stamp = start + 3 * dt
    decoder.update([], stamp, can_valid=False)
  stamp = start + (9 if reason == "stale_button" else 4) * dt
  decoder.update([(stamp, [pressed])], stamp)
  assert not decoder.lkas_release_requested


@pytest.mark.parametrize("acc_on_first", [False, True])
def test_cancel_respects_frame_order_within_one_batch(acc_on_first):
  decoder = RR2017StockCruise(mads_cancel_release=True)
  packer = CANPacker('landrover_rangerover_2017')
  release = packer.make_can_msg('CRUISE_ACC', 0, {'CruiseCancelRequestCandidate': 0})
  press = packer.make_can_msg('CRUISE_ACC', 0, {'CruiseCancelRequestCandidate': 1})
  acc_off = packer.make_can_msg('CRUISE_CONTROL', 0, {'CRUISE_ON': 0})
  acc_on = packer.make_can_msg('CRUISE_CONTROL', 0, {'CRUISE_ON': 1})
  start = 1_000_000_000
  period = 50_000_000
  for step in range(3):
    stamp = start + step * period
    decoder.update([(stamp, [acc_off, release])], stamp)

  frames = [acc_on, press] if acc_on_first else [press, acc_on]
  stamp = start + 3 * period
  decoder.update([(stamp, frames)], stamp)
  assert decoder.lkas_release_requested is not acc_on_first


def test_rr2017_requires_current_matching_panda_permission():
  from unittest.mock import MagicMock
  from opendbc.car import structs
  from openpilot.cereal import log
  from openpilot.sunnypilot.selfdrive.car.landrover import rr2017_steering_ready

  cp = structs.CarParams(alternativeExperience=1024, safetyConfigs=[{'safetyModel': 'landrover', 'safetyParam': 49152}])
  ps = log.PandaState.new_message(safetyModel='landrover', safetyParam=49152, alternativeExperience=1024,
                                  controlsAllowed=True, controlsAllowedLateral=True)
  sm = MagicMock()
  sm.all_checks.return_value = True
  sm.logMonoTime = {'pandaStates': 1_000_000_000}
  sm.__getitem__.return_value = [ps]
  assert rr2017_steering_ready(cp, sm, 1_100_000_000)
  assert not rr2017_steering_ready(cp, sm, 900_000_000)
  assert not rr2017_steering_ready(cp, sm, 1_250_000_001)
  for key, value in [('controlsAllowedLateral', False), ('safetyRxChecksInvalid', True), ('heartbeatLost', True),
                     ('safetyModel', 'noOutput'), ('safetyParam', 32768), ('alternativeExperience', 0)]:
    other = ps.as_reader().as_builder()
    setattr(other, key, value)
    sm.__getitem__.return_value = [other]
    assert not rr2017_steering_ready(cp, sm, 1_100_000_000)
  sm.__getitem__.return_value = []
  assert not rr2017_steering_ready(cp, sm, 1_100_000_000)


@pytest.mark.parametrize('mads,rr_mads,disengage,expected', [
  (True, True, True, 0xC000), (True, True, False, 0xC000), (True, False, False, 0xA000),
  (False, True, False, 0xA000), (False, False, True, 0x9000),
])
def test_rr2017_selects_matching_host_and_panda_gas_policy(mads, rr_mads, disengage, expected):
  from unittest.mock import MagicMock
  from opendbc.car import structs
  from opendbc.car.landrover.values import CAR, rr2017_gas_disengages
  from opendbc.safety import ALTERNATIVE_EXPERIENCE
  from openpilot.sunnypilot.mads.helpers import set_alternative_experience

  cp = structs.CarParams(carFingerprint=CAR.RANGEROVER_VOGUE_2017, safetyConfigs=[{'safetyModel': 'landrover', 'safetyParam': 0xC000}],
                         alternativeExperience=ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
  params = MagicMock()
  params.get_bool.side_effect = {'Mads': mads, 'DisengageOnAccelerator': disengage}.__getitem__
  params.get.return_value = rr_mads
  set_alternative_experience(cp, structs.CarParamsSP(), params)
  assert cp.safetyConfigs[0].safetyParam == expected
  assert bool(cp.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS) == (expected == 0xC000)
  assert rr2017_gas_disengages(cp.safetyConfigs, True, False) == (expected == 0x9000)
  assert not rr2017_gas_disengages(cp.safetyConfigs, True, True)
