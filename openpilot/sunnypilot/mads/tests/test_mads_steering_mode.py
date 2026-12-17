"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.common.parameterized import parameterized

from openpilot.cereal import log, custom
from opendbc.car import structs
from opendbc.car.landrover.values import LandroverFlags
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine as MainStateMachine
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake, read_steering_mode_param
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaFlagsSP
from openpilot.common.test import OpenpilotTestCase

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
SafetyModel = structs.CarParams.SafetyModel


def make_car_state(brake_pressed=False, regen_braking=False, standstill=False, v_ego=0.0):
  cs = structs.CarState()
  cs.brakePressed = brake_pressed
  cs.regenBraking = regen_braking
  cs.standstill = standstill
  cs.vEgo = v_ego
  cs.cruiseState.available = True
  return cs


def make_panda_state(mocker, controls_allowed_lateral=True):
  ps = mocker.MagicMock()
  ps.controlsAllowedLateral = controls_allowed_lateral
  ps.safetyModel = SafetyModel.hyundai
  return ps


def make_params_mock(mocker, values):
  params = mocker.MagicMock()
  params.get = mocker.MagicMock(side_effect=lambda k, **kwargs: values[k])
  return params


def make_mads(mocker, steering_mode, defender_lkas=False):
  sd = mocker.MagicMock()
  sd.CP = structs.CarParams()
  sd.CP.brand = "landrover" if defender_lkas else "hyundai"
  if defender_lkas:
    sd.CP.flags = int(LandroverFlags.CRUISE_HUD_BENCH)
  sd.CP_SP = structs.CarParamsSP()
  sd.params = mocker.MagicMock()
  sd.params.get_bool = mocker.MagicMock(side_effect=lambda k: {
    "Mads": True, "MadsMainCruiseAllowed": False,
    "DisengageOnAccelerator": True, "MadsUnifiedEngagementMode": False,
  }.get(k, False))
  sd.params.get = mocker.MagicMock(return_value=steering_mode)
  sd.events = Events()
  sd.events_sp = EventsSP()
  sd.enabled = False
  sd.enabled_prev = False
  sd.initialized = True
  sd.CS_prev = make_car_state()
  sd.sm = mocker.MagicMock()
  samples = {'pandaStates': [make_panda_state(mocker)]}
  sd.sm.__getitem__.side_effect = samples.__getitem__
  sd.sm.__setitem__.side_effect = samples.__setitem__
  sd.sm.all_checks.return_value = True
  sd.state_machine = mocker.MagicMock()

  mads = ModularAssistiveDrivingSystem(sd)
  mads.enabled_toggle = True
  mads.steering_mode_on_brake = steering_mode
  return mads, sd


def run_frames(mads, sd, cs, n=1):
  for _ in range(n):
    mads.update(cs)
    sd.CS_prev = cs
    sd.events.clear()
    sd.events_sp.clear()


class TestRR2017Mads(OpenpilotTestCase):
  @parameterized.expand([(False, False), (False, True), (True, False), (True, True)], names=["disengage_on_accelerator", "mads_active"])
  def test_gas_press_and_new_acc_edge_with_pedal_held(self, mocker, disengage_on_accelerator, mads_active):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    mads.landrover.rr2017 = mads.landrover.acc_off_seen = mads.unified_engagement_mode = True
    mads.landrover.previous_acc = False  # This fixture represents a previously observed ACC-off state.
    mads.disengage_on_accelerator = disengage_on_accelerator
    mads.enabled = mads.active = mads_active
    mads.state_machine.state = State.enabled if mads_active else State.disabled
    sd.state_machine = MainStateMachine()
    mads.state_machine.ss_state_machine = sd.state_machine
    cs = make_car_state(v_ego=20)
    cs.canValid = cs.cruiseState.enabled = cs.gasPressed = True
    sd.CS_prev.gasPressed = True
    sd.events.add(EventName.gasPressedOverride)
    sd.events.add(EventName.pcmEnable)
    sd.enabled, sd.active = sd.state_machine.update(sd.events)
    mads.update(cs)
    assert sd.enabled and mads.active  # ACC rose while gas was already held.

    # Release and press the accelerator again while stock ACC stays on.
    sd.events.clear()
    released = cs.as_reader().as_builder()
    released.gasPressed = False
    sd.CS_prev = cs
    sd.enabled, sd.active = sd.state_machine.update(sd.events)
    mads.update(released)
    sd.CS_prev = released
    sd.events.clear()
    sd.events.add(EventName.gasPressedOverride)
    if disengage_on_accelerator:
      sd.events.add(EventName.pedalPressed)
    sd.enabled, sd.active = sd.state_machine.update(sd.events)
    mads.update(cs)
    assert sd.enabled == (not disengage_on_accelerator)
    assert mads.active
    assert not sd.events_sp.has(EventNameSP.manualSteeringRequired)

  def test_cancel_while_paused_prevents_silent_resume(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    mads.landrover.rr2017 = mads.no_main_cruise = mads.landrover.acc_off_seen = True
    mads.state_machine.state = State.paused
    mads.enabled = True
    cs = make_car_state(standstill=True)
    cs.canValid = True
    cs.cruiseState.available = False
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.lkas, pressed=True)]
    sd.events.add(EventName.wrongGear)
    run_frames(mads, sd, cs)
    assert not mads.enabled
    cs.buttonEvents = []
    run_frames(mads, sd, cs)
    assert not mads.active

  def test_rr_lateral_mismatch_requires_consecutive_checks(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    mads.landrover.rr2017 = mads.enabled = mads.active = sd.enabled = True
    panda = sd.sm['pandaStates'][0]
    panda.safetyModel = SafetyModel.landrover
    for _ in range(200):
      panda.controlsAllowedLateral = False
      mads.data_sample()
      panda.controlsAllowedLateral = True
      mads.data_sample()
    assert mads.lateral_mismatch_counter == 0
    panda.controlsAllowedLateral = False
    for _ in range(200):
      mads.data_sample()
    assert mads.lateral_mismatch_counter == 200

  def test_brake_then_cancel_without_gap_status(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    mads.landrover.rr2017 = True
    mads.landrover.acc_off_seen = True
    mads.state_machine.state = State.enabled
    mads.enabled = mads.active = True
    sd.CP.brand = "landrover"
    sd.CP.pcmCruise = True
    sd.CS_prev.cruiseState.enabled = True

    cs = make_car_state(brake_pressed=True, v_ego=22.0)
    cs.canValid = True
    sd.events.add(EventName.pcmDisable)
    sd.events.add(EventName.pedalPressed)
    run_frames(mads, sd, cs)
    assert mads.active

    cs.brakePressed = False
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.lkas, pressed=True)]
    run_frames(mads, sd, cs)
    assert not mads.active


class TestDefenderManualLkas(OpenpilotTestCase):
  def test_pcm_enable_does_not_start_manual_lkas(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE, defender_lkas=True)
    mads.unified_engagement_mode = True
    cs = make_car_state(v_ego=20.0)
    cs.cruiseState.available = False
    sd.CS_prev = cs

    sd.events.add(EventName.pcmEnable)
    mads.update(cs)
    assert sd.events.has(EventName.pcmEnable)
    assert not mads.enabled
    sd.events.clear()

    cs = cs.as_reader().as_builder()
    cs.cruiseState.available = True
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.lkas, pressed=True)]
    run_frames(mads, sd, cs)
    assert mads.active

    cs = cs.as_reader().as_builder()
    cs.cruiseState.available = False
    cs.buttonEvents = []
    run_frames(mads, sd, cs)
    assert not mads.enabled


# should_silent_lkas_enable across all modes

class TestShouldSilentLkasEnable(OpenpilotTestCase):
  @parameterized.expand([(True, False), (False, True)], names=["brake", "regen"])
  def test_pause_blocks_reenable_on_braking_at_standstill(self, mocker, brake, regen):
    mads, _ = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    cs = make_car_state(brake_pressed=brake, regen_braking=regen, standstill=True)
    assert mads.should_silent_lkas_enable(cs) is False

  def test_pause_allows_reenable_on_brake_release(self, mocker):
    mads, _ = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    cs = make_car_state(standstill=True)
    assert mads.should_silent_lkas_enable(cs) is True

  def test_remain_active_ignores_brake(self, mocker):
    mads, _ = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    cs = make_car_state(brake_pressed=True, standstill=True)
    assert mads.should_silent_lkas_enable(cs) is True

  def test_disengage_ignores_brake_for_silent_enable(self, mocker):
    mads, _ = make_mads(mocker, MadsSteeringModeOnBrake.DISENGAGE)
    cs = make_car_state(brake_pressed=True, standstill=True)
    assert mads.should_silent_lkas_enable(cs) is True


# pause

class TestPauseMode(OpenpilotTestCase):
  def test_pauses_at_standstill_brake_already_held(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    mads.state_machine.state = State.enabled
    mads.enabled = True
    mads.active = True
    sd.CS_prev = make_car_state(brake_pressed=True, standstill=True)
    sd.sm['pandaStates'] = [make_panda_state(mocker, False)]
    cs = make_car_state(brake_pressed=True, standstill=True)

    run_frames(mads, sd, cs, n=199)
    mads.update(cs)

    assert not sd.events_sp.has(EventNameSP.controlsMismatchLateral)
    assert mads.state_machine.state == State.paused
    assert mads.lateral_mismatch_counter == 0

  def test_stays_paused_at_standstill_brake_held(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    mads.state_machine.state = State.enabled
    mads.enabled = True
    mads.active = True

    sd.events.add(EventName.pedalPressed)
    run_frames(mads, sd, make_car_state(brake_pressed=True, v_ego=15.0))
    assert mads.state_machine.state == State.paused

    sd.sm['pandaStates'] = [make_panda_state(mocker, False)]
    run_frames(mads, sd, make_car_state(brake_pressed=True, standstill=True), n=250)
    assert mads.state_machine.state == State.paused

  def test_resumes_on_brake_release_at_standstill(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    mads.state_machine.state = State.paused
    mads.enabled = True
    mads.active = False

    run_frames(mads, sd, make_car_state(standstill=True))
    assert mads.state_machine.state == State.enabled

  def test_full_cycle_moving_to_standstill(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    mads.state_machine.state = State.enabled
    mads.enabled = True
    mads.active = True

    sd.events.add(EventName.pedalPressed)
    run_frames(mads, sd, make_car_state(brake_pressed=True, v_ego=15.0))
    assert mads.state_machine.state == State.paused

    sd.sm['pandaStates'] = [make_panda_state(mocker, False)]
    run_frames(mads, sd, make_car_state(brake_pressed=True, standstill=True), n=250)
    assert mads.state_machine.state == State.paused

    sd.sm['pandaStates'] = [make_panda_state(mocker, True)]
    run_frames(mads, sd, make_car_state(standstill=True))
    assert mads.state_machine.state == State.enabled


# disengage

class TestDisengageMode(OpenpilotTestCase):
  def test_brake_while_enabled_disables(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.DISENGAGE)
    mads.state_machine.state = State.enabled
    mads.enabled = True
    mads.active = True

    sd.events.add(EventName.pedalPressed)
    run_frames(mads, sd, make_car_state(brake_pressed=True, v_ego=10.0))
    assert mads.state_machine.state == State.disabled

  def test_brake_sends_lkas_disable_when_enabled(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.DISENGAGE)
    mads.state_machine.state = State.enabled
    mads.enabled = True
    mads.active = True

    sd.events.add(EventName.pedalPressed)
    mads.update_events(make_car_state(brake_pressed=True, v_ego=5.0))
    assert sd.events_sp.has(EventNameSP.lkasDisable)


# remain active

class TestRemainActiveMode(OpenpilotTestCase):
  def test_brake_does_not_pause_or_disable(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    mads.state_machine.state = State.enabled
    mads.enabled = True
    mads.active = True

    sd.events.add(EventName.pedalPressed)
    run_frames(mads, sd, make_car_state(brake_pressed=True, v_ego=10.0))
    assert mads.state_machine.state == State.enabled


# lateral mismatch counter

class TestLateralMismatchCounter(OpenpilotTestCase):
  def test_no_accumulation_while_paused(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    mads.state_machine.state = State.paused
    mads.enabled = True
    mads.active = False
    sd.sm['pandaStates'] = [make_panda_state(mocker, False)]

    run_frames(mads, sd, make_car_state(brake_pressed=True, standstill=True), n=250)
    assert mads.lateral_mismatch_counter == 0

  def test_accumulates_when_active_and_panda_disagrees(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    mads.enabled = True
    mads.active = True
    sd.sm['pandaStates'] = [make_panda_state(mocker, False)]

    for _ in range(200):
      mads.data_sample()
    assert mads.lateral_mismatch_counter == 200


# brand restrictions

class TestBrandSteeringModeRestrictions(OpenpilotTestCase):
  def test_rivian_forced_to_disengage(self, mocker):
    CP = structs.CarParams()
    CP.brand = "rivian"
    CP_SP = structs.CarParamsSP()
    params = mocker.MagicMock()
    assert read_steering_mode_param(CP, CP_SP, params) == MadsSteeringModeOnBrake.DISENGAGE
    params.get.assert_not_called()

  def test_tesla_without_vehicle_bus_forced_to_disengage(self, mocker):
    CP = structs.CarParams()
    CP.brand = "tesla"
    CP_SP = structs.CarParamsSP()
    CP_SP.flags = 0
    params = mocker.MagicMock()
    assert read_steering_mode_param(CP, CP_SP, params) == MadsSteeringModeOnBrake.DISENGAGE

  @parameterized.expand([MadsScreenButtonType.THREE_FINGER,
                                             MadsScreenButtonType.FOUR_FINGER,
                                             MadsScreenButtonType.FIVE_FINGER], names=["screen_button"])
  def test_tesla_with_vehicle_bus_uses_param(self, mocker, screen_button):
    CP = structs.CarParams()
    CP.brand = "tesla"
    CP_SP = structs.CarParamsSP()
    CP_SP.flags = TeslaFlagsSP.HAS_VEHICLE_BUS
    params = make_params_mock(mocker, {"TeslaMadsScreenButton": screen_button,
                                       "MadsSteeringMode": MadsSteeringModeOnBrake.REMAIN_ACTIVE})
    assert read_steering_mode_param(CP, CP_SP, params) == MadsSteeringModeOnBrake.REMAIN_ACTIVE

  def test_tesla_with_vehicle_bus_screen_button_off_forced_to_disengage(self, mocker):
    CP = structs.CarParams()
    CP.brand = "tesla"
    CP_SP = structs.CarParamsSP()
    CP_SP.flags = TeslaFlagsSP.HAS_VEHICLE_BUS
    params = make_params_mock(mocker, {"TeslaMadsScreenButton": MadsScreenButtonType.OFF,
                                       "MadsSteeringMode": MadsSteeringModeOnBrake.REMAIN_ACTIVE})
    assert read_steering_mode_param(CP, CP_SP, params) == MadsSteeringModeOnBrake.DISENGAGE

  @parameterized.expand(["hyundai", "toyota", "honda", "gm"], names=["brand"])
  def test_other_brands_use_param(self, mocker, brand):
    CP = structs.CarParams()
    CP.brand = brand
    CP_SP = structs.CarParamsSP()
    params = mocker.MagicMock()
    params.get = mocker.MagicMock(return_value=MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    assert read_steering_mode_param(CP, CP_SP, params) == MadsSteeringModeOnBrake.REMAIN_ACTIVE
