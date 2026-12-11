"""RR2017 standard settings and actual native safety/host brake transitions."""
from types import SimpleNamespace

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car import structs
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.landrovercan import create_rr_lkas_command
from opendbc.car.landrover.values import CAR, LandroverFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.sunnypilot.mads.helpers import read_steering_mode_param
from openpilot.sunnypilot.mads.landrover import configure_rr2017_mads
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.mads.tests.test_defender_acc_linked import PandaStream, Settings
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


class RRSettings(Settings):
  def get(self, key, **kwargs):
    return self.values.get(key)


def configured(mode=0, uem=True, **values):
  cp = CarInterface.get_non_essential_params(CAR.RANGEROVER_VOGUE_2017)
  params = RRSettings(MadsSteeringMode=mode, MadsUnifiedEngagementMode=uem, **values)
  assert configure_rr2017_mads(cp, params)
  return cp, params


@pytest.mark.parametrize('mode', (0, 1, 2))
@pytest.mark.parametrize('uem', (False, True))
def test_rr_uses_session_profile_and_preserves_saved_choices(mode, uem):
  cp, params = configured(mode, uem)
  assert read_steering_mode_param(cp, structs.CarParamsSP(), params) == mode
  assert bool(cp.safetyConfigs[0].safetyParam & LandroverFlags.RR2017_MADS_ACC_DISABLED) == (not uem)
  assert params.get('MadsUnifiedEngagementMode') == uem and params.get('MadsSteeringMode') == mode
  params.values['MadsSteeringMode'] = (mode+1) % 3
  assert read_steering_mode_param(cp, structs.CarParamsSP(), params) == mode


def test_explicit_legacy_off_migrates_once_without_enabling_or_overwriting_uem_brake():
  cp, params = configured(1, False, RR2017Mads=False)
  assert not params.get_bool('Mads') and not cp.alternativeExperience & AE.ENABLE_MADS
  assert 'RR2017Mads' not in params.values
  assert params.get('MadsSteeringMode') == 1 and not params.get_bool('MadsUnifiedEngagementMode')
  params.put_bool('Mads', True)
  configure_rr2017_mads(cp, params)
  assert cp.alternativeExperience & AE.ENABLE_MADS


@pytest.fixture
def coupled(monkeypatch, request):
  mode, uem = getattr(request, 'param', (0, True))
  cp, params = configured(mode, uem)
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(cp.safetyConfigs[0].safetyModel.raw, cp.safetyConfigs[0].safetyParam) == 0
  safety.init_tests()
  safety.mads_apply_alternative_experience(cp.alternativeExperience)
  stream = PandaStream(cp)
  sd = SimpleNamespace(CP=cp, CP_SP=structs.CarParamsSP(), params=params, enabled=False, initialized=True,
                       CS_prev=structs.CarState(), sm=stream, state_machine=StateMachine(), events=Events(), events_sp=EventsSP())
  monkeypatch.setattr('openpilot.sunnypilot.mads.mads.Params', lambda: params)
  engine = ModularAssistiveDrivingSystem(sd)
  packer = CANPacker('landrover_rangerover_2017')
  clock = [1]
  counter = [0]

  def step(acc=False, brake=False, valid=True, cancel_action=False):
    clock[0] += 40_000
    safety.set_timer(clock[0])
    for name, signals in (
      ('EPS_04', {'STEER_TORQUE04': 0}), ('SPEED_02', {'SPEED02': 90}),
      ('ACCELATOR_DRIVER', {'ACCELATOR_DRIVER': 0}),
      ('CRUISE_CONTROL', {'CRUISE_ON': acc, 'DRIVER_BRAKE': brake}),
      ('CRUISE_ACC', {'CruiseCancelRequestCandidate': 0}),
    ):
      addr, data, bus = packer.make_can_msg(name, 0, signals)
      assert safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, data))
    addr, data, _ = create_rr_lkas_command(counter[0], 0)
    counter[0] += 1
    assert safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, 2, data))
    cs = structs.CarState(canValid=valid, brakePressed=brake, vEgo=25., gearShifter=structs.CarState.GearShifter.drive)
    cs.cruiseState.enabled = cs.cruiseState.available = acc
    if cancel_action:
      cs.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.lkas, pressed=True)]
    sd.events.clear()
    sd.events_sp.clear()
    if acc and not sd.CS_prev.cruiseState.enabled:
      sd.events.add(log.OnroadEvent.EventName.pcmEnable)
    if not acc and sd.CS_prev.cruiseState.enabled:
      sd.events.add(log.OnroadEvent.EventName.pcmDisable)
    if brake:
      sd.events.add(log.OnroadEvent.EventName.pedalPressed)
    stream.logMonoTime['pandaStates'] = clock[0]*1000
    stream.panda.controlsAllowedLateral = safety.get_rr2017_steering_ready()
    sd.enabled, _ = sd.state_machine.update(sd.events)
    engine.update(cs)
    safety.receive_rr2017_mads_heartbeat(engine.enabled)
    sd.CS_prev = cs
    return engine, safety
  return step


@pytest.mark.parametrize('coupled', [(m, True) for m in (0, 1, 2)], indirect=True)
def test_rr_native_host_agree_on_brake_and_resume(coupled):
  step = coupled
  step()
  step()
  engine, safety = step(True)
  assert engine.active and safety.get_rr2017_steering_ready()
  mode = engine.steering_mode_on_brake
  engine, safety = step(False, True)
  assert engine.active == (mode == 0)
  assert safety.get_rr2017_steering_ready() == (mode == 0)
  engine, safety = step(False, False)
  assert engine.active == (mode != 2)
  assert safety.get_rr2017_steering_ready() == (mode != 2)
  engine, safety = step(True)
  assert engine.active and safety.get_rr2017_steering_ready()


@pytest.mark.parametrize('coupled', [(m, False) for m in (0, 1, 2)], indirect=True)
def test_rr_uem_off_has_no_enable_input(coupled):
  step = coupled
  step()
  step()
  engine, safety = step(True)
  assert not engine.active and not safety.get_controls_allowed_lateral()
  engine, safety = step(False, cancel_action=True)
  assert not engine.active and not safety.get_controls_allowed_lateral()


def test_rr_startup_recovery_and_cancel_cannot_reuse_acc_on(coupled):
  step = coupled
  assert not step(True)[0].enabled
  assert not step(True)[0].enabled
  step(False)
  assert step(True)[0].enabled
  assert not step(True, valid=False)[0].enabled
  assert not step(True)[0].enabled
  step(False)
  assert step(True)[0].enabled
  assert not step(False, cancel_action=True)[0].enabled
  assert not step(False)[0].enabled
