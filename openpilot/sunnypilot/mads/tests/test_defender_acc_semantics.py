"""Exercise the Defender host, native safety and actual controlsd speed gate together."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car import structs
from opendbc.car.vehicle_model import VehicleModel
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


@pytest.fixture
def coupled(linked, monkeypatch):
  interface, safety = linked
  cp = interface.CP
  settings = Settings()
  clock = SimpleNamespace(us=1)
  stream = PandaStream(cp)
  sd = SimpleNamespace(CP=cp, CP_SP=structs.CarParamsSP(), params=settings, enabled=False, initialized=True,
                       CS_prev=state(False), sm=stream, state_machine=StateMachine(), events=Events(), events_sp=EventsSP())
  monkeypatch.setattr('openpilot.sunnypilot.mads.mads.Params', lambda: settings)
  monkeypatch.setattr('openpilot.sunnypilot.mads.mads.mads_time_ns', lambda sm: clock.us * 1000)
  engine = ModularAssistiveDrivingSystem(sd)
  assert engine.steering_mode_on_brake == 2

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
    cs.standstill = False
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


def test_unknown_recovery_needs_new_acc_then_low_speed_waits_without_losing_mads(coupled):
  update, interface, safety = coupled
  update(1, 0x1FB, 1, hud(0, 0xC0, 6))
  update(5_001, 0x24, 0, bytes(8))
  update(10_001, 0x24, 0, ON)
  _, engine, command = update(50_001, 0x1FB, 1, hud(1, 0x30, 3))
  assert engine.active and not command.latActive
  assert safety.get_controls_allowed_lateral()

  cs, engine, command = update(60_001, 0x1FB, 1, hud(2, 0x50, 6))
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
