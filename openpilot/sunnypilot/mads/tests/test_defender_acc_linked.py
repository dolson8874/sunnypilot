"""UEM reuse, legacy mode isolation, and the host/Panda permission boundary."""
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.values import CAR, LandroverFlags, defender_acc_linked
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from openpilot.cereal import custom
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.mads.landrover import LandroverMadsPolicy, configure_defender_mads
from openpilot.sunnypilot.selfdrive.car.landrover import defender_steering_ready

E = custom.OnroadEventSP.EventName


class Settings:
  def __init__(self, **overrides):
    self.values = {"Mads": True, "DefenderLkasIndependent": False, "MadsUnifiedEngagementMode": True, "MadsSteeringMode": 2}
    self.values.update(overrides)

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, **kwargs):
    return self.values[key]

  def put_bool(self, key, value, **kwargs):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


def config(settings=None):
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  assert configure_defender_mads(cp, settings or Settings())
  return cp


class PandaStream:
  def __init__(self, cp, now=1_000_000_000):
    self.good = True
    self.logMonoTime = {'pandaStates': now}
    self.panda = SimpleNamespace(safetyModel=cp.safetyConfigs[0].safetyModel, safetyParam=cp.safetyConfigs[0].safetyParam,
                                 alternativeExperience=cp.alternativeExperience, safetyRxChecksInvalid=False,
                                 heartbeatLost=False, controlsAllowedLateral=True)

  def __getitem__(self, key):
    assert key == 'pandaStates'
    return [self.panda]

  def all_checks(self, services):
    return self.good


def state(on, **fields):
  cs = structs.CarState(canValid=True)
  cs.cruiseState.available = True
  cs.cruiseState.enabled = on
  for key, value in fields.items():
    setattr(cs, key, value)
  return cs


def step(policy, stream, cs, now=None, active=False, request=False):
  if now is None:
    now = getattr(stream, "test_now", 990_000_000) + 10_000_000
  stream.test_now = now
  immediate_reply = defender_steering_ready(policy.cp, stream, now)
  events, esp = Events(), EventsSP()
  if request:
    esp.add(E.lkasEnable)
  policy.update_defender(cs, active, events, esp, stream, now)
  if policy.pending_until_ns and immediate_reply:
    # Even a zero-delay Panda reply is processed on the following host tick.
    stream.test_now = now + 1_000_000
    stream.logMonoTime['pandaStates'] = stream.test_now
    events, esp = Events(), EventsSP()
    policy.update_defender(cs, active, events, esp, stream, stream.test_now)
  return esp


@pytest.mark.parametrize('uem', (False, True))
def test_uem_alone_selects_acc_or_button_only_requests(uem):
  settings = Settings(MadsUnifiedEngagementMode=uem, MadsSteeringMode=0)
  saved = settings.values.copy()
  cp = config(settings)
  assert defender_acc_linked(cp)
  assert bool(cp.flags & LandroverFlags.DEFENDER_MADS_BUTTON_ONLY) == (not uem)
  assert cp.safetyConfigs[0].safetyParam == (7 if uem else 15)
  assert settings.values == saved


def test_old_independent_choice_migrates_once_to_uem_off():
  settings = Settings(DefenderLkasIndependent=True)
  cp = config(settings)
  assert cp.flags & LandroverFlags.DEFENDER_MADS_BUTTON_ONLY
  assert not settings.get_bool('MadsUnifiedEngagementMode')
  assert 'DefenderLkasIndependent' not in settings.values
  settings.put_bool('MadsUnifiedEngagementMode', True)
  assert not config(settings).flags & LandroverFlags.DEFENDER_MADS_BUTTON_ONLY


@pytest.mark.parametrize('brand,platform', [('landrover', CAR.RANGEROVER_VOGUE_2017), ('hyundai', 'KIA_CARNIVAL')])
def test_other_platforms_keep_identical_flags_even_if_same_numeric_bit_is_set(brand, platform):
  cp = structs.CarParams(brand=brand, carFingerprint=platform, flags=7, alternativeExperience=8192)
  before = cp.to_dict()
  assert not configure_defender_mads(cp, Settings())
  assert cp.to_dict() == before
  assert not defender_acc_linked(cp)


def test_valid_edge_rearms_after_brake_but_release_and_res_alone_do_not():
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  assert not step(policy, stream, state(False)).has(E.lkasEnable)
  assert step(policy, stream, state(True)).has(E.lkasEnable)
  assert step(policy, stream, state(True, brakePressed=True), active=True).has(E.lkasDisable)
  assert not step(policy, stream, state(False)).has(E.lkasEnable)
  assert not step(policy, stream, state(False)).has(E.lkasEnable)  # No inferred RES activation.
  assert step(policy, stream, state(True)).has(E.lkasEnable)
  off = state(False)
  off.cruiseState.available = False
  assert step(policy, stream, off, active=True).has(E.lkasDisable)
  on = state(True)
  on.cruiseState.available = False
  assert not step(policy, stream, on).has(E.lkasEnable)


def test_initial_on_and_recovery_on_are_not_driver_requests():
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  assert not step(policy, stream, state(True)).has(E.lkasEnable)
  assert not step(policy, stream, state(False, canValid=False)).has(E.lkasEnable)
  assert not step(policy, stream, state(True)).has(E.lkasEnable)
  step(policy, stream, state(False))
  assert not step(policy, stream, state(True, blockPcmEnable=True)).has(E.lkasEnable)
  assert not step(policy, stream, state(True)).has(E.lkasEnable)


def test_readiness_wait_is_bounded_and_does_not_resurrect_after_timeout():
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  stream.panda.controlsAllowedLateral = False
  step(policy, stream, state(False))
  assert not step(policy, stream, state(True)).has(E.lkasEnable)
  stream.panda.controlsAllowedLateral = True
  stream.logMonoTime['pandaStates'] = 1_100_000_000
  assert step(policy, stream, state(True), now=1_100_000_000).has(E.lkasEnable)
  step(policy, stream, state(False), now=1_110_000_000)
  stream.panda.controlsAllowedLateral = False
  step(policy, stream, state(True), now=1_120_000_000)
  step(policy, stream, state(True), now=1_370_000_000)
  stream.panda.controlsAllowedLateral = True
  stream.logMonoTime['pandaStates'] = 1_400_000_000
  assert not step(policy, stream, state(True), now=1_400_000_000).has(E.lkasEnable)


@pytest.mark.parametrize('fault', ['heartbeatLost', 'safetyRxChecksInvalid', 'safetyParam', 'alternativeExperience', 'stale', 'invalid'])
def test_panda_fault_or_mismatched_profile_blocks_host_output(fault):
  cp = config()
  stream = PandaStream(cp)
  assert defender_steering_ready(cp, stream, 1_000_000_000)
  if fault in ('heartbeatLost', 'safetyRxChecksInvalid'):
    setattr(stream.panda, fault, True)
  elif fault in ('safetyParam', 'alternativeExperience'):
    setattr(stream.panda, fault, 0)
  elif fault == 'stale':
    stream.logMonoTime['pandaStates'] = 749_999_999
  else:
    stream.good = False
  assert not defender_steering_ready(cp, stream, 1_000_000_000)
  policy = LandroverMadsPolicy(cp)
  assert step(policy, stream, state(True), active=True).has(E.lkasDisable)


def test_real_mads_state_machine_reuses_uem_and_keeps_independent_mode(monkeypatch):
  from openpilot.selfdrive.selfdrived.state import StateMachine
  from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
  cp = config()
  settings = Settings()
  monkeypatch.setattr('openpilot.sunnypilot.mads.mads.Params', lambda: settings)
  clock = SimpleNamespace(ns=1_000_000_000)
  monkeypatch.setattr('openpilot.sunnypilot.mads.mads.mads_time_ns', lambda sm: clock.ns)
  stream = PandaStream(cp)
  sd = SimpleNamespace(CP=cp, CP_SP=structs.CarParamsSP(), params=settings, enabled=False,
                       initialized=True, CS_prev=state(False), sm=stream, state_machine=StateMachine(),
                       events=Events(), events_sp=EventsSP())
  mads = ModularAssistiveDrivingSystem(sd)

  def update(cs):
    clock.ns += 10_000_000
    stream.logMonoTime['pandaStates'] = clock.ns
    sd.events.clear()
    sd.events_sp.clear()
    mads.update(cs)
    sd.CS_prev = cs
    if mads.landrover.pending_until_ns:
      clock.ns += 1_000_000
      stream.logMonoTime['pandaStates'] = clock.ns
      sd.events.clear()
      sd.events_sp.clear()
      mads.update(cs)
    return mads.active

  assert mads.steering_mode_on_brake == 2
  assert not update(state(False))
  assert update(state(True))
  assert not update(state(True, brakePressed=True))
  assert not update(state(False))
  assert update(state(True))
  off = state(True)
  off.cruiseState.available = False
  assert not update(off)
  assert not update(state(True))  # No new ACC request after explicit LKAS OFF.


@pytest.mark.parametrize('fault', ['brake', 'regen', 'invalid', 'lkas_off', 'acc_off'])
def test_pending_request_is_discarded_before_inputs_recover(fault):
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  stream.panda.controlsAllowedLateral = False
  step(policy, stream, state(False))
  step(policy, stream, state(True))
  assert policy.pending_until_ns
  bad = state(True)
  if fault == 'brake':
    bad.brakePressed = True
  elif fault == 'regen':
    bad.regenBraking = True
  elif fault == 'invalid':
    bad.canValid = False
  elif fault == 'lkas_off':
    bad.cruiseState.available = False
  else:
    bad.cruiseState.enabled = False
  step(policy, stream, bad)
  assert not policy.pending_until_ns
  stream.panda.controlsAllowedLateral = True
  # A recovery ON is deliberately blocked by CarState. Releasing a pedal or
  # receiving a repeated ON never resurrects the prior bounded request.
  assert not step(policy, stream, state(True, blockPcmEnable=True)).has(E.lkasEnable)


def test_repeated_button_event_does_not_extend_a_pending_request():
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  stream.panda.controlsAllowedLateral = False
  step(policy, stream, state(True), request=True)
  deadline = policy.pending_until_ns
  step(policy, stream, state(True), now=1_100_000_000, request=True)
  assert policy.pending_until_ns == deadline


def test_legacy_recorded_cp_keeps_independent_policy_but_upgrade_uses_default_off():
  legacy_cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  legacy_policy = LandroverMadsPolicy(legacy_cp)
  assert legacy_policy.lkas_button_only and not legacy_policy.acc_linked
  # The user explicitly selected the same default for existing installations.
  upgraded_cp = config(Settings(MadsUnifiedEngagementMode=True))
  assert defender_acc_linked(upgraded_cp)


@pytest.mark.parametrize('mode,expected', [(0, AE.ENABLE_MADS), (1, AE.ENABLE_MADS | AE.MADS_PAUSE_LATERAL_ON_BRAKE),
                                         (2, AE.ENABLE_MADS | AE.MADS_DISENGAGE_LATERAL_ON_BRAKE)])
def test_linked_brake_mode_uses_saved_choice_and_session_profile(mode, expected):
  from openpilot.sunnypilot.mads.helpers import read_steering_mode_param
  params = Settings(MadsSteeringMode=mode)
  cp = config(params)
  assert cp.alternativeExperience == expected
  params.values['MadsSteeringMode'] = (mode + 1) % 3
  assert read_steering_mode_param(cp, structs.CarParamsSP(), params) == mode
  assert defender_steering_ready(cp, PandaStream(cp), 1_000_000_000)


@pytest.mark.parametrize('mode', (-1, 3, None, True, 'Pause'))
def test_invalid_brake_modes_use_disengage(mode):
  cp = config(Settings(MadsSteeringMode=mode))
  assert cp.alternativeExperience == AE.ENABLE_MADS | AE.MADS_DISENGAGE_LATERAL_ON_BRAKE
