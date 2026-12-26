"""Manual Offroad maintenance does not depend on vehicle CAN or a connection mode."""
import hashlib
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.cereal import messaging, log
from openpilot.selfdrive.car.landrover.fpga import vehicle, maintenance, programmer, worker
from openpilot.selfdrive.car.landrover.tests import test_fpga_update

job_setup = test_fpga_update.job_setup
good_evidence = test_fpga_update.good_evidence


@pytest.mark.parametrize('panda_time,controls', [(0., ()), (0., (True,)), (9.9, ())])
def test_offroad_without_panda_can_or_voltage_is_allowed(panda_time, controls):
  evidence = replace(good_evidence(), panda_time=panda_time, controls_allowed=controls, power_time=0., voltage=0.)
  evidence.require()
  assert evidence.details()['vehicle_can_required'] is False
  assert 'park' not in evidence.details() and 'stationary' not in evidence.details()


@pytest.fixture
def live_guard(monkeypatch):
  now = [10.]
  flags = {'IsOffroad': True}
  states = {
    'deviceState': SimpleNamespace(started=False),
    'managerState': SimpleNamespace(processes=[SimpleNamespace(name=n, running=False)
                       for n in ('card', 'controlsd', 'selfdrived', 'flexray_logd')]),
    'pandaStates': [], 'peripheralState': SimpleNamespace(voltage=0, pandaType=log.PandaState.PandaType.unknown),
  }
  class State(dict):
    valid = {'deviceState': True, 'managerState': True, 'pandaStates': False, 'peripheralState': False}
    alive = valid.copy()
    logMonoTime = dict.fromkeys(states, 9_900_000_000)
    def update(self, _):
      pass
  monkeypatch.setattr(vehicle.time, 'monotonic', lambda: now[0])
  monkeypatch.setattr(messaging, 'SubMaster', lambda *a, **k: State(states))
  # No CAN socket is required, even with no manual-Offroad parameter or ECU data.
  monkeypatch.setattr(messaging, 'sub_sock', Mock(side_effect=AssertionError('unexpected CAN subscription')))
  return vehicle.LiveGuard(SimpleNamespace(get_bool=lambda key: flags.get(key, False))), now, flags


def test_live_offroad_guard_initializes_without_can_subscription_or_vehicle_dbc(live_guard):
  guard, _, _ = live_guard
  guard.check()
  assert guard.last_evidence['offroad'] and guard.last_evidence['voltage_mV'] == 0


def test_panda_update_observation_is_bounded_read_only_and_marks_age(live_guard):
  guard, now, _ = live_guard
  sample = SimpleNamespace(pandaType=log.PandaState.PandaType.dos, uptime=925,
                           safetyModel='noOutput',
                           faults=['interruptRateCan2'] * 50,
                           canState1=SimpleNamespace(totalErrorCnt=66252, irq1CallRate=2500))
  guard.sm['pandaStates'] = [sample] * 10
  observation = guard.observe_panda()
  assert len(observation['pandas']) == 2 and len(observation['pandas'][0]['faults']) == 8
  assert observation['pandas'][0]['uptime'] == 925
  assert observation['pandas'][0]['can'][1]['totalErrorCnt'] == 66252
  assert observation['valid'] is False and observation['alive'] is False
  assert observation['sample_at'] == 9.9 and observation['age_seconds'] == pytest.approx(.1)
  now[0] = 13.
  assert guard.observe_panda()['age_seconds'] == pytest.approx(3.1)
  assert sample.faults == ['interruptRateCan2'] * 50


@pytest.mark.parametrize('fails', [False, True])
def test_program_records_before_after_panda_without_new_gates_or_boot_confirmation(job_setup, fails):
  factory, events, *_ = job_setup
  job = factory()
  previous_factory = job.guard_factory
  source = {'sample_at': 10., 'pandas': [{'faults': []}]}
  observations = []
  def observe():
    if fails:
      raise RuntimeError('injected telemetry failure')
    source['pandas'][0]['faults'] = [] if not observations else ['interruptRateCan2']
    observations.append(True)
    return source
  def new_guard(params):
    guard = previous_factory(params)
    guard.observe_panda = observe
    return guard
  job.guard_factory = new_guard
  job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token)
  status = maintenance.read_status(job.directory)
  assert status['phase'] == 'awaiting_onroad' and status['boot_verified'] is False
  evidence = status['panda_update_diagnostics']
  assert set(evidence) == {'before_helper', 'after_helper', 'after_reboot'}
  if fails:
    assert all(value['available'] is False for value in evidence.values())
  else:
    assert evidence['before_helper']['pandas'][0]['faults'] == []
    assert evidence['after_helper']['pandas'][0]['faults'] == ['interruptRateCan2']
    assert evidence['after_reboot']['sample_at'] == evidence['before_helper']['sample_at']
  assert [event for event in events if event != 'guard'] == ['probe', 'program', 'verify', 'reboot']


@pytest.mark.parametrize('change', ['flag', 'started', 'device_invalid', 'device_stale', 'manager_stale', 'process', 'controls'])
def test_live_guard_rechecks_offroad_and_processes_during_work(live_guard, change):
  guard, _, flags = live_guard
  guard.check()
  if change == 'flag':
    flags['IsOffroad'] = False
  elif change == 'started':
    guard.sm['deviceState'].started = True
  elif change == 'device_invalid':
    guard.sm.valid['deviceState'] = False
  elif change == 'device_stale':
    guard.sm.logMonoTime['deviceState'] = 1
  elif change == 'manager_stale':
    guard.sm.logMonoTime['managerState'] = 1
  elif change == 'process':
    guard.sm['managerState'].processes[0].running = True
  else:
    guard.sm.valid['pandaStates'] = guard.sm.alive['pandaStates'] = True
    guard.sm['pandaStates'] = [SimpleNamespace(pandaType=log.PandaState.PandaType.dos, controlsAllowed=True, voltage=0)]
  with pytest.raises(RuntimeError):
    guard.check()


def test_manual_program_holds_offroad_and_preserves_the_verified_pipeline(job_setup):
  factory, events, *_ = job_setup
  job = factory()
  job.params.put_bool = Mock()
  job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token)
  status = maintenance.read_status(job.directory)
  assert status['offroad_hold'] and 'maintenance_mode' not in status
  assert status['phase'] == 'awaiting_onroad' and status['image_verified'] and not status['boot_verified']
  job.params.put_bool.assert_called_once_with('OffroadMode', True, block=True)
  assert [e for e in events if e != 'guard'] == ['probe', 'program', 'verify', 'reboot']
  assert not maintenance.blocked(job.directory)


def test_preflight_does_not_change_offroad_or_create_a_latch(job_setup):
  factory, _, *_ = job_setup
  job = factory()
  job.params.put_bool = Mock()
  job.run('preflight')
  job.params.put_bool.assert_not_called()
  assert not maintenance.blocked(job.directory)


def fast_deadline(monkeypatch):
  now = [10.]
  def tick():
    now[0] += .1
    return now[0]
  monkeypatch.setattr(worker.time, 'monotonic', tick)
  monkeypatch.setattr(worker.time, 'sleep', lambda _: None)


@pytest.mark.parametrize('during_files', [False, True])
def test_onroad_blocks_direct_worker_before_hardware_or_hold(job_setup, monkeypatch, during_files):
  factory, events, *_ = job_setup
  fast_deadline(monkeypatch)
  onroad = [not during_files]
  class Guard:
    def check(self):
      if onroad[0]:
        raise RuntimeError('Switch to Offroad before updating the FPGA.')
  job = factory()
  job.guard_factory = lambda params: Guard()
  original_loader = job.loader
  def load():
    onroad[0] = True
    return original_loader()
  job.loader = Mock(side_effect=load)
  job.params.put_bool = Mock()
  with pytest.raises(RuntimeError, match='Switch to Offroad'):
    job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token)
  if not during_files:
    job.loader.assert_not_called()
  assert not events and not maintenance.blocked(job.directory)
  job.params.put_bool.assert_not_called()


def test_worker_rejects_preexisting_usb_owner_without_opening_programmer(job_setup):
  factory, events, *_ = job_setup
  job = factory()
  with maintenance.lease(job.usb_lock, shared=True), pytest.raises(BlockingIOError):
    job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token)
  assert all(e == 'guard' for e in events) and maintenance.blocked(job.directory)


def test_worker_freezes_the_delivered_relay_helper_before_tool_calls(job_setup):
  factory, events, fixture_release, fixture_assets, _ = job_setup
  job = factory()
  _, _, profile = worker.load_release()
  job.loader = lambda: (fixture_assets, fixture_release, profile)
  original = job.programmer_factory
  observed = []
  def programmer_factory(frozen, device, check):
    data = frozen.bridge.read_bytes()
    observed.append(hashlib.sha256(data).hexdigest())
    assert len(data) == 271931 and frozen.bridge != profile.bridge
    return original(frozen, device, check)
  job.programmer_factory = programmer_factory
  job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token)
  assert observed == ['70990acdfbc1cb1f692b59e31032ef2ede515e85229d4d16d2b7e4632478c9ab']
  assert maintenance.read_status(job.directory)['helper_sha256'] == observed[0]


def test_helper_change_after_preflight_aborts_before_probe(job_setup):
  factory, events, _, _, _ = job_setup
  job = factory()
  assets, release, profile = job.loader()
  job.params.put_bool = lambda *a, **k: profile.bridge.write_bytes(b'changed helper')
  with pytest.raises(ValueError, match='changed after preflight'):
    job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token)
  assert all(e == 'guard' for e in events) and maintenance.blocked(job.directory)
