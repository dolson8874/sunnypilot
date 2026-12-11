"""USB maintenance is an explicit isolated-board action, never inferred from missing CAN."""
from collections import deque
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.cereal import messaging, log
from openpilot.selfdrive.car.landrover.fpga import vehicle, maintenance, programmer
from openpilot.selfdrive.car.landrover.tests.test_fpga_update import good_evidence, job_setup  # noqa: F401


def bench_evidence():
  return replace(good_evidence(), manual_offroad=False, gear_time=0., wheel_time=0., park=False,
                 wheels=(), monitored_since=8.)


def test_usb_mode_accepts_offroad_without_vehicle_can_but_vehicle_mode_does_not():
  evidence = bench_evidence()
  evidence.require('usb')
  assert evidence.details('usb')['park'] is None
  assert not evidence.details('usb')['vehicle_checks_required']
  with pytest.raises(RuntimeError, match='manual Offroad'):
    evidence.require('vehicle')


@pytest.mark.parametrize('changes', [
  {'offroad': False}, {'manager_time': 0.}, {'panda_time': 0.}, {'controls_allowed': ()},
  {'controls_allowed': (True,)}, {'processes': {}}, {'processes': {'card': True}},
  {'vehicle_can_seen': True}, {'monitored_since': 9.9}, {'monitored_since': 11.},
  {'monitored_since': 0.},
])
def test_usb_mode_preserves_live_offroad_process_panda_and_quiet_checks(changes):
  with pytest.raises(RuntimeError):
    replace(bench_evidence(), **changes).require('usb')


def test_unknown_mode_is_not_a_way_to_skip_vehicle_checks():
  with pytest.raises(ValueError):
    bench_evidence().require('unknown')


@pytest.fixture
def live_bench(monkeypatch):
  clock = [10.]
  incoming = deque()
  states = {
    'deviceState': SimpleNamespace(started=False),
    'managerState': SimpleNamespace(processes=[SimpleNamespace(name=n, running=False)
                                              for n in ('card', 'controlsd', 'selfdrived', 'flexray_logd')]),
    'pandaStates': [SimpleNamespace(pandaType=log.PandaState.PandaType.dos, controlsAllowed=False, voltage=176)],
    'peripheralState': SimpleNamespace(voltage=4718, pandaType=log.PandaState.PandaType.dos),
  }
  class State(dict):
    valid = dict.fromkeys(states, True)
    alive = dict.fromkeys(states, True)
    logMonoTime = dict.fromkeys(states, 9_900_000_000)
    def update(self, _):
      pass
  monkeypatch.setattr(vehicle.time, 'monotonic', lambda: clock[0])
  monkeypatch.setattr(messaging, 'SubMaster', lambda *a, **k: State(states))
  monkeypatch.setattr(messaging, 'sub_sock', lambda *a, **k: object())
  monkeypatch.setattr(messaging, 'recv_one_or_none', lambda socket: incoming.popleft() if incoming else None)
  params = SimpleNamespace(get_bool=lambda key: key == 'IsOffroad')
  guard = vehicle.LiveGuard(params, 1, 'usb')
  return guard, incoming, clock


def test_real_guard_initialization_uses_dbc_and_requires_a_quiet_observation(live_bench):
  guard, _, clock = live_bench
  from opendbc.can.dbc import DBC
  dbc = DBC('landrover_defender_2023')
  assert all(guard.addresses[name] == dbc.name_to_msg[name].address for name in guard.addresses)
  with pytest.raises(RuntimeError, match='Checking for vehicle CAN'):
    guard.check()
  clock[0] = 11.1
  guard.check()
  assert guard.last_evidence['manual_offroad'] is False and guard.last_evidence['park'] is None


@pytest.mark.parametrize('valid', [True, False])
def test_real_guard_aborts_and_remembers_new_physical_can_even_if_message_invalid(live_bench, valid):
  guard, incoming, clock = live_bench
  clock[0] = 11.1
  guard.check()
  msg = messaging.new_message('can', 1)
  msg.valid, msg.logMonoTime = valid, 11_100_000_000
  msg.can[0] = {'address': 0x123, 'src': 1, 'dat': b'\x01'}
  incoming.append(msg)
  with pytest.raises(RuntimeError, match='Vehicle CAN traffic'):
    guard.check()
  with pytest.raises(RuntimeError, match='Vehicle CAN traffic'):
    guard.check()


@pytest.mark.parametrize('change', ['started', 'controls', 'process'])
def test_real_usb_guard_rechecks_operating_conditions_after_start(live_bench, change):
  guard, _, clock = live_bench
  clock[0] = 11.1
  guard.check()
  if change == 'started':
    guard.sm['deviceState'].started = True
  elif change == 'controls':
    guard.sm['pandaStates'][0].controlsAllowed = True
  else:
    guard.sm['managerState'].processes[0].running = True
  with pytest.raises(RuntimeError):
    guard.check()


def test_usb_mode_requires_explicit_disconnection_confirmation_before_any_job(job_setup):
  factory, events, *_ = job_setup
  job = factory()
  with pytest.raises(ValueError, match='Confirm that all vehicle'):
    job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token, 'usb')
  assert not events and not job.directory.exists()


def test_usb_program_holds_existing_offroad_after_guard_and_reuses_verified_pipeline(job_setup):
  factory, events, *_ = job_setup
  job = factory()
  def hold(key, value, **kwargs):
    assert maintenance.blocked(job.directory) and 'guard' in events
    events.append((key, value, kwargs))
  job.params.put_bool = hold
  job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token, 'usb', True)
  status = maintenance.read_status(job.directory)
  assert status['maintenance_mode'] == 'usb' and status['offroad_hold'] is True
  assert status['phase'] == 'awaiting_onroad' and status['image_verified'] and not status['boot_verified']
  assert ('OffroadMode', True, {'block': True}) in events
  assert [e for e in events if isinstance(e, str) and e != 'guard'] == ['probe', 'program', 'verify', 'reboot']
  assert not maintenance.blocked(job.directory)


def test_usb_file_preflight_does_not_change_mode_or_create_maintenance_latch(job_setup):
  factory, _, *_ = job_setup
  job = factory()
  job.params.put_bool = Mock()
  job.run('preflight', mode='usb', vehicle_disconnected=True)
  job.params.put_bool.assert_not_called()
  assert not maintenance.blocked(job.directory)


def test_usb_failure_keeps_the_hold_and_recovery_marker(job_setup, monkeypatch):
  factory, events, _, _, adapter = job_setup
  def fail(self, _):
    raise programmer.ToolError('write failed')
  monkeypatch.setattr(adapter, 'program', fail)
  job = factory()
  job.params.put_bool = Mock()
  with pytest.raises(programmer.ToolError):
    job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token, 'usb', True)
  job.params.put_bool.assert_called_once_with('OffroadMode', True, block=True)
  assert maintenance.blocked(job.directory) and 'verify' not in events and 'reboot' not in events
