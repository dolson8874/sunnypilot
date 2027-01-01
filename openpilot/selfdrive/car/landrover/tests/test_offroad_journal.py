import errno
import fcntl
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.car.landrover import offroad_journal as module

BOOT = '11111111-2222-3333-4444-555555555555'
DEFENDER = CAR.LANDROVER_DEFENDER_2023


@pytest.mark.parametrize('kernel', [False, True])
@pytest.mark.parametrize('boot', [BOOT, BOOT.replace('-', '')])
def test_command_compacts_boot_and_uses_unambiguous_systemd_arguments(boot, kernel):
  assert module.journal_command(boot, kernel=kernel) == [
    'journalctl', '--boot=11111111222233334444555555555555', '--no-pager',
    '--output=short-monotonic', *(['-k'] if kernel else [])]


@pytest.mark.parametrize('bad', [None, '', '--boot=0', '0', 'f' * 31, BOOT + '\n', BOOT + ' x=y'])
def test_malformed_boot_is_rejected_before_spawn(bad):
  with pytest.raises(ValueError):
    module.journal_command(bad)


@pytest.mark.skipif(shutil.which('journalctl') is None, reason='systemd CLI unavailable')
@pytest.mark.parametrize('kernel', [False, True])
def test_real_cli_parses_generated_options_without_reading_log_records(kernel):
  result = subprocess.run([*module.journal_command(BOOT, kernel=kernel), '-n', '0'], capture_output=True, timeout=3.)
  # The chosen boot need not exist. Distinguish that from option/MATCH parsing.
  assert result.returncode in (0, 1)
  assert not any(x in result.stderr.lower() for x in (b'unrecognized option', b'invalid argument', b'failed to parse boot'))


@pytest.fixture
def setup(tmp_path, monkeypatch):
  monkeypatch.setattr(module, 'cloudlog', Mock())
  values = {'CarPlatformBundle': {'platform': DEFENDER}, 'CurrentRoute': '00000071--example',
            'CurrentBootlog': 'test-bootlog', 'GitCommit': 'a' * 40}
  calls = []

  def runner(command, cancel):
    calls.append(command)
    data = b'journal test data\n'
    return data, {'status': 'complete', 'exit_code': 0, 'omitted_captured_bytes': 0, 'unread_bytes': 0}

  obj = module.OffroadJournal(SimpleNamespace(get=values.get), tmp_path / 'journal', runner=runner, boot_getter=lambda: BOOT)
  yield obj, values, calls
  obj.close()


def finish(obj):
  assert obj.thread is not None
  obj.thread.join(timeout=3.)
  assert not obj.thread.is_alive()
  return sorted(obj.directory.glob('capture-*'))


def test_only_onroad_to_offroad_and_same_params_without_writes(setup):
  obj, values, calls = setup
  before = dict(values)
  obj.update(False)
  obj.update(False)
  assert obj.thread is None
  obj.update(True)
  assert not calls
  obj.update(False)
  paths = finish(obj)
  assert len(paths) == 1 and len(calls) == 2
  meta = json.loads((paths[0] / 'metadata.json').read_text())
  assert meta['complete'] and meta['boot_id'] == BOOT
  assert meta['route_observed'] == values['CurrentRoute']
  assert meta['bootlog_observed'] == 'test-bootlog'
  assert all(x['stored_bytes'] == len(b'journal test data\n') for x in meta['commands'].values())
  assert calls[0] == ['journalctl', '--boot=11111111222233334444555555555555', '--no-pager', '--output=short-monotonic', '-k']
  assert calls[1] == calls[0][:-1]
  assert (paths[0] / 'kernel.log').stat().st_mode & 0o777 == 0o600
  obj.update(False)
  assert len(calls) == 2 and values == before


@pytest.mark.parametrize('selection', [{'platform': 'TOYOTA'}, {}, 'invalid', 1])
def test_other_or_invalid_manual_selection_never_captures(setup, selection):
  obj, values, calls = setup
  values['CarPlatformBundle'] = selection
  obj.update(True, DEFENDER, True)
  obj.update(False)
  assert not calls and obj.thread is None


def test_automatic_identification_requires_update_in_this_episode(setup):
  obj, values, calls = setup
  values['CarPlatformBundle'] = None
  obj.update(True, DEFENDER, False)
  obj.update(False)
  assert obj.thread is None
  obj.update(True, DEFENDER, True)
  obj.update(False)
  finish(obj)
  assert len(calls) == 2
  obj.last_request -= module.MIN_CAPTURE_INTERVAL
  obj.update(True, DEFENDER, False)
  obj.update(False)
  assert len(calls) == 2  # The earlier drive's identification cannot arm a new drive.


def test_fast_reentry_cancels_without_blocking_manager_or_starting_second_command(setup):
  obj, _, calls = setup
  entered = threading.Event()

  def slow_runner(command, cancel):
    calls.append(command)
    entered.set()
    assert cancel.wait(2.)
    return b'partial', {'status': 'cancelled', 'exit_code': -15, 'omitted_captured_bytes': 0}

  obj.runner = slow_runner
  obj.update(True)
  start = time.monotonic()
  obj.update(False)
  assert time.monotonic() - start < .5
  assert entered.wait(2.)
  obj.update(True)
  paths = finish(obj)
  meta = json.loads((paths[0] / 'metadata.json').read_text())
  assert len(calls) == 1 and meta['cancelled'] and not meta['complete']


def test_transition_flapping_is_rate_limited(setup):
  obj, _, calls = setup
  obj.update(True)
  obj.update(False)
  finish(obj)
  for _ in range(10):
    obj.update(True)
    obj.update(False)
  assert len(calls) == 2 and obj.dropped_requests == 10
  assert module.cloudlog.warning.call_count == 1


def test_busy_worker_has_no_unbounded_queue(setup):
  obj, _, _ = setup
  obj.thread = SimpleNamespace(is_alive=lambda: True, join=lambda timeout: None)
  obj.update(True)
  obj.update(False)
  assert obj.dropped_requests == 1 and obj.sequence == 0


def test_restart_and_clock_rollback_retention_uses_sequence_and_owns_only_its_folders(setup):
  obj, _, _ = setup
  obj.directory.mkdir()
  other = obj.directory / 'unrelated'
  other.mkdir()
  (other / 'keep').write_text('keep')
  outside = obj.directory.parent / 'outside'
  outside.mkdir()
  (obj.directory / 'capture-0000000000000000-symlink1').symlink_to(outside, target_is_directory=True)
  for i in range(1, 11):
    path = obj.directory / f'capture-{i:016d}-abcdefgh.partial'
    path.mkdir()
    os.utime(path, (10_000_000_000 - i, 10_000_000_000 - i))
  obj.update(True)
  obj.update(False)
  paths = finish(obj)
  owned = obj.snapshots()
  assert len(owned) == module.KEEP_SNAPSHOTS
  assert sorted(int(module.CAPTURE_PATTERN.fullmatch(p.name)[1]) for p in owned) == list(range(4, 12))
  saved = next(p for p in paths if (p / 'metadata.json').exists())
  assert json.loads((saved / 'metadata.json').read_text())['storage_sequence'] == 11
  assert (other / 'keep').read_text() == 'keep' and outside.is_dir()


@pytest.mark.parametrize('fault', ['missing_boot', 'disk_full', 'runner_error'])
def test_capture_failure_cannot_escape_manager_and_leaves_no_partial_own_folder(setup, monkeypatch, fault):
  obj, _, _ = setup
  if fault == 'missing_boot':
    obj.boot_getter = lambda: 'unknown'
  elif fault == 'runner_error':
    obj.runner = Mock(side_effect=OSError(errno.EIO, 'test read failure'))
  else:
    original = Path.open

    def open_file(path, *args, **kwargs):
      if path.suffix == '.log':
        raise OSError(errno.ENOSPC, 'test disk full')
      return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', open_file)
  obj.update(True)
  obj.update(False)
  assert not finish(obj)
  assert module.cloudlog.exception.called


def test_partial_command_is_recorded_as_partial_not_success(setup):
  obj, _, _ = setup
  obj.runner = lambda command, cancel: (b'prefix', {'status': 'read_limit', 'exit_code': -15,
                                                 'omitted_captured_bytes': 0, 'unread_bytes': None})
  obj.update(True)
  obj.update(False)
  meta = json.loads((finish(obj)[0] / 'metadata.json').read_text())
  assert not meta['complete'] and meta['commands']['kernel']['unread_bytes'] is None


def test_head_tail_preserves_original_when_small_and_marks_known_omission():
  b = module.BoundedText(4)
  b.add(b'ab')
  b.add(b'cdef')
  assert b.content() == b'abcdef' and b.omitted == 0
  b.add(b'ghijkl')
  assert b.content().startswith(b'abcd\n[offroad journal: omitted 4 captured bytes')
  assert b.content().endswith(b'ijkl') and b.received == 12


@pytest.mark.parametrize('kind', ['normal', 'error', 'timeout', 'limit', 'cancel'])
def test_command_pipe_bounds_exit_failure_and_shutdown_without_real_journal(monkeypatch, kind):
  original = subprocess.Popen
  created = []
  scripts = {'normal': "import sys; sys.stdout.write('kernel test\\n')",
             'error': "import sys; sys.stderr.write('permission test\\n'); sys.exit(1)",
             'timeout': 'import time; time.sleep(30)',
             'limit': "import os; os.write(1,b'x'*10000)", 'cancel': 'import time; time.sleep(30)'}

  def spawn(command, **kwargs):
    assert command == ['nice', '-n', '10', 'journalctl', '--test-only']
    p = original([sys.executable, '-c', scripts[kind]], **kwargs)
    created.append(p)
    return p

  monkeypatch.setattr(module.subprocess, 'Popen', spawn)
  cancel = threading.Event()
  timer = threading.Timer(.06, cancel.set) if kind == 'cancel' else None
  if timer:
    timer.start()
  start = time.monotonic()
  try:
    data, meta = module.read_journal(['journalctl', '--test-only'], cancel, seconds=.3, read_limit=128, keep_bytes=12)
  finally:
    if timer:
      timer.join()
  assert time.monotonic() - start < 2.
  assert all(p.poll() is not None for p in created)
  assert meta['status'] == {'normal': 'complete', 'error': 'error', 'timeout': 'timeout', 'limit': 'read_limit', 'cancel': 'cancelled'}[kind]
  assert meta['received_bytes'] <= 128 and len(data) < 180
  if kind in ('timeout', 'limit', 'cancel'):
    assert meta['unread_bytes'] is None
  if kind == 'normal':
    assert data == b'kernel test\n'
  if kind == 'error':
    assert b'permission test' in data


def test_close_is_bounded_and_no_further_requests_are_accepted(setup):
  obj, _, _ = setup
  joined = []
  obj.thread = SimpleNamespace(join=lambda timeout: joined.append(timeout))
  obj.close()
  obj.update(True)
  obj.update(False)
  assert joined == [1.] and obj.sequence == 0 and obj.cancel.is_set()


@pytest.mark.parametrize('device', ['pc', 'tizi', 'mici'])
def test_hardware_gate_never_creates_a_service_on_other_devices(monkeypatch, device):
  from openpilot.common.hardware import HARDWARE
  monkeypatch.setattr(module, '_capture', None)
  monkeypatch.setattr(HARDWARE, 'get_device_type', lambda: device)
  module.update_offroad_journal(False, Mock(), SimpleNamespace(carFingerprint=DEFENDER), True)
  assert module._capture is None


def test_existing_owner_lock_does_not_block_manager_or_modify_its_snapshots(setup):
  obj, _, calls = setup
  obj.directory.mkdir()
  with (obj.directory / '.lock').open('a+b') as owner:
    fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
    obj.update(True)
    obj.update(False)
    assert not finish(obj)
  assert not calls and module.cloudlog.exception.called


def test_metadata_lookup_failure_does_not_crash_or_repeat_request(setup):
  obj, _, calls = setup
  obj.update(True)
  obj.params.get = Mock(side_effect=OSError('test params failure'))
  obj.update(False)
  obj.update(False)
  assert not calls and obj.thread is None and module.cloudlog.exception.call_count == 1
import ast
import datetime


def test_actual_manager_transition_hook_runs_before_process_changes_without_hardware():
  from openpilot.common.basedir import BASEDIR

  source = Path(BASEDIR, 'openpilot/system/manager/manager.py').read_text()
  function = next(x for x in ast.parse(source).body if isinstance(x, ast.FunctionDef) and x.name == 'manager_thread')
  trace = []

  class State:
    def __init__(self):
      self.step = -1
      self.updated = {'carParams': False}
      self.valid = {'carParams': True}

    def update(self, timeout):
      self.step += 1
      self.updated['carParams'] = self.step == 1

    def __getitem__(self, name):
      return {'deviceState': SimpleNamespace(started=self.step == 1),
              'carParams': SimpleNamespace(carFingerprint=DEFENDER), 'pandaStates': []}[name]

    def all_checks(self, names):
      return False

  sm = State()
  params = SimpleNamespace(get=lambda key: 'registered-test', get_bool=lambda key: key == 'DoReboot' and sm.step == 2,
                           put_bool=Mock(), put=Mock(), clear_all=Mock())
  message = SimpleNamespace(managerState=SimpleNamespace(processes=[]))
  env = {'cloudlog': Mock(), 'os': SimpleNamespace(environ={}, getenv=lambda key, default=None: default),
         'Params': lambda: params, 'UNREGISTERED_DONGLE_ID': 'unregistered', 'managed_processes': {},
         'messaging': SimpleNamespace(SubMaster=lambda *a, **k: sm, PubMaster=Mock(), new_message=lambda *a, **k: message),
         'ensure_running': lambda processes, started, **kwargs: trace.append(('ensure', started)),
         'defender_fpga_maintenance': lambda: False, 'log': SimpleNamespace(PandaState=SimpleNamespace(
           PandaType=SimpleNamespace(unknown=0))), 'datetime': datetime,
         'ParamKeyFlag': SimpleNamespace(CLEAR_ON_ONROAD_TRANSITION=1, CLEAR_ON_OFFROAD_TRANSITION=2, CLEAR_ON_IGNITION_ON=3),
         'update_offroad_journal': lambda started, params, cp, fresh: trace.append(('journal', started, fresh))}
  exec(compile(ast.Module(body=[function], type_ignores=[]), 'actual-manager-loop', 'exec'), env)
  env['manager_thread']()
  assert trace == [('ensure', False), ('journal', False, False), ('ensure', False),
                   ('journal', True, True), ('ensure', True), ('journal', False, False), ('ensure', False)]
