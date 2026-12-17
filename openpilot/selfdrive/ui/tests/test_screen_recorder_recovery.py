import errno
import json
import os
import sys
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.tests.test_screen_recording import probe, submit, wait_for
from openpilot.system.ui.sunnypilot.lib import screen_recorder as module
from openpilot.system.ui.sunnypilot.lib.recording_metadata import completed_folders, folder_manifest, recording_files
from openpilot.system.ui.sunnypilot.lib.screen_recorder import EncoderPipe, RecordingProfile, RecordingState, ScreenRecorder


ROUTE = '0000001f--4ae99f0d31'
OTHER_ROUTE = '00000020--0123456789'


@pytest.fixture
def profile():
  return RecordingProfile(width=64, fps=5, segment_seconds=1, min_free_bytes=0,
                          finish_timeout=.2, recovery_delay=.01)


def onroad_recorder(root, profile, **kwargs):
  recorder = ScreenRecorder(root, profile, route_getter=kwargs.pop('route_getter', lambda: ROUTE), **kwargs)
  recorder.set_onroad(True)
  recorder.request(True)
  recorder.update(64, 32)
  return recorder


def finish_input(recorder):
  recorder.request(False)
  wait_for(lambda: not recorder._thread.is_alive())
  assert not recorder.error, recorder.error


def test_route_folder_keeps_one_minute_files_and_continues_numbers_after_ui_restart(tmp_path, profile):
  assert module.DEFAULT_PROFILE.segment_seconds == 60
  profile = replace(profile, segment_seconds=60)
  recorder = onroad_recorder(tmp_path, profile)
  start = time.monotonic_ns()
  try:
    for i in range(301):
      submit(recorder, start + i * 200_000_000)
    wait_for(lambda: recorder.frames == 301 or bool(recorder.error))
    finish_input(recorder)
  finally:
    recorder.close()
  folder = tmp_path / ROUTE
  assert [p.name for p in tmp_path.iterdir() if p.is_dir()] == [ROUTE]
  videos = sorted(folder.glob('*.mp4'))
  assert [p.name for p in videos] == [f'{ROUTE}--ui-0000.mp4', f'{ROUTE}--ui-0001.mp4']
  assert [float(probe(p)['duration']) for p in videos] == pytest.approx([60., .2])
  assert all(json.loads(p.with_suffix('.json').read_text())['frame_mapping_complete'] for p in videos)
  before = {p.name: p.read_bytes() for p in videos}
  second = onroad_recorder(tmp_path, profile)
  submit(second, time.monotonic_ns())
  wait_for(lambda: second.frames == 1)
  second.close()
  assert (folder / f'{ROUTE}--ui-0002.mp4').exists()
  assert all((folder / name).read_bytes() == content for name, content in before.items())


def test_same_route_toggles_keep_folder_and_partial_numbers_are_not_reused(tmp_path, profile):
  folder = tmp_path / ROUTE
  folder.mkdir()
  partial = folder / f'{ROUTE}--ui-0008.partial.mp4'
  partial.write_bytes(b'preserve interrupted video')
  folder_manifest(folder, complete=False)
  recorder = onroad_recorder(tmp_path, profile)
  try:
    for _ in range(2):
      recorder.request(True)
      recorder.update(64, 32)
      submit(recorder, time.monotonic_ns())
      wait_for(lambda: recorder.frames == 1)
      finish_input(recorder)
  finally:
    recorder.close()
  assert partial.read_bytes() == b'preserve interrupted video'
  assert (folder / f'{ROUTE}--ui-0009.mp4').exists()
  assert (folder / f'{ROUTE}--ui-0010.mp4').exists()
  assert not json.loads((folder / 'recording-folder.json').read_text())['complete']


def test_late_route_moves_closed_capture_and_timing_into_one_folder(tmp_path, profile):
  route = [None]
  recorder = onroad_recorder(tmp_path, profile, route_getter=lambda: route[0])
  start = time.monotonic_ns()
  submit(recorder, start)
  wait_for(lambda: recorder.frames == 1)
  pending = tmp_path / recorder._drive_key
  route[0] = ROUTE
  recorder._route_checked_at = 0
  submit(recorder, start + 200_000_000)
  wait_for(lambda: recorder.frames == 2 or bool(recorder.error))
  recorder.close()
  assert not recorder.error
  assert not pending.exists()
  videos = sorted((tmp_path / ROUTE).glob('*.mp4'))
  assert len(videos) == 2
  metadata = [json.loads(p.with_suffix('.json').read_text()) for p in videos]
  assert [m['frame_runs'][0][2] for m in metadata] == [start, start + 200_000_000]
  assert all(m['video_filename'] == p.name for m, p in zip(metadata, videos, strict=True))


def test_route_changes_split_routes_but_offroad_does_not_reuse_last_route(tmp_path, profile):
  route = [ROUTE]
  recorder = onroad_recorder(tmp_path, profile, route_getter=lambda: route[0])
  start = time.monotonic_ns()
  submit(recorder, start)
  wait_for(lambda: recorder.frames == 1)
  route[0] = OTHER_ROUTE
  recorder._route_checked_at = 0
  submit(recorder, start + 200_000_000)
  wait_for(lambda: recorder.frames == 2)
  recorder.set_onroad(False)
  submit(recorder, start + 400_000_000)
  wait_for(lambda: recorder.frames == 3)
  recorder.close()
  assert not recorder.error
  assert len(list(tmp_path.glob('offroad-*'))) == 1
  assert len(list((tmp_path / ROUTE).glob('*.mp4'))) == 1
  assert len(list((tmp_path / OTHER_ROUTE).glob('*.mp4'))) == 1


@pytest.mark.parametrize('route', ['../../outside', '0000001f--invalid', None])
def test_invalid_route_stays_pending(tmp_path, profile, route):
  recorder = onroad_recorder(tmp_path, profile, route_getter=lambda: route)
  submit(recorder, time.monotonic_ns())
  wait_for(lambda: recorder.frames == 1)
  recorder.close()
  assert not recorder.error
  assert (tmp_path / recorder._drive_key).is_dir()


def test_reused_pipe_number_is_detected_and_foreign_fd_is_not_closed():
  reader, writer = os.pipe()
  pipe = EncoderPipe(os.fdopen(writer, 'wb', buffering=0), 'test')
  reused = pipe.fd
  try:
    os.dup2(reader, reused)
    with pytest.raises(OSError, match='identity changed') as error:
      pipe.checked_fd()
    assert error.value.errno == errno.EBADF
    with pytest.raises(OSError, match='identity changed'):
      pipe.close()
    os.fstat(reused)  # Still owned by the foreign reader.
    pipe.close()  # Idempotent; does not touch the reused number.
    os.fstat(reused)
  finally:
    os.close(reused)
    os.close(reader)


@pytest.mark.parametrize('fault', ['stdin_closed', 'stderr_closed', 'stdin_reused', 'encoder_killed'])
def test_pipe_failure_reaps_encoder_preserves_partial_and_recovers(tmp_path, profile, monkeypatch, fault):
  recorder = ScreenRecorder(tmp_path, profile, route_getter=lambda: ROUTE)
  original = recorder._write_frame
  children = []
  foreign = []
  calls = 0

  def write(data):
    nonlocal calls
    calls += 1
    if calls == 2:
      children.append(recorder._process)
      if fault == 'encoder_killed':
        recorder._process.kill()
        recorder._process.wait(timeout=1)
      else:
        pipe = recorder._stderr_pipe if fault == 'stderr_closed' else recorder._stdin
        if fault == 'stdin_reused':
          reader, writer = os.pipe()
          os.dup2(reader, pipe.fd)
          foreign.extend([reader, writer, pipe.fd])
        else:
          os.close(pipe.fd)
    original(data)

  monkeypatch.setattr(recorder, '_write_frame', write)
  recorder.set_onroad(True)
  recorder.request(True)
  recorder.update(64, 32)
  try:
    start = time.monotonic_ns()
    submit(recorder, start)
    wait_for(lambda: recorder.frames == 1)
    submit(recorder, start + 200_000_000)
    wait_for(lambda: not recorder._thread.is_alive())
    assert recorder.status == RecordingState.RECOVERING, recorder.error
    assert recorder._process is None and children[0].poll() is not None
    assert recorder.last_error and recorder.recoveries == 0
    for fd in foreign:
      os.fstat(fd)
    wait_for(lambda: time.monotonic() >= recorder._retry_at)
    recorder.update(64, 32)
    submit(recorder, time.monotonic_ns())
    wait_for(lambda: recorder.frames == 1 or bool(recorder.error))
    assert not recorder.error
    assert recorder.recoveries == 1
  finally:
    recorder.close()
    for fd in foreign:
      os.close(fd)
  folder = tmp_path / ROUTE
  metadata = [json.loads(p.read_text()) for p in sorted(folder.glob('*--ui-*.json'))]
  assert len(metadata) == 2
  failed, good = metadata
  assert failed['state'] == 'incomplete' and failed['output_frames'] == 1
  assert failed['encoder_reaped'] and failed['encoder_failure']['pid'] == children[0].pid
  assert failed['encoder_failure']['errno'] in (errno.EBADF, errno.EPIPE)
  assert failed['cleanup_errors'] or fault == 'encoder_killed'
  assert good['state'] == 'complete' and good['previous_error']
  start, failure, closing, end = (failed[key] for key in ('encoder_start', 'encoder_failure', 'encoder_close', 'encoder_end'))
  assert start['monotonic_ns'] <= failure['monotonic_ns'] <= closing['monotonic_ns'] <= end['monotonic_ns']
  assert end['reaped'] and end['pid'] == children[0].pid
  assert {item['owner_pid'] for item in (start, failure, closing, end)} == {os.getpid()}
  assert len({item['native_tid'] for item in (start, failure, closing, end)}) == 1
  assert start['native_tid'] != threading.get_native_id()
  assert all(item['diagnostic_clock'] == 'CLOCK_MONOTONIC' for item in (start, failure, closing, end))
  assert len({item['encoder_generation'] for item in (start, failure, closing, end)}) == 1
  assert good['encoder_start']['encoder_generation'] > start['encoder_generation']
  if fault != 'encoder_killed':
    assert len(list(folder.glob('*.partial.mp4'))) == 1
  assert int(probe(folder / good['video_filename'])['nb_read_frames']) == 1
  assert not json.loads((folder / 'recording-folder.json').read_text())['complete']


def test_repeated_fault_has_a_fixed_retry_budget_and_no_live_children(tmp_path, profile, monkeypatch):
  recorder = ScreenRecorder(tmp_path, profile, route_getter=lambda: ROUTE)
  children = []

  def fail(data):
    children.append(recorder._process)
    os.close(recorder._stdin.fd)
    raise OSError(errno.EBADF, 'injected closed pipe')

  monkeypatch.setattr(recorder, '_write_frame', fail)
  recorder.set_onroad(True)
  recorder.request(True)
  for attempt in range(profile.recovery_attempts + 1):
    recorder.update(64, 32)
    submit(recorder, time.monotonic_ns())
    wait_for(lambda: not recorder._thread.is_alive())
    assert recorder._process is None
    if attempt < profile.recovery_attempts:
      assert recorder.status == RecordingState.RECOVERING
      wait_for(lambda: time.monotonic() >= recorder._retry_at)
  assert recorder.status == RecordingState.ERROR
  assert recorder.recoveries == profile.recovery_attempts
  last_thread = recorder._thread
  for _ in range(10):
    recorder.update(64, 32)
  assert recorder._thread is last_thread
  assert len(children) == 3 and all(child.poll() is not None for child in children)
  recorder.close()


def test_closed_pipe_does_not_skip_kill_wait_for_unresponsive_child(tmp_path, profile, monkeypatch):
  encoder = tmp_path / 'unresponsive'
  encoder.write_text(f'#!{sys.executable}\nimport time\ntime.sleep(20)\n')
  encoder.chmod(0o700)
  recorder = onroad_recorder(tmp_path / 'recordings', replace(profile, recovery_attempts=0), ffmpeg=str(encoder))
  children = []

  def fail(data):
    children.append(recorder._process)
    os.close(recorder._stdin.fd)
    raise OSError(errno.EBADF, 'closed before shutdown')

  monkeypatch.setattr(recorder, '_write_frame', fail)
  start = time.monotonic()
  submit(recorder, time.monotonic_ns())
  wait_for(lambda: not recorder._thread.is_alive(), timeout=2.)
  recorder.close()
  assert time.monotonic() - start < 2
  assert recorder._process is None and children[0].returncode == -9
  metadata = json.loads(next((tmp_path / 'recordings').rglob('*--ui-*.json')).read_text())
  assert metadata['encoder_reaped']
  assert {item['stage'] for item in metadata['cleanup_errors']} >= {'stdin_close', 'encoder_wait'}


def test_route_folder_retention_counts_new_files_but_protects_partial_and_legacy(tmp_path, profile):
  old = tmp_path / ROUTE
  current = tmp_path / OTHER_ROUTE
  old.mkdir()
  current.mkdir()
  for folder in (old, current):
    (folder / f'{folder.name}--ui-0000.mp4').write_bytes(b'x' * 100)
    (folder / f'{folder.name}--ui-0000.json').write_text('{}')
    folder_manifest(folder, complete=True)
  assert set(completed_folders(tmp_path, {OTHER_ROUTE})) == {old}
  legacy = tmp_path / 'ui-legacy.mp4'
  legacy.write_bytes(b'legacy')
  total = sum(p.stat().st_size for p in recording_files(tmp_path))
  recorder = ScreenRecorder(tmp_path, replace(profile, max_total_bytes=total))
  recorder._folder = current
  recorder._check_storage()
  assert not old.exists() and current.exists() and legacy.read_bytes() == b'legacy'
  (current / f'{OTHER_ROUTE}--ui-0001.partial.mp4').write_bytes(b'interrupted')
  assert not completed_folders(tmp_path, set())


def test_route_folder_symlink_is_rejected(tmp_path, profile):
  outside = tmp_path / 'external'
  outside.mkdir()
  (tmp_path / ROUTE).symlink_to(outside, target_is_directory=True)
  recorder = onroad_recorder(tmp_path, profile)
  submit(recorder, time.monotonic_ns())
  wait_for(lambda: not recorder._thread.is_alive())
  recorder.close()
  assert 'symbolic link' in recorder.error
  assert not list(outside.iterdir())


def test_current_route_is_protected_from_pruning_before_first_frame(tmp_path, profile):
  folder = tmp_path / ROUTE
  folder.mkdir()
  video = folder / f'{ROUTE}--ui-0000.mp4'
  video.write_bytes(b'preserve previous recording from this route')
  folder_manifest(folder, complete=True)
  recorder = onroad_recorder(tmp_path, replace(profile, max_total_bytes=1))
  wait_for(lambda: not recorder._thread.is_alive())
  recorder.close()
  assert recorder.state == RecordingState.ERROR
  assert video.read_bytes() == b'preserve previous recording from this route'


def test_stop_during_retry_delay_does_not_launch_another_encoder(tmp_path, profile, monkeypatch):
  recorder = onroad_recorder(tmp_path, replace(profile, recovery_delay=1.))

  def fail(data):
    raise OSError(errno.EBADF, 'injected pipe failure')

  monkeypatch.setattr(recorder, '_write_frame', fail)
  submit(recorder, time.monotonic_ns())
  wait_for(lambda: not recorder._thread.is_alive())
  assert recorder.status == RecordingState.RECOVERING
  old_thread = recorder._thread
  recorder.request(False)
  recorder.update(64, 32)
  assert recorder.status == RecordingState.OFF and recorder._thread is old_thread
  assert recorder._process is None and recorder.recoveries == 0
  recorder.close()


def test_partial_pipe_initialization_failure_reaps_child_and_closes_fds(tmp_path, profile, monkeypatch):
  original_pipe, original_popen = module.EncoderPipe, module.subprocess.Popen
  children = []

  def pipe(stream, label):
    if label == 'stderr':
      raise OSError(errno.EMFILE, 'injected pipe allocation failure')
    return original_pipe(stream, label)

  def popen(*args, **kwargs):
    process = original_popen(*args, **kwargs)
    children.append(process)
    return process

  monkeypatch.setattr(module, 'EncoderPipe', pipe)
  monkeypatch.setattr(module.subprocess, 'Popen', popen)
  recorder = onroad_recorder(tmp_path, profile)
  submit(recorder, time.monotonic_ns())
  wait_for(lambda: not recorder._thread.is_alive())
  recorder.close()
  assert recorder.state == RecordingState.ERROR and recorder._process is None
  assert 'allocation failure' in recorder.error
  assert len(children) == 1 and children[0].poll() is not None
  assert children[0].stdin.closed and children[0].stderr.closed


def test_worker_never_starts_another_child_if_reaping_failed(tmp_path, profile, monkeypatch):
  encoder = tmp_path / 'unresponsive'
  encoder.write_text(f'#!{sys.executable}\nimport time\ntime.sleep(20)\n')
  encoder.chmod(0o700)
  recorder = onroad_recorder(tmp_path / 'recordings', profile, ffmpeg=str(encoder))
  children = []
  real_kill = []

  def fail(data):
    process = recorder._process
    children.append(process)
    real_kill.append(process.kill)
    monkeypatch.setattr(process, 'kill', lambda: (_ for _ in ()).throw(PermissionError('injected kill failure')))
    raise OSError(errno.EBADF, 'initial pipe error')

  monkeypatch.setattr(recorder, '_write_frame', fail)
  try:
    submit(recorder, time.monotonic_ns())
    wait_for(lambda: not recorder._thread.is_alive())
    assert recorder.status == RecordingState.ERROR and recorder._process is children[0]
    old_thread = recorder._thread
    recorder.request(True, retry=True)
    recorder.update(64, 32)
    assert recorder._thread is old_thread and len(children) == 1
    assert recorder.status == RecordingState.ERROR
    metadata = json.loads(next((tmp_path / 'recordings').rglob('*--ui-*.json')).read_text())
    assert not metadata['encoder_reaped']
  finally:
    if real_kill:
      real_kill[0]()
      children[0].wait(timeout=1)
    recorder.close()


def test_repeated_successful_stops_do_not_accumulate_descriptors(tmp_path, profile):
  recorder = onroad_recorder(tmp_path, profile)
  try:
    submit(recorder, time.monotonic_ns())
    wait_for(lambda: recorder.frames == 1)
    finish_input(recorder)
    baseline = len(os.listdir('/proc/self/fd'))
    for _ in range(8):
      recorder.request(True)
      recorder.update(64, 32)
      submit(recorder, time.monotonic_ns())
      wait_for(lambda: recorder.frames == 1)
      finish_input(recorder)
      assert len(os.listdir('/proc/self/fd')) == baseline
  finally:
    recorder.close()


@pytest.mark.parametrize('state', tuple(RecordingState))
def test_settings_can_display_every_recorder_state_including_recovery(monkeypatch, state):
  from openpilot.selfdrive.ui.landrover import settings
  from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode

  monkeypatch.setattr(settings, 'gui_app', SimpleNamespace(legacy_recording=False, screen_recorder=SimpleNamespace(status=state)))
  monkeypatch.setattr(settings, 'ui_state', SimpleNamespace(ui_recording_mode=RecordingMode.OFF))
  assert settings.LandRoverLayout._recording_status_text(None)
