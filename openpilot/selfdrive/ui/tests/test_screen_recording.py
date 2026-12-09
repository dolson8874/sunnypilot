import itertools
import errno
import json
import subprocess
import sys
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.common.params import Params, ParamKeyFlag
from openpilot.selfdrive.ui.lib.screen_recording import recording_requested
from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode, RecordingProfile, RecordingState, ScreenRecorder


def wait_for(predicate, timeout=4.):
  deadline = time.monotonic() + timeout
  while not predicate():
    assert time.monotonic() < deadline, 'recording operation timed out'
    time.sleep(.01)


@pytest.fixture
def profile():
  return RecordingProfile(width=64, fps=5, segment_seconds=1, min_free_bytes=0)


@pytest.mark.parametrize('mode,supported,onroad,markers,vehicle', tuple(itertools.product(
  tuple(RecordingMode), (False, True), (False, True), (False, True), (False, True))))
def test_manual_and_marker_policy(mode, supported, onroad, markers, vehicle):
  actual = recording_requested(mode, supported=supported, onroad=onroad, markers_enabled=markers, marker_vehicle=vehicle)
  expected = supported and (mode == RecordingMode.ON or (mode == RecordingMode.MARKERS and onroad and markers and vehicle))
  assert actual == expected


def test_recording_mode_survives_manager_restart_without_restoring_actual_state(tmp_path):
  params = Params(str(tmp_path))
  assert params.get('UIRecordingMode', return_default=True) == 'markers'
  for mode in RecordingMode:
    params.put('UIRecordingMode', mode.value, block=True)
    params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
    assert RecordingMode.parse(Params(str(tmp_path)).get('UIRecordingMode')) == mode
  assert RecordingMode.parse('invalid') == RecordingMode.OFF
  assert ScreenRecorder(tmp_path).state == RecordingState.OFF


def frame():
  # Texture readback is bottom-up: blue below, red above after ffmpeg's vflip.
  return bytes((0, 0, 255, 255)) * (64 * 16) + bytes((255, 0, 0, 255)) * (64 * 16)


def start_recorder(tmp_path, profile, **kwargs):
  recorder = ScreenRecorder(tmp_path, profile, **kwargs)
  recorder.request(True)
  recorder.update(64, 32)
  return recorder


def submit(recorder, stamp, data=None):
  wait_for(lambda: not recorder._queue.full() or bool(recorder.error))
  assert not recorder.error, recorder.error
  assert recorder.submit(stamp, frame() if data is None else data)


def probe(path):
  return json.loads(subprocess.check_output([
    'ffprobe', '-v', 'error', '-select_streams', 'v:0', '-count_frames', '-show_entries',
    'stream=width,height,r_frame_rate,avg_frame_rate,nb_read_frames,duration', '-of', 'json', str(path),
  ]))['streams'][0]


def test_mp4_segments_preserve_capture_timeline_and_image_orientation(tmp_path, profile):
  recorder = start_recorder(tmp_path, profile)
  try:
    start = time.monotonic_ns()
    for index in (0, 1, 4, 5):
      submit(recorder, start + index * 200_000_000)
    wait_for(lambda: recorder.frames == 6 or bool(recorder.error))
  finally:
    recorder.close()
  assert not recorder.error, recorder.error
  files = sorted(tmp_path.glob('ui-*.mp4'))
  assert len(files) == 2 and not list(tmp_path.glob('*.partial.mp4'))
  streams = [probe(path) for path in files]
  assert sum(int(stream['nb_read_frames']) for stream in streams) == 6
  assert all(stream['width'] == 64 and stream['height'] == 32 and stream['avg_frame_rate'] == '5/1' for stream in streams)
  assert sum(float(stream['duration']) for stream in streams) == pytest.approx(1.2)
  pixels = subprocess.check_output(['ffmpeg', '-v', 'error', '-i', str(files[0]), '-frames:v', '1',
                                    '-f', 'rawvideo', '-pix_fmt', 'rgb24', 'pipe:1'])
  assert pixels[0] > 200 and pixels[2] < 30
  assert pixels[-3] < 30 and pixels[-1] > 200


def test_queue_is_bounded_and_full_does_not_wait_for_the_consumer(tmp_path, profile):
  recorder = ScreenRecorder(tmp_path, replace(profile, max_consecutive_drops=2))
  recorder.request(True)
  recorder.state = RecordingState.STARTING
  recorder.width, recorder.height = 64, 32
  assert recorder.submit(1, frame()) and recorder.submit(2, frame())
  before = time.monotonic()
  assert not recorder.submit(3, frame())
  assert not recorder.submit(4, frame())
  assert time.monotonic() - before < .1
  assert recorder.dropped == 2 and recorder.status == RecordingState.ERROR
  assert not recorder.submit(5, frame())


@pytest.mark.parametrize('failure', ['missing_encoder', 'low_space', 'storage_limit', 'bad_directory'])
def test_startup_failure_is_latched_until_explicit_retry(tmp_path, profile, failure):
  if failure == 'low_space':
    profile = replace(profile, min_free_bytes=1 << 62)
  if failure == 'storage_limit':
    profile = replace(profile, max_total_bytes=0)
  directory = tmp_path
  if failure == 'bad_directory':
    directory = tmp_path / 'file'
    directory.write_text('keep')
  recorder = start_recorder(directory, profile, ffmpeg='missing-ui-recorder-test' if failure == 'missing_encoder' else 'ffmpeg')
  wait_for(lambda: recorder.state == RecordingState.ERROR)
  thread = recorder._thread
  for _ in range(20):
    recorder.request(True)
    recorder.update(64, 32)
  assert recorder._thread is thread and recorder.error
  recorder.close()
  if failure == 'bad_directory':
    assert directory.read_text() == 'keep'


def test_busy_recording_directory_does_not_start_another_encoder(tmp_path, profile):
  first = start_recorder(tmp_path, profile)
  submit(first, time.monotonic_ns())
  wait_for(lambda: first.frames == 1)
  second = start_recorder(tmp_path, profile)
  try:
    wait_for(lambda: second.state == RecordingState.ERROR)
    assert second.error
  finally:
    first.close()
    second.close()


def test_slow_or_fatal_encoder_cannot_block_submit_or_shutdown(tmp_path, profile):
  executable = tmp_path / 'slow_encoder'
  executable.write_text(f'#!{sys.executable}\nimport time\ntime.sleep(10)\n')
  executable.chmod(0o700)
  recorder = start_recorder(tmp_path / 'recordings', replace(profile, io_timeout=.15, finish_timeout=.15), ffmpeg=str(executable))
  start = time.monotonic_ns()
  for index in range(6):
    submit(recorder, start + index * 200_000_000)
  wait_for(lambda: recorder.state == RecordingState.ERROR, timeout=2.)
  before = time.monotonic()
  recorder.close()
  assert time.monotonic() - before < 1.
  assert recorder._process is None


def test_large_encoder_stderr_and_failure_are_bounded(tmp_path, profile):
  executable = tmp_path / 'failed_encoder'
  executable.write_text(f'#!{sys.executable}\nimport sys\nsys.stderr.write("failure"*20000)\nsys.exit(1)\n')
  executable.chmod(0o700)
  recorder = start_recorder(tmp_path / 'recordings', profile, ffmpeg=str(executable))
  submit(recorder, time.monotonic_ns())
  submit(recorder, time.monotonic_ns() + 200_000_000)
  try:
    wait_for(lambda: recorder.state == RecordingState.ERROR)
    assert len(recorder._stderr) <= 4096
  finally:
    recorder.close()


def test_stop_then_restart_creates_unique_files_without_overwriting(tmp_path, profile):
  recorder = start_recorder(tmp_path, profile)
  submit(recorder, time.monotonic_ns())
  wait_for(lambda: recorder.frames == 1)
  recorder.request(False)
  assert not recorder.submit(time.monotonic_ns(), frame())
  wait_for(lambda: not recorder._thread.is_alive())
  original = {path.name: path.read_bytes() for path in tmp_path.glob('ui-*.mp4')}
  assert len(original) == 1
  recorder.request(True)
  recorder.update(64, 32)
  submit(recorder, time.monotonic_ns())
  wait_for(lambda: recorder.frames == 1)
  recorder.close()
  assert len(list(tmp_path.glob('ui-*.mp4'))) == 2
  assert all((tmp_path / name).read_bytes() == data for name, data in original.items())
  recorder.close()  # Idempotent cleanup.


def test_ui_policy_uses_current_vehicle_and_marker_option_not_a_detected_lead(monkeypatch):
  from openpilot.selfdrive.ui import ui_state as module
  from opendbc.car.landrover.values import CAR

  class State:
    valid = {'carParams': True}
    recv_frame = {'carParams': 10}

    def __getitem__(self, key):
      if key == 'carParams':
        return SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023)
      return SimpleNamespace(alertSize=module.log.SelfdriveState.AlertSize.none)

  ui = SimpleNamespace(screen_recording_supported=True, sm=State(), started_frame=10, started=True,
                       ui_recording_mode=RecordingMode.MARKERS, defender_lead_markers=True)
  request = Mock()
  monkeypatch.setattr(module.gui_app, 'set_screen_recording', request)
  module.UIState.update_screen_recording(ui)
  assert request.call_args.args == (True,)
  ui.defender_lead_markers = False
  module.UIState.update_screen_recording(ui)
  assert request.call_args.args == (False,)
  ui.defender_lead_markers = True
  ui.sm.recv_frame['carParams'] = 9
  module.UIState.update_screen_recording(ui)
  assert request.call_args.args == (False,)
  ui.ui_recording_mode = RecordingMode.ON
  ui.started = False
  module.UIState.update_screen_recording(ui)
  assert request.call_args.args == (True,)
  ui.ui_recording_mode = RecordingMode.OFF
  ui.started = True
  module.UIState.update_screen_recording(ui)
  assert request.call_args.args == (False,)


def test_menu_mode_and_marker_changes_request_immediate_update(tmp_path, monkeypatch):
  from openpilot.selfdrive.ui import ui_state as state_module
  from openpilot.selfdrive.ui.landrover import settings as landrover

  params = Params(str(tmp_path))
  update = Mock()
  ui = SimpleNamespace(params=params, update_screen_recording=update)
  state_module.UIState.set_ui_recording_mode(ui, RecordingMode.ON)
  assert params.get('UIRecordingMode') == 'on'
  update.assert_called_once_with(retry=True)
  mocked_state = SimpleNamespace(defender_lead_markers=False, update_screen_recording=Mock())
  monkeypatch.setattr(landrover, 'ui_state', mocked_state)
  landrover.LandRoverLayout._on_lead_markers(SimpleNamespace(_params=params), True)
  assert mocked_state.defender_lead_markers and params.get_bool('DefenderLeadMarkers')
  mocked_state.update_screen_recording.assert_called_once()


def test_write_failure_stops_only_recording_and_preserves_the_selected_mode(tmp_path, profile, monkeypatch):
  params = Params(str(tmp_path / 'params'))
  params.put('UIRecordingMode', 'on', block=True)
  recorder = ScreenRecorder(tmp_path / 'recordings', profile)

  def failed_write(_):
    raise OSError(errno.ENOSPC, 'No space left on device')

  monkeypatch.setattr(recorder, '_write_frame', failed_write)
  recorder.request(True)
  recorder.update(64, 32)
  submit(recorder, time.monotonic_ns())
  wait_for(lambda: recorder.state == RecordingState.ERROR)
  assert 'No space left' in recorder.error
  assert params.get('UIRecordingMode') == 'on'
  assert not recorder.capture_due(time.monotonic_ns())
  recorder.close()


def test_continuous_encoder_stderr_cannot_prevent_a_bounded_stop(tmp_path, profile):
  executable = tmp_path / 'noisy_encoder'
  executable.write_text(f'#!{sys.executable}\nimport sys\nwhile True:\n sys.stderr.write("x"*4096)\n sys.stderr.flush()\n')
  executable.chmod(0o700)
  recorder = start_recorder(tmp_path / 'recordings', replace(profile, io_timeout=.15, finish_timeout=.15), ffmpeg=str(executable))
  start = time.monotonic_ns()
  for index in range(6):
    submit(recorder, start + index * 200_000_000)
  try:
    wait_for(lambda: recorder.state == RecordingState.ERROR, timeout=2.)
    assert len(recorder._stderr) <= 4096
  finally:
    recorder.close()
