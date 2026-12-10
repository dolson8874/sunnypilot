import fcntl
import os
import queue
import re
import select
import shutil
import subprocess
import threading
import time
import uuid
from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path

from openpilot.common.swaglog import cloudlog
from openpilot.common.realtime import drop_realtime
from openpilot.system.ui.sunnypilot.lib.recording_metadata import SegmentMetadata, check_storage, folder_manifest


RECORDING_DIRECTORY = Path('/data/media/0/ui_recordings')
# Captured when UI modules are imported, before the UI pins its realtime thread.
BACKGROUND_AFFINITY = os.sched_getaffinity(0) if hasattr(os, 'sched_getaffinity') else None


class RecordingMode(StrEnum):
  OFF = 'off'
  ON = 'on'
  MARKERS = 'markers'

  @classmethod
  def parse(cls, value):
    try:
      return cls(value)
    except ValueError:
      return cls.OFF


class RecordingState(StrEnum):
  OFF = 'off'
  STARTING = 'starting'
  RECORDING = 'recording'
  SAVING = 'saving'
  ERROR = 'error'


@dataclass(frozen=True)
class RecordingProfile:
  width: int = 1280
  fps: int = 15
  bitrate: int = 2_000_000
  segment_seconds: int = 60
  min_free_bytes: int = 1 << 30
  max_total_bytes: int = 2 << 30
  queue_frames: int = 2
  max_consecutive_drops: int = 15
  io_timeout: float = 1.
  finish_timeout: float = 2.


DEFAULT_PROFILE = RecordingProfile()


class ScreenRecorder:
  """Optional UI capture. Only submit/capture_due run on the rendering thread.

  CFR output positions use capture timestamps, including duplicated frames when
  capture is skipped. Queue drops must not shorten the recorded timeline.
  """
  def __init__(self, directory=RECORDING_DIRECTORY, profile=DEFAULT_PROFILE, ffmpeg='ffmpeg', route_getter=None):
    self.directory = Path(directory)
    self.profile = profile
    self.ffmpeg = ffmpeg
    self.requested = False
    self.state = RecordingState.OFF
    self.error = ''
    self.path = ''
    self.frames = 0
    self.dropped = 0
    self.width = self.height = 0
    self._thread = None
    self._process = None
    self._stop = threading.Event()
    self._queue = queue.Queue(maxsize=profile.queue_frames)
    self._next_capture_ns = 0
    self._consecutive_drops = 0
    self._stderr = ''
    self._drive_key = None
    self._folder = None
    self._metadata = None
    self._skipped_inputs = 0
    self._received_inputs = 0
    self._route_getter = route_getter
    self._boot_id = None

  @staticmethod
  def _identifier():
    return time.strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:8]

  def set_onroad(self, onroad):
    # No filesystem access on the rendering thread. Preserve the same folder
    # when recording is toggled within one continuous onroad period.
    if onroad and self._drive_key is None:
      self._drive_key = 'drive-' + self._identifier()
    elif not onroad:
      self._drive_key = None

  def request(self, enabled, *, retry=False):
    changed = bool(enabled) != self.requested
    self.requested = bool(enabled)
    if not enabled:
      self._stop.set()
    if changed or retry:
      self.error = ''

  def update(self, width, height):
    alive = self._thread is not None and self._thread.is_alive()
    if alive:
      return
    if not self.requested:
      self.state = RecordingState.OFF if not self.error else RecordingState.ERROR
      return
    if self.error:
      return
    self.width = min(self.profile.width, width) // 2 * 2
    self.height = max(2, int(height * self.width / width) // 2 * 2)
    self.frames = self.dropped = self._consecutive_drops = 0
    self._skipped_inputs = 0
    self._received_inputs = 0
    self._next_capture_ns = 0
    self._queue = queue.Queue(maxsize=self.profile.queue_frames)
    self._stop = threading.Event()
    self.state = RecordingState.STARTING
    self._thread = threading.Thread(target=self._run, name='ui_screen_recorder', daemon=True)
    self._thread.start()

  @property
  def status(self):
    if self.error:
      return RecordingState.ERROR
    if self.state not in (RecordingState.ERROR, RecordingState.OFF) and self._stop.is_set():
      return RecordingState.SAVING
    return self.state

  @property
  def accepting_frames(self):
    return self.requested and not self.error and not self._stop.is_set() and self.state in (RecordingState.STARTING, RecordingState.RECORDING)

  def capture_due(self, now_ns):
    if not self.accepting_frames or now_ns < self._next_capture_ns:
      return False
    self._next_capture_ns = now_ns + 1_000_000_000 // self.profile.fps
    return True

  def fail(self, reason):
    if not self.error:
      cloudlog.error('UI recording stopped: %s', reason)
    self.error = str(reason)
    self._stop.set()
    self.state = RecordingState.ERROR

  def submit(self, timestamp_ns, data):
    if not self.accepting_frames:
      return False
    if len(data) != self.width * self.height * 4:
      self.fail('Invalid UI capture frame size')
      return False
    try:
      self._queue.put_nowait((timestamp_ns, data, self._drive_key))
      self._consecutive_drops = 0
      return True
    except queue.Full:
      self.dropped += 1
      self._consecutive_drops += 1
      if self._consecutive_drops >= self.profile.max_consecutive_drops:
        self.fail('UI recording consumer is too slow')
      return False

  def _check_storage(self):
    protected = {self._drive_key}
    if self._folder is not None:
      protected.add(self._folder.name)
    check_storage(self.directory, self.profile, protected)

  def _observed_route(self):
    try:
      route = self._route_getter()
      return route if isinstance(route, str) and re.fullmatch(r'[0-9a-f]{8}--[0-9a-f]{10}', route) else None
    except OSError:
      return None

  def _close_folder(self):
    if self._folder is not None:
      folder_manifest(self._folder, complete=not self.error and not any(self._folder.glob('*.partial.mp4')))
      self._folder = None

  def _read_stderr(self):
    if self._process is None or self._process.stderr.closed:
      return
    try:
      for _ in range(16):
        data = os.read(self._process.stderr.fileno(), 4096)
        if not data:
          break
        self._stderr = (self._stderr + data.decode(errors='replace'))[-4096:]
    except BlockingIOError:
      pass

  def _open_segment(self, session, index, first_ns, start_index):
    path = self._folder / f'ui-{session}-{index:04d}.partial.mp4'
    self.path = str(path)
    self._metadata = SegmentMetadata(path, session, index, first_ns, start_index, self.profile.fps,
                                     self.width, self.height, self.dropped, self._observed_route(), self._boot_id)
    command = [self.ffmpeg, '-v', 'error', '-nostdin', '-n', '-f', 'rawvideo', '-pix_fmt', 'rgba',
               '-s', f'{self.width}x{self.height}', '-r', str(self.profile.fps), '-i', 'pipe:0',
               '-vf', 'vflip,format=yuv420p', '-an', '-c:v', 'libx264', '-preset', 'ultrafast',
               '-threads', '2', '-filter_threads', '1',
               '-b:v', str(self.profile.bitrate), '-g', str(self.profile.fps), '-sc_threshold', '0',
               '-movflags', '+frag_keyframe+empty_moov+default_base_moof', '-f', 'mp4', str(path)]
    self._stderr = ''
    self._process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.PIPE, bufsize=0)
    os.set_blocking(self._process.stdin.fileno(), False)
    os.set_blocking(self._process.stderr.fileno(), False)
    self.path = str(path)

  def _write_frame(self, data):
    view = memoryview(data)
    offset = 0
    deadline = time.monotonic() + self.profile.io_timeout
    while offset < len(view):
      self._read_stderr()
      if self._process.poll() is not None:
        raise OSError(f'UI encoder exited: {self._stderr.strip()}')
      if time.monotonic() >= deadline:
        raise TimeoutError('UI encoder write deadline exceeded')
      _, writable, _ = select.select([], [self._process.stdin], [], .05)
      if writable:
        try:
          n = os.write(self._process.stdin.fileno(), view[offset:])
        except BlockingIOError:
          continue
        if n <= 0:
          raise OSError('UI encoder stopped accepting frames')
        offset += n

  def _finish_segment(self, *, completed):
    process = self._process
    if process is None and self._metadata is None:
      return
    renamed = False
    failure = ''
    try:
      if process is None:
        return
      process.stdin.close()
      deadline = time.monotonic() + self.profile.finish_timeout
      while process.poll() is None and time.monotonic() < deadline:
        self._read_stderr()
        time.sleep(.01)
      if process.poll() is None:
        process.kill()
        process.wait(timeout=1.)
        raise TimeoutError('UI encoder finalization deadline exceeded')
      self._read_stderr()
      if completed:
        if process.returncode:
          raise OSError(f'UI encoder failed ({process.returncode}): {self._stderr.strip()}')
        path = Path(self.path)
        destination = path.with_name(path.name.replace('.partial.mp4', '.mp4'))
        path.rename(destination)
        self.path = str(destination)
        renamed = True
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
      failure = str(exc)
      raise
    finally:
      if process is not None:
        process.stderr.close()
      self._process = None
      metadata, self._metadata = self._metadata, None
      if metadata is not None:
        metadata.finish(complete=renamed, video=self.path, dropped=self.dropped, skipped=self._skipped_inputs,
                        route=self._observed_route(), error=failure or self.error, received=self._received_inputs)

  def _run(self):
    lock = None
    try:
      drop_realtime()
      if BACKGROUND_AFFINITY is not None:
        os.sched_setaffinity(0, BACKGROUND_AFFINITY)
      if shutil.which(self.ffmpeg) is None:
        raise OSError('ffmpeg is not installed')
      self.directory.mkdir(parents=True, exist_ok=True)
      lock = (self.directory / 'ui-recorder.lock').open('a')
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      if self._route_getter is None:
        from openpilot.common.params import Params
        self._route_getter = lambda: Params().get('CurrentRoute')
      try:
        self._boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
      except OSError:
        self._boot_id = None
      self._check_storage()
      session = self._identifier()
      first_ns = None
      previous_data = None
      previous_timestamp = None
      written_index = -1
      segment = -1
      context = None
      last_progress = last_storage_check = time.monotonic()
      while not self._stop.is_set() or not self._queue.empty():
        if self.error:
          break
        try:
          timestamp, data, drive_key = self._queue.get(timeout=.05)
          self._received_inputs += 1
        except queue.Empty:
          if not self._stop.is_set() and time.monotonic() - last_progress > 2.:
            raise TimeoutError('UI capture stopped producing frames') from None
          continue
        if self._folder is None or drive_key != context:
          self._finish_segment(completed=True)
          self._close_folder()
          session = self._identifier()
          folder_key = drive_key or 'offroad-' + session
          folder = self.directory / folder_key
          if folder.is_symlink():
            raise OSError('UI recording folder must not be a symbolic link')
          folder.mkdir(exist_ok=True)
          self._folder = folder
          folder_manifest(self._folder, complete=False)
          context = drive_key
          first_ns, previous_data, previous_timestamp = None, None, None
          written_index, segment = -1, -1
        if first_ns is None:
          first_ns = timestamp
        index = round((timestamp - first_ns) * self.profile.fps / 1e9)
        if index <= written_index:
          self._skipped_inputs += 1
          continue
        if index - written_index > 2 * self.profile.fps:
          raise TimeoutError('UI capture timestamp gap exceeded two seconds')
        for output_index in range(written_index + 1, index + 1):
          next_segment = output_index // (self.profile.fps * self.profile.segment_seconds)
          if next_segment != segment:
            self._finish_segment(completed=True)
            self._check_storage()
            self._open_segment(session, next_segment, first_ns, output_index)
            segment = next_segment
          duplicate = output_index != index and previous_data is not None
          self._write_frame(previous_data if duplicate else data)
          self._metadata.add_frame(previous_timestamp if duplicate else timestamp, duplicate)
          self.frames += 1
          self.state = RecordingState.RECORDING
        written_index, previous_data, previous_timestamp = index, data, timestamp
        last_progress = time.monotonic()
        if last_progress - last_storage_check >= 1.:
          self._check_storage()
          last_storage_check = last_progress
      self._finish_segment(completed=not self.error)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
      self.error = str(exc)
      cloudlog.exception('UI screen recording failed')
    finally:
      try:
        self._finish_segment(completed=False)
        self._close_folder()
      except (OSError, ValueError, subprocess.SubprocessError):
        cloudlog.exception('UI recorder cleanup failed')
      if lock is not None:
        lock.close()
      self.state = RecordingState.ERROR if self.error else RecordingState.OFF

  def close(self):
    self.requested = False
    self._stop.set()
    if self._thread is not None:
      self._thread.join(timeout=self.profile.finish_timeout + self.profile.io_timeout + 1.)
