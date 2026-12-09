import fcntl
import os
import queue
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
  def __init__(self, directory=RECORDING_DIRECTORY, profile=DEFAULT_PROFILE, ffmpeg='ffmpeg'):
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
      self._queue.put_nowait((timestamp_ns, data))
      self._consecutive_drops = 0
      return True
    except queue.Full:
      self.dropped += 1
      self._consecutive_drops += 1
      if self._consecutive_drops >= self.profile.max_consecutive_drops:
        self.fail('UI recording consumer is too slow')
      return False

  def _check_storage(self):
    if shutil.disk_usage(self.directory).free < self.profile.min_free_bytes:
      raise OSError('Not enough free space for UI recording')
    total = sum(path.stat().st_size for path in self.directory.glob('ui-*.mp4'))
    if total >= self.profile.max_total_bytes:
      raise OSError('UI recording storage limit reached; existing files were kept')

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

  def _open_segment(self, session, index):
    path = self.directory / f'ui-{session}-{index:04d}.partial.mp4'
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
    if process is None:
      return
    try:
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
    finally:
      process.stderr.close()
      self._process = None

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
      self._check_storage()
      session = time.strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:8]
      first_ns = None
      previous_data = None
      written_index = -1
      segment = -1
      last_progress = last_storage_check = time.monotonic()
      while not self._stop.is_set() or not self._queue.empty():
        if self.error:
          break
        try:
          timestamp, data = self._queue.get(timeout=.05)
        except queue.Empty:
          if not self._stop.is_set() and time.monotonic() - last_progress > 2.:
            raise TimeoutError('UI capture stopped producing frames') from None
          continue
        if first_ns is None:
          first_ns = timestamp
        index = round((timestamp - first_ns) * self.profile.fps / 1e9)
        if index <= written_index:
          continue
        if index - written_index > 2 * self.profile.fps:
          raise TimeoutError('UI capture timestamp gap exceeded two seconds')
        for output_index in range(written_index + 1, index + 1):
          next_segment = output_index // (self.profile.fps * self.profile.segment_seconds)
          if next_segment != segment:
            self._finish_segment(completed=True)
            self._check_storage()
            self._open_segment(session, next_segment)
            segment = next_segment
          self._write_frame(data if output_index == index or previous_data is None else previous_data)
          self.frames += 1
          self.state = RecordingState.RECORDING
        written_index, previous_data = index, data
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
