import errno
import fcntl
import json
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
from openpilot.system.ui.sunnypilot.lib.recording_metadata import (
  SegmentMetadata, check_storage, folder_manifest, recording_folder_complete, write_json,
)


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
  RECOVERING = 'recovering'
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
  recovery_attempts: int = 2
  recovery_delay: float = .5


DEFAULT_PROFILE = RecordingProfile()


class RecorderPipeError(OSError):
  pass


class EncoderPipe:
  """Worker-owned raw descriptor, with identity checks before use/close.

  These checks detect external closes/reuse, but cannot make an uncooperative
  native close in another thread atomic with our next syscall.
  """
  def __init__(self, stream, label):
    self.fd = os.dup(stream.fileno())
    self.label = label
    try:
      os.set_blocking(self.fd, False)
      self.identity = self._identity()
      stream.close()
    except BaseException:
      os.close(self.fd)
      self.fd = -1
      raise

  def _identity(self):
    state = os.fstat(self.fd)
    return state.st_dev, state.st_ino, state.st_mode, fcntl.fcntl(self.fd, fcntl.F_GETFL) & (os.O_ACCMODE | os.O_NONBLOCK)

  def checked_fd(self):
    try:
      actual = self._identity()
    except OSError as exc:
      raise RecorderPipeError(exc.errno, f'{self.label} fd={self.fd}: {exc.strerror}') from exc
    if actual != self.identity:
      raise RecorderPipeError(errno.EBADF, f'{self.label} fd={self.fd}: descriptor identity changed')
    return self.fd

  def snapshot(self):
    result = {'fd': self.fd, 'expected': self.identity}
    try:
      result['observed'] = self._identity()
    except OSError as exc:
      result['errno'] = exc.errno
    return result

  def close(self):
    if self.fd >= 0:
      try:
        os.close(self.checked_fd())
      finally:
        # Never retry a close: the number may already belong to another owner.
        self.fd = -1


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
    self._stdin = self._stderr_pipe = None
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
    self.last_error = ''
    self.recoveries = 0
    self._retry_at = None
    self._failure_details = {}
    self._route_cache = None
    self._route_checked_at = 0.
    self._route_drive = None
    self._file_index = 0
    self._encoder_generation = 0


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
      self.recoveries = 0
      self._retry_at = None

  def update(self, width, height):
    alive = self._thread is not None and self._thread.is_alive()
    if alive:
      return
    if not self.requested:
      self.state = RecordingState.OFF if not self.error else RecordingState.ERROR
      return
    if self._process is not None:
      self.error = self.error or 'Previous UI encoder has not been reaped'
      self.state = RecordingState.ERROR
      return
    if self.error:
      if self._retry_at is None or time.monotonic() < self._retry_at:
        return
      self.recoveries += 1
      self.error = ''
      self._retry_at = None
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
    if self.state == RecordingState.RECOVERING and self.requested:
      return self.state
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
    protected = {self._drive_key, self._route_cache}
    if self._folder is not None:
      protected.add(self._folder.name)
    check_storage(self.directory, self.profile, protected)

  def _observed_route(self):
    try:
      route = self._route_getter()
      return route if isinstance(route, str) and re.fullmatch(r'[0-9a-f]{8}--[0-9a-f]{10}', route) else None
    except OSError:
      return None

  def _current_route(self, drive_key):
    if drive_key is None:
      return None  # Do not associate offroad capture with a retained old route.
    now = time.monotonic()
    if drive_key != self._route_drive or now - self._route_checked_at >= .5:
      self._route_cache = self._observed_route()
      self._route_checked_at = now
      self._route_drive = drive_key
    return self._route_cache

  def _prepare_folder(self, drive_key, route, session):
    folder = self.directory / (route or drive_key or 'offroad-' + session)
    if folder.is_symlink():
      raise OSError('UI recording folder must not be a symbolic link')
    if folder.exists() and any(folder.iterdir()):
      manifest = folder / 'recording-folder.json'
      if manifest.is_symlink() or not manifest.is_file() or manifest.stat().st_size > 4096:
        raise OSError('UI recording folder has no valid ownership manifest')
      owner = json.loads(manifest.read_text())
      if not isinstance(owner, dict) or owner.get('schema_version') != 1 or owner.get('kind') != 'sunnypilot-ui-recording':
        raise OSError('UI recording folder has no valid ownership manifest')
    folder.mkdir(exist_ok=True)
    self._folder = folder
    # Inspect once per folder entry, not on the render thread or per frame.
    indices = [int(match[1]) for child in folder.iterdir()
               if (match := re.fullmatch(r'.*--ui-(\d+)\.(?:partial\.mp4|mp4|json)', child.name))]
    self._file_index = max(indices, default=-1) + 1
    folder_manifest(folder, complete=False)
    pending = self.directory / drive_key if drive_key else None
    if route and pending is not None and pending != folder and pending.exists():
      self._adopt_pending(pending)

  def _adopt_pending(self, pending):
    if pending.is_symlink():
      raise OSError('Pending UI recording folder must not be a symbolic link')
    children = list(pending.iterdir())
    if any(child.is_symlink() or not child.is_file() or
           (child.name != 'recording-folder.json' and
            re.fullmatch(r'ui-[\w-]+\.(?:partial\.mp4|mp4|json)', child.name) is None) for child in children):
      raise OSError('Unrecognized pending UI recording file; preserve folder')
    for sidecar in sorted(pending.glob('ui-*.json')):
      if sidecar.stat().st_size > 1 << 20:
        raise OSError('Pending UI recording metadata exceeds size limit')
      data = json.loads(sidecar.read_text())
      if not isinstance(data, dict) or data.get('schema_version') != 1:
        raise OSError('Invalid pending UI recording metadata')
      video_name = data.get('video_filename', '')
      if (not isinstance(video_name, str) or re.fullmatch(r'ui-[\w-]+\.(?:partial\.mp4|mp4)', video_name) is None or
          video_name.replace('.partial.mp4', '.json').replace('.mp4', '.json') != sidecar.name):
        raise OSError('Invalid pending UI recording metadata')
      video = pending / video_name
      stem = f'{self._folder.name}--ui-{self._file_index:04d}'
      self._file_index += 1
      target = self._folder / (stem + ('.partial.mp4' if video_name.endswith('.partial.mp4') else '.mp4'))
      if video.exists():
        os.link(video, target)
      data.update(video_filename=target.name, route_folder_observed=self._folder.name)
      write_json(self._folder / (stem + '.json'), data)
      sidecar.unlink()
      video.unlink(missing_ok=True)
    # Unpaired files remain protected instead of being attributed speculatively.
    if all(child.name == 'recording-folder.json' for child in pending.iterdir()):
      (pending / 'recording-folder.json').unlink(missing_ok=True)
      pending.rmdir()

  def _encoder_context(self, stage):
    return {'stage': stage, 'diagnostic_clock': 'CLOCK_MONOTONIC', 'monotonic_ns': time.monotonic_ns(),
            'owner_pid': os.getpid(), 'native_tid': threading.get_native_id(),
            'encoder_generation': self._encoder_generation, 'pid': self._process.pid if self._process else None,
            'returncode': self._process.poll() if self._process else None,
            'session': self._metadata.data['session'] if self._metadata else None,
            'video_filename': Path(self.path).name if self.path else None}

  def _pipe_details(self, stage):
    return self._encoder_context(stage) | {
      'stdin': self._stdin.snapshot() if self._stdin else None,
      'stderr': self._stderr_pipe.snapshot() if self._stderr_pipe else None,
      'stderr_tail': self._stderr[-4096:], 'recovery_attempt': self.recoveries,
      'queued_inputs': self._queue.qsize(), 'received_inputs': self._received_inputs, 'written_frames': self.frames,
    }

  def _close_folder(self):
    if self._folder is not None:
      folder_manifest(self._folder, complete=not self.error and recording_folder_complete(self._folder))
      self._folder = None

  def _read_stderr(self):
    if self._stderr_pipe is None:
      return
    try:
      for _ in range(16):
        data = os.read(self._stderr_pipe.checked_fd(), 4096)
        if not data:
          break
        self._stderr = (self._stderr + data.decode(errors='replace'))[-4096:]
    except BlockingIOError:
      pass

  def _open_segment(self, session, index, first_ns, start_index):
    if re.fullmatch(r'[0-9a-f]{8}--[0-9a-f]{10}', self._folder.name):
      name = f'{self._folder.name}--ui-{self._file_index:04d}'
      self._file_index += 1
    else:
      name = f'ui-{session}-{index:04d}'
    path = self._folder / f'{name}.partial.mp4'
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
    self._encoder_generation += 1
    self._process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.PIPE, bufsize=0)
    self._stdin = EncoderPipe(self._process.stdin, 'stdin')
    self._stderr_pipe = EncoderPipe(self._process.stderr, 'stderr')
    self._failure_details = {}
    self._metadata.data['encoder_start'] = self._pipe_details('open')
    self._metadata.data['previous_error'] = self.last_error[-4096:]
    self._metadata.save()
    cloudlog.info('UI recorder encoder opened: %s', self._pipe_details('open'))
    self.path = str(path)

  def _write_frame(self, data):
    view = memoryview(data)
    offset = 0
    deadline = time.monotonic() + self.profile.io_timeout
    while offset < len(view):
      self._read_stderr()
      if self._process.poll() is not None:
        raise RecorderPipeError(errno.EPIPE, f'UI encoder exited ({self._process.returncode}): {self._stderr.strip()}')
      if time.monotonic() >= deadline:
        raise TimeoutError('UI encoder write deadline exceeded')
      _, writable, _ = select.select([], [self._stdin.checked_fd()], [], .05)
      if writable:
        try:
          n = os.write(self._stdin.checked_fd(), view[offset:])
        except BlockingIOError:
          continue
        if n <= 0:
          raise OSError('UI encoder stopped accepting frames')
        offset += n

  def _finish_segment(self, *, completed):
    process, metadata = self._process, self._metadata
    if process is None and metadata is None:
      return
    errors = []
    renamed = False
    close_details = self._pipe_details('close_begin')

    def note(stage, exc):
      errors.append({'stage': stage, 'errno': getattr(exc, 'errno', None), 'error': str(exc)[:1024]})

    try:
      # A broken/reused pipe must never bypass child termination and wait().
      if self._stdin is not None:
        try:
          self._stdin.close()
        except OSError as exc:
          note('stdin_close', exc)
      if process is not None:
        # Popen's original streams are normally already closed after transfer.
        for stream in (process.stdin, process.stderr):
          if stream is not None and not stream.closed:
            try:
              stream.close()
            except OSError as exc:
              note('original_pipe_close', exc)
        deadline = time.monotonic() + self.profile.finish_timeout
        stderr_failed = False
        while process.poll() is None and time.monotonic() < deadline:
          if not stderr_failed:
            try:
              self._read_stderr()
            except OSError as exc:
              note('stderr_drain', exc)
              stderr_failed = True
          time.sleep(.01)
        if process.poll() is None:
          note('encoder_wait', TimeoutError('UI encoder finalization deadline exceeded'))
          try:
            process.kill()
            process.wait(timeout=1.)
          except (OSError, subprocess.SubprocessError) as exc:
            note('encoder_kill_wait', exc)
        if process.poll() is not None:
          process.wait(timeout=0)
          if not stderr_failed:
            try:
              self._read_stderr()
            except OSError as exc:
              note('stderr_final', exc)
          if process.returncode:
            note('encoder_exit', RecorderPipeError(errno.EPIPE,
                 f'UI encoder failed ({process.returncode}): {self._stderr.strip()}'))
      if self._stderr_pipe is not None:
        try:
          self._stderr_pipe.close()
        except OSError as exc:
          note('stderr_close', exc)
      if completed and not errors and process is not None:
        path = Path(self.path)
        destination = path.with_name(path.name.replace('.partial.mp4', '.mp4'))
        # Unlike rename(), link fails rather than replacing a pre-existing video.
        os.link(path, destination)
        path.unlink()
        self.path = str(destination)
        renamed = True
    finally:
      reaped = process is None or process.poll() is not None
      end_details = self._encoder_context('close_end') | {'reaped': reaped, 'errors': errors}
      if reaped:
        self._process = None
      self._stdin = self._stderr_pipe = None
      self._metadata = None
      if metadata is not None:
        metadata.data.update(encoder_failure=self._failure_details, cleanup_errors=errors,
                             encoder_close=close_details, encoder_end=end_details,
                             encoder_reaped=reaped, encoder_returncode=process.returncode if process else None,
                             last_error=self.last_error[-4096:])
        metadata.finish(complete=renamed, video=self.path, dropped=self.dropped, skipped=self._skipped_inputs,
                        route=self._observed_route(), error=self.error or (errors[0]['error'] if errors else ''),
                        received=self._received_inputs)
      if process is not None:
        cloudlog.info('UI recorder encoder closed: %s', end_details)
    if errors:
      first = errors[0]
      raise OSError(first['errno'] or errno.EIO, first['error'])

  def _run(self):
    lock = None
    recoverable = False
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
      self._route_cache = None
      self._route_checked_at = 0.
      self._route_drive = None
      self._current_route(self._drive_key)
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
        route = self._current_route(drive_key)
        next_context = (drive_key, route)
        if self._folder is None or next_context != context:
          self._finish_segment(completed=True)
          self._close_folder()
          session = self._identifier()
          self._prepare_folder(drive_key, route, session)
          context = next_context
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
      self.last_error = self.error
      recoverable = isinstance(exc, OSError) and exc.errno in (errno.EBADF, errno.EPIPE)
      self._failure_details = self._pipe_details('capture_failure')
      self._failure_details.update(errno=getattr(exc, 'errno', None), error=self.error[-4096:])
      cloudlog.error('UI recorder failure details: %s', json.dumps(self._failure_details))
      cloudlog.exception('UI screen recording failed')
    finally:
      try:
        self._finish_segment(completed=False)
        self._close_folder()
      except (OSError, ValueError, subprocess.SubprocessError) as exc:
        if not isinstance(exc, OSError) or exc.errno not in (errno.EBADF, errno.EPIPE):
          recoverable = False
        cloudlog.exception('UI recorder cleanup failed')
      if lock is not None:
        try:
          lock.close()
        except OSError:
          recoverable = False
          cloudlog.exception('UI recorder lock cleanup failed')
      if (recoverable and self._process is None and self.requested and not self._stop.is_set()
          and self.recoveries < self.profile.recovery_attempts):
        self._retry_at = time.monotonic() + self.profile.recovery_delay
        self.state = RecordingState.RECOVERING
      else:
        self.state = RecordingState.ERROR if self.error else RecordingState.OFF

  def close(self):
    self.requested = False
    self._stop.set()
    if self._thread is not None:
      self._thread.join(timeout=self.profile.finish_timeout + self.profile.io_timeout + 1.)
