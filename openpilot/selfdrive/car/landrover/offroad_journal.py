"""Bounded local journal snapshots after a C3 Defender drive; no device access."""
import json
import fcntl
import os
import re
import selectors
import shutil
import subprocess
import tempfile
import threading
import time
from pathlib import Path

from opendbc.car.landrover.values import CAR
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.landrover.fpga.maintenance import boot_id, sync_dir

KEEP_BYTES = 1024 * 1024
READ_LIMIT = 16 * 1024 * 1024
COMMAND_SECONDS = 5.
KEEP_SNAPSHOTS = 8
MIN_CAPTURE_INTERVAL = 30.
BOOT_PATTERN = re.compile(r'(?:[0-9a-f]{32}|[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12})')
CAPTURE_PATTERN = re.compile(r'capture-([0-9]{16})-[a-z0-9_]{8}(?:\.partial)?')


def label(value):
  return value if isinstance(value, str) and re.fullmatch(r'[A-Za-z0-9_-]{1,100}', value) else None


def journal_command(current_boot, *, kernel=False):
  if not isinstance(current_boot, str) or not BOOT_PATTERN.fullmatch(current_boot):
    raise ValueError('Current kernel boot ID unavailable')
  # --boot takes an optional argument. Keep its compact ID in the same argv
  # element so systemd cannot treat a UUID as a positional journal MATCH.
  return ['journalctl', f'--boot={current_boot.replace("-", "")}', '--no-pager',
          '--output=short-monotonic', *(['-k'] if kernel else [])]


class BoundedText:
  """Keep the start and end, with an explicit gap rather than losing boot silently."""
  def __init__(self, limit=KEEP_BYTES):
    self.limit = limit
    self.head = bytearray()
    self.tail = bytearray()
    self.received = 0

  def add(self, data):
    self.received += len(data)
    n = min(len(data), self.limit - len(self.head))
    self.head.extend(data[:n])
    self.tail.extend(data[n:])
    if len(self.tail) > self.limit:
      del self.tail[:-self.limit]

  @property
  def omitted(self):
    return self.received - len(self.head) - len(self.tail)

  def content(self):
    gap = f'\n[offroad journal: omitted {self.omitted} captured bytes from the middle]\n'.encode() if self.omitted else b''
    return bytes(self.head) + gap + bytes(self.tail)


def stop_process(proc):
  if proc.poll() is None:
    proc.terminate()
    try:
      proc.wait(timeout=.2)
    except subprocess.TimeoutExpired:
      proc.kill()
      proc.wait(timeout=.2)


def read_journal(command, cancel, *, seconds=COMMAND_SECONDS, read_limit=READ_LIMIT, keep_bytes=KEEP_BYTES):
  text = BoundedText(keep_bytes)
  result = {'command': command, 'status': 'error', 'exit_code': None, 'unread_bytes': None}
  start = time.monotonic()
  proc = None
  try:
    if cancel.is_set():
      result['status'] = 'cancelled'
      return b'', result
    # Only this read-only child is niced; manager/UI/control priorities and affinity stay unchanged.
    proc = subprocess.Popen(['nice', '-n', '10', *command], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    assert proc.stdout is not None
    with proc.stdout, selectors.DefaultSelector() as selector:
      os.set_blocking(proc.stdout.fileno(), False)
      selector.register(proc.stdout, selectors.EVENT_READ)
      while True:
        if cancel.is_set():
          result['status'] = 'cancelled'
          break
        remaining = seconds - (time.monotonic() - start)
        if remaining <= 0:
          result['status'] = 'timeout'
          break
        if not selector.select(min(.05, remaining)):
          continue
        data = os.read(proc.stdout.fileno(), min(16384, read_limit - text.received))
        if not data:
          result['exit_code'] = proc.wait(timeout=.2)
          result['unread_bytes'] = 0
          result['status'] = 'complete' if result['exit_code'] == 0 else 'error'
          break
        text.add(data)
        if text.received >= read_limit:
          result['status'] = 'read_limit'
          break
  except (OSError, subprocess.SubprocessError) as e:
    result['error'] = str(e)[:256]
  finally:
    if proc is not None:
      stop_process(proc)
      result['exit_code'] = proc.returncode
    result.update(received_bytes=text.received, omitted_captured_bytes=text.omitted,
                  elapsed_seconds=time.monotonic() - start)
  return text.content(), result


class OffroadJournal:
  def __init__(self, params, directory, *, runner=read_journal, boot_getter=boot_id):
    self.params = params
    self.directory = Path(directory)
    self.runner = runner
    self.boot_getter = boot_getter
    self.was_onroad = self.live_defender = self.armed = False
    self.closed = False
    self.thread = None
    self.cancel = threading.Event()
    self.sequence = self.dropped_requests = 0
    self.last_request = self.last_drop_log = float('-inf')

  def selected(self):
    selected = self.params.get('CarPlatformBundle')
    if selected is not None:
      return isinstance(selected, dict) and selected.get('platform') == CAR.LANDROVER_DEFENDER_2023
    # Only a valid CarParams update in this onroad episode; never CarParamsPersistent/history.
    return self.live_defender

  def update(self, started, fingerprint='', car_params_updated=False):
    if self.closed:
      return
    try:
      if started:
        self.cancel.set()
        if not self.was_onroad:
          self.live_defender = False
        if car_params_updated:
          self.live_defender = fingerprint == CAR.LANDROVER_DEFENDER_2023
        self.armed = self.selected()
      elif self.was_onroad and self.armed and self.selected():
        self.request()
    except Exception:
      # Diagnostics cannot prevent manager transitions or vehicle process startup.
      cloudlog.exception('Land Rover offroad journal request failed')
    finally:
      self.was_onroad = started
      if not started:
        self.armed = False

  def request(self):
    now = time.monotonic()
    busy = self.thread is not None and self.thread.is_alive()
    if busy or now - self.last_request < MIN_CAPTURE_INTERVAL:
      self.dropped_requests += 1
      if now - self.last_drop_log >= MIN_CAPTURE_INTERVAL:
        cloudlog.warning('Land Rover offroad journal skipped reason=%s dropped_requests=%d',
                         'busy' if busy else 'rate_limit', self.dropped_requests)
        self.last_drop_log = now
      return
    self.sequence += 1
    meta = {'version': 1, 'reason': 'onroad_to_offroad', 'boot_id': self.boot_getter(), 'sequence': self.sequence,
            'route_observed': label(self.params.get('CurrentRoute')), 'bootlog_observed': label(self.params.get('CurrentBootlog')),
            'app_commit_observed': label(self.params.get('GitCommit')), 'requested_monotonic_ns': time.monotonic_ns(),
            'requested_wall_ns': time.time_ns(), 'commands': {}, 'complete': False}
    self.cancel = threading.Event()
    self.last_request = now
    self.thread = threading.Thread(target=self.capture, args=(meta, self.cancel), name='offroad-journal', daemon=True)
    self.thread.start()

  def capture(self, meta, cancel):
    temporary = None
    lock = None
    try:
      journal_command(meta['boot_id'])
      if cancel.is_set():
        cloudlog.info('Land Rover offroad journal cancelled before capture')
        return
      if self.directory.is_symlink():
        raise ValueError('Journal directory must not be a symlink')
      self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
      lock = (self.directory / '.lock').open('a+b')
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      self.prune()
      # A persisted filename sequence survives wall-clock corrections and manager restarts.
      number = max((int(CAPTURE_PATTERN.fullmatch(p.name)[1]) for p in self.snapshots()), default=0) + 1
      if number >= 10 ** 16:
        raise ValueError('Journal snapshot sequence exhausted')
      meta['storage_sequence'] = number
      temporary = Path(tempfile.mkdtemp(prefix=f'capture-{number:016d}-', suffix='.partial', dir=self.directory))
      for name in ('kernel', 'journal'):
        command = journal_command(meta['boot_id'], kernel=name == 'kernel')
        data, result = self.runner(command, cancel)
        path = temporary / f'{name}.log'
        with path.open('xb') as f:
          os.chmod(path, 0o600)
          f.write(data)
          f.flush()
          os.fsync(f.fileno())
        result['stored_bytes'] = len(data)
        meta['commands'][name] = result
        if cancel.is_set():
          break
      meta['complete'] = len(meta['commands']) == 2 and all(
        x['status'] == 'complete' and x['omitted_captured_bytes'] == 0 for x in meta['commands'].values())
      meta['cancelled'] = cancel.is_set()
      meta['dropped_requests'] = self.dropped_requests
      meta['finished_monotonic_ns'] = time.monotonic_ns()
      with (temporary / 'metadata.json').open('x') as f:
        json.dump(meta, f, allow_nan=False)
        f.flush()
        os.fsync(f.fileno())
      sync_dir(temporary)
      destination = temporary.with_suffix('')
      os.rename(temporary, destination)
      temporary = None
      self.prune()
      sync_dir(self.directory)
      cloudlog.info('Land Rover offroad journal saved path=%s complete=%s', destination, meta['complete'])
    except Exception:
      cloudlog.exception('Land Rover offroad journal capture failed')
    finally:
      if temporary is not None:
        shutil.rmtree(temporary, ignore_errors=True)
      if lock is not None:
        lock.close()

  def snapshots(self):
    return [p for p in self.directory.glob('capture-*')
            if CAPTURE_PATTERN.fullmatch(p.name) and p.is_dir() and not p.is_symlink()]

  def prune(self):
    # Own snapshots only, including interrupted partial folders; never touch other logging owners.
    paths = sorted(self.snapshots(), key=lambda p: int(CAPTURE_PATTERN.fullmatch(p.name)[1]))
    for path in paths[:-KEEP_SNAPSHOTS]:
      shutil.rmtree(path)

  def close(self):
    self.closed = True
    self.cancel.set()
    if self.thread is not None:
      self.thread.join(timeout=1.)


_capture = None


def update_offroad_journal(started, params, car_params, car_params_updated):
  global _capture
  try:
    if _capture is None:
      from openpilot.common.hardware import HARDWARE
      from openpilot.common.hardware.hw import Paths
      if HARDWARE.get_device_type() != 'tici':
        return
      _capture = OffroadJournal(params, Path(Paths.swaglog_root()) / 'landrover-journal')
    _capture.update(started, car_params.carFingerprint, car_params_updated)
  except Exception:
    cloudlog.exception('Land Rover offroad journal observer failed')


def close_offroad_journal():
  if _capture is not None:
    try:
      _capture.close()
    except Exception:
      cloudlog.exception('Land Rover offroad journal shutdown failed')
