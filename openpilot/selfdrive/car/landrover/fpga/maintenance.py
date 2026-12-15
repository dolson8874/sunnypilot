"""Small manager/capture boundary. No USB, vehicle or opendbc imports."""
import contextlib
import fcntl
import json
import math
import os
import stat
import tempfile
from pathlib import Path

STATE_DIR = Path('/data/fpga_updates/defender')
USB_LOCK = Path('/tmp/defender-fpga-usb.lock')
ACTIVE_PHASES = frozenset(('preflight', 'waiting_for_usb', 'probing', 'programming', 'verifying',
                           'verified_reboot_required', 'rebooting', 'checking_boot'))


def boot_id() -> str:
  try:
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
  except OSError:
    return 'unknown'



def blocked(directory: Path = STATE_DIR) -> bool:
  # A crash or unreadable marker must not silently restore vehicle operation.
  return os.path.lexists(directory / 'maintenance.json')


def write_json(path: Path, value: dict) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, prefix='.fpga-', delete=False) as f:
    temporary = Path(f.name)
    try:
      json.dump(value, f, allow_nan=False)
      f.flush()
      os.fsync(f.fileno())
      os.replace(temporary, path)
      sync_dir(path.parent)
    finally:
      temporary.unlink(missing_ok=True)


def sync_dir(path: Path) -> None:
  fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
  try:
    os.fsync(fd)
  finally:
    os.close(fd)


def read_status(directory: Path = STATE_DIR) -> dict:
  try:
    with (directory / 'status.json').open('rb') as f:
      raw = f.read(32769)
    if len(raw) > 32768:
      raise ValueError('Oversized FPGA status')
    value = json.loads(raw)
    if not isinstance(value, dict):
      raise ValueError('Invalid FPGA status')
    if not isinstance(value.get('phase'), str):
      raise ValueError('Invalid FPGA phase')
    for key in ('elapsed', 'updated_at', 'started_at', 'phase_elapsed', 'percent', 'reported_at'):
      if key in value and (type(value[key]) not in (int, float) or not math.isfinite(value[key]) or value[key] < 0):
        raise ValueError('Invalid FPGA status number')
    for key in ('substage', 'error', 'failed_phase', 'failed_substage'):
      if key in value and value[key] is not None and not isinstance(value[key], str):
        raise ValueError('Invalid FPGA status text')
    # A verified flash may wait across a comma reboot for a new onroad CAN
    # observation. It is not an interrupted flash job.
    pending_phases = ('awaiting_onroad', 'boot_unconfirmed', 'boot_mismatch')
    # A terminal failure is already a durable result. A comma reboot must not
    # replace its original failed stage/tool cause with a generic interruption.
    interrupted = value.get('boot_id', boot_id()) != boot_id() and value['phase'] in ACTIVE_PHASES
    if value['phase'] in ACTIVE_PHASES and not interrupted:
      try:
        with lease(directory / 'job.lock'):
          interrupted = True
      except BlockingIOError:
        pass
    if interrupted or (blocked(directory) and value['phase'] in ('complete', *pending_phases)):
      value = value | {'phase': 'recovery_required' if blocked(directory) else 'failed',
                       'failed_phase': value['phase'], 'error': 'The previous FPGA job was interrupted. Review recovery before retrying.'}
    return value | {'recovery_required': blocked(directory)}
  except (OSError, ValueError, TypeError):
    return {'phase': 'recovery_required' if blocked(directory) else 'idle'}


@contextlib.contextmanager
def lease(path: Path = USB_LOCK, *, shared: bool = False):
  path.parent.mkdir(parents=True, exist_ok=True)
  fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
  try:
    info = os.fstat(fd)
    if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid():
      raise PermissionError('Invalid FPGA maintenance lock owner/type')
    fcntl.flock(fd, (fcntl.LOCK_SH if shared else fcntl.LOCK_EX) | fcntl.LOCK_NB)
    yield
  finally:
    # Keep the inode: unlinking locks would split ownership across processes.
    os.close(fd)
