"""Pinned openFPGALoader adapter. Nothing in this module selects a board automatically."""
import hashlib
import os
import re
import selectors
import signal
import stat
import subprocess
import time
from collections import deque
from dataclasses import dataclass, field, replace
from pathlib import Path
from collections.abc import Callable

from openpilot.selfdrive.car.landrover.fpga.tool_bundle import TOOL_SHA256, HELPER_SHA256, HELPER_NAME, HELPER_BYTES


@dataclass(frozen=True)
class Profile:
  name: str
  board: str
  layout: str
  part: str
  idcode: int
  jedec: int
  region_end: int
  tool: Path
  tool_sha256: str
  bridge: Path
  bridge_sha256: str
  frequency: int
  diagnostic_bus: int = 1
  flash_program_width: int = 1
  bridge_bytes: int | None = None
  reuse_helper: bool = False


# Host configuration for the known board, tool/helper hashes and erase range.
# Configuring a profile does not claim step-8 or physical validation.
BUNDLED_TOOL_ROOT = Path(__file__).resolve().parent / 'jtag_linux_arm64'
BOARD_PROFILES: dict[str, Profile] = {
  'flexrayGateway-xa7s50-mt25ql128-v1': Profile(
    name='flexrayGateway-xa7s50-mt25ql128-v1', board='flexrayGateway', layout='mt25ql128-single-image-zero-v1',
    part='xc7s50csga324', idcode=0x0362f093, jedec=0x20ba18, region_end=0x180000,
    tool=BUNDLED_TOOL_ROOT / 'openFPGALoader-aarch64', tool_sha256=TOOL_SHA256,
    bridge=BUNDLED_TOOL_ROOT / HELPER_NAME, bridge_sha256=HELPER_SHA256, bridge_bytes=HELPER_BYTES,
    frequency=1_000_000, diagnostic_bus=1, flash_program_width=1, reuse_helper=True,
  ),
}
# Independently approved smaller erase region; retain the original exact profile
# for historical receipts. Do not infer an allowed range from a neighboring manifest.
BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-build5-v1'] = replace(
  BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-v1'],
  name='flexrayGateway-xa7s50-mt25ql128-build5-v1', region_end=0x170000,
)

BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-build6-v1'] = replace(
  BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-build5-v1'],
  name='flexrayGateway-xa7s50-mt25ql128-build6-v1',
)
BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-build7-trial-v1'] = replace(
  BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-v1'],
  name='flexrayGateway-xa7s50-mt25ql128-build7-trial-v1', region_end=0x90000,
)

BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-build13-trial-v1'] = replace(
  BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-build6-v1'],
  name='flexrayGateway-xa7s50-mt25ql128-build13-trial-v1',
)

BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-build14-trial-v1'] = replace(
  BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-build6-v1'],
  name='flexrayGateway-xa7s50-mt25ql128-build14-trial-v1',
)


@dataclass(frozen=True)
class Device:
  port: str
  serial: str
  bus: int
  address: int
  description: str = field(default="", compare=False, repr=False)

  @property
  def identity(self) -> str:
    # Persist an opaque board binding, never a plain device serial in receipts.
    return hashlib.sha256(f'{self.port}\0{self.serial}'.encode()).hexdigest()

  @property
  def token(self) -> str:
    return hashlib.sha256(f'{self.identity}\0{self.bus}\0{self.address}'.encode()).hexdigest()


def usb_present(sysfs: Path = Path('/sys/bus/usb/devices')) -> bool:
  for path in sysfs.glob('*'):
    try:
      if (path / 'idVendor').read_text().strip() == '0403' and (path / 'idProduct').read_text().strip() == '6011':
        return True
    except OSError:
      continue
  return False


class DeviceInventory(list):
  """List-compatible scan with bounded, serial-free sysfs failure evidence."""
  def __init__(self):
    super().__init__()
    self.errors = []


def usb_description(path: Path) -> str:
  """Optional display text only; never used for device ownership or matching."""
  def text(name):
    try:
      with (path / name).open(encoding='utf-8', errors='replace') as f:
        value = f.read(256)
      return ' '.join(''.join(c if c.isprintable() else ' ' for c in value).split())[:96]
    except OSError:
      return ''
  product, manufacturer = text('product'), text('manufacturer')
  if product:
    return product if not manufacturer or manufacturer.casefold() in product.casefold() else f'{manufacturer} {product}'[:128]
  return f'{manufacturer} USB (0403:6011)' if manufacturer else ''


def devices(sysfs: Path = Path('/sys/bus/usb/devices')) -> list[Device]:
  found = DeviceInventory()
  for p in sorted(sysfs.glob('*')):
    if ':' in p.name:
      continue  # USB interfaces do not have device descriptors.
    attribute = 'idVendor'
    try:
      if (p / attribute).read_text().strip() != '0403':
        continue
      attribute = 'idProduct'
      if (p / attribute).read_text().strip() != '6011':
        continue
      attribute = 'serial'
      serial = (p / attribute).read_text().strip()
      if not serial or len(serial) > 128 or any(ord(c) < 32 for c in serial):
        if len(found.errors) < 8:
          found.errors.append({'port': p.name, 'attribute': attribute, 'reason': 'invalid'})
        continue
      attribute = 'busnum'
      bus = int((p / attribute).read_text())
      attribute = 'devnum'
      found.append(Device(p.name, serial, bus, int((p / attribute).read_text()), description=usb_description(p)))
    except (OSError, ValueError) as error:
      if len(found.errors) < 8:
        found.errors.append({'port': p.name, 'attribute': attribute, 'errno': getattr(error, 'errno', None)})
  return found


def wait_for_devices(inventory=devices, *, timeout=3., clock=time.monotonic, sleep=time.sleep) -> list[Device]:
  """Bounded enumeration before maintenance, never during a flash operation."""
  deadline = clock() + timeout
  while True:
    found = inventory()
    if found or clock() >= deadline:
      return found
    sleep(min(.1, max(0., deadline - clock())))


def device_descriptor(device: Device, sysfs: Path = Path('/sys/bus/usb/devices')) -> dict:
  """Diagnostic descriptors only; do not infer the physical chip or rewrite EEPROM."""
  result = {}
  for name in ('idVendor', 'idProduct', 'bcdDevice', 'bNumInterfaces', 'speed'):
    try:
      value = (sysfs / device.port / name).read_text().strip()
      if re.fullmatch(r'[0-9a-fA-F.]{1,16}', value):
        result[name] = value
    except OSError:
      pass
  return result


def validate_profile(profile: Profile, manifest: dict) -> None:
  if (profile.name != manifest['programmer_profile'] or profile.board != manifest['board_model']
      or profile.layout != manifest['flash_layout'] or manifest['write_region'] != [0, profile.region_end]
      or profile.region_end > 16 * 1024 * 1024 or profile.region_end <= 0 or profile.region_end % 65536
      or not 0 < profile.frequency <= 30000000 or profile.diagnostic_bus not in range(4)):
    raise ValueError('FPGA release does not match the host-configured board profile')
  if profile.flash_program_width != 1:
    raise ValueError('This programmer backend uses x1 flash writes; SPIx4 boot is a separate setting')
  for path, expected in ((profile.tool, profile.tool_sha256), (profile.bridge, profile.bridge_sha256)):
    if not path.is_absolute() or path.is_symlink() or not re.fullmatch('[0-9a-f]{64}', expected):
      raise ValueError('Invalid configured FPGA tool/helper path or fingerprint')
    info = path.stat()
    if path == profile.bridge and profile.bridge_bytes is not None and info.st_size != profile.bridge_bytes:
      raise ValueError('FPGA helper length does not match the host pin')
    if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o022:
      raise ValueError('FPGA programmer/helper must be regular and not writable by other users')
    with path.open('rb') as f:
      digest = hashlib.file_digest(f, 'sha256').hexdigest()
    if digest != expected:
      raise ValueError('FPGA programmer/helper fingerprint mismatch')
  if not os.access(profile.tool, os.X_OK):
    raise ValueError('FPGA programmer is not executable')


@dataclass
class ToolResult:
  code: int
  first: str
  tail: str
  elapsed: float


class ToolError(RuntimeError):
  def __init__(self, message, *, usb_evidence=None):
    super().__init__(message)
    self.usb_evidence = usb_evidence


def require_device(expected: Device, present, last_seen=None):
  matches = [d for d in present if d.port == expected.port]
  if matches == [expected]:
    return time.monotonic()
  errors = getattr(present, 'errors', [])
  reason = ('inventory_error' if any(e.get('port') == expected.port for e in errors) else
            'missing' if not matches else 'ambiguous' if len(matches) != 1 else
            'identity_changed' if matches[0].identity != expected.identity else 'address_changed')
  evidence = {'reason': reason, 'expected': {'port': expected.port, 'bus': expected.bus, 'address': expected.address},
              'observed': [{'port': d.port, 'bus': d.bus, 'address': d.address} for d in matches[:8]],
              'read_errors': errors[:8], 'last_seen_age': None if last_seen is None else max(0., time.monotonic() - last_seen)}
  raise ToolError('Selected FPGA USB disconnected or changed; reconnect and reselect before retrying', usb_evidence=evidence)


class ProgressDecoder:
  """Bounded parser for the pinned tool's CR/newline progress output."""
  def __init__(self, callback):
    self.callback = callback
    self.pending = ''
    self.last = None

  def feed(self, chunk: bytes):
    text = re.sub(r'\x1b\[[0-9;]*[A-Za-z]', '', self.pending + chunk.decode('utf-8', 'replace'))[-8192:]
    stages = {'Load SRAM': 'loading_helper', 'Erasing': 'erasing', 'Writing': 'writing',
              'Reading': 'tool_verify', 'Read flash': 'readback'}
    for match in re.finditer(r'(Load SRAM|Erasing|Writing|Reading|Read flash)\s*:\s*\[[^]\r\n]*\]\s*([0-9]+(?:\.[0-9]+)?)%', text):
      progress = (stages[match[1]], float(match[2]))
      if 0 <= progress[1] <= 100 and progress != self.last:
        self.last = progress
        self.callback(*progress)
    self.pending = re.split(r'[\r\n]', text)[-1][-1024:]


def run_tool(argv: list[str], check: Callable[[], None], timeout: float = 600., progress=None) -> ToolResult:
  """Continuously drain both pipes, retain a bounded first error and final tail."""
  start = time.monotonic()
  process = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                             start_new_session=True, env={'PATH': '/usr/bin:/bin', 'LANG': 'C', 'LC_ALL': 'C'})
  decoders = {pipe: ProgressDecoder(progress) for pipe in (process.stdout, process.stderr)} if progress is not None else {}
  selector = selectors.DefaultSelector()
  first = bytearray()
  tail = deque(maxlen=8)
  failure = None
  exited_at = None
  def terminate(sig):
    try:
      os.killpg(process.pid, sig)
    except ProcessLookupError:
      pass
  try:
    for pipe in (process.stdout, process.stderr):
      os.set_blocking(pipe.fileno(), False)
      selector.register(pipe, selectors.EVENT_READ)
    while selector.get_map() or process.poll() is None:
      if failure is None:
        try:
          check()
          if time.monotonic() - start > timeout:
            raise TimeoutError('FPGA programmer deadline exceeded')
        except Exception as error:
          failure = error
          terminate(signal.SIGTERM)
          stop_at = time.monotonic() + 2.
      if failure is not None and process.poll() is None and time.monotonic() >= stop_at:
        terminate(signal.SIGKILL)
      for key, _ in selector.select(.05):
        chunk = os.read(key.fileobj.fileno(), 4096)
        if not chunk:
          selector.unregister(key.fileobj)
        else:
          if key.fileobj in decoders:
            decoders[key.fileobj].feed(chunk)
          first.extend(chunk[:max(0, 8192 - len(first))])
          tail.append(chunk[-1024:])
      # Descendants holding pipe FDs must not prevent bounded shutdown/EOF.
      if process.poll() is not None:
        exited_at = time.monotonic() if exited_at is None else exited_at
        if time.monotonic() - exited_at > 2:
          terminate(signal.SIGKILL)
          raise TimeoutError('FPGA programmer pipe drain deadline exceeded')
    code = process.wait(timeout=1)
    result = ToolResult(code, first.decode('utf-8', 'replace'), b''.join(tail).decode('utf-8', 'replace'), time.monotonic() - start)
    if failure is not None:
      raise ToolError(f'{failure}; returncode={code}; first={result.first[:1024]}; tail={result.tail[-2048:]}',
                      usb_evidence=getattr(failure, 'usb_evidence', None)) from failure
    if code:
      raise ToolError(f'FPGA tool returncode={code}; first={result.first[:1024]}; tail={result.tail[-2048:]}')
    return result
  finally:
    selector.close()
    if process.poll() is None:
      terminate(signal.SIGKILL)
      process.wait(timeout=2)
    process.stdout.close()
    process.stderr.close()


class Programmer:
  """One worker job under its exclusive USB lease; readiness is never persisted."""
  def __init__(self, profile: Profile, device: Device, check: Callable[[], None], runner=run_tool, inventory=devices):
    self.profile, self.device, self.check, self.runner, self.inventory = profile, device, check, runner, inventory
    self.progress = None
    self._helper_ready = False
    self._helper_binding = None
    self._session_failed = False
    self.helper_load_attempts = self.helper_loads = self.helper_reuses = self.fpga_boots = 0
    self.program_attempts = self.program_successes = self.readback_attempts = self.readback_successes = 0
    self.readback_bytes = 0

  def invalidate_helper(self, *, failed=False):
    self._helper_ready = False
    self._helper_binding = None
    self._session_failed |= failed

  def session_stats(self):
    return {'helper_load_attempts': self.helper_load_attempts, 'helper_loads': self.helper_loads,
            'helper_reuses': self.helper_reuses, 'fpga_boots': self.fpga_boots,
            'helper_reuse_ready': self._helper_ready}

  def result_stats(self):
    return {'program_attempts': self.program_attempts, 'program_successes': self.program_successes,
            'readback_attempts': self.readback_attempts, 'readback_successes': self.readback_successes,
            'readback_bytes': self.readback_bytes}

  def _require_ready(self):
    if (self._session_failed or not self._helper_ready or self._helper_binding != (self.profile, self.device)):
      raise ToolError('FPGA helper is not reusable. Restart the update from the beginning.')

  def _check_snapshots(self):
    for path, expected in ((self.profile.tool, self.profile.tool_sha256), (self.profile.bridge, self.profile.bridge_sha256)):
      if path.is_symlink():
        raise ToolError('FPGA tool/helper snapshot changed during maintenance')
      with path.open('rb') as f:
        if hashlib.file_digest(f, 'sha256').hexdigest() != expected:
          raise ToolError('FPGA tool/helper snapshot changed during maintenance')

  @staticmethod
  def _require_v2(result):
    versions = re.findall(r'SOJ version:\s*(\d+(?:\.\d+)?)', result.first + '\n' + result.tail)
    if not versions or any(float(v) != 2. for v in versions):
      raise ToolError('FPGA helper protocol changed. Restart the update from the beginning.')

  def call(self, options: list[str], *, reuse=False) -> ToolResult:
    try:
      if self.profile.reuse_helper and self._session_failed:
        raise ToolError('FPGA helper session failed. Restart the update from the beginning.')
      if '--skip-load-bridge' in options:
        raise ToolError('Helper reuse must be authorized by the current job')
      if reuse:
        self._require_ready()
        self._check_snapshots()
        self._check_chain()
      result = self._call((['--skip-load-bridge'] if reuse else []) + options)
      if result.code:
        raise ToolError(f'FPGA tool returncode={result.code}')
      if reuse:
        self._require_v2(result)
        self.helper_reuses += 1
      return result
    except Exception:
      if self.profile.reuse_helper:
        self.invalidate_helper(failed=True)
      raise

  def _call(self, options: list[str]) -> ToolResult:
    self.check()
    last_seen = require_device(self.device, self.inventory())
    p, d = self.profile, self.device
    argv = [str(p.tool), '--cable', 'ft4232', '--ftdi-channel', '0', '--usb-serial-num', d.serial,
            '--busdev-num', f'{d.bus}:{d.address}', '--index-chain', '0', '--fpga-part', p.part,
            '--bridge', str(p.bridge), '--freq', str(p.frequency), '--skip-reset', '--force-terminal-mode', *options]
    def guarded():
      nonlocal last_seen
      self.check()
      last_seen = require_device(self.device, self.inventory(), last_seen)
    try:
      return self.runner(argv, guarded, progress=self.progress)
    except ToolError as error:
      if error.usb_evidence is not None:
        raise  # A guard abort must retain its cause, not a secondary tool tail.
      text = str(error).lower()
      if 'refusing helper reuse: spioverjtag v2 is required' in text:
        raise ToolError(f'FPGA helper protocol changed. Restart the update from the beginning. {error}') from error
      if any(term in text for term in ('libusb_error_access', 'permission denied', 'insufficient permissions')):
        raise ToolError(f'FPGA USB access denied. Check device permissions, then retry. {error}') from error
      if any(term in text for term in ('libusb_error_busy', 'resource busy', 'unable to claim', 'failed to claim')):
        raise ToolError(f'FPGA USB interface could not be claimed. Close the process using it, then retry. {error}') from error
      raise

  def _check_chain(self):
    chain = self.call(['--detect'])
    ids = re.findall(r'\bidcode\s+0x([0-9a-fA-F]+)', chain.first + '\n' + chain.tail)
    if len(re.findall(r'(?m)^index\s+\d+:', chain.first)) != 1 or not ids or any(int(v, 16) != self.profile.idcode for v in ids):
      raise ToolError('FPGA JTAG chain does not match the configured single-device profile')

  def probe(self, directory: Path) -> None:
    try:
      if self.profile.reuse_helper:
        if self._helper_ready or self._session_failed:
          raise ToolError('Start a new FPGA job before loading the helper again')
        self._check_snapshots()
      self._check_chain()
      probe = directory / 'probe.bin'
      self.helper_load_attempts += 1
      result = self.call(['--dump-flash', '--file-size', '1', '--offset', '0', str(probe)])
      jedec = re.findall(r'JEDEC ID:\s*0x([0-9a-fA-F]+)', result.first + '\n' + result.tail)
      if not jedec or any(int(v, 16) != self.profile.jedec for v in jedec) or probe.stat().st_size != 1:
        raise ToolError('FPGA flash JEDEC/readback does not match the configured profile')
      if self.profile.reuse_helper:
        self._require_v2(result)
        self._helper_binding = (self.profile, self.device)
        self._helper_ready = True
      self.helper_loads += 1
    except Exception:
      if self.profile.reuse_helper:
        self.invalidate_helper(failed=True)
      raise

  def program(self, image: Path) -> None:
    self.program_attempts += 1
    self.call(['--write-flash', '--verify', '--file-type', 'bin', '--offset', '0', str(image)], reuse=self.profile.reuse_helper)
    self.program_successes += 1

  def verify(self, image: bytes, directory: Path) -> int:
    self.readback_attempts += 1
    self.readback_bytes = 0
    try:
      dump = directory / 'readback.bin'
      self.call(['--dump-flash', '--file-size', str(len(image)), '--offset', '0', str(dump)], reuse=self.profile.reuse_helper)
      with dump.open('rb') as f:
        actual = f.read(len(image) + 1)
      self.readback_bytes = len(actual)
      if actual != image:
        raise ToolError(f'FPGA flash readback length/content mismatch: expected={len(image)} read={len(actual)}')
      self.readback_successes += 1
      return len(actual)
    except Exception:
      if self.profile.reuse_helper:
        self.invalidate_helper(failed=True)
      raise

  def reboot(self) -> None:
    try:
      if self.profile.reuse_helper:
        self._require_ready()
        self._check_snapshots()
        self._check_chain()
      self.call(['--reset'])
      self.fpga_boots += 1
    except Exception:
      if self.profile.reuse_helper:
        self.invalidate_helper(failed=True)
      raise
    finally:
      if self.profile.reuse_helper:
        self.invalidate_helper()
