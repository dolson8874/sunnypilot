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
from dataclasses import dataclass
from pathlib import Path
from collections.abc import Callable

from openpilot.selfdrive.car.landrover.fpga.tool_bundle import TOOL_SHA256, HELPER_SHA256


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


# Host configuration for the known board, tool/helper hashes and erase range.
# Configuring a profile does not claim step-8 or physical validation.
BUNDLED_TOOL_ROOT = Path(__file__).resolve().parent / 'jtag_linux_arm64'
BOARD_PROFILES: dict[str, Profile] = {
  'flexrayGateway-xa7s50-mt25ql128-v1': Profile(
    name='flexrayGateway-xa7s50-mt25ql128-v1', board='flexrayGateway', layout='mt25ql128-single-image-zero-v1',
    part='xc7s50csga324', idcode=0x0362f093, jedec=0x20ba18, region_end=0x180000,
    tool=BUNDLED_TOOL_ROOT / 'openFPGALoader-aarch64', tool_sha256=TOOL_SHA256,
    bridge=BUNDLED_TOOL_ROOT / 'spiOverJtag_xc7s50csga324.bit', bridge_sha256=HELPER_SHA256,
    frequency=1_000_000, diagnostic_bus=1, flash_program_width=1,
  ),
}


@dataclass(frozen=True)
class Device:
  port: str
  serial: str
  bus: int
  address: int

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


def devices(sysfs: Path = Path('/sys/bus/usb/devices')) -> list[Device]:
  found = []
  for p in sorted(sysfs.glob('*')):
    try:
      if (p / 'idVendor').read_text().strip() != '0403' or (p / 'idProduct').read_text().strip() != '6011':
        continue
      serial = (p / 'serial').read_text().strip()
      if not serial or len(serial) > 128 or any(ord(c) < 32 for c in serial):
        continue
      found.append(Device(p.name, serial, int((p / 'busnum').read_text()), int((p / 'devnum').read_text())))
    except (OSError, ValueError):
      continue
  return found


def wait_for_devices(inventory=devices, *, timeout=3., clock=time.monotonic, sleep=time.sleep) -> list[Device]:
  """Bounded enumeration before maintenance, never during a flash operation."""
  deadline = clock() + timeout
  while True:
    found = inventory()
    if found or clock() >= deadline:
      return found
    sleep(min(.1, max(0., deadline - clock())))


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
  pass


class ProgressDecoder:
  """Bounded parser for the pinned tool's CR/newline progress output."""
  def __init__(self, callback):
    self.callback = callback
    self.pending = ''
    self.last = None

  def feed(self, chunk: bytes):
    text = re.sub(r'\x1b\[[0-9;]*[A-Za-z]', '', self.pending + chunk.decode('utf-8', 'replace'))[-8192:]
    stages = {'Erasing': 'erasing', 'Writing': 'writing', 'Reading': 'tool_verify', 'Read flash': 'readback'}
    for match in re.finditer(r'(Erasing|Writing|Reading|Read flash)\s*:\s*\[[^]\r\n]*\]\s*([0-9]+(?:\.[0-9]+)?)%', text):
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
  decoder = ProgressDecoder(progress) if progress is not None else None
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
          if decoder is not None and key.fileobj is process.stdout:
            decoder.feed(chunk)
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
      raise ToolError(f'{failure}; returncode={code}; first={result.first[:1024]}; tail={result.tail[-2048:]}') from failure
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
  def __init__(self, profile: Profile, device: Device, check: Callable[[], None], runner=run_tool, inventory=devices):
    self.profile, self.device, self.check, self.runner, self.inventory = profile, device, check, runner, inventory
    self.progress = None

  def call(self, options: list[str]) -> ToolResult:
    self.check()
    matches = [d for d in self.inventory() if d.port == self.device.port]
    if matches != [self.device]:
      raise ToolError('Selected FPGA USB identity/address changed; reselect the device')
    p, d = self.profile, self.device
    argv = [str(p.tool), '--cable', 'ft4232', '--ftdi-channel', '0', '--usb-serial-num', d.serial,
            '--busdev-num', f'{d.bus}:{d.address}', '--index-chain', '0', '--fpga-part', p.part,
            '--bridge', str(p.bridge), '--freq', str(p.frequency), '--skip-reset', '--force-terminal-mode', *options]
    def guarded():
      self.check()
      if [d for d in self.inventory() if d.port == self.device.port] != [self.device]:
        raise ToolError('Selected FPGA USB disconnected or changed; reconnect and reselect before retrying')
    try:
      return self.runner(argv, guarded, progress=self.progress)
    except ToolError as error:
      text = str(error).lower()
      if any(term in text for term in ('libusb_error_access', 'permission denied', 'insufficient permissions')):
        raise ToolError(f'FPGA USB access denied. Check device permissions, then retry. {error}') from error
      if any(term in text for term in ('libusb_error_busy', 'resource busy', 'unable to claim', 'failed to claim')):
        raise ToolError(f'FPGA USB interface could not be claimed. Close the process using it, then retry. {error}') from error
      raise

  def probe(self, directory: Path) -> None:
    chain = self.call(['--detect'])
    ids = re.findall(r'\bidcode\s+0x([0-9a-fA-F]+)', chain.first + '\n' + chain.tail)
    # first/tail may overlap. The chain index count still must be exactly one.
    text = chain.first
    if len(re.findall(r'(?m)^index\s+\d+:', text)) != 1 or not ids or any(int(v, 16) != self.profile.idcode for v in ids):
      raise ToolError('FPGA JTAG chain does not match the configured single-device profile')
    probe = directory / 'probe.bin'
    result = self.call(['--dump-flash', '--file-size', '1', '--offset', '0', str(probe)])
    jedec = re.findall(r'JEDEC ID:\s*0x([0-9a-fA-F]+)', result.first + '\n' + result.tail)
    if not jedec or any(int(v, 16) != self.profile.jedec for v in jedec) or probe.stat().st_size != 1:
      raise ToolError('FPGA flash JEDEC/readback does not match the configured profile')

  def program(self, image: Path) -> None:
    self.call(['--write-flash', '--verify', '--file-type', 'bin', '--offset', '0', str(image)])

  def verify(self, image: bytes, directory: Path) -> None:
    dump = directory / 'readback.bin'
    self.call(['--dump-flash', '--file-size', str(len(image)), '--offset', '0', str(dump)])
    with dump.open('rb') as f:
      actual = f.read(len(image) + 1)
    if actual != image:
      raise ToolError('FPGA flash readback length/content mismatch')

  def reboot(self) -> None:
    self.call(['--reset'])
