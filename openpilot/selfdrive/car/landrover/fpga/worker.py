"""Manual Defender JTAG maintenance; no automatic firmware installation."""
import argparse
import hashlib
from dataclasses import replace
import json
import os
import signal
import subprocess
import tempfile
import time
import re
from collections import deque
from copy import deepcopy
from pathlib import Path

from opendbc.car.landrover.firmware_bundle import ASSET_NAMES, verify_bundle, bundle_manifest
from opendbc.car.landrover.values import CAR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR, USB_LOCK, blocked, boot_id, lease, sync_dir, write_json
from openpilot.selfdrive.car.landrover.fpga.programmer import BOARD_PROFILES, Programmer, device_descriptor, devices, usb_present, validate_profile
from openpilot.selfdrive.car.landrover.fpga.vehicle import LiveGuard
from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress, number
from openpilot.selfdrive.car.landrover.fpga.releases import DEFAULT_RELEASE_ID, RELEASES, get_release, selected_release

# User-approved hash-only integrity policy. Never trust only the adjacent manifest.
# The default remains explicit; selecting the restore image never trusts a neighboring manifest.
TRUSTED_IMAGE_SHA256 = get_release().image_sha256
EXPECTED_RELEASE = get_release().expected_manifest
OPERATIONS = ('preflight', 'program', 'verify', 'reboot')


def defender_selected(params) -> bool:
  selection = params.get('CarPlatformBundle')
  if selection is not None and (not isinstance(selection, dict) or selection.get('platform') != CAR.LANDROVER_DEFENDER_2023):
    return False
  platform = selection.get('platform') if isinstance(selection, dict) else None
  identified = False
  try:
    previous = params.get('CarParamsPersistent')
    if previous:
      from opendbc.car.structs import car
      with car.CarParams.from_bytes(previous) as cp:
        if cp.carFingerprint and cp.carFingerprint not in ('MOCK', CAR.LANDROVER_DEFENDER_2023):
          return False
        identified = cp.carFingerprint == CAR.LANDROVER_DEFENDER_2023
  except Exception:
    # Corrupt persistent parameters must disable maintenance, not crash settings.
    return False
  return platform == CAR.LANDROVER_DEFENDER_2023 or identified


def load_release(directory=None, trusted=None, profiles=None, *, release_id=DEFAULT_RELEASE_ID):
  release = get_release(release_id)
  directory = release.directory if directory is None else directory
  fingerprint = TRUSTED_IMAGE_SHA256 if release_id == DEFAULT_RELEASE_ID else release.image_sha256
  assets = verify_bundle(directory, fingerprint if trusted is None else trusted)
  manifest = bundle_manifest(assets)
  expected = EXPECTED_RELEASE if release_id == DEFAULT_RELEASE_ID else release.expected_manifest
  if any(type(manifest.get(key)) is not type(value) or manifest[key] != value for key, value in expected.items()):
    raise ValueError('FPGA manifest does not match the host-pinned release metadata')
  profile = (BOARD_PROFILES if profiles is None else profiles).get(manifest['programmer_profile'])
  if profile is None:
    raise ValueError('No configured FPGA board/programmer profile is installed')
  validate_profile(profile, manifest)
  return assets, manifest, profile


def programming_configured(release_id=DEFAULT_RELEASE_ID):
  release = get_release(release_id)
  fingerprint = TRUSTED_IMAGE_SHA256 if release_id == DEFAULT_RELEASE_ID else release.image_sha256
  return bool(fingerprint and BOARD_PROFILES) and all((release.directory / name).is_file() for name in ASSET_NAMES)


def readiness(params) -> str:
  if not defender_selected(params):
    return 'Select Land Rover Defender before FPGA maintenance.'
  try:
    release = selected_release(params)
  except ValueError:
    return 'Select a supported FPGA firmware file.'
  if not all((release.directory / name).is_file() for name in ASSET_NAMES):
    return 'The matching direct-JTAG BIN and manifest are required.'
  if TRUSTED_IMAGE_SHA256 is None:
    return 'The expected FPGA image SHA-256 must be configured.'
  if not BOARD_PROFILES:
    return 'The bundled C3 JTAG programmer, helper and board configuration are required.'
  return 'Start update while Offroad to check the files and USB device. Vehicle CAN reception is not required.'


def kernel_usb_evidence(started):
  """Best-effort bounded local evidence, after the tool has already stopped."""
  try:
    result = subprocess.run(['dmesg', '-s', '65536'], capture_output=True, text=True, errors='replace', timeout=2.)
  except (OSError, subprocess.TimeoutExpired):
    return {'available': False}
  if result.returncode:
    return {'available': False, 'returncode': result.returncode}
  lines = []
  for line in result.stdout[-65536:].splitlines():
    timestamp = re.match(r'\[\s*([0-9]+(?:\.[0-9]+)?)\]', line)
    if timestamp and float(timestamp[1]) >= started - 1 and re.search(r'usb|ftdi|xhci', line, re.I):
      lines.append(re.sub(r'(serialnumber[=: ]+).*', r'\1[redacted]', line, flags=re.I)[:256])
  return {'available': True, 'lines': lines[-16:]}


class Job:
  def __init__(self, params, directory: Path = STATE_DIR, usb_lock: Path = USB_LOCK,
               loader=None, inventory=devices, guard_factory=LiveGuard, programmer_factory=Programmer, *, release_id=DEFAULT_RELEASE_ID):
    self.params, self.directory, self.usb_lock = params, directory, usb_lock
    self.release_id = get_release(release_id).id
    self.loader = loader if loader is not None else lambda: load_release(release_id=self.release_id)
    self.inventory, self.guard_factory, self.programmer_factory = inventory, guard_factory, programmer_factory
    self.cancelled = False
    self.started = time.monotonic()
    self.meta = {'files_verified': False, 'maintenance_verified': False}
    self.progress_at = 0.
    self.progress_stage = None
    self.phase = None
    self.current_substage = None
    self.phase_at = self.started
    self.trace = deque(maxlen=32)
    self.job_boot_id = boot_id()
    self._programmer = None
    self.overall = None

  def report(self, phase, **fields):
    now = time.monotonic()
    if self._programmer is not None and hasattr(self._programmer, 'session_stats'):
      self.meta.update(self._programmer.session_stats())
    if self._programmer is not None and hasattr(self._programmer, 'result_stats'):
      self.meta.update(self._programmer.result_stats())
    if self.overall is not None:
      self.meta['progress'] = self.overall.snapshot()
    if phase != self.phase:
      self.phase, self.phase_at = phase, now
      self.current_substage = None
      self.trace.append({'phase': phase, 'elapsed': now - self.started})
    if 'substage' in fields:
      self.current_substage = fields['substage']
    value = {'phase': phase, 'operation': getattr(self, 'operation', None), 'pid': os.getpid(), 'elapsed': now - self.started,
             'reported_at': time.time(),
             'phase_elapsed': now - self.phase_at, 'boot_id': self.job_boot_id, 'stages': list(self.trace),
             'recovery_required': blocked(self.directory), 'updated_at': now, 'started_at': self.started, **self.meta, **fields}
    write_json(self.directory / 'status.json', value)
    if phase in ('awaiting_onroad', 'complete', 'failed', 'recovery_required'):
      # A bounded local receipt survives UI restarts; every retry also gets a fresh status.
      write_json(self.directory / 'last-result.json', value)
    cloudlog.info('Defender FPGA: ' + json.dumps(value, sort_keys=True))

  def progress_callback(self, phase, scope):
    token = self.overall.begin(scope)
    def receive(stage, percent):
      if not self.overall.feed(token, stage, percent):
        # A legacy/non-reuse tool may load a helper inside this call. Keep its
        # actual failure stage without resetting or advancing the overall bar.
        if token == self.overall.scope and stage == 'loading_helper' and number(percent) and 0 <= percent <= 100:
          self.current_substage = stage
        return
      if scope == 'program' and stage == 'tool_verify':
        self.meta['tool_verify_result'] = 'running'
      now = time.monotonic()
      if stage != self.progress_stage or now - self.progress_at >= .5:
        self.progress_stage, self.progress_at = stage, now
        self.report(phase, substage=stage, percent=percent)
    return token, receive

  def run(self, operation: str, port: str | None = None, device_token: str | None = None):
    if operation not in OPERATIONS:
      raise ValueError('Unsupported FPGA operation')
    self.operation = operation
    self.started = time.monotonic()
    self.overall = JobProgress(operation)
    self.meta = {'files_verified': False, 'maintenance_verified': False, 'local_update_complete': False, 'release_id': self.release_id,
                 'write_result': 'not_requested' if operation != 'program' else 'pending',
                 'tool_verify_result': 'not_requested' if operation != 'program' else 'pending',
                 'readback_result': 'not_requested' if operation not in ('program', 'verify') else 'pending',
                 'reboot_result': 'not_requested' if operation == 'preflight' else 'pending'}
    self._programmer = None
    self.phase = self.current_substage = None
    self.trace.clear()
    self.phase_at = self.started
    self.progress_stage = None
    self.progress_at = 0.
    self.directory.mkdir(parents=True, exist_ok=True)
    with lease(self.directory / 'job.lock'):
      try:
        self._run(operation, port, device_token)
        self.overall.finish()
        self.meta['local_update_complete'] = True
        self.report('ready' if operation == 'preflight' else 'awaiting_onroad',
                    note=('Files and current maintenance conditions passed. Start update rechecks both before writing.'
                          if operation == 'preflight' else
                          'Firmware write/verification and reboot finished. Switch to onroad to confirm firmware reception.'))
      except Exception as error:
        self.overall.fail()
        self.meta['local_update_complete'] = False
        self.meta['failed_step'] = self.overall.snapshot()['stage']
        if self.current_substage == 'tool_verify' and self.meta['write_result'] == 'running':
          self.meta['write_result'] = 'unverified'
        for key in ('write_result', 'tool_verify_result', 'readback_result', 'reboot_result'):
          if self.meta[key] == 'running':
            self.meta[key] = 'failed'
        usb_evidence = getattr(error, 'usb_evidence', None)
        self.report('recovery_required' if blocked(self.directory) else 'failed', error=str(error)[:6144], operation=operation,
                    failed_phase=self.phase, failed_substage=self.current_substage,
                    usb_evidence=usb_evidence,
                    usb_kernel=kernel_usb_evidence(self.started) if usb_evidence is not None else None)
        raise
      finally:
        if self._programmer is not None and hasattr(self._programmer, 'invalidate_helper'):
          self._programmer.invalidate_helper()

  def check_guard(self, guard):
    if self.cancelled:
      raise RuntimeError('FPGA maintenance interrupted; reprogram from the beginning if writing started')
    try:
      guard.check()
    except RuntimeError:
      self.meta['maintenance_verified'] = False
      raise
    else:
      self.meta['maintenance_verified'] = True
    finally:
      evidence = getattr(guard, 'last_evidence', None)
      if evidence is not None:
        self.meta['maintenance_evidence'] = evidence

  def observe_panda(self, guard, phase):
    """Bounded before/after evidence, without configuring/resetting the Panda."""
    try:
      observe = getattr(guard, 'observe_panda', None)
      value = observe() if observe is not None else {'available': False}
    except (OSError, RuntimeError, ValueError, TypeError, AttributeError):
      value = {'available': False, 'error': 'Panda observation unavailable'}
    self.meta.setdefault('panda_update_diagnostics', {})[phase] = deepcopy(value)

  def wait_for_idle(self, guard):
    deadline = time.monotonic() + 4.
    while True:
      try:
        self.check_guard(guard)
        return
      except RuntimeError:
        if self.cancelled or time.monotonic() >= deadline:
          raise
        time.sleep(.05)

  def _run(self, operation, port, device_token):
    if not defender_selected(self.params):
      raise ValueError('FPGA maintenance is limited to the selected Defender')
    self.report('preflight', operation=operation, substage='maintenance')
    guard = self.guard_factory(self.params)
    self.wait_for_idle(guard)
    self.report('preflight', substage='files')
    assets, manifest, profile = self.loader()
    digest = hashlib.sha256(assets[0]).hexdigest()
    self.meta.update({'helper_file': profile.bridge.name, 'helper_sha256': profile.bridge_sha256,
                 'manifest_sha256': digest, 'firmware_version': manifest['firmware_version'], 'build_id': manifest['build_id'],
                 'files_verified': True, 'maintenance_verified': False})
    present = self.inventory()
    if not present:
      if usb_present():
        raise ValueError('FPGA USB detected, but its identity cannot be read. Check permissions and the data cable, then retry.')
      raise ValueError('FPGA USB is not connected. Connect the data cable to USB2 and retry.')
    selected = [d for d in present if d.port == port]
    if operation != 'preflight':
      if len(selected) != 1:
        raise ValueError('Select exactly one present FPGA USB device and retry.')
      if selected[0].token != device_token:
        raise ValueError('Selected FPGA USB changed. Reselect the device and retry.')
      self.meta['device_identity'] = selected[0].identity
      self.meta['usb_descriptor'] = device_descriptor(selected[0])
    self.report('preflight', substage='maintenance')
    def check():
      self.check_guard(guard)
    self.wait_for_idle(guard)
    if operation == 'preflight':
      self.meta['devices'] = len(present)
      self.overall.prepare_done()
      self.report('ready', operation=operation, devices=len(present),
                  note='Files and current maintenance conditions passed. Start update rechecks both before writing.')
      return
    if operation == 'reboot':
      # report(preflight) above intentionally does not supply boot authorization:
      # use the durable maintenance marker written after successful readback.
      marker_path = self.directory / 'maintenance.json'
      with marker_path.open('rb') as f:
        marker = json.loads(f.read(32769))
      if not isinstance(marker, dict):
        raise ValueError('Invalid verified FPGA recovery marker')
      if marker.get('manifest_sha256') != digest or marker.get('verified') is not True or marker.get('device_identity') != selected[0].identity:
        raise ValueError('Only the verified release/device can be rebooted by this operation')
    self.meta['image_verified'] = operation == 'reboot'
    marker = {'manifest_sha256': digest, 'port': port, 'device_identity': selected[0].identity,
              'verified': operation == 'reboot'}
    write_json(self.directory / 'maintenance.json', marker)
    # Hold the already-Offroad device only after files and idle checks passed.
    # Success/failure never automatically returns the device Onroad.
    check()
    self.params.put_bool('OffroadMode', True, block=True)
    self.meta['offroad_hold'] = True
    self.report('waiting_for_usb', operation=operation)
    with lease(self.usb_lock):
      check()
      with tempfile.TemporaryDirectory(prefix='.jtag-', dir=self.directory) as temporary:
        work = Path(temporary)
        image = work / 'defender.bin'
        image.write_bytes(assets[1])
        # Freeze the hash-verified tool/helper too: a branch update must not
        # replace the executable or bridge between preflight and programming.
        for original, name, expected, limit in ((profile.tool, 'programmer', profile.tool_sha256, 64 * 1024 * 1024),
                                                (profile.bridge, 'bridge.bit', profile.bridge_sha256, 4 * 1024 * 1024)):
          with original.open('rb') as f:
            data = f.read(limit + 1)
          if not data or len(data) > limit or hashlib.sha256(data).hexdigest() != expected:
            raise ValueError('FPGA programmer/helper changed after preflight')
          cached = work / name
          cached.write_bytes(data)
          cached.chmod(0o500)
        profile = replace(profile, tool=work / 'programmer', bridge=work / 'bridge.bit')
        programmer = self._programmer = self.programmer_factory(profile, selected[0], check)
        self.overall.prepare_done()
        self.observe_panda(guard, 'before_helper')
        token, programmer.progress = self.progress_callback('probing', 'probe')
        self.report('probing', operation=operation)
        programmer.probe(work)
        self.observe_panda(guard, 'after_helper')
        self.overall.end(token)
        if operation in ('program', 'verify'):
          if operation == 'program':
            self.meta.update(write_result='running', tool_verify_result='pending')
            token, programmer.progress = self.progress_callback('programming', 'program')
            self.report('programming', operation=operation)
            programmer.program(image)
            self.overall.end(token)
            self.meta.update(write_result='passed', tool_verify_result='passed')
          self.meta.update(readback_result='running', expected_readback_bytes=len(assets[1]))
          token, programmer.progress = self.progress_callback('verifying', 'readback')
          self.report('verifying', operation=operation)
          count = programmer.verify(assets[1], work)
          if type(count) is not int or count != len(assets[1]):
            raise ValueError('FPGA independent readback did not confirm the complete image length')
          self.overall.end(token)
          self.meta['readback_result'] = 'passed'
          if type(count) is int:
            self.meta['readback_bytes'] = count
          check()
          write_json(self.directory / 'maintenance.json', marker | {'verified': True})
          self.meta['image_verified'] = True
          self.report('verified_reboot_required', operation=operation)
        token, _ = self.progress_callback('rebooting', 'reboot')
        self.meta['reboot_result'] = 'running'
        self.report('rebooting', operation=operation)
        after = time.monotonic()
        programmer.progress = None
        programmer.reboot()
        self.observe_panda(guard, 'after_reboot')
        self.overall.end(token)
        self.meta['reboot_result'] = 'passed'
        # Do not change Panda power saving or safety settings to receive CAN
        # offroad. Readback and reboot have finished; confirm identity only
        # after the user explicitly returns to normal onroad operation.
        self.meta.update(image_verified=True, boot_verified=False, diagnostic_bus=profile.diagnostic_bus,
                         rebooted_at=after)
        pending = {**self.meta, 'operation': operation, 'boot_id': self.job_boot_id, 'started_at': self.started}
        write_json(self.directory / 'pending-boot.json', pending)
        (self.directory / 'maintenance.json').unlink()
        sync_dir(self.directory)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('operation', choices=OPERATIONS)
  parser.add_argument('--port')
  parser.add_argument('--device-token')
  parser.add_argument('--release', choices=tuple(RELEASES), default=DEFAULT_RELEASE_ID)
  args = parser.parse_args()
  from openpilot.common.hardware import HARDWARE, PC
  if PC or HARDWARE.get_device_type() != 'tici':
    raise RuntimeError('FPGA programming is enabled only on the C3 TICI target')
  job = Job(Params(), release_id=args.release)
  def stop(signum, frame):
    job.cancelled = True
  signal.signal(signal.SIGINT, stop)
  signal.signal(signal.SIGTERM, stop)
  job.run(args.operation, args.port, args.device_token)


if __name__ == '__main__':
  main()
