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
from pathlib import Path

from opendbc.car.landrover.firmware_bundle import ASSET_NAMES, BUNDLE_DIR, verify_bundle, bundle_manifest
from opendbc.car.landrover.values import CAR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR, USB_LOCK, blocked, boot_id, lease, sync_dir, write_json
from openpilot.selfdrive.car.landrover.fpga.programmer import BOARD_PROFILES, Programmer, device_descriptor, devices, usb_present, validate_profile
from openpilot.selfdrive.car.landrover.fpga.vehicle import LiveGuard, MAINTENANCE_MODES

# User-approved hash-only integrity policy. Never trust only the adjacent manifest.
# Values are from the shared 2.0.0/build2 delivery; hardware validation remains pending.
TRUSTED_IMAGE_SHA256 = 'ddbd005e4d6b08360d9a99b6dc00e8ea9dfd916d3d563b8592351a46a7f1aa7f'
EXPECTED_RELEASE = {
  'firmware_version': '2.0.0', 'build_id': 2, 'image_bytes': 1541500,
  'source_commit': 'ea80eb7557b6ea5ff08c25244b998d211eaacf6f',
  'fpga_part': 'xa7s50csga324-1Q', 'write_region': [0, 0x180000],
  'board_model': 'flexrayGateway', 'board_revision': None,
}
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


def load_release(directory=BUNDLE_DIR, trusted=None, profiles=None):
  assets = verify_bundle(directory, TRUSTED_IMAGE_SHA256 if trusted is None else trusted)
  manifest = bundle_manifest(assets)
  if any(manifest.get(key) != value for key, value in EXPECTED_RELEASE.items()):
    raise ValueError('FPGA manifest does not match the host-pinned release metadata')
  profile = (BOARD_PROFILES if profiles is None else profiles).get(manifest['programmer_profile'])
  if profile is None:
    raise ValueError('No configured FPGA board/programmer profile is installed')
  validate_profile(profile, manifest)
  return assets, manifest, profile


def programming_configured():
  return TRUSTED_IMAGE_SHA256 is not None and bool(BOARD_PROFILES) and all((BUNDLE_DIR / name).is_file() for name in ASSET_NAMES)


def readiness(params) -> str:
  if not defender_selected(params):
    return 'Select Land Rover Defender before FPGA maintenance.'
  if not all((BUNDLE_DIR / name).is_file() for name in ASSET_NAMES):
    return 'The matching direct-JTAG BIN and manifest are required.'
  if TRUSTED_IMAGE_SHA256 is None:
    return 'The expected FPGA image SHA-256 must be configured.'
  if not BOARD_PROFILES:
    return 'The bundled C3 JTAG programmer, helper and board configuration are required.'
  return 'Start update to confirm the vehicle connection and check the files, device and maintenance conditions.'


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
               loader=load_release, inventory=devices, guard_factory=LiveGuard, programmer_factory=Programmer):
    self.params, self.directory, self.usb_lock = params, directory, usb_lock
    self.loader, self.inventory, self.guard_factory, self.programmer_factory = loader, inventory, guard_factory, programmer_factory
    self.cancelled = False
    self.started = time.monotonic()
    self.meta = {}
    self.progress_at = 0.
    self.progress_stage = None
    self.phase = None
    self.current_substage = None
    self.phase_at = self.started
    self.trace = deque(maxlen=32)
    self.job_boot_id = boot_id()

  def report(self, phase, **fields):
    now = time.monotonic()
    if phase != self.phase:
      self.phase, self.phase_at = phase, now
      self.current_substage = None
      self.trace.append({'phase': phase, 'elapsed': now - self.started})
    if 'substage' in fields:
      self.current_substage = fields['substage']
    value = {'phase': phase, 'operation': getattr(self, 'operation', None), 'pid': os.getpid(), 'elapsed': now - self.started,
             'maintenance_mode': getattr(self, 'mode', 'vehicle'),
             'reported_at': time.time(),
             'phase_elapsed': now - self.phase_at, 'boot_id': self.job_boot_id, 'stages': list(self.trace),
             'recovery_required': blocked(self.directory), 'updated_at': now, 'started_at': self.started, **self.meta, **fields}
    write_json(self.directory / 'status.json', value)
    if phase in ('awaiting_onroad', 'complete', 'failed', 'recovery_required'):
      # A bounded local receipt survives UI restarts; every retry also gets a fresh status.
      write_json(self.directory / 'last-result.json', value)
    cloudlog.info('Defender FPGA: ' + json.dumps(value, sort_keys=True))

  def progress(self, phase, stage, percent):
    now = time.monotonic()
    if stage != self.progress_stage or now - self.progress_at >= .5:
      self.progress_stage, self.progress_at = stage, now
      self.report(phase, substage=stage, percent=percent)

  def run(self, operation: str, port: str | None = None, device_token: str | None = None,
          mode: str = 'vehicle', vehicle_disconnected: bool = False):
    if operation not in OPERATIONS:
      raise ValueError('Unsupported FPGA operation')
    if mode not in MAINTENANCE_MODES:
      raise ValueError('Unsupported FPGA maintenance mode')
    if mode == 'usb' and vehicle_disconnected is not True:
      raise ValueError('Confirm that all vehicle CAN/FlexRay cables are disconnected before USB-only maintenance')
    self.mode = mode
    self.operation = operation
    self.directory.mkdir(parents=True, exist_ok=True)
    with lease(self.directory / 'job.lock'):
      try:
        self._run(operation, port, device_token)
      except Exception as error:
        usb_evidence = getattr(error, 'usb_evidence', None)
        self.report('recovery_required' if blocked(self.directory) else 'failed', error=str(error)[:6144], operation=operation,
                    failed_phase=self.phase, failed_substage=self.current_substage,
                    usb_evidence=usb_evidence,
                    usb_kernel=kernel_usb_evidence(self.started) if usb_evidence is not None else None)
        raise

  def _run(self, operation, port, device_token):
    if not defender_selected(self.params):
      raise ValueError('FPGA maintenance is limited to the selected Defender')
    self.report('preflight', operation=operation, substage='files')
    assets, manifest, profile = self.loader()
    digest = hashlib.sha256(assets[0]).hexdigest()
    self.meta = {'manifest_sha256': digest, 'firmware_version': manifest['firmware_version'], 'build_id': manifest['build_id'],
                 'files_verified': True, 'maintenance_verified': False}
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
    guard = (self.guard_factory(self.params, profile.diagnostic_bus, 'usb') if self.mode == 'usb' else
             self.guard_factory(self.params, profile.diagnostic_bus))
    def check():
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
    # Wait only for fresh evidence, never infer Park from a cached CarState.
    deadline = time.monotonic() + 4.
    while True:
      try:
        check()
        break
      except RuntimeError:
        if self.cancelled or time.monotonic() >= deadline:
          raise
        time.sleep(.05)
    self.meta['maintenance_verified'] = True
    if operation == 'preflight':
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
              'verified': operation == 'reboot', 'maintenance_mode': self.mode}
    write_json(self.directory / 'maintenance.json', marker)
    if self.mode == 'usb':
      # Hold an already-Offroad device only after explicit USB confirmation
      # and fresh idle/control checks. Never change Panda configuration.
      # Keep the hold after success or failure; returning onroad is manual.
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
        programmer = self.programmer_factory(profile, selected[0], check)
        self.report('probing', operation=operation)
        programmer.probe(work)
        if operation in ('program', 'verify'):
          if operation == 'program':
            self.report('programming', operation=operation)
            programmer.progress = lambda stage, percent: self.progress('programming', stage, percent)
            programmer.program(image)
          self.report('verifying', operation=operation)
          programmer.progress = lambda stage, percent: self.progress('verifying', stage, percent)
          programmer.verify(assets[1], work)
          check()
          write_json(self.directory / 'maintenance.json', marker | {'verified': True})
          self.meta['image_verified'] = True
          self.report('verified_reboot_required', operation=operation)
        self.report('rebooting', operation=operation)
        after = time.monotonic()
        programmer.progress = None
        programmer.reboot()
        # Do not change Panda power saving or safety settings to receive CAN
        # offroad. Readback and reboot have finished; confirm identity only
        # after the user explicitly returns to normal onroad operation.
        self.meta.update(image_verified=True, boot_verified=False, diagnostic_bus=profile.diagnostic_bus,
                         rebooted_at=after)
        pending = {**self.meta, 'operation': operation, 'maintenance_mode': self.mode,
                   'boot_id': self.job_boot_id, 'started_at': self.started}
        write_json(self.directory / 'pending-boot.json', pending)
        self.report('awaiting_onroad', note='Firmware write/verification and reboot finished. Switch to onroad to confirm firmware reception.')
        (self.directory / 'maintenance.json').unlink()
        sync_dir(self.directory)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('operation', choices=OPERATIONS)
  parser.add_argument('--port')
  parser.add_argument('--device-token')
  parser.add_argument('--maintenance-mode', choices=MAINTENANCE_MODES, default='vehicle')
  parser.add_argument('--vehicle-disconnected', action='store_true')
  args = parser.parse_args()
  from openpilot.common.hardware import HARDWARE, PC
  if PC or HARDWARE.get_device_type() != 'tici':
    raise RuntimeError('FPGA programming is enabled only on the C3 TICI target')
  job = Job(Params())
  def stop(signum, frame):
    job.cancelled = True
  signal.signal(signal.SIGINT, stop)
  signal.signal(signal.SIGTERM, stop)
  job.run(args.operation, args.port, args.device_token, args.maintenance_mode, args.vehicle_disconnected)


if __name__ == '__main__':
  main()
