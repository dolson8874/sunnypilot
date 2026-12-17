"""Finish a verified JTAG receipt from fresh onroad identity observations only.

No USB, Panda configuration, vehicle commands or automatic programming.
The caller supplies the existing observer's two-record consistent observation.
"""
import json
import math

from openpilot.selfdrive.car.landrover.fpga.maintenance import blocked, lease, read_status, sync_dir, write_json
from openpilot.selfdrive.car.landrover.fpga.update_policy import FRESH_SECONDS, parse_identity

PENDING_PHASES = ('awaiting_onroad', 'boot_unconfirmed', 'boot_mismatch')


def confirm_pending(directory, manifest_hash, bus, boot, now, onroad_since, observation=None):
  if (not manifest_hash or type(bus) is not int or bus not in range(4)
      or not all(type(v) in (int, float) and math.isfinite(v) and 0 <= v <= now for v in (now, onroad_since))):
    return
  # Never settle an older attempt while a new writer owns the job or a
  # maintenance/recovery latch remains. Keep the same lock inode as the writer.
  with lease(directory / 'job.lock'):
    if blocked(directory):
      return
    try:
      with (directory / 'pending-boot.json').open('rb') as f:
        raw = f.read(32769)
      if len(raw) > 32768:
        return
      pending = json.loads(raw)
    except (OSError, ValueError):
      return
    status = read_status(directory)
    if (not isinstance(pending, dict) or pending.get('image_verified') is not True
        or pending.get('manifest_sha256') != manifest_hash or type(pending.get('diagnostic_bus')) is not int
        or pending['diagnostic_bus'] != bus or status.get('started_at') != pending.get('started_at')
        or status.get('phase') not in PENDING_PHASES):
      return
    try:
      expected = parse_identity([*(int(v) for v in pending['firmware_version'].split('.')), pending['build_id']])
    except (KeyError, ValueError, TypeError, AttributeError):
      return
    after = pending.get('rebooted_at')
    started = pending.get('started_at')
    if (expected is None or type(after) not in (int, float) or not math.isfinite(after) or after < 0
        or type(started) not in (int, float) or not math.isfinite(started) or not 0 <= started <= after
        or not isinstance(pending.get('boot_id'), str) or not pending['boot_id']
        or (pending.get('boot_id') == boot and onroad_since <= after)):
      return
    if observation is None:
      if now - onroad_since < 10. or status['phase'] == 'boot_unconfirmed':
        return
      phase, note = 'boot_unconfirmed', 'No fresh FPGA identity received. Check the board/CAN connection; retry confirmation on the next onroad transition.'
      extra = {}
    else:
      identity, stamp = observation
      if (type(stamp) not in (int, float) or not math.isfinite(stamp)
          or not onroad_since <= stamp <= now or now - stamp >= FRESH_SECONDS):
        return
      matches = identity == expected
      phase = 'complete' if matches else 'boot_mismatch'
      note = ('FPGA firmware identity confirmed onroad.' if matches else
              'FPGA firmware identity does not match the verified release. Check the board and retry from the Land Rover menu while offroad.')
      extra = {'boot_verified': matches, 'verified_identity_at': stamp,
               'observed_identity': [identity.major, identity.minor, identity.patch, identity.build_id]}
    value = {**status, **extra, 'phase': phase, 'note': note, 'boot_id': boot, 'updated_at': now,
             'observation_after': onroad_since, 'recovery_required': False}
    write_json(directory / 'status.json', value)
    write_json(directory / 'last-result.json', value)
    if phase == 'complete':
      (directory / 'pending-boot.json').unlink()
      sync_dir(directory)
