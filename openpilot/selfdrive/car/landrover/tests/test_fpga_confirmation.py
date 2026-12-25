"""Deferred onroad confirmation; no USB, Panda mutations or vehicle writes."""
import hashlib
import json

import pytest

from openpilot.selfdrive.car.landrover.fpga import confirmation as c, maintenance as m
from openpilot.selfdrive.car.landrover.tests.test_fpga_update import job_setup  # noqa: F401
from openpilot.selfdrive.car.landrover.fpga.programmer import Device
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity

BOOT = 'test-boot'
TARGET = FirmwareIdentity(2, 0, 0, 2)


def pending(tmp_path, **fields):
  value = {'manifest_sha256': 'hash', 'image_verified': True, 'boot_verified': False, 'diagnostic_bus': 1,
           'firmware_version': '2.0.0', 'build_id': 2, 'boot_id': BOOT, 'rebooted_at': 10., 'started_at': 5., **fields}
  m.write_json(tmp_path / 'pending-boot.json', value)
  m.write_json(tmp_path / 'status.json', value | {'phase': 'awaiting_onroad', 'updated_at': 10.})


def confirm(tmp_path, observation=(TARGET, 21.), **args):
  c.confirm_pending(tmp_path, **({'manifest_hash': 'hash', 'bus': 1, 'boot': BOOT, 'now': 22.,
                               'onroad_since': 20., 'observation': observation} | args))


def test_fresh_consistent_onroad_observation_finishes_receipt(tmp_path):
  pending(tmp_path)
  confirm(tmp_path)
  status = json.loads((tmp_path / 'status.json').read_text())
  assert status['phase'] == 'complete' and status['image_verified'] and status['boot_verified']
  assert status['verified_identity_at'] == 21. and status['observed_identity'] == [2, 0, 0, 2]
  assert not (tmp_path / 'pending-boot.json').exists() and not m.blocked(tmp_path)


@pytest.mark.parametrize('observation', [(TARGET, 19.), (TARGET, 23.), (TARGET, 18.), (TARGET, float('nan'))])
def test_cached_old_future_and_invalid_times_never_finish(tmp_path, observation):
  pending(tmp_path)
  confirm(tmp_path, observation)
  assert json.loads((tmp_path / 'status.json').read_text())['phase'] == 'awaiting_onroad'


@pytest.mark.parametrize('args', [{'bus': 2}, {'bus': True}, {'manifest_hash': 'other'}, {'onroad_since': 9.}])
def test_wrong_context_and_pre_reboot_onroad_are_rejected(tmp_path, args):
  pending(tmp_path)
  confirm(tmp_path, **args)
  assert (tmp_path / 'pending-boot.json').exists()
  assert json.loads((tmp_path / 'status.json').read_text())['phase'] == 'awaiting_onroad'


def test_missing_identity_and_mismatch_remain_retryable_without_programming(tmp_path):
  pending(tmp_path)
  confirm(tmp_path, None)
  assert json.loads((tmp_path / 'status.json').read_text())['phase'] == 'awaiting_onroad'
  confirm(tmp_path, None, now=30.)
  assert json.loads((tmp_path / 'status.json').read_text())['phase'] == 'boot_unconfirmed'
  confirm(tmp_path, (FirmwareIdentity(1, 1, 0, 6), 41.), now=42., onroad_since=40.)
  status = json.loads((tmp_path / 'status.json').read_text())
  assert status['phase'] == 'boot_mismatch' and not status['boot_verified']
  assert (tmp_path / 'pending-boot.json').exists()
  confirm(tmp_path, (TARGET, 61.), now=62., onroad_since=60.)
  assert json.loads((tmp_path / 'status.json').read_text())['phase'] == 'complete'


def test_new_job_and_unverified_recovery_cannot_be_cleared(tmp_path):
  pending(tmp_path)
  with m.lease(tmp_path / 'job.lock'), pytest.raises(BlockingIOError):
    confirm(tmp_path)
  m.write_json(tmp_path / 'maintenance.json', {'verified': False})
  confirm(tmp_path)
  assert m.blocked(tmp_path) and (tmp_path / 'pending-boot.json').exists()
  (tmp_path / 'maintenance.json').unlink()
  m.write_json(tmp_path / 'status.json', {'phase': 'failed', 'started_at': 25.})
  confirm(tmp_path)
  assert json.loads((tmp_path / 'status.json').read_text())['phase'] == 'failed'


def test_pending_confirmation_can_survive_comma_restart(tmp_path):
  pending(tmp_path, rebooted_at=5000.)
  assert m.read_status(tmp_path)['phase'] == 'awaiting_onroad'
  confirm(tmp_path, boot='new-boot')
  assert json.loads((tmp_path / 'status.json').read_text())['phase'] == 'complete'


@pytest.mark.parametrize('recovery', [False, True])
def test_build1_receipt_cannot_complete_build2_or_clear_recovery(tmp_path, recovery):
  pending(tmp_path, build_id=1, manifest_sha256='build1-manifest')
  if recovery:
    m.write_json(tmp_path / 'maintenance.json', {'verified': False})
  before = {p.name: p.read_bytes() for p in tmp_path.glob('*.json')}
  confirm(tmp_path, manifest_hash='build2-manifest')
  assert {p.name: p.read_bytes() for p in tmp_path.glob('*.json')} == before
  assert m.blocked(tmp_path) == recovery


@pytest.mark.parametrize('old_build', [0, 1, 2, 3, 4, 5])
@pytest.mark.parametrize('recovery', [False, True])
def test_predecessor_receipt_cannot_complete_current_build6_or_clear_recovery(tmp_path, old_build, recovery):
  from openpilot.selfdrive.car.landrover.fpga.worker import load_release
  assets, release, _ = load_release()
  current_hash = hashlib.sha256(assets[0]).hexdigest()
  identity = FirmwareIdentity(*(int(v) for v in release['firmware_version'].split('.')), release['build_id'])
  assert identity == FirmwareIdentity(2, 0, 0, 6)
  pending(tmp_path, build_id=old_build, manifest_sha256=f'old-build{old_build}-manifest')
  if recovery:
    m.write_json(tmp_path / 'maintenance.json', {'verified': False})
  before = {p.name: p.read_bytes() for p in tmp_path.glob('*.json')}
  confirm(tmp_path, (identity, 21.), manifest_hash=current_hash)
  assert {p.name: p.read_bytes() for p in tmp_path.glob('*.json')} == before
  assert m.blocked(tmp_path) == recovery


def test_current_build6_requires_fresh_matching_identity_not_usb_or_previous_build(tmp_path):
  from openpilot.selfdrive.car.landrover.fpga.worker import load_release
  assets, release, _ = load_release()
  digest = hashlib.sha256(assets[0]).hexdigest()
  identity = FirmwareIdentity(*(int(v) for v in release['firmware_version'].split('.')), release['build_id'])
  pending(tmp_path, build_id=release['build_id'], manifest_sha256=digest)
  confirm(tmp_path, None, manifest_hash=digest)
  assert m.read_status(tmp_path)['phase'] == 'awaiting_onroad'
  confirm(tmp_path, (FirmwareIdentity(2, 0, 0, 2), 21.), manifest_hash=digest)
  assert m.read_status(tmp_path)['phase'] == 'boot_mismatch'
  assert not m.read_status(tmp_path)['boot_verified']
  confirm(tmp_path, (identity, 24.), manifest_hash=digest, now=25.)
  status = m.read_status(tmp_path)
  assert status['phase'] == 'complete' and status['boot_verified']
  assert status['observed_identity'] == [2, 0, 0, 6]


def test_program_flow_does_not_wait_for_offroad_can_or_modify_panda(job_setup):  # noqa: F811 - imported shared pytest fixture
  factory, events, meta, assets, _ = job_setup
  job = factory()
  job.run('program', '1-2', Device('1-2', 'test', 1, 3).token)
  status = m.read_status(job.directory)
  assert status['phase'] == 'awaiting_onroad'
  assert [v for v in events if v != 'guard'] == ['probe', 'program', 'verify', 'reboot']
  assert not m.blocked(job.directory)
  # Complete from a subsequent onroad observation, independently of USB.
  stamp = status['rebooted_at']
  expected = FirmwareIdentity(*(int(v) for v in meta['firmware_version'].split('.')), meta['build_id'])
  c.confirm_pending(job.directory, hashlib.sha256(assets[0]).hexdigest(), 1, status['boot_id'], stamp + 4., stamp + 2.,
                    (expected, stamp + 3.))
  assert m.read_status(job.directory)['phase'] == 'complete'


def test_offroad_preparation_failure_does_not_claim_files_were_checked(job_setup):  # noqa: F811 - imported shared pytest fixture
  factory, events, *_ = job_setup
  job = factory()
  class BadGuard:
    last_evidence = {'voltage_mV': 154, 'power_source': 'peripheralState.voltage'}
    def check(self):
      # Stop immediately in this fixture; real transient evidence has a bounded wait.
      raise ValueError('Capture process state is unconfirmed')
  job.guard_factory = lambda *args: BadGuard()
  with pytest.raises(ValueError, match='unconfirmed'):
    job.run('preflight')
  status = m.read_status(job.directory)
  assert not status['files_verified'] and not status['maintenance_verified'] and status['phase'] == 'failed'
  assert status['maintenance_evidence']['voltage_mV'] == 154
  assert not events and not m.blocked(job.directory)
