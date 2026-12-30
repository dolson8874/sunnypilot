"""Default/restore build6 and explicit trial build10; no USB access."""

import hashlib
import json
from types import SimpleNamespace
from unittest.mock import Mock
from itertools import permutations

import pytest

from openpilot.selfdrive.car.landrover.fpga import worker, maintenance
from openpilot.selfdrive.car.landrover.fpga.confirmation import confirm_pending
from openpilot.selfdrive.car.landrover.fpga.releases import DEFAULT_RELEASE_ID, RELEASE_PARAM, get_release, selected_release
from openpilot.selfdrive.car.landrover.tests.test_fpga_notifications import setup_monitor
from openpilot.selfdrive.car.landrover.tests.test_fpga_update import job_setup as _job_setup
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity

CHOICES = ('build6', 'build15-resident-warning')
job_setup = _job_setup


@pytest.mark.parametrize('key', CHOICES)
def test_each_approved_image_has_independent_metadata_hash_and_release_specific_flash_bounds(key):
  release = get_release(key)
  assets, manifest, profile = worker.load_release(release_id=key)
  assert hashlib.sha256(assets[1]).hexdigest() == release.image_sha256
  assert len(assets[1]) == release.image_bytes == manifest['image_bytes']
  assert all(manifest[k] == v for k, v in release.expected_manifest.items())
  assert manifest['write_region'] == [0, profile.region_end] == [0, release.write_region_end]
  assert profile.flash_program_width == 1 and manifest['boot_interface'] == 'SPIx4'
  assert (len(assets[1]) + 65535) // 65536 * 65536 == profile.region_end


@pytest.mark.parametrize('key', ['../build5', 'BUILD3', 'build4', '', None, True, 3])
def test_unknown_release_never_reaches_a_device_or_becomes_an_arbitrary_path(key):
  with pytest.raises(ValueError, match='selection'):
    worker.Job(SimpleNamespace(), release_id=key)


def test_trial_selection_is_explicit_and_missing_defaults_to_build6():
  assert DEFAULT_RELEASE_ID == 'build6'
  values = {}
  params = SimpleNamespace(get=values.get)
  assert selected_release(params).build_id == 6
  values[RELEASE_PARAM] = 'build15-resident-warning'
  assert selected_release(params).build_id == 15
  values[RELEASE_PARAM] = 'corrupt'
  with pytest.raises(ValueError, match='selection'):
    selected_release(params)


def test_retired_saved_build4_resolves_to_build6_without_rewriting_settings_or_accepting_old_jobs():
  values = {RELEASE_PARAM: 'build4'}
  params = SimpleNamespace(get=values.get)
  assert selected_release(params).id == 'build6'
  assert values == {RELEASE_PARAM: 'build4'}
  with pytest.raises(ValueError, match='selection'):
    get_release('build4')


@pytest.mark.parametrize('key,other', list(permutations(CHOICES, 2)))
def test_each_release_rejects_the_other_erase_profile_with_the_same_approved_image(tmp_path, key, other):
  release = get_release(key)
  for name in ('manifest.json', 'defender.bin'):
    (tmp_path / name).write_bytes((release.directory / name).read_bytes())
  path = tmp_path / 'manifest.json'
  manifest = json.loads(path.read_text())
  manifest['programmer_profile'] = get_release(other).programmer_profile
  path.write_text(json.dumps(manifest))
  with pytest.raises(ValueError, match='host-pinned release metadata'):
    worker.load_release(tmp_path, release_id=key)


@pytest.mark.parametrize('key,other', list(permutations(CHOICES, 2)))
def test_other_approved_image_cannot_impersonate_the_selected_release(tmp_path, key, other):
  release = get_release(other)
  for name in ('manifest.json', 'defender.bin'):
    (tmp_path / name).write_bytes((release.directory / name).read_bytes())
  with pytest.raises(ValueError, match='host-pinned'):
    worker.load_release(tmp_path, release_id=key)


@pytest.mark.parametrize('key', CHOICES)
@pytest.mark.parametrize('damage', ['bit', 'truncated', 'metadata'])
def test_corrupt_image_or_changed_source_metadata_is_rejected_for_both_choices(tmp_path, key, damage):
  release = get_release(key)
  for name in ('manifest.json', 'defender.bin'):
    (tmp_path / name).write_bytes((release.directory / name).read_bytes())
  if damage == 'metadata':
    value = json.loads((tmp_path / 'manifest.json').read_text())
    value['source_commit'] = 'a' * 40
    (tmp_path / 'manifest.json').write_text(json.dumps(value))
  else:
    path = tmp_path / 'defender.bin'
    raw = path.read_bytes()
    path.write_bytes(bytes([raw[0] ^ 1]) + raw[1:] if damage == 'bit' else raw[:-1])
  with pytest.raises(ValueError):
    worker.load_release(tmp_path, release_id=key)


@pytest.mark.parametrize('key', CHOICES)
def test_program_uses_the_frozen_choice_and_retains_write_verify_reboot_pipeline(job_setup, key):
  factory, events, meta, assets, _ = job_setup
  job = factory()
  release = get_release(key)
  # Existing mock tool/guard isolate physical operations; use real verified firmware bytes.
  actual, manifest, _ = worker.load_release(release_id=key)
  profile = job.loader()[2]
  job = worker.Job(
    job.params,
    job.directory,
    job.usb_lock,
    loader=lambda: (actual, manifest, profile),
    inventory=job.inventory,
    guard_factory=job.guard_factory,
    programmer_factory=job.programmer_factory,
    release_id=key,
  )

  # Test tool fixture checks its original small image; replace that method with a byte assertion.
  def program(self, path):
    events.append('program')
    assert path.read_bytes() == actual[1]
    self.progress('writing', 100.0)

  job.programmer_factory.program = program
  from openpilot.selfdrive.car.landrover.fpga.programmer import Device

  device = Device('1-2', 'test', 1, 3)
  job.run('program', device.port, device.token)
  status = maintenance.read_status(job.directory)
  pending = json.loads((job.directory / 'pending-boot.json').read_text())
  assert [x for x in events if x != 'guard'] == ['probe', 'program', 'verify', 'reboot']
  assert status['release_id'] == key and status['build_id'] == release.build_id
  assert status['expected_readback_bytes'] == release.image_bytes == status['readback_bytes']
  assert status['image_verified'] and not status['boot_verified'] and status['phase'] == 'awaiting_onroad'
  assert pending['manifest_sha256'] == hashlib.sha256(actual[0]).hexdigest()
  assert not maintenance.blocked(job.directory)


@pytest.mark.parametrize('key,other', list(permutations(CHOICES, 2)))
def test_only_matching_fresh_identity_completes_each_release_receipt(tmp_path, key, other):
  release = get_release(key)
  assets, _, _ = worker.load_release(release_id=key)
  digest = hashlib.sha256(assets[0]).hexdigest()
  pending = {
    'firmware_version': release.firmware_version,
    'build_id': release.build_id,
    'image_verified': True,
    'manifest_sha256': digest,
    'diagnostic_bus': 1,
    'boot_id': 'old-boot',
    'started_at': 5.0,
    'rebooted_at': 10.0,
  }
  maintenance.write_json(tmp_path / 'pending-boot.json', pending)
  maintenance.write_json(tmp_path / 'status.json', pending | {'phase': 'awaiting_onroad'})

  def confirm(identity, stamp):
    confirm_pending(tmp_path, digest, 1, 'new-boot', stamp + 0.1, 20.0, (identity, stamp))

  confirm(FirmwareIdentity(*get_release(other).identity), 21.0)
  assert maintenance.read_status(tmp_path)['phase'] == 'boot_mismatch'
  confirm(FirmwareIdentity(*release.identity), 22.0)
  assert maintenance.read_status(tmp_path)['phase'] == 'complete'
  assert maintenance.read_status(tmp_path)['observed_identity'] == list(release.identity)


def test_monitor_switches_target_discards_old_history_and_does_not_request_rollback(tmp_path, monkeypatch):
  monitor, values, clock, factory = setup_monitor(tmp_path, monkeypatch)
  monitor.update(False)
  original = monitor.receiver
  assert monitor.view.target.build_id == 6
  values[RELEASE_PARAM] = 'build15-resident-warning'
  clock[0] += 1.0
  monitor.update(False)
  assert original.stopped and monitor.receiver is not original
  assert monitor.view.target.build_id == 15 and monitor.receiver.release_id == 'build15-resident-warning'
  clock[0] += 1.0
  monitor.update(True)
  identity = FirmwareIdentity(*get_release('build15-resident-warning').identity)
  monitor.receiver.events.extend(((identity, clock[0]), (identity, clock[0] + 0.5)))
  clock[0] += 0.5
  monitor.update(True, force=True)
  assert monitor.view.state == 'matching' and not monitor.view.onroad_due
  assert monitor.receiver.saved_values[-1]['release'] == get_release('build15-resident-warning').image_sha256
  trial_receiver = monitor.receiver
  values[RELEASE_PARAM] = 'build6'
  clock[0] += 1.0
  monitor.update(False)
  assert trial_receiver.stopped and monitor.view.target.build_id == 6 and monitor.policy.record is None
  monitor.stop()


def test_upgrade_to_trial_is_explicit_and_restore_is_not_an_automatic_recommendation():
  from openpilot.selfdrive.car.landrover.fpga.update_policy import classify

  normal = FirmwareIdentity(*get_release('build6').identity)
  trial = FirmwareIdentity(*get_release('build15-resident-warning').identity)
  assert classify(normal, trial) == 'recommended'
  assert classify(trial, normal) == 'different'
  assert classify(FirmwareIdentity(2, 0, 0, 999), trial) == 'different'


@pytest.mark.parametrize('key', CHOICES)
def test_real_identity_receiver_verifies_selected_manifest_without_usb_or_can_subscription(tmp_path, monkeypatch, key):
  import time
  from openpilot.cereal import messaging
  from openpilot.selfdrive.car.landrover.fpga import monitor

  subscribe = Mock()
  monkeypatch.setattr(messaging, 'sub_sock', subscribe)
  receiver = monitor.IdentityReceiver(1, tmp_path, release_id=key)
  try:
    deadline = time.monotonic() + 2.0
    while not receiver.ready and time.monotonic() < deadline:
      time.sleep(0.005)
    assert receiver.ready and not receiver.error
    assets, _, _ = worker.load_release(release_id=key)
    assert receiver.manifest_hash == hashlib.sha256(assets[0]).hexdigest()
    assert receiver.release.id == key
    subscribe.assert_not_called()
  finally:
    receiver.stop()
    receiver.thread.join(2.0)
    assert not receiver.thread.is_alive()


@pytest.mark.parametrize('saved', [None, 'build3', 'build4', 'build5', 'build5-restore',
                                    'build6', 'build7-warning-test-nolog', 'build9-warning-cache-logging',
                                    'build13-warning-adas-hold', 'build14-fr31-byte-trial'])
def test_retired_saved_selections_default_to_build6_read_only_and_old_jobs_are_rejected(saved):
  values = {} if saved is None else {RELEASE_PARAM: saved}
  before = dict(values)
  assert selected_release(SimpleNamespace(get=values.get)).id == 'build6'
  assert values == before
  if saved not in (None, 'build6'):
    with pytest.raises(ValueError, match='selection'):
      worker.Job(SimpleNamespace(), release_id=saved)


@pytest.mark.parametrize('key', ['build13-warning-adas-hold', 'build14-fr31-byte-trial'])
def test_retired_payloads_are_not_shipped_or_accepted_as_queued_jobs(key):
  from opendbc.car.landrover.firmware_bundle import BUNDLE_DIR

  assert not (BUNDLE_DIR / key).exists()
  with pytest.raises(ValueError, match='selection'):
    worker.Job(SimpleNamespace(), release_id=key)


@pytest.mark.parametrize('field,value', [
  ('write_region', [0, 0x170000]), ('resident_jtag_enabled', False),
  ('jtag_hz', 7_500_000), ('b_audio_enabled', False), ('settings', {}),
])
def test_build15_pinned_contract_rejects_old_bounds_and_modified_capabilities(tmp_path, field, value):
  release = get_release('build15-resident-warning')
  for name in ('manifest.json', 'defender.bin'):
    (tmp_path / name).write_bytes((release.directory / name).read_bytes())
  manifest = json.loads((tmp_path / 'manifest.json').read_text())
  manifest[field] = value
  (tmp_path / 'manifest.json').write_text(json.dumps(manifest))
  with pytest.raises(ValueError):
    worker.load_release(tmp_path, release_id=release.id)
