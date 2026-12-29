import copy
from types import SimpleNamespace
import json
import logging
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.common.hardware.comma import agnos, starpilot_agnos


class TestStarPilotAgnos(unittest.TestCase):
  def test_device_and_version_gate(self):
    with tempfile.TemporaryDirectory() as folder:
      model = Path(folder) / 'model'
      version = Path(folder) / 'version'
      with patch.multiple(starpilot_agnos, DEVICE_MODEL=model, OS_VERSION=version):
        with self.assertRaises(FileNotFoundError):
          starpilot_agnos.require_supported_device()
        for name, os_version, accepted in (
          ('comma tici\x00', '20.5.5\n', True),
          ('comma tici\x00', '12.8\n', False),
          ('comma tici\x00', '20.6\n', True),
          ('comma tici\x00', '20.8.3\n', True),
          ('comma tici\x00', '20.9\n', True),
          ('comma tizi\x00', '20.5.5\n', False),
          ('comma mici\x00', '20.5.5\n', False),
        ):
          with self.subTest(model=name, version=os_version):
            model.write_text(name)
            version.write_text(os_version)
            if accepted:
              starpilot_agnos.require_supported_device()
            else:
              with self.assertRaises(RuntimeError):
                starpilot_agnos.require_supported_device()

  def test_tici_wip_onroad_requires_verified_port(self):
    channel = 'test/lrmaster-SP-tici-flexraylog-v2-wip'
    self.assertEqual(starpilot_agnos.UPDATE_BRANCH, channel)
    for device, version, supported in (
      ('comma tici', '20.5.5', False),
      ('comma tici', '20.8.3', False),
      ('comma tici', '20.8-sunnypilot.2', True),
      ('comma tici', '12.8', False),
      ('comma tici', '20.6', False),
      ('comma tizi', '20.5.5', False),
    ):
      with self.subTest(device=device, version=version), tempfile.TemporaryDirectory() as folder:
        model = Path(folder) / 'model'
        os_version = Path(folder) / 'version'
        model.write_text(device)
        os_version.write_text(version)
        with patch.multiple(starpilot_agnos, DEVICE_MODEL=model, OS_VERSION=os_version):
          self.assertEqual(starpilot_agnos.supports_tici_onroad(channel, 'feature'), supported)
          os_version.unlink()
          self.assertFalse(starpilot_agnos.supports_tici_onroad(channel, 'feature'))

  def test_other_tici_channels_use_standard_classification(self):
    with patch.object(starpilot_agnos, 'require_supported_device', side_effect=AssertionError('unexpected OS check')):
      self.assertTrue(starpilot_agnos.supports_tici_onroad('release-tici', 'tici'))
      self.assertFalse(starpilot_agnos.supports_tici_onroad('test/lrmaster-SP-wip-starpilot-agnos', 'feature'))
      self.assertFalse(starpilot_agnos.supports_tici_onroad('test/lrmaster-SP-wip', 'feature'))
      self.assertFalse(starpilot_agnos.supports_tici_onroad('test/lrmaster-SP-tici-wip', 'feature'))
      self.assertFalse(starpilot_agnos.supports_tici_onroad('test/lrmaster-SP-flexraylog-v2-wip', 'feature'))

  def copy_app(self, root):
    source = Path(__file__).resolve().parents[5]
    for relative in (*starpilot_agnos.APP_ENTRYPOINTS, 'openpilot/common/hardware/comma/agnos.json', 'openpilot/common/hardware/comma/agnos_tici.json'):
      dest = root / relative
      dest.parent.mkdir(parents=True, exist_ok=True)
      shutil.copy2(source / relative, dest)

  def test_app_implementation_changes_are_allowed(self):
    with tempfile.TemporaryDirectory() as folder:
      current, candidate = Path(folder) / 'current', Path(folder) / 'candidate'
      self.copy_app(current)
      self.copy_app(candidate)
      # Ordinary source changes used to be rejected before finalization.
      for relative in ('tools/op.sh', 'openpilot/system/updated/updated.py'):
        with (candidate / relative).open('a') as f:
          f.write('\n# upstream application implementation change\n')
      starpilot_agnos.require_app_update(current, candidate)
      for relative in ('launch_chffrplus.sh', 'openpilot/system/updated/updated.py'):
        with self.subTest(relative=relative):
          path = candidate / relative
          path.unlink()
          path.symlink_to(current / relative)
          with self.assertRaisesRegex(RuntimeError, 'entry point'):
            starpilot_agnos.require_app_update(current, candidate)
          path.unlink()
          shutil.copy2(current / relative, path)
      entry = candidate / 'launch_chffrplus.sh'
      entry.chmod(0o644)
      with self.assertRaisesRegex(RuntimeError, 'executable'):
        starpilot_agnos.require_app_update(current, candidate)

  def test_future_os_release_is_deployment_data_not_a_fixed_version(self):
    with tempfile.TemporaryDirectory() as folder:
      current, candidate = Path(folder) / 'current', Path(folder) / 'candidate'
      self.copy_app(current)
      self.copy_app(candidate)
      env = candidate / 'launch_env.sh'
      env.write_text(env.read_text().replace('20.8-sunnypilot.2', '20.9.1'))
      manifest = candidate / 'openpilot/common/hardware/comma/agnos.json'
      values = json.loads(manifest.read_text())
      values[-1]['url'] = values[-1]['url'].replace('/20.8.3/', '/20.9.1/')
      manifest.write_text(json.dumps(values))
      starpilot_agnos.require_app_update(current, candidate)
      values[-1]['url'] = values[-1]['url'].replace('/20.9.1/', '/20.8.3/')
      manifest.write_text(json.dumps(values))
      with self.assertRaisesRegex(RuntimeError, 'release differ'):
        starpilot_agnos.require_app_update(current, candidate)

  def test_rejects_incomplete_or_wrong_hardware_manifest(self):
    original = json.loads((Path(agnos.__file__).parent / 'agnos_tici.json').read_text())
    changes = (
      lambda m: m.pop(),
      lambda m: m[0].update(has_ab=False),
      lambda m: m[2].update(hash_raw='29fd7ed1c012e599420764840f9f11286d34dbff4adaf102a447f06d8c5e0b35'),
      lambda m: m[-1].update(url='https://example.com/system.img.xz'),
      lambda m: m[-1].update(url=m[-1]['url'].replace('https:', 'http:')),
      lambda m: m[-1].update(hash_raw='0' * 64),
      lambda m: m[-1].update(size=True),
      lambda m: m[-1].update(size=-1),
      lambda m: m[-1].update(hash=''),
      lambda m: m.__setitem__(1, m[0]),
    )
    for i, change in enumerate(changes):
      with self.subTest(case=i):
        value = copy.deepcopy(original)
        change(value)
        with self.assertRaises(RuntimeError):
          starpilot_agnos.validate_manifest(value, '20.8-sunnypilot.2')
    starpilot_agnos.validate_manifest(original, '20.8-sunnypilot.2')

  def test_active_and_unknown_slots_are_rejected_before_io(self):
    with patch.object(starpilot_agnos, 'require_supported_device'), \
         patch.object(starpilot_agnos.subprocess, 'check_output', return_value='_a') as query, \
         patch.object(starpilot_agnos.subprocess, 'run', side_effect=AssertionError('unexpected process')):
      for slot in (0, -1, 2):
        with self.subTest(slot=slot), self.assertRaisesRegex(RuntimeError, 'inactive slot'):
          starpilot_agnos.require_inactive_slot(slot)
      self.assertEqual(query.call_count, 3)
      query.return_value = 'unknown'
      with self.assertRaises(RuntimeError):
        starpilot_agnos.require_inactive_slot(1)

  def test_inactive_slot_requires_capacity_and_unmounted_partition(self):
    partition = json.loads((Path(agnos.__file__).parent / 'agnos.json').read_text())[-1]
    with patch.object(starpilot_agnos, 'require_supported_device'), \
         patch.object(starpilot_agnos.subprocess, 'check_output', side_effect=['_a', str(partition['size'] + 64)]), \
         patch.object(starpilot_agnos.subprocess, 'run', return_value=subprocess.CompletedProcess([], 1)):
      starpilot_agnos.require_inactive_slot(1, partition)
    for capacity, mounted in ((0, 1), (partition['size'] + 64, 0), (partition['size'] + 64, 2)):
      with self.subTest(capacity=capacity, mounted=mounted), \
           patch.object(starpilot_agnos, 'require_supported_device'), \
           patch.object(starpilot_agnos.subprocess, 'check_output', side_effect=['_a', str(capacity)]), \
           patch.object(starpilot_agnos.subprocess, 'run', return_value=subprocess.CompletedProcess([], mounted)), \
           self.assertRaises(RuntimeError):
        starpilot_agnos.require_inactive_slot(1, partition)

  def test_write_entry_points_keep_the_hardware_slot_gate(self):
    manifest = str(Path(agnos.__file__).parent / 'agnos_tici.json')
    partition = json.loads(Path(manifest).read_text())[0]
    calls = (
      (agnos.clear_partition_hash, (1, partition)),
      (agnos.extract_compressed_image, (1, partition, logging)),
      (agnos.flash_partition, (1, partition, logging)),
      (agnos.swap, (manifest, 1, logging)),
      (agnos.flash_agnos_update, (manifest, 1, logging)),
    )
    with patch.object(agnos, 'require_inactive_slot', side_effect=RuntimeError('slot denied')), \
         patch.object(agnos.subprocess, 'run', side_effect=AssertionError('write command issued')):
      for function, args in calls:
        with self.subTest(function=function.__name__), self.assertRaisesRegex(RuntimeError, 'slot denied'):
          function(*args)

  def test_failed_readback_never_activates(self):
    manifest = str(Path(agnos.__file__).parent / 'agnos_tici.json')
    with patch.object(agnos, 'require_inactive_slot'), \
         patch.object(agnos, 'verify_partition', return_value=False), \
         patch.object(agnos.subprocess, 'check_output', side_effect=AssertionError('slot activated')), \
         self.assertRaisesRegex(agnos.AgnosImageError, 'Full readback'):
      agnos.swap(manifest, 1, logging)

  def test_slot_activation_retry_is_bounded(self):
    manifest = str(Path(agnos.__file__).parent / 'agnos_tici.json')
    with patch.object(agnos, 'require_inactive_slot'), \
         patch.object(agnos, 'verify_partition', return_value=True), \
         patch.object(agnos, 'clear_partition_hash'), \
         patch.object(agnos.subprocess, 'check_output', return_value='failed') as activate, \
         self.assertRaisesRegex(agnos.AgnosImageError, 'activate'):
      agnos.swap(manifest, 1, logging)
    self.assertEqual(activate.call_count, 3)

  def test_marker_alone_cannot_skip_readback(self):
    manifest = str(Path(agnos.__file__).parent / 'agnos_tici.json')
    with patch.object(agnos, 'verify_partition', return_value=True) as verify:
      self.assertTrue(agnos.verify_agnos_update(manifest, 1))
    self.assertTrue(all(call.kwargs.get('force_full_check') for call in verify.call_args_list))

  def test_mismatched_os_is_prepared_without_activating(self):
    from openpilot.system.updated import updated
    with patch.object(updated.HARDWARE, 'get_os_version', return_value='20.5.5'), \
         patch.object(starpilot_agnos, 'target_version', return_value='20.9.1'), \
         patch.object(updated, 'set_consistent_flag') as flag, \
         patch.object(agnos, 'get_target_slot_number', return_value=1), \
         patch.object(agnos, 'flash_agnos_update') as flash, \
         patch.object(agnos, 'swap', side_effect=AssertionError('unexpected activation')):
      updated.handle_agnos_update()
      flag.assert_called_once_with(False)
      self.assertEqual(flash.call_args.args[1], 1)
    with patch.object(updated.HARDWARE, 'get_os_version', return_value='20.9.1'), \
         patch.object(starpilot_agnos, 'target_version', return_value='20.9.1'), \
         patch.object(agnos, 'flash_agnos_update', side_effect=AssertionError('unnecessary flash')):
      updated.handle_agnos_update()

  def test_unconfigured_nvme_does_not_run_privileged_commands(self):
    with tempfile.TemporaryDirectory() as folder, \
         patch.object(starpilot_agnos, 'NVME_UNIT', Path(folder) / 'missing'), \
         patch.object(starpilot_agnos, 'SAVED_NVME_UNIT', Path(folder) / 'also-missing'), \
         patch.object(starpilot_agnos.subprocess, 'run', side_effect=AssertionError('unexpected command')):
      starpilot_agnos.preserve_nvme_mount()
      self.assertTrue(starpilot_agnos.restore_nvme_mount())

  def test_nvme_restore_links_only_existing_configuration(self):
    with tempfile.TemporaryDirectory() as folder:
      root = Path(folder)
      saved, unit = root / 'saved.service', root / 'missing.service'
      saved.write_text('[Service]\nExecStart=/bin/mount /dev/nvme0n1 /data/media\n')
      with patch.object(starpilot_agnos, 'NVME_UNIT', unit), \
           patch.object(starpilot_agnos, 'SAVED_NVME_UNIT', saved), \
           patch.object(starpilot_agnos, 'trusted_nvme_unit', return_value=saved), \
           patch.object(starpilot_agnos.subprocess, 'run', side_effect=[
             subprocess.CompletedProcess([], 0), subprocess.CompletedProcess([], 0),
             subprocess.CompletedProcess([], 1), subprocess.CompletedProcess([], 0), subprocess.CompletedProcess([], 0)]) as run:
        self.assertTrue(starpilot_agnos.restore_nvme_mount())
        self.assertIn('--runtime', run.call_args_list[0].args[0])
        self.assertEqual(run.call_args_list[3].args[0][-2:], ['start', 'mount-nvme.service'])
        self.assertFalse(any('mkfs' in str(call) for call in run.call_args_list))
      with patch.object(starpilot_agnos, 'NVME_UNIT', unit), \
           patch.object(starpilot_agnos, 'SAVED_NVME_UNIT', saved), \
           patch.object(starpilot_agnos, 'trusted_nvme_unit', side_effect=RuntimeError('untrusted')), \
           patch.object(starpilot_agnos.subprocess, 'run', side_effect=AssertionError('unexpected command')):
        self.assertFalse(starpilot_agnos.restore_nvme_mount())

  def test_nvme_configuration_is_protected(self):
    with tempfile.TemporaryDirectory() as folder:
      path = Path(folder) / 'unit'
      path.write_text('untrusted')
      path.chmod(0o666)
      with self.assertRaisesRegex(RuntimeError, 'root-owned'):
        starpilot_agnos.trusted_nvme_unit(path)

  def test_update_snapshot_omits_only_git_lfs_cache(self):
    from openpilot.system.updated import updated
    with tempfile.TemporaryDirectory() as folder:
      root = Path(folder)
      merged, final = root / 'merged', root / 'final'
      (merged / '.git/lfs').mkdir(parents=True)
      (merged / '.git/lfs/blob').write_bytes(b'cache')
      (merged / 'lfs').mkdir()
      (merged / 'lfs/source').write_bytes(b'source')
      (merged / 'model.onnx').write_bytes(b'materialized model')
      with patch.multiple(updated, OVERLAY_MERGED=str(merged), FINALIZED=str(final), STAGING_ROOT=str(root)), \
           patch.object(updated, 'set_consistent_flag') as flag, patch.object(updated, 'run'):
        self.assertEqual(updated.update_copy_bytes(), len(b'source') + len(b'materialized model'))
        updated.finalize_update()
        self.assertFalse((final / '.git/lfs').exists())
        self.assertEqual((final / 'model.onnx').read_bytes(), b'materialized model')
        self.assertTrue((final / 'lfs/source').is_file())
        flag.assert_any_call(True)

  def test_update_snapshot_space_and_failure_keep_current_app(self):
    from openpilot.system.updated import updated
    with tempfile.TemporaryDirectory() as folder:
      root=Path(folder)
      merged, final = root / 'merged', root / 'final'
      merged.mkdir()
      (merged / 'source').write_text('preserved')
      with patch.multiple(updated, OVERLAY_MERGED=str(merged), FINALIZED=str(final), STAGING_ROOT=str(root)), \
           patch.object(updated, 'set_consistent_flag') as flag, \
           patch.object(updated.shutil, 'disk_usage', return_value=SimpleNamespace(free=0)), \
           self.assertRaisesRegex(RuntimeError, 'Insufficient space'):
        updated.finalize_update()
      self.assertFalse(final.exists())
      self.assertEqual((merged / 'source').read_text(), 'preserved')
      flag.assert_called_once_with(False)
      def failed_copy(*args, **kwargs):
        final.mkdir()
        (final / 'partial').write_text('partial')
        raise OSError('simulated write failure')
      with patch.multiple(updated, OVERLAY_MERGED=str(merged), FINALIZED=str(final), STAGING_ROOT=str(root)), \
           patch.object(updated, 'set_consistent_flag') as flag, \
           patch.object(updated.shutil, 'copytree', side_effect=failed_copy), self.assertRaises(OSError):
        updated.finalize_update()
      self.assertFalse(final.exists())
      self.assertEqual((merged / 'source').read_text(), 'preserved')
      flag.assert_called_once_with(False)
