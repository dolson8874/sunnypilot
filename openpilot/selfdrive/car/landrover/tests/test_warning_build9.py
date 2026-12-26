"""Build9 cached-C2 profile: exact identity, bounded menu requests, no hardware."""
import json
import shutil

import pytest

from opendbc.car import structs
from opendbc.car.landrover.oem_warning_test import CANCEL
from opendbc.car.landrover.warning_test_modes import BUILD6, BUILD7_TRIAL, BUILD9_TRIAL, Mode
from openpilot.selfdrive.car.landrover.fpga import worker
from openpilot.selfdrive.car.landrover.fpga.releases import DEFAULT_RELEASE_ID, get_release
from openpilot.selfdrive.car.landrover.fpga.update_policy import classify
from openpilot.selfdrive.car.landrover.tests.test_warning_build7 import setup7
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW, step
from openpilot.selfdrive.car.landrover.warning_test import REQUEST, STATUS, enqueue
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity

RELEASE = 'build9-warning-cache-logging'


def test_build9_delivered_image_and_metadata_are_independently_pinned():
  release = get_release(RELEASE)
  assets, manifest, profile = worker.load_release(release_id=RELEASE)
  assert DEFAULT_RELEASE_ID == 'build6' and get_release('build5').build_id == 5
  assert release.identity == BUILD9_TRIAL
  assert release.source_commit == '4dc8f1d2bb9f0415c3754309078968956b0c4aef'
  assert release.image_sha256 == '2b70db849f9be859cb2d1590690817dfa330308ec6f235f4a8cb45a799ff7a8c'
  assert len(assets[1]) == 1502020 and profile.region_end == 0x170000
  assert profile.flash_program_width == 1 and profile.frequency == 1_000_000
  assert manifest['boot_interface'] == 'SPIx4' and manifest['raw_sources'] == [4, 5, 6]
  assert manifest['raw_logging'] is True and manifest['c2_replay_enabled'] is True and manifest['trial_only'] is True


@pytest.mark.parametrize('field,value', [
  ('profile', 'warning_test_nolog'), ('trial_only', False), ('raw_logging', False),
  ('raw_logging', 1), ('raw_sources', [4, 6]), ('c2_replay_enabled', False),
  ('c2_replay_enabled', 1), ('build_id', 8), ('source_commit', 'a' * 40),
  ('programmer_profile', 'flexrayGateway-xa7s50-mt25ql128-build6-v1'),
])
def test_build9_profile_cannot_be_replaced_by_adjacent_manifest(tmp_path, field, value):
  release = get_release(RELEASE)
  for name in ('manifest.json', 'defender.bin'):
    shutil.copyfile(release.directory / name, tmp_path / name)
  path = tmp_path / 'manifest.json'
  manifest = json.loads(path.read_text())
  manifest[field] = value
  path.write_text(json.dumps(manifest))
  with pytest.raises(ValueError):
    worker.load_release(tmp_path, release_id=RELEASE)


@pytest.mark.parametrize('other', [BUILD6, BUILD7_TRIAL, (2, 0, 0, 8), (2, 0, 1, 9)])
def test_start_bound_to_different_identity_never_executes(other):
  cp, cs, sm, params, bridge = setup7(BUILD9_TRIAL)
  params[REQUEST] = dict(action='start', issuedNs=NOW + 1, request=1, controllerStartNs=NOW,
                         mode=Mode.HANDS_DISPLAY.value, firmwareIdentity=list(other))
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == CANCEL
  assert bridge.request.deadline is None


def test_build7_to_build9_does_not_apply_an_old_request_or_resume_after_guard_loss(tmp_path):
  cp, cs, sm, params, bridge = setup7(BUILD7_TRIAL)
  enqueue(params, 'start', NOW + 1, controller_start=NOW, directory=tmp_path,
          mode=Mode.COMMON_HANDS, firmware=BUILD7_TRIAL)
  t = NOW + 110_000_000
  bridge.observe([(t, [(0x1fa, bytes.fromhex('2f02000009000000'), 1)])], t)
  assert step(cp, cs, sm, params, bridge, t).operation == CANCEL
  enqueue(params, 'start', t + 1, controller_start=NOW, directory=tmp_path,
          mode=Mode.COMMON_HANDS, firmware=BUILD9_TRIAL)
  assert step(cp, cs, sm, params, bridge, t + 110_000_000).operation == 0x14
  sm['pandaStates'][0].safetyModel = structs.CarParams.SafetyModel.noOutput
  assert step(cp, cs, sm, params, bridge, t + 220_000_000).operation == CANCEL
  sm['pandaStates'][0].safetyModel = cp.safetyConfigs[0].safetyModel
  assert step(cp, cs, sm, params, bridge, t + 330_000_000).operation == CANCEL
  assert bridge.request.deadline is None and params[STATUS]['eligible']


def test_trial_update_recommendation_never_infers_support_from_larger_build_number():
  target = FirmwareIdentity(*BUILD9_TRIAL)
  for known in ((2, 0, 0, 5), BUILD6, BUILD7_TRIAL):
    assert classify(FirmwareIdentity(*known), target) == 'recommended'
  assert classify(target, target) == 'matching'
  for unknown in ((2, 0, 0, 8), (2, 0, 0, 10)):
    assert classify(FirmwareIdentity(*unknown), target) == 'different'
  assert classify(target, FirmwareIdentity(*BUILD6)) == 'different'
