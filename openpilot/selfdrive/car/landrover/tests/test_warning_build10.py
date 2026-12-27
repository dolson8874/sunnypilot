"""Build10 independent-counter profile: exact identity, bounded menu requests, no hardware."""
import json
import shutil

import pytest

from opendbc.car import structs
from opendbc.car.landrover.oem_warning_test import CANCEL
from opendbc.car.landrover.warning_test_modes import BUILD6, BUILD7_TRIAL, BUILD9_LEGACY, BUILD10_TRIAL, Mode
from openpilot.selfdrive.car.landrover.fpga import worker
from openpilot.selfdrive.car.landrover.fpga.releases import DEFAULT_RELEASE_ID, get_release
from openpilot.selfdrive.car.landrover.fpga.update_policy import classify
from openpilot.selfdrive.car.landrover.tests.test_warning_trials import setup_trial
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW, step
from openpilot.selfdrive.car.landrover.warning_test import REQUEST, STATUS, enqueue
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity

RELEASE = 'build10-warning-counter-logging'


def test_build10_delivered_image_and_metadata_are_independently_pinned():
  release = get_release(RELEASE)
  assets, manifest, profile = worker.load_release(release_id=RELEASE)
  assert DEFAULT_RELEASE_ID == 'build6' and get_release('build6').build_id == 6
  assert release.identity == BUILD10_TRIAL
  assert release.source_commit == 'ea053a8b2e47228e9f7d32352c81fc75b8c11ea6'
  assert release.image_sha256 == '0958fda6038ac23cca5e53f61a645557983dc26ba754bbcbe8dd19576775e6af'
  assert len(assets[1]) == 1457180 and profile.region_end == 0x170000
  assert profile.flash_program_width == 1 and profile.frequency == 1_000_000
  assert manifest['boot_interface'] == 'SPIx4' and manifest['raw_sources'] == [4, 5, 6]
  assert manifest['raw_logging'] is True and manifest['c2_replay_enabled'] is True and manifest['trial_only'] is True


@pytest.mark.parametrize('field,value', [
  ('profile', 'warning_cache_logging'), ('trial_only', False), ('raw_logging', False),
  ('raw_logging', 1), ('raw_sources', [4, 6]), ('c2_replay_enabled', False),
  ('c2_replay_enabled', 1), ('c2_counter_policy', 'prior_counter_replay'), ('build_id', 9), ('source_commit', 'a' * 40),
  ('programmer_profile', 'flexrayGateway-xa7s50-mt25ql128-build6-v1'),
])
def test_build10_profile_cannot_be_replaced_by_adjacent_manifest(tmp_path, field, value):
  release = get_release(RELEASE)
  for name in ('manifest.json', 'defender.bin'):
    shutil.copyfile(release.directory / name, tmp_path / name)
  path = tmp_path / 'manifest.json'
  manifest = json.loads(path.read_text())
  manifest[field] = value
  path.write_text(json.dumps(manifest))
  with pytest.raises(ValueError):
    worker.load_release(tmp_path, release_id=RELEASE)


@pytest.mark.parametrize('other', [BUILD6, BUILD7_TRIAL, BUILD9_LEGACY, (2, 0, 0, 8), (2, 0, 1, 10)])
def test_start_bound_to_different_identity_never_executes(other):
  cp, cs, sm, params, bridge = setup_trial(BUILD10_TRIAL)
  params[REQUEST] = dict(action='start', issuedNs=NOW + 1, request=1, controllerStartNs=NOW,
                         mode=Mode.HANDS_DISPLAY.value, firmwareIdentity=list(other))
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == CANCEL
  assert bridge.request.deadline is None


def test_retired_trial_request_does_not_execute_after_build10_arrives(tmp_path):
  cp, cs, sm, params, bridge = setup_trial(BUILD9_LEGACY)
  # An old UI may have queued a start for the retired build9 controller.
  params[REQUEST] = dict(action='start', issuedNs=NOW + 1, request=1, controllerStartNs=NOW,
                         mode=Mode.COMMON_HANDS.value, firmwareIdentity=list(BUILD9_LEGACY))
  t = NOW + 110_000_000
  bridge.observe([(t, [(0x1fa, bytes.fromhex('2f0200000a000000'), 1)])], t)
  assert step(cp, cs, sm, params, bridge, t).operation == CANCEL
  enqueue(params, 'start', t + 1, controller_start=NOW, directory=tmp_path,
          mode=Mode.COMMON_HANDS, firmware=BUILD10_TRIAL)
  assert step(cp, cs, sm, params, bridge, t + 110_000_000).operation == 0x14
  sm['pandaStates'][0].safetyModel = structs.CarParams.SafetyModel.noOutput
  assert step(cp, cs, sm, params, bridge, t + 220_000_000).operation == CANCEL
  sm['pandaStates'][0].safetyModel = cp.safetyConfigs[0].safetyModel
  assert step(cp, cs, sm, params, bridge, t + 330_000_000).operation == CANCEL
  assert bridge.request.deadline is None and params[STATUS]['eligible']


def test_trial_update_recommendation_never_infers_support_from_larger_build_number():
  target = FirmwareIdentity(*BUILD10_TRIAL)
  for known in ((2, 0, 0, 5), BUILD6, BUILD7_TRIAL, BUILD9_LEGACY):
    assert classify(FirmwareIdentity(*known), target) == 'recommended'
  assert classify(target, target) == 'matching'
  for unknown in ((2, 0, 0, 8), (2, 0, 0, 11)):
    assert classify(FirmwareIdentity(*unknown), target) == 'different'
  assert classify(target, FirmwareIdentity(*BUILD6)) == 'different'


@pytest.mark.parametrize('retired', [BUILD7_TRIAL, BUILD9_LEGACY])
@pytest.mark.parametrize('mode', list(Mode))
def test_retired_identity_never_executes_any_warning_mode(retired, mode, tmp_path):
  cp, cs, sm, params, bridge = setup_trial(retired)
  with pytest.raises(ValueError, match='FPGA support'):
    enqueue(params, 'start', NOW + 1, controller_start=NOW, directory=tmp_path, mode=mode, firmware=retired)
  params[REQUEST] = dict(action='start', issuedNs=NOW + 1, request=1, controllerStartNs=NOW,
                         mode=mode.value, firmwareIdentity=list(retired))
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000) is None
  assert bridge.request.deadline is None and not params[STATUS]['supported']
