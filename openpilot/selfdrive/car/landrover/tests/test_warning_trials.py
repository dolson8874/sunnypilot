"""Build10 selection to existing controller/native safety, no live sender."""
from types import SimpleNamespace as NS
import json
import shutil

import pytest
from opendbc.car import structs
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.oem_warning_test import CANCEL
from opendbc.car.landrover.warning_test_modes import Mode, BUILD6, BUILD10_TRIAL, supported_modes, operation_for_mode
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.selfdrive.car.landrover.tests.test_warning_test import setup, step, NOW
from openpilot.selfdrive.car.landrover.warning_test import enqueue, STATUS, REQUEST
from openpilot.selfdrive.ui.landrover.warning_test import LegacyWarningTestMenu as WarningTestMenu
from openpilot.selfdrive.car.landrover.fpga import worker
from openpilot.selfdrive.car.landrover.fpga.releases import get_release, DEFAULT_RELEASE_ID, selected_release


def setup_trial(firmware=BUILD10_TRIAL):
  cp, cs, sm, params, b = setup()
  b.identity = None
  b.identity_stamp = 0
  b.observe([(NOW, [(0x1fa, bytes((0x2f, *firmware[:3])) + firmware[3].to_bytes(4, 'little'), 1)])], NOW)
  step(cp, cs, sm, params, b, NOW)
  return cp, cs, sm, params, b


@pytest.mark.parametrize('mode', supported_modes(BUILD10_TRIAL))
@pytest.mark.parametrize('firmware', [BUILD10_TRIAL])
def test_selected_mode_reaches_exact_dbc_hud_and_preserves_steering(tmp_path, mode, firmware):
  cp, cs, sm, params, b = setup_trial(firmware)
  menu = WarningTestMenu(params, clock=lambda: NOW + 1, directory=tmp_path)
  menu.show()
  assert menu.select(mode) and menu.enabled()
  menu.click()
  assert params[REQUEST]['mode'] == mode.value and params[REQUEST]['firmwareIdentity'] == list(firmware)
  command = step(cp, cs, sm, params, b, NOW + 110_000_000)
  expected = 0x11 + list(Mode).index(mode)  # Independent published wire contract.
  assert command.operation == expected == operation_for_mode(mode)
  assert params[STATUS]['activeMode'] == mode.value
  assert set(params[STATUS]['supportedModes']) == {m.value for m in supported_modes(BUILD10_TRIAL)}
  ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, cp.carFingerprint))
  baseline = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, cp.carFingerprint))
  ci.CS.out = baseline.CS.out = cs.as_reader()
  ci.CC.set_warning_test(command, NOW)
  cc = sm['carControl'].as_reader()
  _, actual = ci.apply(cc, structs.CarControlSP(), NOW)
  _, original = baseline.apply(cc, structs.CarControlSP(), NOW)
  for a, old in zip(actual, original, strict=True):
    if a[0] != 0x1f9:
      assert a == old
    else:
      assert a[2] == 1 and len(a[1]) == 8 and a[1][2] == expected and a[1][4] == command.request
      assert all(a[1][i] == old[1][i] for i in (1, 3, 5, 6, 7))
      safety = libsafety_py.libsafety
      assert safety.set_safety_hooks(structs.CarParams.SafetyModel.landrover, cp.safetyConfigs[0].safetyParam) == 0
      safety.init_tests()
      safety.set_controls_allowed(False)
      assert safety.safety_tx_hook(libsafety_py.make_CANPacket(a[0], a[2], a[1]))
      assert not safety.get_controls_allowed()
      assert safety.set_safety_hooks(structs.CarParams.SafetyModel.noOutput, 0) == 0
      assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(a[0], a[2], a[1]))


@pytest.mark.parametrize('mode', supported_modes(BUILD10_TRIAL))
@pytest.mark.parametrize('firmware', [BUILD10_TRIAL])
def test_timeout_cancel_and_firmware_change_do_not_replay_modes(tmp_path, mode, firmware):
  cp, cs, sm, params, b = setup_trial(firmware)
  enqueue(params, 'start', NOW + 1, controller_start=NOW, directory=tmp_path, mode=mode, firmware=firmware)
  assert step(cp, cs, sm, params, b, NOW + 110_000_000).operation == operation_for_mode(mode)
  b.observe([(NOW + 150_000_000, [(0x1fa, bytes.fromhex('2f02000006000000'), 1)])], NOW + 150_000_000)
  assert step(cp, cs, sm, params, b, NOW + 220_000_000).operation == CANCEL
  b.observe([(NOW + 250_000_000, [(0x1fa, bytes((0x2f, *firmware[:3])) + firmware[3].to_bytes(4, 'little'), 1)])], NOW + 250_000_000)
  assert step(cp, cs, sm, params, b, NOW + 330_000_000).operation == CANCEL
  assert b.request.deadline is None


@pytest.mark.parametrize('firmware', [BUILD10_TRIAL])
def test_trial_requires_explicit_mode_and_observed_identity_not_old_ui_request(firmware):
  for fields in ({}, {'mode': Mode.HANDS_DISPLAY.value}, {'mode': Mode.CLEAR_ONLY.value, 'firmwareIdentity': list(BUILD6)}):
    cp, cs, sm, params, b = setup_trial(firmware)
    params[REQUEST] = dict(action='start', issuedNs=NOW + 1, request=1, controllerStartNs=NOW, **fields)
    assert step(cp, cs, sm, params, b, NOW + 110_000_000).operation == CANCEL
    assert b.request.deadline is None


def test_build10_bundle_has_exact_profile_hash_scope_and_default_unchanged():
  assert DEFAULT_RELEASE_ID == 'build6'
  release = get_release('build10-warning-counter-logging')
  assets, manifest, profile = worker.load_release(release_id=release.id)
  assert len(assets[1]) == 1457180 and manifest['trial_only'] and manifest['raw_logging'] is True
  assert release.identity == BUILD10_TRIAL and release.source_commit == 'ea053a8b2e47228e9f7d32352c81fc75b8c11ea6'
  assert profile.region_end == 0x170000 == manifest['write_region'][1]
  assert profile.flash_program_width == 1 and manifest['boot_interface'] == 'SPIx4'
  assert selected_release(NS(get=lambda key: release.id)).id == release.id
  assert supported_modes(BUILD6) == (Mode.HANDS_DISPLAY,)
  assert supported_modes((2, 0, 0, 8)) == ()


@pytest.mark.parametrize('field,value', [('profile', 'product'), ('trial_only', False), ('trial_only', 1),
                                        ('raw_logging', False), ('raw_logging', 1)])
def test_trial_profile_metadata_is_pinned_independently_of_image_hash(tmp_path, field, value):
  release = get_release('build10-warning-counter-logging')
  for name in ('manifest.json', 'defender.bin'):
    shutil.copyfile(release.directory / name, tmp_path / name)
  manifest = json.loads((tmp_path / 'manifest.json').read_text())
  manifest[field] = value
  (tmp_path / 'manifest.json').write_text(json.dumps(manifest))
  with pytest.raises(ValueError, match='host-pinned release metadata'):
    worker.load_release(tmp_path, release_id=release.id)


@pytest.mark.parametrize('mode', supported_modes(BUILD10_TRIAL))
@pytest.mark.parametrize('firmware', [BUILD10_TRIAL])
def test_trial_expiry_cancels_once_without_restarting_same_request(tmp_path, mode, firmware):
  cp, cs, sm, params, b = setup_trial(firmware)
  enqueue(params, 'start', NOW + 1, controller_start=NOW, directory=tmp_path, mode=mode, firmware=firmware)
  assert step(cp, cs, sm, params, b, NOW + 110_000_000).operation == operation_for_mode(mode)
  end = b.request.deadline
  b.observe([(end, [(0x1fa, bytes((0x2f, *firmware[:3])) + firmware[3].to_bytes(4, 'little'), 1)])], end)
  assert step(cp, cs, sm, params, b, end).operation == CANCEL
  assert step(cp, cs, sm, params, b, end + 110_000_000).operation == CANCEL
