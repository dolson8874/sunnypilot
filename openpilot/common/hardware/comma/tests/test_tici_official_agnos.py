"""C3 deployment and hardware configuration checks with no device operations."""
import copy
import json
from pathlib import Path
from unittest.mock import mock_open, patch

import pytest

from openpilot.common.hardware.comma import agnos, amplifier, hardware, starpilot_agnos, tici_agnos

ROOT = Path(__file__).resolve().parents[5]


def copy_deployment(root, version="20.8-sunnypilot.2"):
  root.mkdir(parents=True, exist_ok=True)
  (root / "launch_env.sh").write_text(f'export AGNOS_VERSION="{version}"\n')
  for relative in (tici_agnos.OFFICIAL_MANIFEST, tici_agnos.LEGACY_MANIFEST):
    dest = root / relative
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_bytes((ROOT / relative).read_bytes())


def test_legacy_import_shares_policy_state():
  assert starpilot_agnos is tici_agnos
  with patch.object(tici_agnos, "require_supported_device", side_effect=RuntimeError("blocked")):
    with pytest.raises(RuntimeError, match="blocked"):
      starpilot_agnos.require_supported_device()


@pytest.mark.parametrize("version,relative", [
  ("20.8-sunnypilot.2", tici_agnos.OFFICIAL_MANIFEST),
  ("20.9-sunnypilot.unknown", tici_agnos.OFFICIAL_MANIFEST),
  ("20.8.3", tici_agnos.LEGACY_MANIFEST),
])
def test_manifest_selected_from_candidate_version(tmp_path, version, relative):
  copy_deployment(tmp_path, version)
  assert tici_agnos.manifest_path(tmp_path) == tmp_path / relative
  if "unknown" in version:
    with pytest.raises(RuntimeError, match="Unreviewed"):
      agnos.load_manifest(str(tmp_path / relative))
  else:
    assert len(agnos.load_manifest(str(tmp_path / relative))) == 7


def test_official_manifest_never_falls_back_to_legacy(tmp_path):
  copy_deployment(tmp_path)
  (tmp_path / tici_agnos.OFFICIAL_MANIFEST).unlink()
  assert (tmp_path / tici_agnos.LEGACY_MANIFEST).is_file()
  with pytest.raises(FileNotFoundError):
    agnos.load_manifest(str(tici_agnos.manifest_path(tmp_path)))
  with pytest.raises(RuntimeError):
    agnos.load_manifest(str(tmp_path / tici_agnos.LEGACY_MANIFEST))


@pytest.mark.parametrize("field,new_value", [
  ("size", 2147483648 + 4096), ("full_check", True),
  ("hash_raw", "0" * 64), ("hash", "1" * 64),
])
def test_release_binding_rejects_modified_images(field, new_value):
  value = json.loads((ROOT / tici_agnos.OFFICIAL_MANIFEST).read_text())
  value[-1][field] = new_value
  with pytest.raises(RuntimeError):
    tici_agnos.validate_manifest(value, "20.8-sunnypilot.2")


def test_release_binding_rejects_other_valid_release_at_same_url():
  value = json.loads((ROOT / tici_agnos.OFFICIAL_MANIFEST).read_text())
  value[-1]["hash"] = value[-1]["hash_raw"] = "a" * 64
  value[-1]["url"] = "https://huggingface.co/sunnypilot/agnos/resolve/main/system-" + "a" * 64 + ".img.xz"
  tici_agnos.validate_partition(value[-1])
  with pytest.raises(RuntimeError, match="mismatched"):
    tici_agnos.validate_manifest(value, "20.8-sunnypilot.2")


def test_official_boot_chain_matches_existing_c3_not_c3x():
  official = json.loads((ROOT / tici_agnos.OFFICIAL_MANIFEST).read_text())
  legacy = json.loads((ROOT / tici_agnos.LEGACY_MANIFEST).read_text())
  by_name = {p["name"]: p for p in legacy}
  for part in official:
    if part["name"] in tici_agnos.C3_BOOTCHAIN:
      assert all(part[key] == by_name[part["name"]][key] for key in ("size", "hash_raw", "has_ab"))
      broken = copy.deepcopy(part)
      broken["hash_raw"] = "b" * 64
      with pytest.raises(RuntimeError, match="boot chain"):
        tici_agnos.validate_partition(broken)


@pytest.mark.parametrize("device", ["tici", "tizi", "mici"])
def test_hardware_initialization_usb_and_ir_are_device_scoped(device):
  hw = hardware.HardwareComma()
  with patch.object(hw, "get_device_type", return_value=device), \
       patch.object(hw, "amplifier", None), \
       patch.object(hardware, "gpio_init"), patch.object(hardware, "gpio_set"), \
       patch.object(hardware, "sudo_write") as write, patch.object(hardware, "affine_irq") as irq, \
       patch.object(hardware.subprocess, "run"), patch.object(hardware.subprocess, "call"), \
       patch.object(hardware.subprocess, "check_output", return_value="123"):
    hw.initialize_hardware()
    usb_irqs = [c.args for c in irq.call_args_list if c.args[1].startswith("xhci")]
    assert usb_irqs == ([(3, "xhci-hcd:usb3"), (3, "xhci-hcd:usb1")] if device == "tici" else [])
    usb_writes = [c.args for c in write.call_args_list if "/usb" in c.args[1]]
    assert usb_writes == ([("on", "/sys/bus/usb/devices/usb1/power/control")] if device == "tici" else [])
    with patch("builtins.open", mock_open()) as opened:
      hw.set_ir_power(50)
      assert opened.call_count == (0 if device in ("tici", "tizi") else 3)


@pytest.mark.parametrize("device", ["tici", "tizi", "mici"])
def test_dfu_wait_only_for_c3(device):
  hw = hardware.HardwareComma()
  with patch.object(hw, "get_device_type", return_value=device), \
       patch.object(hardware, "gpio_init"), patch.object(hardware, "gpio_set"), \
       patch.object(hardware.time, "sleep") as sleep:
    hw.recover_internal_panda()
    assert [call.args[0] for call in sleep.call_args_list] == ([0.01, 0.01, 3] if device == "tici" else [0.01, 0.01])


@pytest.mark.parametrize("device", ["comma tici\x00", "comma tizi\x00", "comma mici\x00"])
def test_amplifier_configuration_without_i2c(device):
  amp = amplifier.Amplifier()
  with patch("builtins.open", mock_open(read_data=device)), patch.object(amp, "set_configs", return_value=True) as configure:
    assert amp.initialize_configuration()
  values = configure.call_args.args[0]
  assert values[0] == amp._get_shutdown_config(True)
  assert values[-1] == amp._get_shutdown_config(False)
  assert values[1:-1] == (amplifier.TICI_CONFIG if "tici" in device else amplifier.CONFIG)


def test_updated_prepares_official_manifest_without_slot_activation():
  from openpilot.system.updated import updated
  with patch.object(updated, "OVERLAY_MERGED", str(ROOT)), \
       patch.object(updated.HARDWARE, "get_os_version", return_value="20.8.3"), \
       patch.object(updated, "set_consistent_flag"), \
       patch.object(agnos, "get_target_slot_number", return_value=1), \
       patch.object(agnos, "flash_agnos_update") as flash, \
       patch.object(agnos, "swap", side_effect=AssertionError("background swap")):
    updated.handle_agnos_update()
  assert flash.call_args.args[0].endswith("/agnos_tici.json")
  assert flash.call_args.args[1] == 1


def test_fork_updater_keeps_its_existing_branch_destination():
  from openpilot.system.updated.updated import Updater
  assert object.__new__(Updater).target_branch == tici_agnos.UPDATE_BRANCH
