"""Delivered helper integrity/provenance and rebuild selection; no hardware execution."""
import hashlib
import importlib.util
import json
from pathlib import Path
from dataclasses import replace

import pytest

from openpilot.selfdrive.car.landrover.fpga import programmer, tool_bundle, worker


ROOT = programmer.BUNDLED_TOOL_ROOT
NAME = 'spiOverJtag_xa7s50csga324_relay0_repeater_v1.bit'
DIGEST = 'af30bb157318a69effa7dfc5217b2e93ef402a302bc99fc05d3e909e0def089d'


def recipe():
  spec = importlib.util.spec_from_file_location('helper_rebuild_recipe', ROOT / 'rebuild.py')
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


def test_delivered_relay_helper_and_source_provenance_match_independent_pins():
  data = (ROOT / NAME).read_bytes()
  assert len(data) == tool_bundle.HELPER_BYTES == 319097
  assert hashlib.sha256(data).hexdigest() == tool_bundle.HELPER_SHA256 == DIGEST
  info = json.loads((ROOT / 'helper_info.json').read_text())
  assert info['source_commit'] == tool_bundle.HELPER_SOURCE_COMMIT == '9552042e9f22d84e9e2e994490482b9a87902c0e'
  assert info['upstream_commit'] == tool_bundle.SOURCE_COMMIT == '65b656e4f0b3a85bcf28e30702d0311abfb798d9'
  assert info['fpga_part'] == 'xa7s50csga324-1Q' and info['relay_level'] == 0
  assert info['flash'] == 'MT25QL128' and info['host_jtag_hz'] == 1000000
  assert info['flash_program_width'] == 1 and info['application_boot_width'] == 4
  assert not info['hardware_programming_tested'] and info['flexray_forwarding']
  assert not info['frame_modification'] and not info['logging'] and not info['can_protocol_transmit_or_ack']
  assert info['can_tx_level'] == info['can_standby_level'] == 1
  assert info['board_clock_hz'] == 12000000 and info['forwarding_clock_hz'] == 80000000
  assert not info['physical_can_noninterference_measured']
  assert len(info['inputs_sha256']) == 16
  for rel, expected in info['inputs_sha256'].items():
    path = Path(rel)
    assert not path.is_absolute() and '..' not in path.parts
    assert hashlib.sha256((ROOT / 'helper_source' / path).read_bytes()).hexdigest() == expected
  assert (ROOT / NAME).stat().st_mode & 0o022 == 0
  assert not (ROOT / 'spiOverJtag_xc7s50csga324.bit').exists()


def test_bit_header_and_idcode_are_for_the_configured_device():
  bit = (ROOT / NAME).read_bytes()
  n = int.from_bytes(bit[:2], 'big')
  pos = n + 2
  assert bit[pos:pos+2] == b'\x00\x01'
  pos += 2
  fields = {}
  while True:
    tag = chr(bit[pos]); pos += 1
    width = 4 if tag == 'e' else 2
    size = int.from_bytes(bit[pos:pos+width], 'big'); pos += width
    fields[tag] = bit[pos:pos+size]; pos += size
    assert len(fields[tag]) == size
    if tag == 'e':
      break
  assert pos == len(bit) and fields['b'] == b'xa7s50csga324\0'
  assert b'\xaa\x99\x55\x66' in fields['e']
  assert b'\x30\x01\x80\x01\x03\x62\xf0\x93' in fields['e']


def test_tool_metadata_keeps_helper_source_separate_and_build2_unchanged():
  metadata = json.loads((ROOT / 'build-info.json').read_text())
  assert metadata['source_commit'] == tool_bundle.SOURCE_COMMIT and metadata['source_modified']
  assert metadata['patches'][0]['sha256'] == tool_bundle.TOOL_PATCH_SHA256
  assert metadata['helper']['source_commit'] == tool_bundle.HELPER_SOURCE_COMMIT
  assert metadata['helper']['source_modified'] and not metadata['helper']['hardware_tested']
  assert metadata['files'][NAME] == {'bytes': 319097, 'sha256': DIGEST}
  _, release, profile = worker.load_release()
  assert profile.bridge.name == NAME and profile.bridge_bytes == 319097 and profile.frequency == 1000000
  assert release['firmware_version'] == '2.0.0' and release['build_id'] == 2
  assert release['boot_interface'] == 'SPIx4' and release['image_bytes'] == 1541500
  with pytest.raises(ValueError, match='length'):
    programmer.validate_profile(replace(profile, bridge_bytes=319098), release)


def test_tool_rebuild_copies_only_the_pinned_board_helper_and_sources(tmp_path):
  recipe().copy_helper(ROOT, tmp_path)
  assert (tmp_path / NAME).read_bytes() == (ROOT / NAME).read_bytes()
  assert (tmp_path / 'helper_info.json').is_file() and (tmp_path / 'helper_source').is_dir()
  assert not (tmp_path / 'spiOverJtag_xc7s50csga324.bit').exists()


def test_rebuild_refuses_corrupt_helper_instead_of_using_an_upstream_fallback(tmp_path):
  inputs = tmp_path / 'input'; inputs.mkdir()
  (inputs / NAME).write_bytes(b'incorrect helper')
  output = tmp_path / 'output'; output.mkdir()
  with pytest.raises(ValueError, match='integrity'):
    recipe().copy_helper(inputs, output)
  assert not list(output.iterdir())


def test_relay1_is_retained_but_missing_active_repeater_never_falls_back(tmp_path):
  legacy = ROOT / 'spiOverJtag_xa7s50csga324_relay1_v1.bit'
  assert legacy.stat().st_size == 271931
  assert hashlib.sha256(legacy.read_bytes()).hexdigest() == '70990acdfbc1cb1f692b59e31032ef2ede515e85229d4d16d2b7e4632478c9ab'
  legacy_info = json.loads((ROOT / 'helper_info-relay1.json').read_text())
  assert legacy_info['helper_revision'] == 'relay1-v1' and legacy_info['relay_level'] == 1
  for rel, expected in legacy_info['inputs_sha256'].items():
    assert hashlib.sha256((ROOT / 'helper_source' / rel).read_bytes()).hexdigest() == expected
  _, _, profile = worker.load_release()
  assert profile.bridge.name == NAME and profile.bridge != legacy
  with pytest.raises(FileNotFoundError):
    worker.load_release(profiles={profile.name: replace(profile, bridge=tmp_path / NAME)})


@pytest.mark.parametrize('same_size', [False, True])
def test_corrupt_active_helper_is_rejected_even_with_valid_legacy_present(tmp_path, same_size):
  _, _, profile = worker.load_release()
  damaged = tmp_path / NAME
  data = profile.bridge.read_bytes()
  damaged.write_bytes(bytes([data[0] ^ 1]) + data[1:] if same_size else data[:-1])
  with pytest.raises(ValueError):
    worker.load_release(profiles={profile.name: replace(profile, bridge=damaged)})
