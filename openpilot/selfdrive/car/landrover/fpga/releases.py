"""Approved Defender image choices; no device I/O or automatic rollback."""

from dataclasses import dataclass
from pathlib import Path

from opendbc.car.landrover.firmware_bundle import BUNDLE_DIR

DEFAULT_RELEASE_ID = 'build6'
RELEASE_PARAM = 'DefenderFpgaFirmwareRelease'


@dataclass(frozen=True)
class Release:
  id: str
  build_id: int
  image_bytes: int
  image_sha256: str
  source_commit: str
  directory: Path
  firmware_version: str = '2.0.0'
  write_region_end: int = 0x180000
  programmer_profile: str = 'flexrayGateway-xa7s50-mt25ql128-v1'

  @property
  def identity(self):
    return (*(int(v) for v in self.firmware_version.split('.')), self.build_id)

  @property
  def label(self):
    return f'{self.firmware_version} / build {self.build_id}'

  @property
  def expected_manifest(self):
    expected = {
      'firmware_version': self.firmware_version,
      'build_id': self.build_id,
      'image_bytes': self.image_bytes,
      'source_commit': self.source_commit,
      'fpga_part': 'xa7s50csga324-1Q',
      'write_region': [0, self.write_region_end],
      'programmer_profile': self.programmer_profile,
      'board_model': 'flexrayGateway',
      'board_revision': None,
    }
    if self.id == 'build7-warning-test-nolog':
      expected.update(profile='warning_test_nolog', trial_only=True, raw_logging=False)
    elif self.id == 'build9-warning-cache-logging':
      expected.update(profile='warning_cache_logging', trial_only=True, raw_logging=True,
                      raw_sources=[4, 5, 6], c2_replay_enabled=True)
    return expected


RELEASES = {
  'build9-warning-cache-logging': Release(
    'build9-warning-cache-logging', 9, 1502020, '2b70db849f9be859cb2d1590690817dfa330308ec6f235f4a8cb45a799ff7a8c',
    '4dc8f1d2bb9f0415c3754309078968956b0c4aef', BUNDLE_DIR / 'build9-warning-cache-logging',
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build9-trial-v1',
  ),
  'build7-warning-test-nolog': Release(
    'build7-warning-test-nolog', 7, 588640, 'e6ffd92cac4582c8d2c265a66fa7181b55b7b08ecb1f6a80172c77420b0498d6',
    '38edab76b7451f41971069f35e90a86edc0124f8', BUNDLE_DIR / 'build7-warning-test-nolog',
    write_region_end=0x90000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build7-trial-v1',
  ),
  'build6': Release(
    'build6', 6, 1460968, '1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370', '27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0', BUNDLE_DIR,
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build6-v1',
  ),
  'build5': Release(
    'build5', 5, 1456984, '93b2b6c2445df69e11a719d0d8100893a82e2a108ad1a9fe3185f621300b645d', 'faf833239bc8382bdade462ec0ba7224f360a521', BUNDLE_DIR / 'build5',
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build5-v1',
  ),
}


def get_release(release_id=DEFAULT_RELEASE_ID):
  if not isinstance(release_id, str) or release_id not in RELEASES:
    raise ValueError('Unsupported Defender FPGA firmware selection')
  return RELEASES[release_id]


def selected_release(params):
  value = params.get(RELEASE_PARAM)
  # Retired update choices resolve to build6. A distinct stored restore token
  # separates new build5 restoration from the former build5 update default.
  # The retired build3 restore choice resolves to build5. No write is started.
  if value == 'build5-restore' or value == 'build3':
    return get_release('build5')
  return get_release(DEFAULT_RELEASE_ID if value is None or value in ('build4', 'build5') else value)
