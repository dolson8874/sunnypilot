"""Approved Defender image choices; no device I/O or automatic rollback."""

from dataclasses import dataclass
from pathlib import Path

from opendbc.car.landrover.firmware_bundle import BUNDLE_DIR

DEFAULT_RELEASE_ID = 'build4'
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

  @property
  def identity(self):
    return (*(int(v) for v in self.firmware_version.split('.')), self.build_id)

  @property
  def label(self):
    return f'{self.firmware_version} / build {self.build_id}'

  @property
  def expected_manifest(self):
    return {
      'firmware_version': self.firmware_version,
      'build_id': self.build_id,
      'image_bytes': self.image_bytes,
      'source_commit': self.source_commit,
      'fpga_part': 'xa7s50csga324-1Q',
      'write_region': [0, 0x180000],
      'board_model': 'flexrayGateway',
      'board_revision': None,
    }


RELEASES = {
  'build4': Release(
    'build4', 4, 1544652, '7100a6393fa743abf63416b824dcd3b431a0890a5ecec6c13117db071dd8395c', 'de665b3deb042319d9afe3f979a85525ba993881', BUNDLE_DIR
  ),
  'build3': Release(
    'build3', 3, 1542508, '6f9101d75a3f4114589ba00635d2236555443a3233709138882b49fa370ce49b', 'fe1d12378831a1622be7ae8d77bf904e0d5d10bd', BUNDLE_DIR / 'build3'
  ),
}


def get_release(release_id=DEFAULT_RELEASE_ID):
  if not isinstance(release_id, str) or release_id not in RELEASES:
    raise ValueError('Unsupported Defender FPGA firmware selection')
  return RELEASES[release_id]


def selected_release(params):
  value = params.get(RELEASE_PARAM)
  # Missing values use the new default; malformed saved choices fail closed.
  return get_release(DEFAULT_RELEASE_ID if value is None else value)
