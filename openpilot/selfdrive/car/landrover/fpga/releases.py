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
    if self.id == 'build10-warning-counter-logging':
      expected.update(profile='warning_counter_logging', trial_only=True, raw_logging=True,
                      raw_sources=[4, 5, 6], c2_replay_enabled=True,
                      c2_counter_policy='independent_next_cycle_prediction')
    if self.id == 'build11-warning-runtime-prototype':
      expected.update(profile='warning_runtime_prototype', trial_only=True, raw_logging=True,
                      raw_sources=[4, 5, 6], adas_enabled=False, source_lease_ms=200, destination_lease_ms=200,
                      settings=dict(tick_ms=10, event_budget_ms=2000, pulse_window_ms=30, manual_ms=2000,
                                    display_ms=2000, quiet_ms=20, repeat_cap=3))
    return expected


RELEASES = {
  'build6': Release(
    'build6', 6, 1460968, '1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370', '27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0', BUNDLE_DIR,
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build6-v1',
  ),
  'build10-warning-counter-logging': Release(
    'build10-warning-counter-logging', 10, 1457180, '0958fda6038ac23cca5e53f61a645557983dc26ba754bbcbe8dd19576775e6af',
    'ea053a8b2e47228e9f7d32352c81fc75b8c11ea6', BUNDLE_DIR / 'build10-warning-counter-logging',
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build10-trial-v1',
  ),
  'build11-warning-runtime-prototype': Release(
    'build11-warning-runtime-prototype', 11, 1490908,
    'c6aa064a5620a2824a19e025099f228110d3d92e11fb33699d07a04d27e6e297',
    '5be935e20b44dae461fe3f5a54fcd4e307172d7f', BUNDLE_DIR / 'build11-warning-runtime-prototype',
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build11-trial-v1',
  ),

}

RETIRED_RELEASE_IDS = ('build3', 'build4', 'build5', 'build5-restore',
                       'build7-warning-test-nolog', 'build9-warning-cache-logging')


def get_release(release_id=DEFAULT_RELEASE_ID):
  if not isinstance(release_id, str) or release_id not in RELEASES:
    raise ValueError('Unsupported Defender FPGA firmware selection')
  return RELEASES[release_id]


def selected_release(params):
  value = params.get(RELEASE_PARAM)
  # Retired saved selections resolve read-only to the normal/restore image.
  # Old jobs still fail get_release(); migration never starts a flash write.
  return get_release(DEFAULT_RELEASE_ID if value is None or value in RETIRED_RELEASE_IDS else value)
