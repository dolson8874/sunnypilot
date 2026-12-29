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
    if self.id in ('build13-warning-adas-hold', 'build14-fr31-byte-trial'):
      expected.update(profile='warning_runtime_adas_hold', trial_only=True, raw_logging=True,
                      raw_sources=[4, 5, 6], adas_enabled=True, adas_hold=True,
                      original_m63_zero_precheck=False, warm_reset_history_retained=True,
                      c2_replay_enabled=True, c2_counter_policy='independent_next_cycle_prediction',
                      source_lease_ms=200, destination_lease_ms=200,
                      settings=dict(tick_ms=10, event_budget_ms=2000, pulse_window_ms=30, manual_ms=2000,
                                    display_ms=2000, quiet_ms=20, repeat_cap=3))
    if self.id == 'build14-fr31-byte-trial':
      expected.update(profile='warning_fr31_byte_trial_v1', byte_trial_enabled=True,
                      byte_can_id='0x1FC', byte_wire_version=1,
                      byte_kinds=dict(active='50', cancel='00'), byte_operations={'or': '01', 'masked_set': '02'},
                      byte_period_ms=40, byte_neutral_ms=200, byte_budget_ms=2000,
                      byte_crc='poly1D/init0/xorCC over bytes1..7',
                      byte_pdu_policy='previous qualified body + predicted counter + requested mask + regenerated CRC8',
                      settings=dict(tick_ms=10, event_budget_ms=2000, pulse_window_ms=30, manual_ms=2000,
                                    display_ms=2000, quiet_ms=20, repeat_cap=3, byte_cache_ms=50,
                                    adas_pending_ms=0, byte_budget_ms=2000, byte_can_id=508,
                                    byte_neutral_ms=200, adas_lease_ms=200, byte_lease_ms=200, byte_hz=25))
    return expected


RELEASES = {
  'build6': Release(
    'build6', 6, 1460968, '1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370', '27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0', BUNDLE_DIR,
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build6-v1',
  ),
  'build13-warning-adas-hold': Release(
    'build13-warning-adas-hold', 13, 1490908,
    'f34ca0ca753477c064fb201e40e6cf7f9c7e9d2e97e17a40095b82470646c77f',
    'f99ccab7acf53748765264efa22366eca084ecc4', BUNDLE_DIR / 'build13-warning-adas-hold',
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build13-trial-v1',
  ),
  'build14-fr31-byte-trial': Release(
    'build14-fr31-byte-trial', 14, 1505132,
    '3a6c6eaf5d70d311bc7d3f632035c1de4ed756edda56e1225acca6f567338497',
    'b600cd80ef3d9f4ee6b0621f038de04c80eb1343', BUNDLE_DIR / 'build14-fr31-byte-trial',
    write_region_end=0x170000, programmer_profile='flexrayGateway-xa7s50-mt25ql128-build14-trial-v1',
  ),
}

RETIRED_RELEASE_IDS = ('build10-warning-counter-logging', 'build11-warning-runtime-prototype', 'build3', 'build4', 'build5', 'build5-restore',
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
