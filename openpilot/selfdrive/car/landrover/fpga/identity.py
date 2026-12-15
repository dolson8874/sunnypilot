"""Read-only fixed firmware identification record; no SPI capture dependency."""
from dataclasses import dataclass

DIAGNOSTIC_ID = 0x1FA


@dataclass(frozen=True)
class FirmwareIdentity:
  major: int
  minor: int
  patch: int
  build_id: int

  @property
  def version(self):
    return f'{self.major}.{self.minor}.{self.patch}'


def decode_firmware(address, bus, data, expected_bus):
  if bus != expected_bus or address != DIAGNOSTIC_ID or len(data) != 8 or data[0] != 0x2F:
    return None
  return FirmwareIdentity(data[1], data[2], data[3], int.from_bytes(data[4:8], 'little'))
