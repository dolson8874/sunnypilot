"""Read-only inventory and compatibility check for external C3 USB Pandas."""

import json
import struct
from contextlib import closing
from dataclasses import dataclass, field

import usb1

from panda import McuType, Panda, PandaProtocolMismatch
from openpilot.selfdrive.pandad.pandad import TICI_DOS_USB_PORT, get_expected_signature


PANDA_BOOTSTUB_PID = 0xDDEE
USB_TIMEOUT_MS = 100
UPDATABLE_STATUSES = frozenset({"legacy_protocol", "protocol_mismatch", "firmware_signature_mismatch"})


@dataclass(frozen=True)
class ExternalRedPanda:
  serial: str = field(repr=False)
  usb_port: tuple[int, tuple[int, ...]]
  status: str


def _probe_device(device: usb1.USBDevice) -> dict:
  bus = device.getBusNumber()
  ports = tuple(device.getPortNumberList())
  product = device.getProductID()
  result = {"port": f"{bus}-" + ".".join(map(str, ports)), "vid": f"{device.getVendorID():04x}", "pid": f"{product:04x}"}
  if product == PANDA_BOOTSTUB_PID:
    return result | {"status": "bootstub"}

  # Panda() also resets communications and changes CAN settings. Only issue the metadata reads here.
  try:
    with closing(device.open()) as handle:
      def read(request: int, length: int) -> bytes:
        return bytes(handle.controlRead(Panda.REQUEST_IN, request, 0, 0, length, timeout=USB_TIMEOUT_MS))

      hardware_type = read(0xC1, 1)
      if len(hardware_type) != 1:
        return result | {"status": "invalid_hardware_response"}
      result["hardware_type"] = hardware_type.hex()
      if hardware_type != Panda.HW_TYPE_RED_PANDA:
        return result | {"status": "other_panda"}

      versions = read(0xDD, 8)
      result["protocol_length"] = len(versions)
      if len(versions) not in (3, 8):
        return result | {"status": "invalid_protocol_response"}
      legacy_protocol = len(versions) == 3
      protocol_matches = False
      if not legacy_protocol:
        health_version, can_version = struct.unpack("<II", versions)
        result.update(health_version=health_version, can_version=can_version)
        protocol_matches = (health_version, can_version) == (Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION)

      try:
        expected_signature = get_expected_signature(McuType.H7)
      except OSError:
        return result | {"status": "firmware_reference_unavailable"}
      if len(expected_signature) != 128:
        return result | {"status": "firmware_reference_unavailable"}
      part_1, part_2 = read(0xD3, 64), read(0xD4, 64)
      if len(part_1) != 64 or len(part_2) != 64:
        return result | {"status": "invalid_signature_response"}
      signature_matches = part_1 + part_2 == expected_signature
      if not protocol_matches:
        status = "protocol_signature_conflict" if signature_matches else ("legacy_protocol" if legacy_protocol else "protocol_mismatch")
      else:
        status = "compatible" if signature_matches else "firmware_signature_mismatch"
      return result | {"status": status}
  except usb1.USBError as exc:
    return result | {"status": "usb_error", "error": type(exc).__name__}


def _external_usb_pandas(context: usb1.USBContext):
  return (
    device for device in context.getDeviceList(skip_on_error=True)
    if device.getVendorID() in Panda.USB_VIDS and device.getProductID() in Panda.USB_PIDS
    and (device.getBusNumber(), tuple(device.getPortNumberList())) != TICI_DOS_USB_PORT
  )


def probe_external_usb_pandas() -> list[dict]:
  with usb1.USBContext() as context:
    return [_probe_device(device) for device in _external_usb_pandas(context)]


def detect_external_red_panda() -> ExternalRedPanda | None:
  with usb1.USBContext() as context:
    candidates = []
    for device in _external_usb_pandas(context):
      result = _probe_device(device)
      if result["status"] != "other_panda":
        candidates.append((device, result))

    if not candidates:
      return None
    if len(candidates) != 1:
      raise PandaProtocolMismatch("Multiple external Panda candidates")
    device, result = candidates[0]
    status = result["status"]
    if status != "compatible" and status not in UPDATABLE_STATUSES:
      detail = result.get("error") or status
      if "protocol_length" in result:
        detail += f" ({result['protocol_length']} protocol bytes)"
      raise PandaProtocolMismatch(f"USB {result['port']}: {detail}")

    serial = device.getSerialNumber()
    ports = tuple(device.getPortNumberList())
    if not serial or len(serial) != 24 or not ports:
      raise PandaProtocolMismatch("Invalid external Red Panda USB identity")
    return ExternalRedPanda(serial, (device.getBusNumber(), ports), status)


if __name__ == "__main__":
  print(json.dumps({"external_pandas": probe_external_usb_pandas()}, indent=2))
