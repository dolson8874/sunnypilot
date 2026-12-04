"""Read-only inventory and compatibility check for external C3 USB Pandas."""

import json
import struct
from contextlib import closing

import usb1

from panda import McuType, Panda, PandaProtocolMismatch
from openpilot.selfdrive.pandad.pandad import TICI_DOS_USB_PORT, get_expected_signature


PANDA_BOOTSTUB_PID = 0xDDEE
USB_TIMEOUT_MS = 100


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
      if len(versions) != 8:
        return result | {"status": "invalid_protocol_response"}
      health_version, can_version = struct.unpack("<II", versions)
      result.update(health_version=health_version, can_version=can_version)
      if (health_version, can_version) != (Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION):
        return result | {"status": "protocol_mismatch"}

      try:
        expected_signature = get_expected_signature(McuType.H7)
      except OSError:
        return result | {"status": "firmware_reference_unavailable"}
      part_1, part_2 = read(0xD3, 64), read(0xD4, 64)
      if len(part_1) != 64 or len(part_2) != 64:
        return result | {"status": "invalid_signature_response"}
      status = "compatible" if part_1 + part_2 == expected_signature else "firmware_signature_mismatch"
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


def select_external_red_panda() -> str | None:
  with usb1.USBContext() as context:
    red_pandas = []
    for device in _external_usb_pandas(context):
      result = _probe_device(device)
      if result.get("hardware_type") == Panda.HW_TYPE_RED_PANDA.hex():
        red_pandas.append((device, result["status"]))

    if not red_pandas:
      return None
    if len(red_pandas) != 1:
      raise PandaProtocolMismatch("Expected one external Red Panda for KA4")

    device, status = red_pandas[0]
    if status != "compatible":
      raise PandaProtocolMismatch(f"External Red Panda is unavailable: {status}")

    serial = device.getSerialNumber()
    if len(serial) != 24:
      raise PandaProtocolMismatch("Invalid external Red Panda USB serial")
    return serial


if __name__ == "__main__":
  print(json.dumps({"external_pandas": probe_external_usb_pandas()}, indent=2))
