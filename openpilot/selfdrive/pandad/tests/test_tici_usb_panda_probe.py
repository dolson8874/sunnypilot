import struct
from unittest.mock import MagicMock, call

import pytest
import usb1

from panda import McuType, Panda, PandaProtocolMismatch
from openpilot.selfdrive.pandad import tici_usb_panda_probe as probe


SIGNATURE = bytes(range(128))


def usb_device(ports=(1, 3), *, product=0xDDCC, vendor=0x3801, hardware_type=Panda.HW_TYPE_RED_PANDA, bus=1):
  device = MagicMock(spec=usb1.USBDevice)
  device.getBusNumber.return_value = bus
  device.getPortNumberList.return_value = list(ports)
  device.getProductID.return_value = product
  device.getVendorID.return_value = vendor
  device.getSerialNumber.return_value = "ABCDEF0123456789ABCDEF01"

  handle = MagicMock(spec=usb1.USBDeviceHandle)
  replies = {
    0xC1: hardware_type,
    0xDD: struct.pack("<II", Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION),
    0xD3: SIGNATURE[:64],
    0xD4: SIGNATURE[64:],
  }
  handle.controlRead.side_effect = lambda request_type, request, value, index, length, timeout: replies[request]
  device.open.return_value = handle
  return device, handle, replies


def test_external_probe_excludes_internal_port_and_uses_only_metadata_reads(monkeypatch):
  internal, _, _ = usb_device(ports=(1, 2), hardware_type=Panda.HW_TYPE_DOS)
  unrelated, _, _ = usb_device(vendor=0x0483)
  bootstub, _, _ = usb_device(ports=(1, 4), product=0xDDEE)
  red, handle, _ = usb_device()
  context = MagicMock(spec=usb1.USBContext)
  context.__enter__.return_value = context
  context.getDeviceList.return_value = [internal, unrelated, bootstub, red]
  monkeypatch.setattr(probe.usb1, "USBContext", lambda: context)
  expected_signature = MagicMock(return_value=SIGNATURE)
  monkeypatch.setattr(probe, "get_expected_signature", expected_signature)

  assert probe.probe_external_usb_pandas() == [
    {"port": "1-1.4", "vid": "3801", "pid": "ddee", "status": "bootstub"},
    {"port": "1-1.3", "vid": "3801", "pid": "ddcc", "hardware_type": Panda.HW_TYPE_RED_PANDA.hex(),
     "health_version": Panda.HEALTH_PACKET_VERSION, "can_version": Panda.CAN_PACKET_VERSION, "status": "compatible"},
  ]
  for skipped in (internal, unrelated, bootstub):
    skipped.open.assert_not_called()
  expected_signature.assert_called_once_with(McuType.H7)
  assert handle.method_calls == [
    call.controlRead(Panda.REQUEST_IN, request, 0, 0, length, timeout=probe.USB_TIMEOUT_MS)
    for request, length in [(0xC1, 1), (0xDD, 8), (0xD3, 64), (0xD4, 64)]
  ] + [call.close()]


@pytest.mark.parametrize("request_code,payload,status", [
  (0xC1, b"", "invalid_hardware_response"),
  (0xC1, Panda.HW_TYPE_DOS, "other_panda"),
  (0xDD, b"\0", "invalid_protocol_response"),
  (0xDD, b"\0" * 8, "protocol_mismatch"),
  (0xD3, b"", "invalid_signature_response"),
  (0xD3, b"\0" * 64, "firmware_signature_mismatch"),
])
def test_incompatible_devices_close_without_writing(monkeypatch, request_code, payload, status):
  monkeypatch.setattr(probe, "get_expected_signature", lambda mcu: SIGNATURE)
  device, handle, replies = usb_device()
  replies[request_code] = payload
  assert probe._probe_device(device)["status"] == status
  handle.close.assert_called_once()
  handle.controlWrite.assert_not_called()
  handle.bulkWrite.assert_not_called()
  handle.claimInterface.assert_not_called()


def test_missing_firmware_reference_and_usb_permission_are_reported(monkeypatch):
  expected_signature = MagicMock(side_effect=FileNotFoundError)
  monkeypatch.setattr(probe, "get_expected_signature", expected_signature)
  device, handle, _ = usb_device()
  assert probe._probe_device(device)["status"] == "firmware_reference_unavailable"
  assert handle.controlRead.call_count == 2
  handle.close.assert_called_once()

  device.open.side_effect = usb1.USBErrorAccess
  result = probe._probe_device(device)
  assert result["status"] == "usb_error"
  assert result["error"] == "USBErrorAccess"


def test_selects_one_compatible_red_panda(monkeypatch):
  dos, _, _ = usb_device(ports=(1, 2), hardware_type=Panda.HW_TYPE_DOS)
  non_red, _, _ = usb_device(ports=(1, 4), hardware_type=Panda.HW_TYPE_TRES)
  red, red_handle, replies = usb_device()
  another_red, _, _ = usb_device(ports=(1, 5))
  context = MagicMock(spec=usb1.USBContext)
  context.__enter__.return_value = context
  monkeypatch.setattr(probe.usb1, "USBContext", lambda: context)
  monkeypatch.setattr(probe, "get_expected_signature", lambda mcu: SIGNATURE)

  context.getDeviceList.return_value = [dos, non_red]
  assert probe.select_external_red_panda() is None

  context.getDeviceList.return_value += [red]
  assert probe.select_external_red_panda() == red.getSerialNumber.return_value
  red_handle.controlWrite.assert_not_called()
  dos.open.assert_not_called()

  red.getSerialNumber.return_value = ""
  with pytest.raises(PandaProtocolMismatch, match="Invalid external Red Panda USB serial"):
    probe.select_external_red_panda()

  replies[0xDD] = b"\0" * 8
  with pytest.raises(PandaProtocolMismatch, match="protocol_mismatch"):
    probe.select_external_red_panda()

  context.getDeviceList.return_value += [another_red]
  with pytest.raises(PandaProtocolMismatch, match="Expected one external Red Panda"):
    probe.select_external_red_panda()
