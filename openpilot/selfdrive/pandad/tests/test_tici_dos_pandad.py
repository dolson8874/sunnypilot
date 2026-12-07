from unittest.mock import MagicMock, patch

import pytest

from panda import McuType, Panda, PandaProtocolMismatch
from openpilot.selfdrive.pandad import pandad, tici_usb_panda_probe
from openpilot.selfdrive.selfdrived import alertmanager


SERIAL = "ABCDEF0123456789ABCDEF01"
SIGNATURE = b"panda-signature"


@pytest.fixture
def dos(monkeypatch):
  board = MagicMock()
  board.__enter__.return_value = board
  board.bootstub = False
  board.get_type.return_value = Panda.HW_TYPE_DOS
  board.get_signature.return_value = SIGNATURE
  board.get_packets_versions.return_value = (Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION)
  board.get_usb_serial.return_value = SERIAL
  board.health.return_value = {"heartbeat_lost": False}
  usb_list = MagicMock(return_value=[SERIAL])
  open_panda = MagicMock(return_value=board)
  open_panda.usb_list = usb_list
  open_panda.HW_TYPE_DOS = Panda.HW_TYPE_DOS
  open_panda.HEALTH_PACKET_VERSION = Panda.HEALTH_PACKET_VERSION
  open_panda.CAN_PACKET_VERSION = Panda.CAN_PACKET_VERSION
  monkeypatch.setattr(pandad, "Panda", open_panda)
  monkeypatch.setattr(pandad, "get_expected_signature", MagicMock(return_value=SIGNATURE))
  return board, open_panda


def test_dos_selects_internal_usb_and_f4_image(dos):
  board, open_panda = dos
  assert pandad.prepare_tici_panda() == SERIAL
  open_panda.usb_list.assert_called_once_with(usb_port=(1, (1, 2)))
  open_panda.assert_called_once_with(SERIAL, disable_checks=False, usb_port=(1, (1, 2)))
  pandad.get_expected_signature.assert_called_once_with(McuType.F4)
  board.flash.assert_not_called()


def test_dos_updates_legacy_firmware_with_f4_image(dos):
  board, _ = dos
  board.get_signature.side_effect = [b"legacy", SIGNATURE]
  assert pandad.prepare_tici_panda() == SERIAL
  board.flash.assert_called_once_with(fn=pandad.os.path.join(pandad.FW_PATH, McuType.F4.config.app_fn))


@pytest.mark.parametrize("failure", ["type", "signature", "protocol"])
def test_dos_refuses_incompatible_firmware(dos, failure):
  board, _ = dos
  if failure == "type":
    board.get_type.return_value = Panda.HW_TYPE_TRES
  elif failure == "signature":
    board.get_signature.return_value = b"legacy"
  else:
    board.get_packets_versions.return_value = (0, 0)
  with pytest.raises(PandaProtocolMismatch):
    pandad.prepare_tici_panda()
  if failure != "signature":
    board.flash.assert_not_called()


@pytest.mark.parametrize("mcu_type", [McuType.F4, McuType.H7])
def test_dos_recovers_only_f4_on_the_internal_port(dos, mcu_type):
  _, open_panda = dos
  open_panda.usb_list.return_value = []
  dfu_serial = "AABBCCDDEEFF"
  with patch.object(pandad, "PandaDFU") as dfu:
    dfu.usb_list.return_value = [dfu_serial]
    bootloader = dfu.return_value.__enter__.return_value
    bootloader.get_mcu_type.return_value = mcu_type
    if mcu_type == McuType.H7:
      with pytest.raises(PandaProtocolMismatch):
        pandad.prepare_tici_panda()
      bootloader.recover.assert_not_called()
    else:
      assert pandad.prepare_tici_panda() is None
      bootloader.recover.assert_called_once_with()
    dfu.usb_list.assert_called_once_with(usb_port=(1, (1, 2)))
    dfu.assert_called_once_with(dfu_serial, usb_port=(1, (1, 2)))


@pytest.mark.parametrize("platform,red_present,expected_args", [
  (None, True, []),
  ("LANDROVER_RANGE_ROVER_2017", True, []),
  ("KIA_CARNIVAL_4TH_GEN", False, None),
  ("KIA_CARNIVAL_4TH_GEN", True, ["--tici-red-panda", "external-red-serial"]),
])
def test_tici_pandad_selects_one_vehicle_can_source(monkeypatch, platform, red_present, expected_args):
  params = MagicMock()
  params.get.return_value = {"platform": platform} if platform else None
  monkeypatch.setattr(pandad, "Params", lambda: params)
  monkeypatch.setattr(pandad.HARDWARE, "get_device_type", lambda: "tici")
  monkeypatch.setattr(pandad, "prepare_tici_panda", prepare_dos := MagicMock(return_value=SERIAL))
  red = tici_usb_panda_probe.ExternalRedPanda("external-red-serial", (3, (1,)), "compatible")
  monkeypatch.setattr(tici_usb_panda_probe, "detect_external_red_panda", find_red := MagicMock(
    return_value=red if red_present else None))
  monkeypatch.setattr(alertmanager, "set_offroad_alert", MagicMock())
  monkeypatch.setattr(pandad.subprocess, "Popen", popen := MagicMock())
  monkeypatch.setenv("MANAGER_DAEMON", "test")
  monkeypatch.setattr(pandad.signal, "signal", install_handler := MagicMock())

  sleeps = 0

  def wait(_):
    nonlocal sleeps
    sleeps += 1
    # An external session that has exited must stay disconnected through another loop.
    if sleeps == (2 if platform == "KIA_CARNIVAL_4TH_GEN" and red_present else 1):
      install_handler.call_args.args[1](pandad.signal.SIGINT, None)

  monkeypatch.setattr(pandad.time, "sleep", wait)
  pandad.main()

  if expected_args is None:
    popen.assert_not_called()
  else:
    assert popen.call_args.args[0] == ["./pandad", SERIAL, *expected_args]
    popen.assert_called_once()
    prepare_dos.assert_called_once()
  assert find_red.call_count == (1 if platform == "KIA_CARNIVAL_4TH_GEN" else 0)
  prepare_dos.assert_called_once()


@pytest.mark.parametrize("port,board_type,after_valid", [
  ((3, (1,)), Panda.HW_TYPE_RED_PANDA, True),
  ((3, (1,)), Panda.HW_TYPE_RED_PANDA, False),
  ((3, (1,)), Panda.HW_TYPE_DOS, True),
  ((1, (1, 2)), Panda.HW_TYPE_RED_PANDA, True),
])
def test_flash_confines_h7_to_port_and_serial_and_verifies_app(monkeypatch, port, board_type, after_valid):
  red = tici_usb_panda_probe.ExternalRedPanda(SERIAL, port, "legacy_protocol")
  board = MagicMock(bootstub=False)
  board.__enter__.return_value = board
  board.get_type.return_value = board_type
  board.get_usb_serial.return_value = SERIAL
  board.get_packets_versions.return_value = (Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION) if after_valid else (0, 0)
  board.get_signature.return_value = b"a" * 128
  monkeypatch.setattr(pandad, "Panda", open_panda := MagicMock(return_value=board))
  open_panda.HW_TYPE_RED_PANDA = Panda.HW_TYPE_RED_PANDA
  open_panda.HEALTH_PACKET_VERSION = Panda.HEALTH_PACKET_VERSION
  open_panda.CAN_PACKET_VERSION = Panda.CAN_PACKET_VERSION
  monkeypatch.setattr(pandad, "get_expected_signature", lambda mcu: b"a" * 128)

  if port != pandad.TICI_DOS_USB_PORT and board_type == Panda.HW_TYPE_RED_PANDA and after_valid:
    pandad.flash_tici_red_panda(red)
  else:
    with pytest.raises(PandaProtocolMismatch):
      pandad.flash_tici_red_panda(red)

  if port == pandad.TICI_DOS_USB_PORT:
    open_panda.assert_not_called()
  else:
    open_panda.assert_called_once_with(SERIAL, disable_checks=False, usb_port=port)
  if port != pandad.TICI_DOS_USB_PORT and board_type == Panda.HW_TYPE_RED_PANDA:
    board.flash.assert_called_once_with(fn=pandad.os.path.join(pandad.FW_PATH, McuType.H7.config.app_fn))
  else:
    board.flash.assert_not_called()


@pytest.mark.parametrize("case", ["success", "failed", "unconfirmed", "expired", "onroad", "engaged", "ambiguous"])
def test_ka4_first_connection_updates_only_in_armed_session(monkeypatch, case):
  port = (3, (1,))
  outdated = tici_usb_panda_probe.ExternalRedPanda("external-red-serial", port, "legacy_protocol")
  options = {"CarPlatformBundle": {"platform": "KIA_CARNIVAL_4TH_GEN"}, "IsOffroad": True}
  if case not in ("unconfirmed",):
    options["TiciRedPandaUpdateUntil"] = 99 if case == "expired" else 110
  if case == "onroad":
    options["IsOffroad"] = False
  elif case == "engaged":
    options["IsEngaged"] = True
  params = MagicMock()
  params.get.side_effect = options.get
  params.get_bool.side_effect = lambda key: bool(options.get(key))
  params.remove.side_effect = lambda key: options.pop(key, None)
  monkeypatch.setattr(pandad, "Params", lambda: params)
  monkeypatch.setattr(pandad.HARDWARE, "get_device_type", lambda: "tici")
  monkeypatch.setattr(pandad, "prepare_tici_panda", prepare_dos := MagicMock(return_value=SERIAL))
  response = PandaProtocolMismatch("Multiple external Panda candidates") if case == "ambiguous" else outdated
  monkeypatch.setattr(tici_usb_panda_probe, "detect_external_red_panda", find_red := MagicMock(side_effect=[None, *[response] * 3]))
  monkeypatch.setattr(alertmanager, "set_offroad_alert", report := MagicMock())
  monkeypatch.setattr(pandad.subprocess, "Popen", popen := MagicMock())
  monkeypatch.setattr(pandad.signal, "signal", install_handler := MagicMock())
  monkeypatch.setattr(pandad.time, "monotonic", lambda: 100)

  def flash(board):
    assert "TiciRedPandaUpdateUntil" not in options
    assert board == outdated
    if case == "failed":
      raise PandaProtocolMismatch("Simulated USB removal")

  monkeypatch.setattr(pandad, "flash_tici_red_panda", flash_mock := MagicMock(side_effect=flash))
  sleeps = 0

  def wait(_):
    nonlocal sleeps
    sleeps += 1
    if sleeps == 4:
      install_handler.call_args.args[1](pandad.signal.SIGINT, None)

  monkeypatch.setattr(pandad.time, "sleep", wait)
  pandad.main()
  prepare_dos.assert_called_once()
  if case == "success":
    popen.assert_called_once()
    assert "--tici-red-panda" in popen.call_args.args[0]
    assert find_red.call_count == 2
  else:
    popen.assert_not_called()
  assert flash_mock.call_count == (1 if case in ("success", "failed") else 0)
  assert any("USB" in args[2] for args, _ in report.call_args_list if args[1])
