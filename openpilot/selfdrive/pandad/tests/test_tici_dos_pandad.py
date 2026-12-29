from unittest.mock import MagicMock, patch

import pytest

from panda import McuType, Panda, PandaProtocolMismatch
from openpilot.selfdrive.pandad import pandad, tici_usb_panda_probe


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
  open_panda.NO_HW_TYPE_ENDPOINT = b"\xff\x00\xc1\x3e\xde\xad\xd0\x0d"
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
  monkeypatch.setattr(tici_usb_panda_probe, "select_external_red_panda", find_red := MagicMock(
    return_value="external-red-serial" if red_present else None))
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
    prepare_dos.assert_not_called()
  else:
    assert popen.call_args.args[0] == ["./pandad", SERIAL, *expected_args]
    popen.assert_called_once()
    prepare_dos.assert_called_once()
  assert find_red.call_count == (1 if platform == "KIA_CARNIVAL_4TH_GEN" else 0)


@pytest.mark.parametrize("prepare_failure", [False, True])
def test_internal_dos_session_retries_with_fresh_preparation_after_failure(monkeypatch, prepare_failure):
  params = MagicMock()
  params.get.return_value = None
  monkeypatch.setattr(pandad, "Params", lambda: params)
  monkeypatch.setattr(pandad.HARDWARE, "get_device_type", lambda: "tici")
  outcomes = [RuntimeError("simulated unavailable USB"), SERIAL] if prepare_failure else [SERIAL, SERIAL]
  prepare = MagicMock(side_effect=outcomes)
  monkeypatch.setattr(pandad, "prepare_tici_panda", prepare)
  child = MagicMock()
  child.wait.return_value = 1
  monkeypatch.setattr(pandad.subprocess, "Popen", popen := MagicMock(return_value=child))
  monkeypatch.setattr(pandad.signal, "signal", install_handler := MagicMock())
  monkeypatch.setenv("MANAGER_DAEMON", "test")
  sleeps = []

  def wait(seconds):
    sleeps.append(seconds)
    if len(sleeps) == 2:
      install_handler.call_args.args[1](pandad.signal.SIGINT, None)

  monkeypatch.setattr(pandad.time, "sleep", wait)
  pandad.main()
  assert sleeps == [1, 1]
  assert prepare.call_count == 2
  assert popen.call_count == child.wait.call_count == (1 if prepare_failure else 2)
  assert popen.call_args.args[0] == ["./pandad", SERIAL]


@pytest.mark.parametrize("bootstub,mcu,allowed", [(True, McuType.F4, True), (True, McuType.H7, False), (False, McuType.F4, False)])
def test_old_untyped_bootstub_requires_internal_f4_recovery(dos, monkeypatch, bootstub, mcu, allowed):
  board, open_panda = dos
  board.bootstub = bootstub
  board.get_type.return_value = open_panda.NO_HW_TYPE_ENDPOINT
  board.get_mcu_type.return_value = mcu
  recover = MagicMock()
  monkeypatch.setattr(pandad.HARDWARE, "recover_internal_panda", recover)
  if allowed:
    assert pandad.prepare_tici_panda() is None
    recover.assert_called_once_with()
    board.get_signature.assert_not_called()
    board.get_packets_versions.assert_not_called()
  else:
    with pytest.raises(PandaProtocolMismatch):
      pandad.prepare_tici_panda()
    recover.assert_not_called()
  board.flash.assert_not_called()
  board.__exit__.assert_called_once()
