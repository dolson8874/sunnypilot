#!/usr/bin/env python3
# simple pandad wrapper that updates the panda first
import os
import usb1
import time
import signal
import subprocess
from typing import TYPE_CHECKING

from panda import Panda, PandaDFU, PandaProtocolMismatch, McuType, FW_PATH
from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.pandad.rivian_long_flasher import flash_rivian_long

if TYPE_CHECKING:
  from openpilot.selfdrive.pandad.tici_usb_panda_probe import ExternalRedPanda


# The internal C3 Panda is behind the SOM USB hub.
TICI_DOS_USB_PORT = (1, (1, 2))
TICI_RED_PANDA_UPDATE_WINDOW = 300


def get_expected_signature(mcu_type: McuType = McuType.H7) -> bytes:
  fn = os.path.join(FW_PATH, mcu_type.config.app_fn)
  return Panda.get_signature_from_firmware(fn)

def flash_panda(panda_serial: str):
  panda = Panda(panda_serial)

  # skip flashing if the detected panda is not supported
  if panda.get_type() not in Panda.SUPPORTED_DEVICES:
    cloudlog.warning(f"Panda {panda_serial} is not supported (hw_type: {panda.get_type()}), skipping flash...")
    panda.close()
    return

  fw_signature = get_expected_signature()
  internal_panda = panda.is_internal()

  panda_version = "bootstub" if panda.bootstub else panda.get_version()
  panda_signature = b"" if panda.bootstub else panda.get_signature()
  cloudlog.warning(f"Panda {panda_serial} connected, version: {panda_version}, signature {panda_signature.hex()[:16]}, expected {fw_signature.hex()[:16]}")

  if panda.bootstub or panda_signature != fw_signature:
    cloudlog.info("Panda firmware out of date, update required")
    panda.flash()
    cloudlog.info("Done flashing")

  if panda.bootstub:
    bootstub_version = panda.get_version()
    cloudlog.info(f"Flashed firmware not booting, flashing development bootloader. {bootstub_version=}, {internal_panda=}")
    if internal_panda:
      HARDWARE.recover_internal_panda()
    panda.recover(reset=(not internal_panda))
    cloudlog.info("Done flashing bootstub")

  if panda.bootstub:
    cloudlog.info("Panda still not booting, exiting")
    raise AssertionError

  panda_signature = panda.get_signature()
  if panda_signature != fw_signature:
    cloudlog.info("Version mismatch after flashing, exiting")
    raise AssertionError

  panda.close()

def prepare_tici_panda() -> str | None:
  """Use only the internal DOS USB port for app and bootstub selection."""
  serials = Panda.usb_list(usb_port=TICI_DOS_USB_PORT)
  if not serials:
    dfu_serials = PandaDFU.usb_list(usb_port=TICI_DOS_USB_PORT)
    if len(dfu_serials) == 1:
      with PandaDFU(dfu_serials[0], usb_port=TICI_DOS_USB_PORT) as dfu:
        if dfu.get_mcu_type() != McuType.F4:
          raise PandaProtocolMismatch("Unexpected MCU on the internal C3 USB port")
        dfu.recover()
    return None

  if len(serials) != 1:
    raise PandaProtocolMismatch("Expected one internal C3 Panda")

  with Panda(serials[0], disable_checks=False, usb_port=TICI_DOS_USB_PORT) as panda:
    if panda.get_type() != Panda.HW_TYPE_DOS:
      raise PandaProtocolMismatch("Expected a DOS Panda on the internal C3 USB port")
    expected_signature = get_expected_signature(McuType.F4)
    if panda.bootstub or panda.get_signature() != expected_signature:
      panda.flash(fn=os.path.join(FW_PATH, McuType.F4.config.app_fn))
    if (panda.bootstub or panda.get_type() != Panda.HW_TYPE_DOS or
        panda.get_signature() != expected_signature or
        panda.get_packets_versions() != (Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION)):
      raise PandaProtocolMismatch("DOS firmware signature or packet version mismatch")
    if panda.health()["heartbeat_lost"]:
      Params().put_bool("PandaHeartbeatLost", True, block=True)
    return panda.get_usb_serial()


def tici_uses_external_red_panda(params: Params) -> bool:
  bundle = params.get("CarPlatformBundle")
  return isinstance(bundle, dict) and bundle.get("platform") == HYUNDAI_CAR.KIA_CARNIVAL_4TH_GEN


def tici_red_panda_update_permitted(params: Params) -> bool:
  deadline = params.get("TiciRedPandaUpdateUntil")
  now = time.monotonic()
  return (isinstance(deadline, int) and now < deadline <= now + TICI_RED_PANDA_UPDATE_WINDOW and
          params.get_bool("IsOffroad") and not params.get_bool("IsEngaged"))


def flash_tici_red_panda(board: "ExternalRedPanda") -> None:
  from openpilot.selfdrive.pandad.tici_usb_panda_probe import UPDATABLE_STATUSES

  if board.usb_port == TICI_DOS_USB_PORT or board.status not in UPDATABLE_STATUSES:
    raise PandaProtocolMismatch("Invalid external H7 update target")

  image = os.path.join(FW_PATH, McuType.H7.config.app_fn)
  expected_signature = get_expected_signature(McuType.H7)
  if len(expected_signature) != 128:
    raise PandaProtocolMismatch("Invalid H7 firmware reference")

  # The USB port and serial constrain both the initial claim and the bootstub/app reopens.
  with Panda(board.serial, disable_checks=False, usb_port=board.usb_port) as panda:
    if panda.bootstub or panda.get_type() != Panda.HW_TYPE_RED_PANDA or panda.get_usb_serial() != board.serial:
      raise PandaProtocolMismatch("External Red Panda identity changed")
    panda.flash(fn=image)
    if (panda.bootstub or panda.get_type() != Panda.HW_TYPE_RED_PANDA or panda.get_usb_serial() != board.serial or
        panda.get_packets_versions() != (Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION) or
        panda.get_signature() != expected_signature):
      raise PandaProtocolMismatch("External Red Panda verification failed after flashing")


def check_panda_support(panda_serials: list[str]) -> list[str]:
  spi_serials = set(Panda.spi_list())
  for serial in panda_serials:
    if serial in spi_serials:
      return [serial]

  for serial in panda_serials:
    panda = Panda(serial)
    is_internal = panda.is_internal()
    panda.close()
    if is_internal:
      return [serial]

  return []


def main() -> None:
  # signal pandad to close the relay and exit
  def signal_handler(signum, frame):
    cloudlog.info(f"Caught signal {signum}, exiting")
    nonlocal do_exit
    do_exit = True
    if process is not None:
      process.send_signal(signal.SIGINT)

  process = None
  do_exit = False
  signal.signal(signal.SIGINT, signal_handler)

  if HARDWARE.get_device_type() == "tici":
    from openpilot.selfdrive.pandad.tici_usb_panda_probe import detect_external_red_panda
    from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert

    # Select once at startup. Disconnecting the Red Panda must never assign CAN to the DOS.
    params = Params()
    external = tici_uses_external_red_panda(params)
    external_started = False
    update_failed = False
    offroad_message = None
    dos_serial = None

    def report_red_panda(message: str | None):
      nonlocal offroad_message
      if message != offroad_message:
        set_offroad_alert("Offroad_TiciRedPanda", message is not None, message)
        if message is not None:
          cloudlog.warning("KA4 Red Panda: %s", message)
        offroad_message = message

    while not do_exit:
      try:
        if external_started:
          time.sleep(1)
          continue

        red_serial = None
        if external:
          if dos_serial is None:
            dos_serial = prepare_tici_panda()
          if dos_serial is None:
            report_red_panda("Waiting for the internal F4 Panda.")
            time.sleep(1)
            continue

          try:
            red = detect_external_red_panda()
          except (PandaProtocolMismatch, usb1.USBError) as error:
            prefix = "Firmware update failed. " if update_failed else ""
            report_red_panda(f"{prefix}{error}")
            time.sleep(1)
            continue

          if red is None:
            report_red_panda("Connect the external Red Panda to USB.")
            time.sleep(1)
            continue
          if red.status != "compatible":
            if do_exit:
              break
            if not tici_red_panda_update_permitted(params):
              details = "3-byte legacy response" if red.status == "legacy_protocol" else red.status
              reason = "Firmware update failed" if update_failed else f"Firmware update required ({details})"
              report_red_panda(f"{reason}. Disconnect vehicle CAN and prepare the update in Developer settings.")
              time.sleep(1)
              continue
            # Consume the user's bench confirmation before any USB writes. No automatic retry after failure.
            params.remove("TiciRedPandaUpdateUntil")
            report_red_panda("Updating firmware. Keep USB connected.")
            cloudlog.event("KA4 Red Panda H7 update", usb_port=red.usb_port, status=red.status,
                           protocol_length=3 if red.status == "legacy_protocol" else 8)
            try:
              flash_tici_red_panda(red)
            except Exception as error:
              update_failed = True
              detail = str(error) if isinstance(error, PandaProtocolMismatch) else type(error).__name__
              report_red_panda(f"Firmware update failed ({detail}).")
              time.sleep(1)
              continue
            finally:
              params.remove("TiciRedPandaUpdateUntil")
            cloudlog.info("KA4 Red Panda H7 firmware verified after update")
          red_serial = red.serial
          params.remove("TiciRedPandaUpdateUntil")
          report_red_panda(None)
          serial = dos_serial
        else:
          serial = prepare_tici_panda()

        if serial is not None and not do_exit:
          os.environ["MANAGER_DAEMON"] = "pandad"
          command = ["./pandad", serial]
          if red_serial is not None:
            command += ["--tici-red-panda", red_serial]
          process = subprocess.Popen(command, cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"))
          external_started = external
          if do_exit:
            process.send_signal(signal.SIGINT)
          process.wait()
          if external and not do_exit:
            report_red_panda("Panda session stopped. Restart offroad to reconnect.")
      except Exception:
        cloudlog.exception("pandad.tici_usb")
      if not do_exit:
        time.sleep(1)
    return

  # check health for lost heartbeat
  try:
    for s in Panda.list():
      with Panda(s) as p:
        health = p.health()
        if p.is_internal() and health["heartbeat_lost"]:
          Params().put_bool("PandaHeartbeatLost", True, block=True)
          cloudlog.event("heartbeat lost", deviceState=health)
  except Exception:
    cloudlog.exception("pandad.uncaught_exception")

  count = 0
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)
      if (count % 2) == 0:
        HARDWARE.reset_internal_panda()
      else:
        HARDWARE.recover_internal_panda()
      count += 1

      # Flash all Pandas in DFU mode
      for serial in PandaDFU.list():
        cloudlog.info(f"Panda in DFU mode found, flashing recovery {serial}")
        PandaDFU(serial).recover()
        time.sleep(1)

      panda_serials = Panda.list()
      if len(panda_serials):
        # custom flasher for xnor's Rivian Longitudinal Upgrade Kit
        flash_rivian_long(panda_serials)
        # find the internal supported panda (e.g. skip external Black Panda)
        panda_serials = check_panda_support(panda_serials)

        assert len(panda_serials) == 1
        cloudlog.info(f"{len(panda_serials)} panda found, connecting - {panda_serials}")
        flash_panda(panda_serials[0])

        # run real pandad
        os.environ['MANAGER_DAEMON'] = 'pandad'
        process = subprocess.Popen(["./pandad"], cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"))
        process.wait()
    # TODO: wrap all panda exceptions in a base panda exception
    except (usb1.USBErrorNoDevice, usb1.USBErrorPipe):
      # a panda was disconnected while setting everything up. let's try again
      cloudlog.exception("Panda USB exception while setting up")
    except PandaProtocolMismatch:
      cloudlog.exception("pandad.protocol_mismatch")
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")


if __name__ == "__main__":
  main()
