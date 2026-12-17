"""Defender steering settings shared by the existing screen adapters."""
from functools import lru_cache

from opendbc.car.landrover.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.selfdrive.ui.ui_state import ui_state


@lru_cache(maxsize=1)
def _remembered_platform(raw):
  if raw is not None:
    try:
      return messaging.log_from_bytes(raw, car.CarParams).carFingerprint
    except Exception:
      pass  # Corrupt/old history must not crash the optional settings page.
  return None


def selected_platform(state=None):
  state = ui_state if state is None else state
  offroad = state.is_offroad()
  bundle = state.params.get("CarPlatformBundle") if offroad else None
  if bundle:
    return bundle.get("platform")
  platform = getattr(state.CP, "carFingerprint", None)
  if offroad and platform in (None, 'MOCK'):
    return _remembered_platform(state.params.get('CarParamsPersistent'))
  return platform


def landrover_selected():
  return selected_platform() in (CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017)


def defender_selected():
  return selected_platform() == CAR.LANDROVER_DEFENDER_2023


def defender_mads_selected():
  return defender_selected() and ui_state.params.get_bool("Mads")


def landrover_mads_selected():
  return landrover_selected() and ui_state.params.get_bool("Mads")
