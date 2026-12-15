"""Defender steering settings shared by the existing screen adapters."""
from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.ui.ui_state import ui_state


def selected_platform(state=None):
  state = ui_state if state is None else state
  bundle = state.params.get("CarPlatformBundle") if state.is_offroad() else None
  return bundle.get("platform") if bundle else getattr(state.CP, "carFingerprint", None)


def landrover_selected():
  return selected_platform() in (CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017)


def defender_selected():
  return selected_platform() == CAR.LANDROVER_DEFENDER_2023


def defender_mads_selected():
  return defender_selected() and ui_state.params.get_bool("Mads")


def landrover_mads_selected():
  return landrover_selected() and ui_state.params.get_bool("Mads")
