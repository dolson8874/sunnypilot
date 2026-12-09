"""Defender steering settings shared by the existing screen adapters."""
from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp

INDEPENDENT_PARAM = "DefenderLkasIndependent"


def selected_platform(state=None):
  state = ui_state if state is None else state
  bundle = state.params.get("CarPlatformBundle") if state.is_offroad() else None
  return bundle.get("platform") if bundle else getattr(state.CP, "carFingerprint", None)


def landrover_selected():
  return selected_platform() in (CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017)


def defender_selected():
  return selected_platform() == CAR.LANDROVER_DEFENDER_2023


def defender_link_selected():
  return (defender_selected() and ui_state.params.get_bool("Mads") and
          ui_state.params.get_bool("MadsUnifiedEngagementMode") and not ui_state.params.get_bool(INDEPENDENT_PARAM))


def save_independent(enabled):
  if defender_selected() and ui_state.is_offroad():
    ui_state.params.put_bool(INDEPENDENT_PARAM, enabled, block=True)


def independent_description():
  return tr("Off (default): follow UEM. On: enable steering only with the LKAS button. " +
            "With UEM linked, braking disengages steering; a new valid ACC activation can re-engage it. " +
            "Brake release alone does not re-engage. Restart sunnypilot after changing this setting or UEM.")


def independent_item():
  item = toggle_item_sp(lambda: tr("Independent LKAS"), description=independent_description,
                        initial_state=ui_state.params.get_bool(INDEPENDENT_PARAM), callback=save_independent,
                        enabled=lambda: defender_selected() and ui_state.is_offroad())
  item.set_visible(defender_selected)
  return item
