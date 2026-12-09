"""Defender steering settings shared by the existing screen adapters."""
from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp, multiple_button_item_sp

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


def save_uem(enabled):
  if defender_selected() and ui_state.is_offroad():
    ui_state.params.put_bool("MadsUnifiedEngagementMode", enabled, block=True)


def save_brake_mode(index):
  if defender_selected() and ui_state.is_offroad() and not defender_link_selected() and index in range(3):
    ui_state.params.put("MadsSteeringMode", index, block=True)


def displayed_brake_mode():
  if defender_link_selected():
    return 2
  index = ui_state.params.get("MadsSteeringMode", return_default=True)
  return index if index in range(3) else 2


def brake_description():
  if defender_link_selected():
    return tr("Defender ACC linking uses Disengage. Your saved brake setting is retained for independent LKAS.")
  return tr("Choose how Automatic Lane Centering (ALC) behaves after the brake pedal is manually pressed in sunnypilot.")


def uem_item():
  item = toggle_item_sp(
    lambda: tr("Unified Engagement Mode (UEM)"),
    description=lambda: tr("Defender follows UEM when Independent LKAS is off. Restart after changing UEM."),
    initial_state=ui_state.params.get_bool("MadsUnifiedEngagementMode"), callback=save_uem,
    enabled=lambda: defender_selected() and ui_state.is_offroad(),
  )
  item.set_visible(defender_selected)
  return item


def brake_item():
  item = multiple_button_item_sp(
    lambda: tr("Steering Mode on Brake Pedal"), brake_description,
    buttons=[lambda: tr("Remain Active"), lambda: tr("Pause"), lambda: tr("Disengage")],
    selected_index=displayed_brake_mode(), callback=save_brake_mode,
  )
  item.set_visible(defender_selected)
  item.action_item.set_enabled(lambda: defender_selected() and ui_state.is_offroad() and not defender_link_selected())
  return item
