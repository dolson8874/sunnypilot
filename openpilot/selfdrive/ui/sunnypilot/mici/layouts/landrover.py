"""Compact Land Rover controls; existing settings and Defender eligibility."""
from openpilot.selfdrive.ui.landrover.steering import (INDEPENDENT_PARAM, defender_selected, defender_link_selected,
                                                    independent_description)
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl, BigMultiParamToggle
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


class LandRoverSettingsMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._independent = BigParamControl(tr("Independent LKAS"), INDEPENDENT_PARAM,
                                       description=independent_description())
    self._mads = BigParamControl(tr("MADS"), "Mads")
    self._uem = BigParamControl(tr("Unified Engagement Mode (UEM)"), "MadsUnifiedEngagementMode",
                               description=tr("Defender follows UEM when Independent LKAS is off. Restart after changing UEM."))
    self._options = [tr("Remain Active"), tr("Pause"), tr("Disengage")]
    self._brake = BigMultiParamToggle(tr("Steering Mode on Brake Pedal"), "MadsSteeringMode", self._options,
                                    description=tr("Defender ACC linking uses Disengage. Your saved brake setting is retained for independent LKAS."))
    for item in (self._independent, self._mads, self._uem, self._brake):
      item.set_visible(defender_selected)
      item.set_enabled(lambda: defender_selected() and ui_state.is_offroad())
    self._brake.set_enabled(lambda: defender_selected() and ui_state.is_offroad() and not defender_link_selected())
    self._scroller.add_widgets([self._independent, self._mads, self._uem, self._brake])

  def _update_state(self):
    super()._update_state()
    self._refresh()

  def _refresh(self):
    for item in (self._independent, self._mads, self._uem):
      item.refresh()
    index = 2 if defender_link_selected() else ui_state.params.get("MadsSteeringMode", return_default=True)
    if index not in range(3):
      index = 2
    self._brake.set_value(self._options[index])

  def show_event(self):
    super().show_event()
    self._refresh()
