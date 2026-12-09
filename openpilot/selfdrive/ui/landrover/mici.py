"""Compact Land Rover menu adapters; no vehicle logic or new services."""
import time

from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.ui.landrover.features import FEATURES
from openpilot.selfdrive.ui.landrover.steering import (INDEPENDENT_PARAM, defender_selected, defender_link_selected,
                                                    independent_description, landrover_selected, selected_platform)
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigMultiParamToggle
from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
from openpilot.selfdrive.ui.sunnypilot.model_info import (current_lane_preference, lane_preference_available,
                                                        lane_preference_edit_allowed, lane_preference_label)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


def rr2017_selected():
  return selected_platform(ui_state) == CAR.RANGEROVER_VOGUE_2017


class SteeringSettingsMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._independent = BigParamControl(tr("Independent LKAS"), INDEPENDENT_PARAM,
                                       description=independent_description())
    self._mads = BigParamControl(tr("MADS"), "Mads")
    self._rr2017_mads = BigParamControl(
      tr("Range Rover MADS"), "RR2017Mads",
      description=tr("Stock ACC engages steering. Braking cancels ACC and keeps steering assist. Press CANCEL with ACC off to disengage steering."),
    )
    self._uem = BigParamControl(tr("Unified Engagement Mode (UEM)"), "MadsUnifiedEngagementMode",
                               description=tr("Defender follows UEM when Independent LKAS is off. Restart after changing UEM."))
    self._options = [tr("Remain Active"), tr("Pause"), tr("Disengage")]
    self._brake = BigMultiParamToggle(tr("Steering Mode on Brake Pedal"), "MadsSteeringMode", self._options,
                                    description=tr("Defender ACC linking uses Disengage. Your saved brake setting is retained for independent LKAS."))
    for item in (self._independent, self._uem, self._brake):
      item.set_visible(defender_selected)
      item.set_enabled(lambda: defender_selected() and ui_state.is_offroad())
    self._mads.set_visible(landrover_selected)
    self._rr2017_mads.set_visible(rr2017_selected)
    for item in (self._mads, self._rr2017_mads):
      item.set_enabled(ui_state.is_offroad)
    self._brake.set_enabled(lambda: defender_selected() and ui_state.is_offroad() and not defender_link_selected())
    self._scroller.add_widgets([self._independent, self._mads, self._rr2017_mads, self._uem, self._brake])

  def _update_state(self):
    super()._update_state()
    for item in (self._independent, self._mads, self._uem):
      item.refresh()
    self._rr2017_mads.set_checked(bool(ui_state.params.get("RR2017Mads", return_default=True)))
    index = 2 if defender_link_selected() else ui_state.params.get("MadsSteeringMode", return_default=True)
    self._brake.set_value(self._options[index if index in range(3) else 2])


class FlexraySettingsMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._record = BigParamControl(tr("Record FlexRay Data"), "FlexrayLoggingEnabled",
                                  description=tr("Record FlexRay data with the driving logs when the vehicle is on, including dashcam mode. " +
                                                 "A connected FlexRay capture board is required. Changes take effect without restarting sunnypilot."))
    self._status = BigParamControl(tr("Show FlexRay Receive Status"), "FlexrayShowStatus",
                                  description=tr("Show FlexRay receive status and source 4/6 frame rates on the driving screen. " +
                                                 "This only changes the display; data collection and logging are unchanged."))
    self._skip5 = BigParamControl(tr("Skip FlexRay source 5 recording"), "FlexraySkipSource5Recording",
                                 description=tr("Keep recording sources 4 and 6. Takes effect when capture next starts."))
    self._status.set_enabled(lambda: ui_state.params.get_bool("FlexrayLoggingEnabled"))
    self._skip5.set_enabled(lambda: ui_state.is_offroad() and ui_state.params.get_bool("FlexrayLoggingEnabled"))
    self._scroller.add_widgets([self._record, self._status, self._skip5])

  def _update_state(self):
    super()._update_state()
    for item in (self._record, self._status, self._skip5):
      item.refresh()


class LandRoverSettingsMici(NavScroller):
  def __init__(self, lane_preference_page=None):
    super().__init__()
    if lane_preference_page is None:
      from openpilot.selfdrive.ui.landrover.lane_preference import LanePreferencePage
      lane_preference_page = LanePreferencePage()
    # The settings shell/main/onroad code all retain this same editor object.
    self.lane_preference_page = lane_preference_page
    self._steering_page = SteeringSettingsMici()
    self._steering_button = BigButton(tr("Steering"))
    self._steering_button.set_visible(landrover_selected)
    self._steering_button.set_click_callback(lambda: gui_app.push_widget(self._steering_page))
    self._lane_preference = BigButton(tr("Lane position preference"))
    self._lane_preference.set_enabled(lambda: lane_preference_available() and lane_preference_edit_allowed())
    self._lane_preference.set_click_callback(self._choose_lane_preference)
    self._scroller.add_widgets([self._steering_button, self._lane_preference])
    if FEATURES.flexray:
      self._flexray_page = FlexraySettingsMici()
      self._recording_button = BigButton(tr("Data recording"))
      self._recording_button.set_click_callback(lambda: gui_app.push_widget(self._flexray_page))
      self._scroller.add_widgets([self._recording_button])
    self._fpga_support = None
    self._fpga_visible = False
    if FEATURES.fpga_info:
      from openpilot.selfdrive.ui.landrover.settings import _fpga_menu_support
      self._fpga_support = _fpga_menu_support()
      self._fpga_button = BigButton(tr("FPGA firmware information"))
      self._fpga_button.set_visible(lambda: self._fpga_visible)
      self._fpga_button.set_click_callback(self._show_fpga_information)
      self._scroller.add_widgets([self._fpga_button])
    self._refresh_at = 0.

  def _choose_lane_preference(self):
    if lane_preference_available() and lane_preference_edit_allowed():
      gui_app.push_widget(self.lane_preference_page)

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now < self._refresh_at:
      return
    self._refresh_at = now + .5
    self._lane_preference.set_value(lane_preference_label(current_lane_preference()))
    if self._fpga_support is not None:
      self._fpga_visible = self._fpga_support.fpga_reinstall_details(ui_state.params) is not None

  def show_event(self):
    super().show_event()
    self._refresh_at = 0.

  def _show_fpga_information(self):
    if self._fpga_support is not None:
      details = self._fpga_support.fpga_reinstall_details(ui_state.params)
      if details is not None:
        gui_app.push_widget(BigDialog(tr("FPGA firmware information"), details))
