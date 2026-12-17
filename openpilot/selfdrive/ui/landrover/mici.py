"""Compact Land Rover menu adapters; no vehicle logic or new services."""
import time
import pyray as rl

from opendbc.car.landrover.values import CAR

from openpilot.selfdrive.ui.landrover.features import FEATURES
from openpilot.selfdrive.ui.landrover.steering import landrover_selected, selected_platform
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigToggle
from openpilot.selfdrive.ui.landrover.guidance import mads_settings_guidance
from openpilot.system.ui.widgets.label import UnifiedLabel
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
    self._mads_guidance = UnifiedLabel(
      lambda: "MADS / UEM\n" + mads_settings_guidance(compact=True), font_size=26, text_padding=20, elide=False,
    )
    self._mads_guidance.set_rect(rl.Rectangle(0, 0, 400, 180))
    self._mads_guidance.set_visible(landrover_selected)
    self._scroller.add_widgets([self._mads_guidance])

  def _update_state(self):
    super()._update_state()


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
    for item in (self._record, self._status, self._skip5):
      item.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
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
      self._recording_button.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
      self._recording_button.set_click_callback(lambda: gui_app.push_widget(self._flexray_page))
      self._scroller.add_widgets([self._recording_button])
    if FEATURES.gear:
      self._gear = BigParamControl(tr('Gear display'), 'DefenderGearCandidate')
      self._gear.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
      self._scroller.add_widgets([self._gear])
    if FEATURES.recording:
      self._screen_record = BigToggle(tr('Screen recording'), toggle_callback=self._record_screen)
      self._screen_record.set_enabled(lambda: ui_state.screen_recording_supported and not gui_app.legacy_recording)
      self._screen_record.set_visible(lambda: ui_state.screen_recording_supported)
      self._scroller.add_widgets([self._screen_record])
    self._fpga_support = None
    self._fpga_visible = False
    if FEATURES.fpga_info:
      from openpilot.selfdrive.ui.landrover.settings import _fpga_menu_support
      self._fpga_support = _fpga_menu_support()
      from openpilot.selfdrive.ui.landrover.fpga_mici import FpgaPageMici
      self._fpga_page = FpgaPageMici(ui_state.params)
      self._fpga_button = BigButton(tr("FPGA Update"))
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
    if FEATURES.gear:
      self._gear.refresh()
    if FEATURES.recording:
      self._screen_record.set_checked(ui_state.ui_recording_mode == 'on')
    if self._fpga_support is not None:
      self._fpga_visible = self._fpga_support.selected(ui_state.params)

  def show_event(self):
    super().show_event()
    self._refresh_at = 0.

  def _record_screen(self, enabled):
    ui_state.set_ui_recording_mode('on' if enabled else 'off')

  def _show_fpga_information(self):
    if self._fpga_support is not None and self._fpga_visible:
      gui_app.push_widget(self._fpga_page)
