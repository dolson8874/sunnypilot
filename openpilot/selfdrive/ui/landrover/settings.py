"""Land Rover controls, sharing existing state and feature callbacks."""
from importlib import import_module
import time

from opendbc.car.landrover.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.ui.ui_state import ui_state, device
from openpilot.selfdrive.ui.landrover.fpga_screen import UpdateScreenHold
from openpilot.selfdrive.ui.landrover.features import FEATURES
from openpilot.selfdrive.ui.landrover.steering import selected_platform
from openpilot.selfdrive.car.landrover.warning_audio import ENABLED, automatic_enabled
from openpilot.selfdrive.ui.landrover.stock_acc import DISPLAY_PARAM, display_enabled
from openpilot.selfdrive.ui.sunnypilot.model_info import (current_lane_preference, lane_preference_available, lane_preference_edit_allowed,
                                                        lane_preference_label, save_lane_preference)
from openpilot.sunnypilot.modeld_v2.constants import PREFERENCE_LEVELS, PREFERENCE_PARAM
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.sunnypilot.widgets.list_view import (ListItemSP, ButtonActionSP, toggle_item_sp as toggle_item,
                                                           multiple_button_item_sp as multiple_button_item, button_item_sp as button_item)
from openpilot.system.ui.sunnypilot.widgets.option_control import OptionControlSP
from openpilot.system.ui.sunnypilot.lib.styles import style


class LanePreferenceItem(ListItemSP):
  def _update_state(self):
    was_visible = self.description_visible
    self.description_visible = bool(self.description)
    super()._update_state()
    if was_visible != self.description_visible:
      self._rect.height = self.get_item_height(self._font, max(0, int(self._rect.width - 2 * style.ITEM_PADDING)))


class WarningTestItem(LanePreferenceItem):
  """Own the menu heartbeat in Vehicle's existing item lifecycle."""
  def __init__(self, *args, menu, **kwargs):
    super().__init__(*args, **kwargs)
    self._menu = menu
    self._shown = False
    self._screen_hold = UpdateScreenHold(device)

  def show_event(self):
    super().show_event()
    if not self._shown:
      gui_app.add_nav_stack_tick(self.refresh)
    self._shown = True
    self.refresh()

  def hide_event(self):
    self._shown = False
    gui_app.remove_nav_stack_tick(self.refresh)
    self._screen_hold.update(False)
    self._menu.hide()
    super().hide_event()

  def refresh(self):
    if self._shown and self.is_visible and not ui_state.is_offroad():
      if not self._menu.visible:
        self._menu.show()
      self._menu.tick()
    else:
      self._menu.hide()
    # Keep configuration/active trials visible through the existing owned
    # timeout API. Explicit close/navigation still cancels and releases it.
    self._screen_hold.update(self._shown and self.is_visible and not ui_state.is_offroad() and self._menu.visible)


def rr2017_selected():
  return selected_platform(ui_state) == CAR.RANGEROVER_VOGUE_2017


def landrover_selected():
  return selected_platform(ui_state) in (CAR.RANGEROVER_VOGUE_2017, CAR.LANDROVER_DEFENDER_2023)


def _fpga_menu_support():
  # This branch exposes its brand-specific FPGA maintenance panel.
  try:
    return import_module("openpilot.selfdrive.ui.landrover.fpga")
  except ModuleNotFoundError as error:
    if error.name != "openpilot.selfdrive.ui.landrover.fpga":
      raise
    return None


class LandRoverLayout(Widget):
  def __init__(self, on_focus=None):
    super().__init__()
    self._params = Params()
    self._refresh_at = 0.
    self._external_focus = on_focus
    self._bindings = []
    self.items = []

    self.lane_preference_control = OptionControlSP(
      PREFERENCE_PARAM, PREFERENCE_LEVELS.start, PREFERENCE_LEVELS.stop - 1,
      enabled=lambda: lane_preference_available() and lane_preference_edit_allowed(),
      label_width=500, label_callback=lane_preference_label,
      read_value=current_lane_preference, write_value=lambda level: save_lane_preference(level, allow_onroad=True),
    )
    self.lane_preference = LanePreferenceItem(title=lambda: tr("Lane position"), action_item=self.lane_preference_control,
                                            description=self._lane_preference_description)
    self.items.append(self.lane_preference)

    warning_toggle = toggle_item(
      lambda: tr("Vehicle driving warning icons and sounds"),
      description=lambda: tr("Use supported vehicle warnings for steering and driver attention alerts. " +
                             "Comma sounds remain available when vehicle warning support is unavailable."),
      initial_state=automatic_enabled(self._params),
      callback=lambda enabled: self._params.put_bool(ENABLED, enabled, block=True),
    )
    warning_toggle.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
    self.items.append(warning_toggle)
    self._bindings.append((ENABLED, warning_toggle))

    if FEATURES.radar:
      self._lead_markers_toggle = toggle_item(
        lambda: tr("Lead markers"),
        description=lambda: tr("Show the Comma model lead and the CAN1 radar candidate with distance and relative speed."),
        initial_state=self._params.get_bool("DefenderLeadMarkers"), callback=self._on_lead_markers,
      )
      self._surrounding_markers_toggle = toggle_item(
        lambda: tr("Surrounding radar slot numbers"),
        description=lambda: tr("Show only orange slot numbers for up to four other radar candidates."),
        initial_state=self._params.get_bool("DefenderSurroundingRadarMarkers"),
        callback=lambda enabled: self._params.put_bool("DefenderSurroundingRadarMarkers", enabled, block=True),
        enabled=self._lead_markers_toggle.action_item.get_state,
      )
      self._all_radar_slots_toggle = toggle_item(
        lambda: tr("All radar slot numbers"),
        description=lambda: tr("Analysis display: try to show all current occupied radar slots. Lead markers have priority. " +
                               "Slots outside the view or without label space remain in diagnostics. This does not change steering or cruise control."),
        initial_state=self._params.get_bool("DefenderAllRadarSlots"), callback=self._on_all_radar_slots,
        enabled=self._lead_markers_toggle.action_item.get_state,
      )
      self._all_radar_slots_toggle.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
      self._surrounding_markers_toggle.set_enabled(lambda: self._lead_markers_toggle.action_item.get_state()
                                                  and not self._all_radar_slots_toggle.action_item.get_state())
      self._bindings.extend([("DefenderLeadMarkers", self._lead_markers_toggle),
                             ("DefenderSurroundingRadarMarkers", self._surrounding_markers_toggle),
                             ("DefenderAllRadarSlots", self._all_radar_slots_toggle)])
      self.items.extend([self._lead_markers_toggle,
                         self._surrounding_markers_toggle, self._all_radar_slots_toggle])
      for row in (self._lead_markers_toggle, self._surrounding_markers_toggle):
        row.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
    if FEATURES.gear:
      self._gear_candidate_toggle = toggle_item(
        lambda: tr("Gear display"),
        description=lambda: tr("Show the CAN0 gear candidate beside the selector display. The candidate is not a confirmed engaged gear. " +
                               "Read-only display; steering and cruise control are unchanged."),
        initial_state=self._params.get_bool("DefenderGearCandidate"), callback=self._on_gear_candidate,
      )
      self._bindings.append(("DefenderGearCandidate", self._gear_candidate_toggle))
      self._gear_candidate_toggle.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
      self.items.append(self._gear_candidate_toggle)
    if FEATURES.flexray:
      stock_acc_toggle = toggle_item(
        lambda: tr("Stock ACC stop/restart display"),
        description=lambda: tr("Show read-only stop and restart observations when developer display is enabled. " +
                               "This changes the display only; logging and vehicle control are unchanged."),
        initial_state=display_enabled(self._params),
        callback=lambda enabled: self._params.put_bool(DISPLAY_PARAM, enabled, block=True),
      )
      stock_acc_toggle.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
      self._bindings.append((DISPLAY_PARAM, stock_acc_toggle))
      self.items.append(stock_acc_toggle)
      self._record_flexray_toggle = toggle_item(
        lambda: tr("FlexRay recording"),
        description=lambda: tr("Record FlexRay data with the driving logs when the vehicle is on, including dashcam mode. " +
                               "A connected FlexRay capture board is required. Changes take effect without restarting sunnypilot."),
        initial_state=self._params.get_bool("FlexrayLoggingEnabled"),
        callback=lambda enabled: self._params.put_bool("FlexrayLoggingEnabled", enabled, block=True),
      )
      self._show_flexray_status_toggle = toggle_item(
        lambda: tr("FlexRay receive status"),
        description=lambda: tr("Show FlexRay receive status and source 4/6 frame rates on the driving screen. " +
                               "This only changes the display; data collection and logging are unchanged."),
        initial_state=self._params.get_bool("FlexrayShowStatus"),
        callback=lambda enabled: self._params.put_bool("FlexrayShowStatus", enabled, block=True),
        enabled=self._record_flexray_toggle.action_item.get_state,
      )
      self._skip_flexray_source5_toggle = toggle_item(
        lambda: tr("Skip source 5 recording"),
        description=lambda: tr("Keep recording sources 4 and 6. Takes effect when capture next starts."),
        initial_state=self._params.get_bool("FlexraySkipSource5Recording"),
        callback=lambda enabled: self._params.put_bool("FlexraySkipSource5Recording", enabled, block=True),
        enabled=lambda: ui_state.is_offroad() and self._record_flexray_toggle.action_item.get_state(),
      )
      rows = [self._record_flexray_toggle, self._show_flexray_status_toggle, self._skip_flexray_source5_toggle]
      self._bindings.extend(zip(("FlexrayLoggingEnabled", "FlexrayShowStatus", "FlexraySkipSource5Recording"), rows, strict=True))
      for row in rows:
        row.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
      self.items.extend(rows)
      from openpilot.selfdrive.ui.landrover.warning_test import WarningTestMenu
      self._warning_test_menu = WarningTestMenu(self._params)
      self._warning_mode_selector = LanePreferenceItem(
        title=lambda: tr('Warning test item') + ': ' + self._warning_test_menu.selection_label(),
        description=self._warning_test_menu.mode_description,
        action_item=ButtonActionSP(lambda: tr('Select'), enabled=self._warning_test_menu.selection_enabled),
        callback=self._choose_warning_test,
      )
      self._warning_mode_selector.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
      self.items.append(self._warning_mode_selector)
      # Reuse the brand's always-described item so a disabled test explains why.
      self._oem_warning_test = WarningTestItem(
        menu=self._warning_test_menu,
        title=lambda: tr("Vehicle warning test"), description=self._warning_test_menu.description,
        action_item=ButtonActionSP(self._warning_test_menu.label, enabled=self._warning_test_menu.enabled),
        callback=self._warning_test_menu.click,
      )
      self._oem_warning_test.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
      self.items.append(self._oem_warning_test)
    if FEATURES.recording:
      from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode, RecordingState
      self._recording_modes = (RecordingMode.OFF, RecordingMode.ON)
      self._screen_recording_mode = multiple_button_item(
        lambda: tr("Screen recording"),
        lambda: tr("Record the device screen only when enabled. Marker JSON logging is independent."),
        buttons=[lambda: tr("Off"), lambda: tr("On")],
        selected_index=self._recording_modes.index(ui_state.ui_recording_mode),
        callback=lambda index: ui_state.set_ui_recording_mode(self._recording_modes[index]),
        inline=True,
      )
      self._screen_recording_mode.action_item.set_enabled(lambda: not gui_app.legacy_recording)
      self._screen_recording_status = button_item(
        lambda: tr("Recording status") + ': ' + self._recording_status_text(), lambda: tr("Retry"),
        description=self._recording_details, callback=lambda: ui_state.update_screen_recording(retry=True),
        enabled=lambda: gui_app.screen_recorder is not None and gui_app.screen_recorder.status == RecordingState.ERROR,
      )
      for item in (self._screen_recording_mode, self._screen_recording_status):
        item.set_visible(lambda: ui_state.screen_recording_supported)
      self.items.extend([self._screen_recording_mode, self._screen_recording_status])
    self._fpga_support = _fpga_menu_support() if FEATURES.fpga_info else None
    self._fpga_card = None
    self._fpga_focus_pending = False
    if self._fpga_support is not None:
      self._fpga_card = self._fpga_support.FpgaUpdateCard(self._params, on_focus=self.focus_fpga)
      self.items.append(self._fpga_card)
    self._scroller = Scroller(self.items, line_separator=True, spacing=0)
    self._update_state()

  def _choose_warning_test(self):
    if selected_platform(ui_state) != CAR.LANDROVER_DEFENDER_2023 or not self._warning_test_menu.selection_enabled():
      return
    options = {label: mode for mode, label in self._warning_test_menu.choices()}

    def choose(result):
      if (result == DialogResult.CONFIRM and dialog.selection in options and
          selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023):
        self._warning_test_menu.select(options[dialog.selection])
        if self._warning_test_menu.mode == self._warning_test_menu.COORDINATE:
          from openpilot.selfdrive.ui.landrover.warning_coordinate_editor import open_coordinate_editor
          open_coordinate_editor(self._warning_test_menu)
        elif self._warning_test_menu.mode == self._warning_test_menu.SWEEP:
          from openpilot.selfdrive.ui.landrover.warning_coordinate_editor import open_sweep_editor
          open_sweep_editor(self._warning_test_menu)

    dialog = MultiOptionDialog(tr('Warning test item'), list(options), self._warning_test_menu.selection_label(), callback=choose)
    gui_app.push_widget(dialog)

  def _render(self, rect):
    self._scroller.render(rect)
    if self._fpga_focus_pending and self._fpga_card is not None and self._fpga_card.is_visible:
      # Wait for the single scroller to finish measuring dynamic row heights.
      # A start click can expand the card during that same render.
      self._fpga_card.set_parent_rect(rect)
      visible = [item for item in self.items if item.is_visible]
      total = sum(item.rect.height for item in visible) + max(0, len(visible) - 1)
      self._scroller.scroll_panel.set_offset(-max(0, total - rect.height))
      self._fpga_focus_pending = False

  def hide_event(self):
    super().hide_event()
    self._scroller.hide_event()

  def focus_fpga(self):
    if self._fpga_card is not None:
      if self._external_focus is not None:
        self._external_focus()
      else:
        self._fpga_focus_pending = True

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._refresh_at = 0.
    self._update_state()

  def _update_state(self):
    now = time.monotonic()
    if now < self._refresh_at:
      return
    self._refresh_at = now + .5
    if FEATURES.flexray:
      self._oem_warning_test.refresh()
    self.lane_preference_control.current_value = current_lane_preference()
    for key, item in self._bindings:
      value = (automatic_enabled(self._params) if key == ENABLED else display_enabled(self._params)
               if key == DISPLAY_PARAM else self._params.get_bool(key))
      item.action_item.set_state(bool(value))
    if FEATURES.recording:
      self._screen_recording_mode.action_item.set_selected_button(self._recording_modes.index(ui_state.ui_recording_mode))
    if self._fpga_card is not None:
      self._fpga_card.set_visible(self._fpga_support.selected(self._params))

  @staticmethod
  def _lane_preference_description():
    if not lane_preference_available():
      return tr("Enable Blendful with a supported model in Models to adjust lane position.")
    if not lane_preference_edit_allowed():
      return tr("Lane position cannot be changed in the current driving state.")
    return ''

  def _on_lead_markers(self, enabled):
    self._params.put_bool("DefenderLeadMarkers", enabled, block=True)
    ui_state.defender_lead_markers = enabled
    ui_state.update_screen_recording()

  def _on_all_radar_slots(self, enabled):
    self._params.put_bool("DefenderAllRadarSlots", enabled, block=True)
    ui_state.defender_all_radar_slots = enabled

  def _on_gear_candidate(self, enabled):
    self._params.put_bool("DefenderGearCandidate", enabled, block=True)
    ui_state.defender_gear_candidate = enabled

  def _recording_status_text(self):
    from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode, RecordingState
    if gui_app.legacy_recording:
      return tr("Legacy RECORD environment")
    recorder = gui_app.screen_recorder
    state = recorder.status if recorder is not None else RecordingState.OFF
    if state == RecordingState.OFF and ui_state.ui_recording_mode == RecordingMode.MARKERS:
      return tr("Waiting for markers")
    return {RecordingState.OFF: tr("Off"), RecordingState.STARTING: tr("Preparing"),
            RecordingState.RECOVERING: tr("Preparing"),
            RecordingState.RECORDING: tr("Recording"), RecordingState.SAVING: tr("Saving"),
            RecordingState.ERROR: tr("Recording error")}[state]

  def _recording_details(self):
    from openpilot.system.ui.sunnypilot.lib.screen_recorder import RECORDING_DIRECTORY
    recorder = gui_app.screen_recorder
    details = str(RECORDING_DIRECTORY)
    if recorder is not None:
      details += '\n' + recorder.path
      if recorder.error:
        details += '\n' + recorder.error
      details += '\n' + tr("Dropped recording frames: {}").format(recorder.dropped)
    return details
