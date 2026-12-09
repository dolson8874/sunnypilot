"""Land Rover controls, sharing existing state and feature callbacks."""
from importlib import import_module
import time

from opendbc.car.landrover.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.landrover.features import FEATURES
from openpilot.selfdrive.ui.landrover.steering import INDEPENDENT_PARAM, independent_item, selected_platform
from openpilot.selfdrive.ui.sunnypilot.model_info import (current_lane_preference, lane_preference_available, lane_preference_edit_allowed,
                                                        lane_preference_label, save_lane_preference)
from openpilot.sunnypilot.modeld_v2.constants import PREFERENCE_LEVELS, PREFERENCE_PARAM
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.confirm_dialog import alert_dialog
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.sunnypilot.widgets.list_view import (ListItemSP, toggle_item_sp as toggle_item,
                                                           multiple_button_item_sp as multiple_button_item, button_item_sp as button_item)
from openpilot.system.ui.sunnypilot.widgets.option_control import OptionControlSP


def rr2017_selected():
  return selected_platform(ui_state) == CAR.RANGEROVER_VOGUE_2017


def landrover_selected():
  return selected_platform(ui_state) in (CAR.RANGEROVER_VOGUE_2017, CAR.LANDROVER_DEFENDER_2023)


def _fpga_menu_support():
  # Only branches with existing read-only preparation expose the information.
  try:
    return import_module("openpilot.selfdrive.ui.layouts.settings.defender_fpga")
  except ModuleNotFoundError as error:
    if error.name != "openpilot.selfdrive.ui.layouts.settings.defender_fpga":
      raise
    return None


class LandRoverLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._refresh_at = 0.
    self._bindings = []
    self.items = []
    self._mads_page = None
    self._independent_lkas = independent_item()
    self._bindings.append((INDEPENDENT_PARAM, self._independent_lkas))
    self._rr2017_toggle = toggle_item(
      lambda: tr("Range Rover Vogue 2017 MADS"),
      description=lambda: tr("Stock ACC engages steering. Braking cancels ACC and keeps steering assist. Press CANCEL with ACC off to disengage steering."),
      initial_state=bool(self._params.get("RR2017Mads", return_default=True)),
      callback=lambda enabled: self._params.put_bool("RR2017Mads", enabled, block=True),
      enabled=ui_state.is_offroad,
    )
    self._rr2017_toggle.set_visible(rr2017_selected)
    self._bindings.append(("RR2017Mads", self._rr2017_toggle))
    self._mads_settings_button = button_item(
      lambda: tr("MADS settings"), lambda: tr("Open"), callback=self._open_mads, enabled=ui_state.is_offroad,
      description=lambda: tr("Use the existing MADS, UEM and brake settings. Restart after changing engagement settings."),
    )
    self._mads_settings_button.set_visible(lambda: selected_platform(ui_state) == CAR.LANDROVER_DEFENDER_2023)
    self._mads_toggle = toggle_item(lambda: tr("MADS"), param="Mads", enabled=ui_state.is_offroad)
    self._mads_toggle.set_visible(landrover_selected)
    self._bindings.append(("Mads", self._mads_toggle))
    self._section(tr_noop("Steering"), [self._independent_lkas, self._rr2017_toggle, self._mads_toggle, self._mads_settings_button])

    self.lane_preference_control = OptionControlSP(
      PREFERENCE_PARAM, PREFERENCE_LEVELS.start, PREFERENCE_LEVELS.stop - 1,
      enabled=lambda: lane_preference_available() and lane_preference_edit_allowed(),
      label_width=500, label_callback=lane_preference_label,
      read_value=current_lane_preference, write_value=lambda level: save_lane_preference(level, allow_onroad=True),
    )
    self.lane_preference = ListItemSP(title=lambda: tr("Lane position preference"), action_item=self.lane_preference_control,
                                    description=self._lane_preference_description, description_visible=True)
    self._section(tr_noop("Lane position"), [self.lane_preference])

    if FEATURES.radar:
      self._lead_markers_toggle = toggle_item(
        lambda: tr("Defender Lead Markers"),
        description=lambda: tr("Show the Comma model lead and the CAN1 radar candidate with distance and relative speed."),
        initial_state=self._params.get_bool("DefenderLeadMarkers"), callback=self._on_lead_markers,
      )
      self._surrounding_markers_toggle = toggle_item(
        lambda: tr("Defender Surrounding Radar Markers"),
        description=lambda: tr("Show up to four other radar candidates in orange on the driving screen."),
        initial_state=self._params.get_bool("DefenderSurroundingRadarMarkers"),
        callback=lambda enabled: self._params.put_bool("DefenderSurroundingRadarMarkers", enabled, block=True),
        enabled=self._lead_markers_toggle.action_item.get_state,
      )
      self._bindings.extend([("DefenderLeadMarkers", self._lead_markers_toggle),
                             ("DefenderSurroundingRadarMarkers", self._surrounding_markers_toggle)])
      self._section(tr_noop("Radar display"), [self._lead_markers_toggle, self._surrounding_markers_toggle])
    if FEATURES.gear:
      self._gear_candidate_toggle = toggle_item(
        lambda: tr("Defender Gear Candidate"),
        description=lambda: tr("Show the CAN0 gear candidate beside the selector display. The candidate is not a confirmed engaged gear. " +
                               "Read-only display; steering and cruise control are unchanged."),
        initial_state=self._params.get_bool("DefenderGearCandidate"), callback=self._on_gear_candidate,
      )
      self._bindings.append(("DefenderGearCandidate", self._gear_candidate_toggle))
      self._section(tr_noop("Gear display"), [self._gear_candidate_toggle])
    if FEATURES.flexray:
      self._record_flexray_toggle = toggle_item(
        lambda: tr("Record FlexRay Data"),
        description=lambda: tr("Record FlexRay data with the driving logs when the vehicle is on, including dashcam mode. " +
                               "A connected FlexRay capture board is required. Changes take effect without restarting sunnypilot."),
        initial_state=self._params.get_bool("FlexrayLoggingEnabled"),
        callback=lambda enabled: self._params.put_bool("FlexrayLoggingEnabled", enabled, block=True),
      )
      self._show_flexray_status_toggle = toggle_item(
        lambda: tr("Show FlexRay Receive Status"),
        description=lambda: tr("Show FlexRay receive status and source 4/6 frame rates on the driving screen. " +
                               "This only changes the display; data collection and logging are unchanged."),
        initial_state=self._params.get_bool("FlexrayShowStatus"),
        callback=lambda enabled: self._params.put_bool("FlexrayShowStatus", enabled, block=True),
        enabled=self._record_flexray_toggle.action_item.get_state,
      )
      self._skip_flexray_source5_toggle = toggle_item(
        lambda: tr("Skip FlexRay source 5 recording"),
        description=lambda: tr("Keep recording sources 4 and 6. Takes effect when capture next starts."),
        initial_state=self._params.get_bool("FlexraySkipSource5Recording"),
        callback=lambda enabled: self._params.put_bool("FlexraySkipSource5Recording", enabled, block=True),
        enabled=lambda: ui_state.is_offroad() and self._record_flexray_toggle.action_item.get_state(),
      )
      rows = [self._record_flexray_toggle, self._show_flexray_status_toggle, self._skip_flexray_source5_toggle]
      self._bindings.extend(zip(("FlexrayLoggingEnabled", "FlexrayShowStatus", "FlexraySkipSource5Recording"), rows, strict=True))
      self._section(tr_noop("Data recording"), rows)
    if FEATURES.recording:
      from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode, RecordingState
      self._recording_modes = (RecordingMode.OFF, RecordingMode.ON, RecordingMode.MARKERS)
      self._screen_recording_mode = multiple_button_item(
        lambda: tr("UI Screen Recording"),
        lambda: tr("Save the UI, including markers, locally. The mode persists across reboots. " +
                   "Marker auto records Defender driving with lead markers enabled. Off overrides automatic recording."),
        buttons=[lambda: tr("Off"), lambda: tr("On"), lambda: tr("Marker auto")],
        selected_index=self._recording_modes.index(ui_state.ui_recording_mode), button_width=200,
        callback=lambda index: ui_state.set_ui_recording_mode(self._recording_modes[index]),
      )
      self._screen_recording_mode.action_item.set_enabled(lambda: not gui_app.legacy_recording)
      self._screen_recording_status = button_item(
        lambda: tr("Recording status") + ': ' + self._recording_status_text(), lambda: tr("Retry"),
        description=self._recording_details, callback=lambda: ui_state.update_screen_recording(retry=True),
        enabled=lambda: gui_app.screen_recorder is not None and gui_app.screen_recorder.status == RecordingState.ERROR,
      )
      for item in (self._screen_recording_mode, self._screen_recording_status):
        item.set_visible(lambda: ui_state.screen_recording_supported)
      self._section(tr_noop("Screen recording"), [self._screen_recording_mode, self._screen_recording_status])
    self._fpga_support = _fpga_menu_support() if FEATURES.fpga_info else None
    if FEATURES.fpga_info:
      self._fpga_reinstall_button = button_item(
        lambda: tr("FPGA firmware information"), lambda: tr("View"),
        description=lambda: tr("View existing firmware preparation and reinstall information. This does not program the FPGA."),
        callback=self._show_fpga_reinstall_details,
      )
      self._fpga_section = self._section(tr_noop("FPGA information"), [self._fpga_reinstall_button])
    self._scroller = Scroller(self.items, line_separator=True, spacing=0)
    self._update_state()

  def _section(self, title, rows):
    header = ListItemSP(title=lambda: tr(title))
    header.set_visible(lambda: any(row.is_visible for row in rows))
    self.items.extend([header, *rows])
    return header

  def _open_mads(self):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.mads_settings import MadsSettingsLayout
    if self._mads_page is None:
      self._mads_page = MadsSettingsLayout(lambda: gui_app.pop_widget())
    gui_app.push_widget(self._mads_page)

  def _render(self, rect):
    self.lane_preference.description_visible = True
    self._scroller.render(rect)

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
    self.lane_preference_control.current_value = current_lane_preference()
    for key, item in self._bindings:
      value = self._params.get(key, return_default=True) if key == "RR2017Mads" else self._params.get_bool(key)
      item.action_item.set_state(bool(value))
    if FEATURES.recording:
      self._screen_recording_mode.action_item.set_selected_button(self._recording_modes.index(ui_state.ui_recording_mode))
    if FEATURES.fpga_info:
      visible = self._fpga_support is not None and self._fpga_support.fpga_reinstall_details(self._params) is not None
      self._fpga_reinstall_button.set_visible(visible)

  @staticmethod
  def _lane_preference_description():
    if not lane_preference_available():
      return tr("Enable Blendful with a supported model in Models to adjust lane position.")
    if not lane_preference_edit_allowed():
      return tr("Lane position cannot be changed in the current driving state.")
    return ''

  def _show_fpga_reinstall_details(self):
    if self._fpga_support is not None:
      details = self._fpga_support.fpga_reinstall_details(self._params)
      if details is not None:
        gui_app.push_widget(alert_dialog(details))

  def _on_lead_markers(self, enabled):
    self._params.put_bool("DefenderLeadMarkers", enabled, block=True)
    ui_state.defender_lead_markers = enabled
    ui_state.update_screen_recording()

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
