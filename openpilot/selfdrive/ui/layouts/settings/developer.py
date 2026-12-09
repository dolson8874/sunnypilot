from openpilot.common.params import Params
from openpilot.selfdrive.ui.widgets.ssh_key import ssh_key_item
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import toggle_item, multiple_button_item, button_item
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode, RecordingState, RECORDING_DIRECTORY

if gui_app.sunnypilot_ui():
  from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp as toggle_item
  from openpilot.system.ui.sunnypilot.widgets.list_view import multiple_button_item_sp as multiple_button_item
  from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp as button_item

RECORDING_MODES = (RecordingMode.OFF, RecordingMode.ON, RecordingMode.MARKERS)

# Description constants
DESCRIPTIONS = {
  'enable_adb': tr_noop(
    "ADB (Android Debug Bridge) allows connecting to your device over USB or over the network. " +
    "See https://docs.comma.ai/how-to/connect-to-comma for more info."
  ),
  'ssh_key': tr_noop(
    "Warning: This grants SSH access to all public keys in your GitHub settings. Never enter a GitHub username " +
    "other than your own. A comma employee will NEVER ask you to add their GitHub username."
  ),
  'alpha_longitudinal': tr_noop(
    "<b>WARNING: sunnypilot longitudinal control is in alpha for this car and may disable Automatic Emergency Braking (AEB).</b><br><br>" +
    "On this car, sunnypilot defaults to the car's built-in ACC instead of sunnypilot's longitudinal control. " +
    "Enable this to switch to sunnypilot longitudinal control. " +
    "Enabling Experimental mode is recommended when enabling sunnypilot longitudinal control alpha. " +
    "Changing this setting will restart sunnypilot if the car is powered on."
  ),
}


class DeveloperLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._is_release = False  # self._params.get_bool("IsReleaseBranch")

    # Build items and keep references for callbacks/state updates
    self._adb_toggle = toggle_item(
      lambda: tr("Enable ADB"),
      description=lambda: tr(DESCRIPTIONS["enable_adb"]),
      initial_state=self._params.get_bool("AdbEnabled"),
      callback=self._on_enable_adb,
      enabled=ui_state.is_offroad,
    )

    # SSH enable toggle + SSH key management
    self._ssh_toggle = toggle_item(
      lambda: tr("Enable SSH"),
      description="",
      initial_state=self._params.get_bool("SshEnabled"),
      callback=self._on_enable_ssh,
    )
    self._ssh_keys = ssh_key_item(lambda: tr("SSH Keys"), description=lambda: tr(DESCRIPTIONS["ssh_key"]))

    self._joystick_toggle = toggle_item(
      lambda: tr("Joystick Debug Mode"),
      description="",
      initial_state=self._params.get_bool("JoystickDebugMode"),
      callback=self._on_joystick_debug_mode,
      enabled=ui_state.is_offroad,
    )

    self._long_maneuver_toggle = toggle_item(
      lambda: tr("Longitudinal Maneuver Mode"),
      description="",
      initial_state=self._params.get_bool("LongitudinalManeuverMode"),
      callback=self._on_long_maneuver_mode,
    )

    self._lat_maneuver_toggle = toggle_item(
      lambda: tr("Lateral Maneuver Mode"),
      description="",
      initial_state=self._params.get_bool("LateralManeuverMode"),
      callback=self._on_lat_maneuver_mode,
    )

    self._alpha_long_toggle = toggle_item(
      lambda: tr("sunnypilot Longitudinal Control (Alpha)"),
      description=lambda: tr(DESCRIPTIONS["alpha_longitudinal"]),
      initial_state=self._params.get_bool("AlphaLongitudinalEnabled"),
      callback=self._on_alpha_long_enabled,
      enabled=lambda: not ui_state.engaged,
    )

    self._ui_debug_toggle = toggle_item(
      lambda: tr("UI Debug Mode"),
      description="",
      initial_state=self._params.get_bool("ShowDebugInfo"),
      callback=self._on_enable_ui_debug,
    )
    self._on_enable_ui_debug(self._params.get_bool("ShowDebugInfo"))

    self._screen_recording_mode = multiple_button_item(
      lambda: tr('UI Screen Recording'),
      lambda: tr('Save the UI, including markers, locally. The mode persists across reboots. ' +
                 'Marker auto records Defender driving with lead markers enabled. Off overrides automatic recording.'),
      buttons=[lambda: tr('Off'), lambda: tr('On'), lambda: tr('Marker auto')],
      selected_index=RECORDING_MODES.index(ui_state.ui_recording_mode), button_width=200,
      callback=lambda index: ui_state.set_ui_recording_mode(RECORDING_MODES[index]),
    )
    self._screen_recording_mode.action_item.set_enabled(lambda: not gui_app.legacy_recording)
    self._screen_recording_status = button_item(
      lambda: tr('Recording status') + ': ' + self._recording_status_text(), lambda: tr('Retry'),
      description=self._recording_details, callback=lambda: ui_state.update_screen_recording(retry=True),
      enabled=lambda: gui_app.screen_recorder is not None and gui_app.screen_recorder.status == RecordingState.ERROR,
    )
    for item in (self._screen_recording_mode, self._screen_recording_status):
      item.set_visible(ui_state.screen_recording_supported)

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

    self._lead_markers_toggle = toggle_item(
      lambda: tr("Defender Lead Markers"),
      description=lambda: tr("Show the Comma model lead and the CAN1 radar candidate with distance and relative speed."),
      initial_state=self._params.get_bool("DefenderLeadMarkers"),
      callback=self._on_lead_markers,
    )

    self._surrounding_markers_toggle = toggle_item(
      lambda: tr("Defender Surrounding Radar Markers"),
      description=lambda: tr("Show up to four other radar candidates in orange on the driving screen."),
      initial_state=self._params.get_bool("DefenderSurroundingRadarMarkers"),
      callback=lambda enabled: self._params.put_bool("DefenderSurroundingRadarMarkers", enabled, block=True),
      enabled=self._lead_markers_toggle.action_item.get_state,
    )

    self._scroller = Scroller([
      self._adb_toggle,
      self._ssh_toggle,
      self._ssh_keys,
      self._joystick_toggle,
      self._long_maneuver_toggle,
      self._lat_maneuver_toggle,
      self._alpha_long_toggle,
      self._ui_debug_toggle,
      self._screen_recording_mode,
      self._screen_recording_status,
      self._record_flexray_toggle,
      self._show_flexray_status_toggle,
      self._skip_flexray_source5_toggle,
      self._lead_markers_toggle,
      self._surrounding_markers_toggle,
    ], line_separator=True, spacing=0)

    # Toggles should be not available to change in onroad state
    ui_state.add_offroad_transition_callback(self._update_toggles)

  def _render(self, rect):
    self._scroller.render(rect)

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._screen_recording_mode.action_item.set_selected_button(RECORDING_MODES.index(ui_state.ui_recording_mode))

    # Hide non-release toggles on release builds
    # TODO: we can do an onroad cycle, but alpha long toggle requires a deinit function to re-enable radar and not fault
    for item in (self._joystick_toggle, self._long_maneuver_toggle, self._lat_maneuver_toggle, self._alpha_long_toggle):
      item.set_visible(not self._is_release)

    # CP gating
    if ui_state.CP is not None:
      alpha_avail = ui_state.CP.alphaLongitudinalAvailable
      if not alpha_avail or self._is_release:
        self._alpha_long_toggle.set_visible(False)
        self._params.remove("AlphaLongitudinalEnabled")
      else:
        self._alpha_long_toggle.set_visible(True)

      long_man_enabled = ui_state.has_longitudinal_control and ui_state.is_offroad()
      self._long_maneuver_toggle.action_item.set_enabled(long_man_enabled)
      self._lat_maneuver_toggle.action_item.set_enabled(ui_state.is_offroad())
    else:
      self._long_maneuver_toggle.action_item.set_enabled(False)
      self._lat_maneuver_toggle.action_item.set_enabled(False)
      self._alpha_long_toggle.set_visible(False)

    # TODO: make a param control list item so we don't need to manage internal state as much here
    # refresh toggles from params to mirror external changes
    for key, item in (
      ("AdbEnabled", self._adb_toggle),
      ("SshEnabled", self._ssh_toggle),
      ("JoystickDebugMode", self._joystick_toggle),
      ("LongitudinalManeuverMode", self._long_maneuver_toggle),
      ("LateralManeuverMode", self._lat_maneuver_toggle),
      ("AlphaLongitudinalEnabled", self._alpha_long_toggle),
      ("ShowDebugInfo", self._ui_debug_toggle),
      ("FlexrayLoggingEnabled", self._record_flexray_toggle),
      ("FlexrayShowStatus", self._show_flexray_status_toggle),
      ("FlexraySkipSource5Recording", self._skip_flexray_source5_toggle),
      ("DefenderLeadMarkers", self._lead_markers_toggle),
      ("DefenderSurroundingRadarMarkers", self._surrounding_markers_toggle),
    ):
      item.action_item.set_state(self._params.get_bool(key))

  def _on_enable_ui_debug(self, state: bool):
    self._params.put_bool("ShowDebugInfo", state, block=True)
    gui_app.set_show_touches(state)
    gui_app.set_show_fps(state)
    gui_app.set_show_mouse_coords(state)

  def _on_lead_markers(self, enabled):
    self._params.put_bool('DefenderLeadMarkers', enabled, block=True)
    ui_state.defender_lead_markers = enabled
    ui_state.update_screen_recording()

  def _recording_status_text(self):
    if gui_app.legacy_recording:
      return tr('Legacy RECORD environment')
    recorder = gui_app.screen_recorder
    state = recorder.status if recorder is not None else RecordingState.OFF
    if state == RecordingState.OFF and ui_state.ui_recording_mode == RecordingMode.MARKERS:
      return tr('Waiting for markers')
    return {RecordingState.OFF: tr('Off'), RecordingState.STARTING: tr('Preparing'),
            RecordingState.RECORDING: tr('Recording'), RecordingState.SAVING: tr('Saving'),
            RecordingState.ERROR: tr('Recording error')}[state]

  def _recording_details(self):
    recorder = gui_app.screen_recorder
    details = str(RECORDING_DIRECTORY)
    if recorder is not None:
      details += '\n' + recorder.path
      if recorder.error:
        details += '\n' + recorder.error
      details += '\n' + tr('Dropped recording frames: {}').format(recorder.dropped)
    return details

  def _on_enable_adb(self, state: bool):
    self._params.put_bool("AdbEnabled", state, block=True)

  def _on_enable_ssh(self, state: bool):
    self._params.put_bool("SshEnabled", state, block=True)

  def _on_joystick_debug_mode(self, state: bool):
    self._params.put_bool("JoystickDebugMode", state, block=True)
    self._params.put_bool("LongitudinalManeuverMode", False, block=True)
    self._long_maneuver_toggle.action_item.set_state(False)
    self._params.put_bool("LateralManeuverMode", False, block=True)
    self._lat_maneuver_toggle.action_item.set_state(False)

  def _on_long_maneuver_mode(self, state: bool):
    self._params.put_bool("LongitudinalManeuverMode", state, block=True)
    self._params.put_bool("JoystickDebugMode", False, block=True)
    self._joystick_toggle.action_item.set_state(False)
    self._params.put_bool("LateralManeuverMode", False, block=True)
    self._lat_maneuver_toggle.action_item.set_state(False)

  def _on_lat_maneuver_mode(self, state: bool):
    self._params.put_bool("LateralManeuverMode", state, block=True)
    self._params.put_bool("JoystickDebugMode", False, block=True)
    self._joystick_toggle.action_item.set_state(False)
    self._params.put_bool("LongitudinalManeuverMode", False, block=True)
    self._long_maneuver_toggle.action_item.set_state(False)

  def _on_alpha_long_enabled(self, state: bool):
    if state:
      def confirm_callback(result: DialogResult):
        if result == DialogResult.CONFIRM:
          self._params.put_bool("AlphaLongitudinalEnabled", True, block=True)
          self._params.put_bool("OnroadCycleRequested", True, block=True)
          self._update_toggles()
        else:
          self._alpha_long_toggle.action_item.set_state(False)

      # show confirmation dialog
      content = (f"<h1>{self._alpha_long_toggle.title}</h1><br>" +
                 f"<p>{self._alpha_long_toggle.description}</p>")

      dlg = ConfirmDialog(content, tr("Enable"), rich=True, callback=confirm_callback)
      gui_app.push_widget(dlg)

    else:
      self._params.put_bool("AlphaLongitudinalEnabled", False, block=True)
      self._params.put_bool("OnroadCycleRequested", True, block=True)
      self._update_toggles()
