"""Feature-gated menu relocation must preserve existing state and callbacks."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pyray as rl
import pytest
from opendbc.car.landrover.values import CAR

from openpilot.common.params import Params
from openpilot.selfdrive.ui.landrover import settings as module, steering
from openpilot.selfdrive.ui.landrover.features import FEATURES


@pytest.fixture
def panel(tmp_path, monkeypatch):
  params = Params(str(tmp_path))
  params.put('CarPlatformBundle', {'platform': CAR.LANDROVER_DEFENDER_2023}, block=True)
  params.put_bool('Mads', True, block=True)
  params.put_bool('MadsUnifiedEngagementMode', True, block=True)
  state = SimpleNamespace(params=params, CP=None, CP_SP=None, is_offroad=lambda: True)
  if FEATURES.recording:
    from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode
    state.screen_recording_supported = True
    state.ui_recording_mode = RecordingMode.MARKERS
    state.set_ui_recording_mode = Mock()
    state.update_screen_recording = Mock()
  unsupported = set()
  if not FEATURES.flexray:
    unsupported.update(('FlexrayLoggingEnabled', 'FlexrayShowStatus', 'FlexraySkipSource5Recording'))
  if not FEATURES.radar:
    unsupported.update(('DefenderLeadMarkers', 'DefenderSurroundingRadarMarkers'))
  if not FEATURES.gear:
    unsupported.add('DefenderGearCandidate')
  if not FEATURES.recording:
    unsupported.add('UIRecordingMode')

  class GuardParams:
    def get(self, key, *args, **kwargs):
      assert key not in unsupported, key
      return params.get(key, *args, **kwargs)

    def get_bool(self, key, *args, **kwargs):
      assert key not in unsupported, key
      return params.get_bool(key, *args, **kwargs)

    def __getattr__(self, name):
      return getattr(params, name)

  monkeypatch.setattr(module, 'Params', GuardParams)
  monkeypatch.setattr(module, 'ui_state', state)
  monkeypatch.setattr(steering, 'ui_state', state)
  monkeypatch.setattr(module.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(module, '_fpga_menu_support', Mock(return_value=None))
  monkeypatch.setattr(module, 'current_lane_preference', lambda: -2)
  monkeypatch.setattr(module, 'lane_preference_available', lambda: True)
  monkeypatch.setattr(module, 'lane_preference_edit_allowed', lambda: True)
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.list_view.Params', lambda: params)
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.option_control.Params', lambda: params)
  view = module.LandRoverLayout()
  assert module._fpga_menu_support.call_count == int(FEATURES.fpga_info)
  return view, state


def stored(params):
  return {p.name: p.read_bytes() for p in Path(params.get_param_path()).iterdir() if p.is_file()}


def refresh(view):
  view._refresh_at = 0.
  view._update_state()


def test_only_supported_widgets_are_created_and_navigation_never_writes(panel):
  view, state = panel
  for field, available in (('_record_flexray_toggle', FEATURES.flexray), ('_lead_markers_toggle', FEATURES.radar),
                           ('_gear_candidate_toggle', FEATURES.gear), ('_screen_recording_mode', FEATURES.recording),
                           ('_fpga_reinstall_button', FEATURES.fpga_info)):
    assert hasattr(view, field) == available
  before = stored(state.params)
  view.show_event()
  view.hide_event()
  view.show_event()
  refresh(view)
  assert stored(state.params) == before
  assert view.lane_preference_control.get_value() == -2
  if FEATURES.recording:
    state.update_screen_recording.assert_not_called()
    state.set_ui_recording_mode.assert_not_called()


@pytest.mark.parametrize('platform', [CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017, 'KIA_CARNIVAL'])
def test_vehicle_controls_and_empty_steering_section_are_gated(panel, platform):
  view, state = panel
  state.params.put('CarPlatformBundle', {'platform': platform}, block=True)
  refresh(view)
  assert view._rr2017_toggle.is_visible == (platform == CAR.RANGEROVER_VOGUE_2017)
  assert view._independent_lkas.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)
  assert view._uem_toggle.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)
  assert view._brake_mode.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)
  assert view.items[0].is_visible == (platform != 'KIA_CARNIVAL')
  if FEATURES.fpga_info:
    assert not view._fpga_section.is_visible


def test_same_lane_preference_api_and_offroad_independent_guard(panel, monkeypatch):
  view, state = panel
  save = Mock(return_value=False)
  monkeypatch.setattr(module, 'save_lane_preference', save)
  view.lane_preference_control.set_value(3)
  save.assert_called_once_with(3, allow_onroad=True)
  assert view.lane_preference_control.get_value() == -2
  assert (view.lane_preference_control.min_value, view.lane_preference_control.max_value) == (-10, 10)
  monkeypatch.setattr(module, 'lane_preference_edit_allowed', lambda: False)
  assert not view.lane_preference_control.enabled
  state.is_offroad = lambda: False
  assert not view._independent_lkas.action_item.enabled


def test_inline_mads_preserves_linked_and_independent_brake_settings(panel):
  view, state = panel
  state.params.put("MadsSteeringMode", 0, block=True)
  before = stored(state.params)
  refresh(view)
  assert not hasattr(view, "_mads_settings_button")
  assert view._uem_toggle.action_item.get_state()
  assert view._brake_mode.action_item.get_selected_button() == 2
  assert not view._brake_mode.action_item.enabled
  view._brake_mode.action_item.callback(2)
  assert stored(state.params) == before
  steering.save_independent(True)
  refresh(view)
  assert view._brake_mode.action_item.get_selected_button() == 0
  assert view._brake_mode.action_item.enabled
  view._brake_mode.action_item.callback(1)
  refresh(view)
  assert state.params.get("MadsSteeringMode") == 1
  assert view._brake_mode.action_item.get_selected_button() == 1


def test_inline_uem_uses_existing_value_and_offroad_guard(panel):
  view, state = panel
  state.params.put("MadsSteeringMode", 0, block=True)
  view._uem_toggle.action_item.toggle._callback(False)
  refresh(view)
  assert not state.params.get_bool("MadsUnifiedEngagementMode")
  assert view._brake_mode.action_item.get_selected_button() == 0
  assert state.params.get("MadsSteeringMode") == 0
  before = stored(state.params)
  state.is_offroad = lambda: False
  assert not view._uem_toggle.action_item.enabled
  assert not view._brake_mode.action_item.enabled
  view._uem_toggle.action_item.toggle._callback(True)
  view._brake_mode.action_item.callback(1)
  assert stored(state.params) == before


def test_inline_mads_callbacks_do_not_change_another_vehicle(panel):
  view, state = panel
  state.params.put("CarPlatformBundle", {"platform": CAR.RANGEROVER_VOGUE_2017}, block=True)
  before = stored(state.params)
  view._uem_toggle.action_item.toggle._callback(False)
  view._brake_mode.action_item.callback(1)
  assert not view._uem_toggle.is_visible
  assert not view._brake_mode.is_visible
  assert stored(state.params) == before


def test_brake_setting_rejects_invalid_indices(panel):
  view, state = panel
  steering.save_independent(True)
  before = stored(state.params)
  view._brake_mode.action_item.callback(-1)
  view._brake_mode.action_item.callback(3)
  assert stored(state.params) == before


def test_recording_callbacks_keep_immediate_state_updates(panel):
  if not FEATURES.recording:
    return
  view, state = panel
  from openpilot.system.ui.sunnypilot.lib.styles import style
  from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode
  assert view._screen_recording_mode.action_item.button_width == style.BUTTON_ACTION_WIDTH
  view._screen_recording_mode.action_item.callback(2)
  state.set_ui_recording_mode.assert_called_once_with(RecordingMode.MARKERS)
  view._on_lead_markers(True)
  assert state.params.get_bool('DefenderLeadMarkers') and state.defender_lead_markers
  state.update_screen_recording.assert_called_once()
  view._on_gear_candidate(True)
  assert state.params.get_bool('DefenderGearCandidate') and state.defender_gear_candidate


def test_flexray_master_and_source5_conditions_survive_relocation(panel):
  if not FEATURES.flexray:
    return
  view, state = panel
  view._record_flexray_toggle.action_item.set_state(False)
  assert not view._show_flexray_status_toggle.action_item.enabled
  assert not view._skip_flexray_source5_toggle.action_item.enabled
  view._record_flexray_toggle.action_item.set_state(True)
  assert view._show_flexray_status_toggle.action_item.enabled
  assert view._skip_flexray_source5_toggle.action_item.enabled
  state.is_offroad = lambda: False
  assert not view._skip_flexray_source5_toggle.action_item.enabled
  assert view._show_flexray_status_toggle.action_item.enabled


@pytest.fixture
def compact(panel, monkeypatch):
  _, state = panel
  from openpilot.selfdrive.ui.landrover import mici
  from openpilot.selfdrive.ui.mici.widgets import button
  monkeypatch.setattr(mici, 'ui_state', state)
  monkeypatch.setattr(button, 'Params', lambda: state.params)
  def texture(*args, **kwargs):
    value = rl.Texture()
    value.width = value.height = 64
    return value
  monkeypatch.setattr(module.gui_app, 'texture', texture)
  monkeypatch.setattr(mici, 'current_lane_preference', lambda: -2)
  monkeypatch.setattr(mici, 'lane_preference_available', lambda: True)
  monkeypatch.setattr(mici, 'lane_preference_edit_allowed', lambda: True)
  editor = object()
  view = mici.LandRoverSettingsMici(editor)
  return view, state, editor


def test_compact_menu_reuses_same_onroad_editor_and_gates_entry(compact, monkeypatch):
  from openpilot.selfdrive.ui.landrover import mici
  view, _, editor = compact
  push = Mock()
  monkeypatch.setattr(module.gui_app, 'push_widget', push)
  assert view.lane_preference_page is editor
  view._choose_lane_preference()
  push.assert_called_once_with(editor)
  monkeypatch.setattr(mici, 'lane_preference_edit_allowed', lambda: False)
  assert not view._lane_preference.enabled
  view._choose_lane_preference()
  assert push.call_count == 1
  assert hasattr(view, '_flexray_page') == FEATURES.flexray
  assert hasattr(view, '_fpga_button') == FEATURES.fpga_info


def test_compact_page_navigation_preserves_params_and_effective_brake(compact):
  view, state, _ = compact
  state.params.put('MadsSteeringMode', 0, block=True)
  before = stored(state.params)
  view.show_event()
  view._update_state()
  view._steering_page._update_state()
  assert view._steering_page._brake.value == view._steering_page._options[2]
  assert stored(state.params) == before
  state.params.put('CarPlatformBundle', {'platform': CAR.RANGEROVER_VOGUE_2017}, block=True)
  assert not view._steering_page._independent.is_visible
  assert view._steering_page._rr2017_mads.is_visible
  assert not view._steering_page._uem.is_visible


def test_compact_flexray_dependency_uses_current_stored_master(compact):
  if not FEATURES.flexray:
    return
  view, state, _ = compact
  state.params.put_bool('FlexrayLoggingEnabled', False, block=True)
  assert not view._flexray_page._status.enabled
  assert not view._flexray_page._skip5.enabled
  state.params.put_bool('FlexrayLoggingEnabled', True, block=True)
  assert view._flexray_page._status.enabled
  assert view._flexray_page._skip5.enabled
  state.is_offroad = lambda: False
  assert not view._flexray_page._skip5.enabled
