"""Feature-gated menu relocation must preserve existing state and callbacks."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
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
    state.ui_recording_mode = RecordingMode.OFF
    state.set_ui_recording_mode = Mock()
    state.update_screen_recording = Mock()
  unsupported = set()
  if not FEATURES.flexray:
    unsupported.update(('FlexrayLoggingEnabled', 'FlexrayShowStatus', 'FlexraySkipSource5Recording'))
  if not FEATURES.radar:
    unsupported.update(('DefenderLeadMarkers', 'DefenderSurroundingRadarMarkers', 'DefenderAllRadarSlots'))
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
                           ('_gear_candidate_toggle', FEATURES.gear), ('_screen_recording_mode', FEATURES.recording)):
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
  assert not hasattr(view, '_rr2017_toggle')
  assert not hasattr(view, '_independent_lkas')
  assert not hasattr(view, "_mads_guidance")
  if FEATURES.fpga_info:
    assert view._fpga_card is None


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
  assert not hasattr(view, '_independent_lkas')


def test_brand_menu_preserves_preferences_without_mads_controls_or_guidance(panel):
  view, state = panel
  state.params.put("MadsSteeringMode", 0, block=True)
  before = stored(state.params)
  for field in ("_mads_toggle", "_uem_toggle", "_brake_mode", "_mads_settings_button", "_mads_guidance"):
    assert not hasattr(view, field)
  view.show_event()
  refresh(view)
  view.hide_event()
  assert stored(state.params) == before


def test_external_mads_choices_remain_unchanged_when_menu_reopens(panel):
  view, state = panel
  for independent, uem, brake in ((False, True, 0), (True, False, 1), (True, True, 2)):
    state.params.put_bool('DefenderLkasIndependent', independent, block=True)
    state.params.put_bool("MadsUnifiedEngagementMode", uem, block=True)
    state.params.put("MadsSteeringMode", brake, block=True)
    before = stored(state.params)
    view.show_event()
    refresh(view)
    view.hide_event()
    assert stored(state.params) == before
    assert not hasattr(view, '_independent_lkas')


def test_recording_callbacks_keep_immediate_state_updates(panel):
  if not FEATURES.recording:
    return
  view, state = panel
  from openpilot.system.ui.sunnypilot.lib.styles import style
  from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode
  assert view._screen_recording_mode.action_item.button_width == style.BUTTON_ACTION_WIDTH
  view._screen_recording_mode.action_item.callback(1)
  state.set_ui_recording_mode.assert_called_once_with(RecordingMode.ON)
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


def test_compact_navigation_preserves_params_without_an_empty_steering_page(compact):
  view, state, _ = compact
  state.params.put('MadsSteeringMode', 0, block=True)
  for platform in (CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017):
    state.params.put('CarPlatformBundle', {'platform': platform}, block=True)
    before = stored(state.params)
    view.show_event()
    view._update_state()
    for field in ("_steering_page", "_steering_button", "_mads", "_uem", "_brake"):
      assert not hasattr(view, field)
    assert stored(state.params) == before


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


def test_fpga_focus_uses_final_row_heights_once_without_resetting_user_scroll(panel, monkeypatch):
  view, _ = panel
  first = Mock(is_visible=True, rect=rl.Rectangle(0, 0, 1560, 100))
  card = Mock(is_visible=True, rect=rl.Rectangle(0, 0, 1560, 200))
  view._fpga_card = card
  view.items = [first, card]
  def measure(rect):
    first.rect.height = 300
    card.rect.height = 400
  monkeypatch.setattr(view._scroller, 'render', Mock(side_effect=measure))
  offset = Mock()
  monkeypatch.setattr(view._scroller.scroll_panel, 'set_offset', offset)
  view.focus_fpga()
  view._render(rl.Rectangle(550, 25, 1560, 500))
  offset.assert_called_once_with(-201)
  assert not view._fpga_focus_pending
  view._render(rl.Rectangle(550, 25, 1560, 500))
  offset.assert_called_once_with(-201)


@pytest.mark.parametrize('platform', [CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017, 'OTHER_CAR', None])
def test_flexray_menu_is_visible_only_for_supported_defender(panel, platform):
  view, state = panel
  state.params.put('CarPlatformBundle', {'platform': platform}, block=True)
  if FEATURES.flexray:
    for item in (view._record_flexray_toggle, view._show_flexray_status_toggle, view._skip_flexray_source5_toggle):
      assert item.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)


@pytest.mark.parametrize('platform', [CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017, 'OTHER_CAR'])
def test_compact_flexray_menu_is_visible_only_for_supported_defender(compact, platform):
  view, state, _ = compact
  state.params.put('CarPlatformBundle', {'platform': platform}, block=True)
  if FEATURES.flexray:
    assert view._recording_button.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)
    for item in (view._flexray_page._record, view._flexray_page._status, view._flexray_page._skip5):
      assert item.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)


@pytest.mark.skipif(not FEATURES.radar, reason='Radar display not supported')
def test_all_radar_slots_default_off_persists_and_does_not_change_surrounding_preference(panel):
  view, state = panel
  assert not state.params.get_bool('DefenderAllRadarSlots')
  view._on_lead_markers(True)
  state.params.put_bool('DefenderSurroundingRadarMarkers', True, block=True)
  view._on_all_radar_slots(True)
  refresh(view)
  assert state.defender_all_radar_slots and state.params.get_bool('DefenderAllRadarSlots')
  assert not view._surrounding_markers_toggle.enabled
  assert state.params.get_bool('DefenderSurroundingRadarMarkers')
  view._on_all_radar_slots(False)
  refresh(view)
  assert not state.defender_all_radar_slots and view._surrounding_markers_toggle.enabled
  view._on_all_radar_slots(True)
  other = module.LandRoverLayout()
  assert other._all_radar_slots_toggle.action_item.get_state()
  state.params.put('CarPlatformBundle', {'platform': CAR.RANGEROVER_VOGUE_2017}, block=True)
  assert not other._all_radar_slots_toggle.is_visible


def test_vehicle_warning_test_is_defender_only_and_cannot_transmit_before_fpga_support(panel):
  view, state = panel
  if not FEATURES.flexray:
    return
  item = view._oem_warning_test
  assert not item.action_item.enabled
  before = stored(state.params)
  for platform in (CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017, 'OTHER_CAR'):
    state.params.put('CarPlatformBundle', {'platform': platform}, block=True)
    assert item.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)
  state.params.put('CarPlatformBundle', {'platform': CAR.LANDROVER_DEFENDER_2023}, block=True)
  # The disabled action has no request/preview sender or persistent test state.
  assert not item.action_item.enabled
  after = stored(state.params)
  assert {k: v for k, v in before.items() if k != 'CarPlatformBundle'} == {k: v for k, v in after.items() if k != 'CarPlatformBundle'}


def test_warning_mode_selector_replaces_sound_button_without_sending(panel, monkeypatch):
  view, state = panel
  if not FEATURES.flexray:
    return
  from opendbc.car.landrover.warning_test_modes import Mode
  selector = view._warning_mode_selector
  assert not hasattr(view, '_oem_sound_test')
  assert selector is not view._oem_warning_test
  assert selector.action_item.enabled
  before = stored(state.params)
  dialogs = []

  def dialog(title, options, current, callback):
    item = SimpleNamespace(title=title, options=options, selection=current, callback=callback)
    dialogs.append(item)
    return item

  monkeypatch.setattr(module, 'MultiOptionDialog', dialog)
  monkeypatch.setattr(module.gui_app, 'push_widget', lambda widget: None)
  view._choose_warning_test()
  assert len(dialogs[-1].options) == 6
  for mode, label in view._warning_test_menu.choices():
    dialogs[-1].selection = label
    dialogs[-1].callback(module.DialogResult.CONFIRM)
    assert view._warning_test_menu.mode == mode
    assert not view._oem_warning_test.action_item.enabled  # No fresh onroad status.
  dialogs[-1].selection = dialogs[-1].options[0]
  dialogs[-1].callback(module.DialogResult.CANCEL)
  assert view._warning_test_menu.mode == view._warning_test_menu.SWEEP
  for platform in (CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017, 'OTHER_CAR'):
    state.params.put('CarPlatformBundle', {'platform': platform}, block=True)
    assert selector.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)
  view._choose_warning_test()
  assert len(dialogs) == 1  # Other vehicle cannot open the selector.
  state.params.put('CarPlatformBundle', {'platform': CAR.LANDROVER_DEFENDER_2023}, block=True)
  assert {k: v for k, v in stored(state.params).items() if k != 'CarPlatformBundle'} == {
    k: v for k, v in before.items() if k != 'CarPlatformBundle'}
