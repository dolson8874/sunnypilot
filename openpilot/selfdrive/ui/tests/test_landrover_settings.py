"""Settings relocation must preserve Params, feature lifecycles and RR2017 policy."""
import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
import pytest
from opendbc.car.landrover.values import CAR

from openpilot.common.params import Params
from openpilot.selfdrive.ui.landrover import settings as module
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts import mads_settings
from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode


@pytest.fixture
def setup_panel(tmp_path, monkeypatch):
  params = Params(str(tmp_path))
  state = SimpleNamespace(params=params, CP=None, is_offroad=lambda: True,
                          screen_recording_supported=True, ui_recording_mode=RecordingMode.OFF,
                          update_screen_recording=Mock(), set_ui_recording_mode=Mock())
  monkeypatch.setattr(module, 'Params', lambda: params)
  monkeypatch.setattr(module, 'ui_state', state)
  monkeypatch.setattr('openpilot.selfdrive.ui.landrover.steering.ui_state', state)
  monkeypatch.setattr(mads_settings, 'ui_state', state)
  monkeypatch.setattr(module.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(module, '_fpga_menu_support', lambda: None)
  monkeypatch.setattr(module, 'current_lane_preference', lambda: -2)
  monkeypatch.setattr(module, 'lane_preference_available', lambda: True)
  monkeypatch.setattr(module, 'lane_preference_edit_allowed', lambda: True)
  # Other param-backed widgets use their own Params instance.
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.list_view.Params', lambda: params)
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.option_control.Params', lambda: params)
  return module.LandRoverLayout(), state


def stored_values(params):
  return {p.name: p.read_bytes() for p in Path(params.get_param_path()).iterdir() if p.is_file()}


def refresh(panel):
  panel._refresh_at = 0.
  panel._update_state()


def test_navigation_never_changes_stored_settings_or_recording_request(setup_panel):
  panel, state = setup_panel
  for key in ('FlexrayLoggingEnabled', 'FlexrayShowStatus', 'FlexraySkipSource5Recording', 'DefenderLeadMarkers',
              'DefenderSurroundingRadarMarkers', 'RR2017Mads'):
    state.params.put_bool(key, True, block=True)
  state.params.put('BlendfulLanePreferenceStep', -2, block=True)
  state.params.put('UIRecordingMode', 'markers', block=True)
  before = stored_values(state.params)
  panel.show_event()
  panel.hide_event()
  panel.show_event()
  assert stored_values(state.params) == before
  state.update_screen_recording.assert_not_called()
  state.set_ui_recording_mode.assert_not_called()
  assert panel.lane_preference_control.get_value() == -2


def test_master_child_and_offroad_requirements_survive_relocation(setup_panel):
  panel, state = setup_panel
  panel._record_flexray_toggle.action_item.set_state(False)
  assert not panel._show_flexray_status_toggle.action_item.enabled
  assert not panel._skip_flexray_source5_toggle.action_item.enabled
  panel._record_flexray_toggle.action_item.set_state(True)
  assert panel._show_flexray_status_toggle.action_item.enabled
  assert panel._skip_flexray_source5_toggle.action_item.enabled
  state.is_offroad = lambda: False
  assert panel._show_flexray_status_toggle.action_item.enabled
  assert not panel._skip_flexray_source5_toggle.action_item.enabled
  panel._lead_markers_toggle.action_item.set_state(False)
  assert not panel._surrounding_markers_toggle.action_item.enabled
  panel._lead_markers_toggle.action_item.set_state(True)
  assert panel._surrounding_markers_toggle.action_item.enabled


def test_lane_editor_uses_existing_guards_and_write_api(setup_panel, monkeypatch):
  panel, _ = setup_panel
  save = Mock(return_value=False)
  monkeypatch.setattr(module, 'save_lane_preference', save)
  panel.lane_preference_control.set_value(3)
  save.assert_called_once_with(3, allow_onroad=True)
  assert panel.lane_preference_control.get_value() == -2
  save.return_value = True
  panel.lane_preference_control.set_value(3)
  assert panel.lane_preference_control.get_value() == 3
  for gate in ('lane_preference_available', 'lane_preference_edit_allowed'):
    with monkeypatch.context() as m:
      m.setattr(module, gate, lambda: False)
      assert not panel.lane_preference_control.enabled
      assert panel._lane_preference_description()
  assert panel.lane_preference_control.min_value == -10
  assert panel.lane_preference_control.max_value == 10


def test_gear_display_toggle_persists_and_does_not_control_recording(setup_panel):
  panel, state = setup_panel
  assert panel._gear_candidate_toggle.title == 'Gear display'
  assert 'not a confirmed engaged gear' in panel._gear_candidate_toggle.description
  assert not state.params.get_bool('DefenderGearCandidate')
  panel._on_gear_candidate(True)
  assert state.params.get_bool('DefenderGearCandidate') and state.defender_gear_candidate
  refresh(panel)
  assert panel._gear_candidate_toggle.action_item.get_state()
  panel._on_gear_candidate(False)
  assert not state.params.get_bool('DefenderGearCandidate') and not state.defender_gear_candidate
  state.update_screen_recording.assert_not_called()


def test_menu_uses_setting_rows_without_duplicate_section_headers(setup_panel):
  panel, _ = setup_panel
  assert not hasattr(panel, "_mads_guidance")
  assert panel.lane_preference.title == 'Lane position'
  assert panel._screen_recording_mode.inline
  assert len(panel._screen_recording_mode.action_item.buttons) == 2


def test_lane_unavailable_explanation_disappears_without_empty_row_height(setup_panel, monkeypatch):
  panel, _ = setup_panel
  item = panel.lane_preference
  item._update_state()
  assert not item.description_visible
  normal_height = item.rect.height
  # Stub text height, because these unit tests use an empty raylib font.
  monkeypatch.setattr(item._html_renderer, 'get_total_height', lambda width: 90. if item.description else 0.)
  monkeypatch.setattr(module, 'lane_preference_available', lambda: False)
  item._update_state()
  assert item.description_visible and item.rect.height > normal_height
  monkeypatch.setattr(module, 'lane_preference_available', lambda: True)
  item._update_state()
  assert not item.description_visible and item.rect.height == normal_height
  assert item.action_item.get_value() == -2


@pytest.mark.parametrize('offroad', (True, False))
@pytest.mark.parametrize('platform', (None, CAR.RANGEROVER_VOGUE_2017, CAR.LANDROVER_DEFENDER_2023))
def test_rr2017_visibility_respects_selected_or_actual_vehicle(setup_panel, platform, offroad):
  panel, state = setup_panel
  state.is_offroad = lambda: offroad
  state.CP = SimpleNamespace(carFingerprint=platform)
  if offroad and platform is not None:
    state.params.put('CarPlatformBundle', {'platform': platform}, block=True)
    state.CP = None
  refresh(panel)
  assert not hasattr(panel, '_rr2017_toggle')
  assert not hasattr(panel, '_mads_guidance')


def test_rr2017_mads_page_retains_general_policy_without_parameter_normalization(setup_panel, monkeypatch):
  _, state = setup_panel
  state.params.put('CarPlatformBundle', {'platform': CAR.RANGEROVER_VOGUE_2017}, block=True)
  state.params.put_bool('Mads', True, block=True)
  state.params.put_bool('MadsMainCruiseAllowed', False, block=True)
  state.params.put_bool('MadsUnifiedEngagementMode', False, block=True)
  state.params.put('MadsSteeringMode', 0, block=True)
  page = mads_settings.MadsSettingsLayout(lambda: None)
  before = stored_values(state.params)
  monkeypatch.setattr(page, '_mads_limited_settings', Mock(side_effect=AssertionError('RR2017 must skip normalization')))
  page._update_toggles()
  assert not hasattr(page, '_rr2017_note')
  assert not page._main_cruise_toggle.action_item.enabled
  assert page._unified_engagement_toggle.action_item.enabled
  assert page._steering_mode.action_item.enabled
  assert stored_values(state.params) == before


def test_fpga_status_is_optional_and_inline_without_a_second_page(setup_panel, monkeypatch):
  panel, state = setup_panel
  assert panel._fpga_card is None
  card = Mock()
  support = SimpleNamespace(selected=Mock(return_value=True), FpgaUpdateCard=Mock(return_value=card))
  monkeypatch.setattr(module, '_fpga_menu_support', lambda: support)
  view = module.LandRoverLayout()
  if not module.FEATURES.fpga_info:
    assert view._fpga_card is None
    support.FpgaUpdateCard.assert_not_called()
    return
  assert view._fpga_card is card and view.items[-1] is card
  support.FpgaUpdateCard.assert_called_once_with(view._params, on_focus=view.focus_fpga)
  push = Mock()
  monkeypatch.setattr(module.gui_app, 'push_widget', push)
  view.focus_fpga()
  assert view._fpga_focus_pending
  support.selected.return_value = False
  refresh(view)
  card.set_visible.assert_called_with(False)
  push.assert_not_called()
  state.update_screen_recording.assert_not_called()


def test_optional_module_absence_does_not_hide_broken_dependencies(monkeypatch):
  original = module.import_module
  def absent(name):
    raise ModuleNotFoundError(name=name)
  monkeypatch.setattr(module, 'import_module', absent)
  assert module._fpga_menu_support() is None
  def broken(name):
    raise ModuleNotFoundError(name='a_missing_dependency')
  monkeypatch.setattr(module, 'import_module', broken)
  with pytest.raises(ModuleNotFoundError):
    module._fpga_menu_support()
  monkeypatch.setattr(module, 'import_module', original)


def test_only_c3_vehicle_registers_brand_settings_without_a_duplicate_panel():
  root = Path(__file__).resolve().parents[1]
  settings = ast.parse((root / 'sunnypilot/layouts/settings/settings.py').read_text())
  enum = next(n for n in ast.walk(settings) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'IntEnum')
  assert [n.value for n in enum.args[1].right.elts][-2:] == ['VEHICLE', 'LANDROVER']
  # Keep enum numbering compatible, but remove its separately constructed page.
  assert 'PanelType.LANDROVER:' not in (root / 'sunnypilot/layouts/settings/settings.py').read_text()
  factory = (root / 'sunnypilot/layouts/settings/vehicle/brands/factory.py').read_text()
  assert '"landrover": LandRoverSettings' in factory
  dev = (root / 'layouts/settings/developer.py').read_text()
  for key in ('FlexrayLoggingEnabled', 'DefenderLeadMarkers', 'UIRecordingMode'):
    assert key not in dev
  assert 'ShowDebugInfo' in dev and 'AlphaLongitudinalEnabled' in dev
  models = (root / 'sunnypilot/layouts/settings/models.py').read_text()
  assert 'not landrover_selected()' in models and '"Blendful"' in models and '"CameraOffset"' in models
  assert 'LandRoverLayout' not in (root / 'sunnypilot/mici/layouts/settings.py').read_text()
