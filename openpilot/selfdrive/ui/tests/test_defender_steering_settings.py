from types import SimpleNamespace

import pyray as rl
import pytest
from opendbc.car.landrover.values import CAR

from openpilot.common.params import Params
from openpilot.selfdrive.ui.landrover import steering
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts import mads_settings


@pytest.fixture
def settings(tmp_path, monkeypatch):
  params = Params(str(tmp_path))
  params.put_bool('Mads', True, block=True)
  params.put('CarPlatformBundle', {'platform': CAR.LANDROVER_DEFENDER_2023}, block=True)
  state = SimpleNamespace(params=params, CP=None, CP_SP=None, is_offroad=lambda: True)
  monkeypatch.setattr(steering, 'ui_state', state)
  monkeypatch.setattr(mads_settings, 'ui_state', state)
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.list_view.Params', lambda: params)
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.toggle.Params', lambda: params)
  monkeypatch.setattr('openpilot.system.ui.lib.application.gui_app.font', lambda *args: rl.Font())
  return params, state


def test_independent_control_is_removed_and_brand_selection_is_preserved(settings):
  _, state = settings
  assert steering.defender_selected()
  assert not hasattr(steering, 'independent_item')
  assert not hasattr(steering, 'save_independent')
  state.is_offroad = lambda: False
  state.CP = SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023)
  assert steering.defender_selected()


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_rr2017_uses_standard_uem_and_brake_choices(settings, mode):
  params, _ = settings
  params.put('CarPlatformBundle', {'platform': CAR.RANGEROVER_VOGUE_2017}, block=True)
  params.put('MadsSteeringMode', mode, block=True)
  params.put_bool('MadsUnifiedEngagementMode', False, block=True)
  params.put_bool('MadsMainCruiseAllowed', True, block=True)
  page = mads_settings.MadsSettingsLayout(lambda: None)
  page._update_toggles()
  assert not hasattr(page, '_rr2017_note')
  assert not page._main_cruise_toggle.action_item.get_state()
  assert params.get_bool('MadsMainCruiseAllowed')
  assert page._steering_mode.action_item.get_selected_button() == mode
  assert params.get('MadsSteeringMode') == mode and not params.get_bool('MadsUnifiedEngagementMode')


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_linked_brake_display_does_not_overwrite_saved_brake_or_uem(settings, mode):
  params, _ = settings
  params.put('MadsSteeringMode', mode, block=True)
  params.put_bool('MadsUnifiedEngagementMode', True, block=True)
  page = mads_settings.MadsSettingsLayout(lambda: None)
  page._update_toggles()
  assert page._steering_mode.action_item.get_selected_button() == mode
  assert params.get('MadsSteeringMode') == mode
  assert params.get_bool('MadsUnifiedEngagementMode')
  params.put_bool("MadsUnifiedEngagementMode", False, block=True)
  page._update_toggles()
  assert page._steering_mode.action_item.get_selected_button() == mode


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_linked_brake_options_remain_selectable_onroad(settings, mode):
  params, state = settings
  params.put_bool('MadsUnifiedEngagementMode', True, block=True)
  params.put('MadsSteeringMode', mode, block=True)
  state.CP = SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023, brand='landrover')
  state.is_offroad = lambda: False
  page = mads_settings.MadsSettingsLayout(lambda: None)
  page._update_toggles()
  assert page._steering_mode.action_item.enabled
  assert page._steering_mode.action_item.get_selected_button() == mode
  assert not page._unified_engagement_toggle.action_item.enabled


def test_onroad_brake_buttons_save_all_three_choices(settings):
  import time
  params, state = settings
  state.CP = SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023, brand='landrover')
  state.is_offroad = lambda: False
  page = mads_settings.MadsSettingsLayout(lambda: None)
  page._update_toggles()
  action = page._steering_mode.action_item
  assert action.enabled and action.enabled_buttons is None
  action._rect = rl.Rectangle(0., 0., 1050., 100.)
  for mode in (1, 2, 0):
    action._handle_mouse_release(rl.Vector2((mode + .5) * action.button_width, 50.))
    deadline = time.monotonic() + 1.
    while params.get('MadsSteeringMode') != mode and time.monotonic() < deadline:
      time.sleep(.01)
    assert params.get('MadsSteeringMode') == mode


@pytest.mark.parametrize('platform', (CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017))
def test_customize_mads_navigation_is_available_onroad_for_landrover(settings, monkeypatch, platform):
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings import steering as page_module
  params, state = settings
  state.CP = SimpleNamespace(carFingerprint=platform, brand='landrover',
                            steerControlType=page_module.car.CarParams.SteerControlType.angle)
  state.is_offroad = lambda: False
  state.is_metric = True
  monkeypatch.setattr(page_module, 'ui_state', state)
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.option_control.Params', lambda: params)
  page = page_module.SteeringLayout()
  page._update_state()
  assert page._mads_settings_button.action_item.enabled
  assert not page._mads_toggle.action_item.enabled
