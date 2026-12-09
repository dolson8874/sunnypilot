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
  monkeypatch.setattr('openpilot.system.ui.lib.application.gui_app.font', lambda *args: rl.Font())
  return params, state


def test_native_registry_default_off_persistence_and_offroad_guard(settings, tmp_path):
  params, state = settings
  assert not params.get_bool(steering.INDEPENDENT_PARAM)
  item = steering.independent_item()
  assert not item.action_item.get_state() and item.action_item.enabled
  steering.save_independent(True)
  assert Params(str(tmp_path)).get_bool(steering.INDEPENDENT_PARAM)
  state.is_offroad = lambda: False
  steering.save_independent(False)
  assert params.get_bool(steering.INDEPENDENT_PARAM)
  assert not item.action_item.enabled
  state.is_offroad = lambda: True
  params.put('CarPlatformBundle', {'platform': CAR.RANGEROVER_VOGUE_2017}, block=True)
  steering.save_independent(False)
  assert params.get_bool(steering.INDEPENDENT_PARAM) and not item.is_visible


def test_linked_brake_display_does_not_overwrite_saved_brake_or_uem(settings):
  params, _ = settings
  params.put('MadsSteeringMode', 0, block=True)
  params.put_bool('MadsUnifiedEngagementMode', True, block=True)
  page = mads_settings.MadsSettingsLayout(lambda: None)
  page._update_toggles()
  assert page._steering_mode.action_item.get_selected_button() == 2
  assert params.get('MadsSteeringMode') == 0
  assert params.get_bool('MadsUnifiedEngagementMode')
  steering.save_independent(True)
  page._update_toggles()
  assert page._steering_mode.action_item.get_selected_button() == 0
