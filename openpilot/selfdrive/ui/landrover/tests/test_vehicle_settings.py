"""Vehicle hosts the existing items; viewing/selecting must not alter settings."""
from pathlib import Path
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import raylib_nb as rl

from opendbc.car.structs import car
from opendbc.car.landrover.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.ui.landrover import settings, steering, fpga_notice
from openpilot.selfdrive.ui.sunnypilot.layouts.settings import vehicle
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle import platform_selector
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.factory import BrandSettingsFactory
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode


@pytest.fixture
def context(tmp_path, monkeypatch):
  params = Params(str(tmp_path))
  state = SimpleNamespace(params=params, CP=None, CP_SP=None, is_offroad=lambda: True,
                          screen_recording_supported=True, ui_recording_mode=RecordingMode.OFF,
                          set_ui_recording_mode=Mock(), update_screen_recording=Mock())
  for mod in (vehicle, platform_selector, settings, steering):
    monkeypatch.setattr(mod, 'ui_state', state)
  monkeypatch.setattr(settings, 'Params', lambda: params)
  monkeypatch.setattr(settings.gui_app, 'font', lambda *a: rl.Font())
  monkeypatch.setattr(settings.gui_app, 'texture', lambda *a, **kw: rl.Texture())
  monkeypatch.setattr(settings, 'current_lane_preference', lambda: 0)
  monkeypatch.setattr(settings, 'lane_preference_available', lambda: False)
  monkeypatch.setattr(settings, 'lane_preference_edit_allowed', lambda: True)
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.list_view.Params', lambda: params)
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.option_control.Params', lambda: params)

  class Card(Widget):
    def __init__(self, params, on_focus):
      super().__init__()
      self.on_focus = on_focus
      self.shown = False
      self.rect.height = 100
    def show_event(self): self.shown = True
    def hide_event(self): self.shown = False
    def _render(self, rect): pass

  monkeypatch.setattr(settings, '_fpga_menu_support', lambda: SimpleNamespace(
    FpgaUpdateCard=Card, selected=lambda _: steering.defender_selected()))
  return params, state


def stored(params):
  return {p.name:p.read_bytes() for p in Path(params.get_param_path()).iterdir() if p.is_file()}


def wait_param(params, key, predicate):
  deadline = time.monotonic() + 1
  while not predicate(value := params.get(key)):
    assert time.monotonic() < deadline, key
    time.sleep(.005)
  return value


@pytest.fixture
def legacy_warning_menu(monkeypatch):
  # Preserve the original lifecycle regression as historical PC behavior.
  # Production uses the nonexecuting two-probe menu tested separately below.
  from openpilot.selfdrive.ui.landrover import warning_test
  monkeypatch.setattr(warning_test, 'WarningTestMenu', warning_test.LegacyWarningTestMenu)


@pytest.mark.parametrize('selection', ['manual', 'automatic'])
def test_embedded_warning_menu_opens_without_request_and_closes(context, tmp_path, selection, legacy_warning_menu):
  from openpilot.selfdrive.car.landrover.tests.test_warning_test import setup, NOW
  from openpilot.selfdrive.car.landrover.warning_test import MENU_TIME, STATUS, REQUEST
  params, state = context
  state.is_offroad = lambda: False
  state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023)
  if selection == 'manual':
    params.put('CarPlatformBundle', {'brand': 'landrover', 'platform': CAR.LANDROVER_DEFENDER_2023}, block=True)
  else:
    state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023)
  params.put_bool('IsOffroad', False, block=True)
  view = vehicle.VehicleLayout()
  view._update_state()
  menu = view._brand_settings.panel._warning_test_menu
  now = [NOW]
  menu.clock = lambda: now[0]
  menu.directory = tmp_path
  assert not menu.visible and params.get(MENU_TIME) is None
  view.show_event()
  wait_param(params, MENU_TIME, lambda value: value == NOW)
  cp, cs, sm, _, bridge = setup()
  bridge.params = params
  bridge.update(cp, cs, sm, NOW)
  wait_param(params, STATUS, lambda value: isinstance(value, dict) and value['eligible'])
  now[0] += 210_000_000
  menu.tick()
  assert menu.enabled() and menu.status['eligibilityReason'] == 'READY'
  assert params.get(REQUEST) is None  # Viewing must never start a test.
  view.hide_event()
  assert not menu.visible and params.get(MENU_TIME) == 0
  assert params.get(REQUEST) is None
  view.show_event()
  assert view._brand_settings.panel._warning_test_menu is menu and menu.visible
  view.hide_event()


@pytest.mark.parametrize('leave', ['close', 'other_brand', 'rr2017', 'offroad'])
def test_warning_menu_exit_cancels_and_does_not_resume(context, tmp_path, leave, legacy_warning_menu):
  from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
  from openpilot.selfdrive.car.landrover.warning_test import MENU_TIME, REQUEST
  params, state = context
  state.is_offroad = lambda: False
  state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023)
  params.put('CarPlatformBundle', {'brand': 'landrover', 'platform': CAR.LANDROVER_DEFENDER_2023}, block=True)
  view = vehicle.VehicleLayout()
  view._update_state()
  panel = view._brand_settings.panel
  menu = panel._warning_test_menu
  menu.clock = lambda: NOW
  menu.directory = tmp_path
  view.show_event()
  wait_param(params, MENU_TIME, lambda value: value == NOW)
  menu.status = {'updatedNs': NOW, 'controllerStartNs': NOW, 'active': True, 'deadlineNs': NOW + 3_000_000_000}
  if leave == 'close':
    view.hide_event()
  else:
    if leave == 'offroad':
      state.is_offroad = lambda: True
    elif leave == 'rr2017':
      state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.RANGEROVER_VOGUE_2017)
      params.put('CarPlatformBundle', {'brand': 'landrover', 'platform': CAR.RANGEROVER_VOGUE_2017}, block=True)
    else:
      params.put('CarPlatformBundle', {'brand': 'other', 'platform': 'OTHER'}, block=True)
    panel._refresh_at = 0
    view._update_state()
  assert not menu.visible and params.get(MENU_TIME) == 0
  assert params.get(REQUEST)['action'] == 'cancel'
  # A fresh view cannot restore the old active status or issue a new START.
  assert menu.status is None and not menu.enabled()


def test_warning_menu_offroad_to_onroad_and_standalone_lifecycle(context, legacy_warning_menu):
  from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
  from openpilot.selfdrive.car.landrover.warning_test import MENU_TIME, REQUEST
  params, state = context
  state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023)
  params.put('CarPlatformBundle', {'brand': 'landrover', 'platform': CAR.LANDROVER_DEFENDER_2023}, block=True)
  panel = settings.LandRoverLayout()
  menu = panel._warning_test_menu
  menu.clock = lambda: NOW
  panel.show_event()
  assert not menu.visible and params.get(MENU_TIME) is None
  state.is_offroad = lambda: False
  panel._refresh_at = 0
  panel._update_state()
  wait_param(params, MENU_TIME, lambda value: value == NOW)
  assert menu.visible and not menu.enabled() and params.get(REQUEST) is None
  panel.hide_event()
  assert not menu.visible and params.get(MENU_TIME) == 0


@pytest.mark.parametrize('selection', ['manual', 'automatic'])
@pytest.mark.parametrize('leave', ['close', 'other_brand', 'rr2017', 'offroad'])
def test_current_vehicle_menu_lifecycle_cannot_refresh_or_execute_old_jobs(context, selection, leave):
  from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
  from openpilot.selfdrive.car.landrover.warning_test import MENU_TIME, REQUEST, STATUS
  from opendbc.car.landrover.warning_test_modes import PENDING_MODES
  params, state = context
  state.is_offroad = lambda: False
  state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023)
  if selection == 'manual':
    params.put('CarPlatformBundle', {'brand': 'landrover', 'platform': CAR.LANDROVER_DEFENDER_2023}, block=True)
  old = {'action': 'start', 'request': 99, 'mode': 'hands_full'}
  params.put(REQUEST, old, block=True)
  params.put(MENU_TIME, NOW, block=True)
  params.put(STATUS, {'active': True, 'eligible': True, 'supported': True, 'updatedNs': NOW}, block=True)
  view = vehicle.VehicleLayout();view._update_state()
  panel = view._brand_settings.panel;menu = panel._warning_test_menu
  menu.clock = lambda: NOW + 100_000_000
  view.show_event();menu.tick()
  assert tuple(dict(menu.choices())) == (*PENDING_MODES, menu.C1_BOTH, menu.C1_HANDS, menu.COORDINATE, menu.SWEEP, menu.ADAS)
  assert menu.visible and not menu.enabled() and not menu.active()
  menu.click()
  if leave == 'close':
    view.hide_event()
  else:
    if leave == 'offroad': state.is_offroad = lambda: True
    elif leave == 'rr2017':
      state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.RANGEROVER_VOGUE_2017)
      params.put('CarPlatformBundle', {'brand': 'landrover', 'platform': CAR.RANGEROVER_VOGUE_2017}, block=True)
    else: params.put('CarPlatformBundle', {'brand': 'other', 'platform': 'OTHER'}, block=True)
    panel._refresh_at = 0;view._update_state()
  assert not menu.visible and not menu.enabled()
  assert params.get(REQUEST) == old and params.get(MENU_TIME) == NOW


@pytest.mark.parametrize('platform', [CAR.LANDROVER_DEFENDER_2023, CAR.RANGEROVER_VOGUE_2017])
@pytest.mark.parametrize('selection', ['manual', 'automatic', 'history'])
def test_selection_and_remembered_auto_vehicle_reuse_the_items(context, platform, selection):
  params, state = context
  if selection == 'manual':
    params.put('CarPlatformBundle', {'brand':'landrover','platform':platform,'name':'Land Rover'}, block=True)
  elif selection == 'automatic':
    state.CP = car.CarParams(brand='landrover',carFingerprint=platform)
  else:
    params.put('CarParamsPersistent',car.CarParams(brand='landrover',carFingerprint=platform).to_bytes(),block=True)
  before = stored(params)
  view = vehicle.VehicleLayout()
  view.show_event()
  view._update_state()
  brand = view._brand_settings
  assert view.get_brand() == 'landrover'
  assert view.items[2:] == brand.panel.items
  assert len(view.items) == len({id(item) for item in view.items})
  assert brand.panel._fpga_card.shown
  assert brand.panel._fpga_card.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)
  for row in (brand.panel._lead_markers_toggle,brand.panel._gear_candidate_toggle,brand.panel._record_flexray_toggle):
    assert row.is_visible == (platform == CAR.LANDROVER_DEFENDER_2023)
  view.focus_fpga()
  assert view._focus_pending is brand.panel._fpga_card
  view.hide_event()
  assert not brand.panel._fpga_card.shown
  view.show_event()
  assert view._brand_settings is brand
  assert stored(params) == before


@pytest.mark.parametrize('previous', [CAR.LANDROVER_DEFENDER_2023,CAR.RANGEROVER_VOGUE_2017])
def test_other_manual_vehicle_overrides_land_rover_history(context, monkeypatch, previous):
  params, _ = context
  params.put('CarParamsPersistent',car.CarParams(brand='landrover',carFingerprint=previous).to_bytes(),block=True)
  view = vehicle.VehicleLayout()
  view.show_event()
  old = view._brand_settings.panel._fpga_card
  assert old.shown
  params.put('CarPlatformBundle',{'brand':'other','platform':'OTHER','name':'Other'},block=True)
  view._update_state()
  assert view._brand_settings is None and len(view.items) == 2 and not old.shown
  assert steering.selected_platform() == 'OTHER'
  params.remove('CarPlatformBundle')
  view._update_state()
  assert view.get_brand() == 'landrover' and view._brand_settings is not None


def test_corrupt_or_absent_history_does_not_show_land_rover(context):
  params, state = context
  assert steering.selected_platform() is None
  params.put('CarParamsPersistent',b'bad capnp',block=True)
  assert steering.selected_platform() is None
  view = vehicle.VehicleLayout()
  view.show_event()
  assert view._brand_settings is None
  state.CP = car.CarParams(brand='toyota',carFingerprint='OTHER')
  assert steering.selected_platform() == 'OTHER'


def test_onroad_does_not_use_stale_history_as_the_active_vehicle(context):
  params, state = context
  params.put('CarParamsPersistent',car.CarParams(brand='landrover',carFingerprint=CAR.LANDROVER_DEFENDER_2023).to_bytes(),block=True)
  state.is_offroad = lambda: False
  assert steering.selected_platform() is None


def test_notice_opens_vehicle_and_focuses_the_same_card(context):
  from enum import IntEnum
  params, _ = context
  params.put('CarPlatformBundle',{'brand':'landrover','platform':CAR.LANDROVER_DEFENDER_2023},block=True)
  view = vehicle.VehicleLayout()
  panels = IntEnum('Panel',['DEVICE','VEHICLE'])
  home = SimpleNamespace(_fpga_notice=SimpleNamespace(set_open_callback=Mock()))
  shell = SimpleNamespace(_panels={panels.VEHICLE:SimpleNamespace(instance=view)})
  open_settings = Mock(side_effect=lambda _:view.show_event())
  fpga_notice.connect_fpga_notice(home,shell,open_settings)
  home._fpga_notice.set_open_callback.call_args.args[0]()
  open_settings.assert_called_once_with(panels.VEHICLE)
  first = view._brand_settings.panel._fpga_card
  assert view._focus_pending is first
  view.focus_fpga()
  assert view._brand_settings.panel._fpga_card is first
  assert BrandSettingsFactory._BRAND_MAP['landrover'] is type(view._brand_settings)


def test_fpga_focus_uses_the_vehicle_scroller(context, monkeypatch):
  params, _ = context
  params.put('CarPlatformBundle',{'brand':'landrover','platform':CAR.LANDROVER_DEFENDER_2023},block=True)
  view = vehicle.VehicleLayout()
  view.show_event()
  card = view._brand_settings.panel._fpga_card
  monkeypatch.setattr(view._scroller,'render',lambda _:None)
  offset = Mock()
  monkeypatch.setattr(view._scroller.scroll_panel,'set_offset',offset)
  view.focus_fpga()
  view._render(rl.Rectangle(0,0,1500,300))
  assert view._focus_pending is None
  assert offset.call_args.args[0] < 0
  assert view._brand_settings.panel._fpga_card is card
