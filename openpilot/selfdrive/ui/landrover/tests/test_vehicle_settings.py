"""Vehicle hosts the existing items; viewing/selecting must not alter settings."""
from pathlib import Path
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
