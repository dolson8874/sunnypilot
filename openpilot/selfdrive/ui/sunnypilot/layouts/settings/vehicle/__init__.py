"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import ButtonAction
from openpilot.system.ui.widgets.scroller_tici import Scroller

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.factory import BrandSettingsFactory
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.platform_selector import PlatformSelector, LegendWidget
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP
from openpilot.selfdrive.ui.landrover.steering import landrover_selected


class VehicleLayout(Widget):
  def __init__(self):
    super().__init__()
    self._brand_settings = None
    self._brand_items = []
    self._current_brand = None
    self._shown = False
    self._focus_pending = None
    self._platform_selector = PlatformSelector(self._update_brand_settings)

    self._vehicle_item = ListItemSP(title=self._platform_selector.text, action_item=ButtonAction(text=tr("SELECT")),
                                    callback=self._platform_selector._on_clicked)
    self._vehicle_item.title_color = self._platform_selector.color
    self._legend_widget = LegendWidget(self._platform_selector)

    self.items = [self._vehicle_item, self._legend_widget]
    self._scroller = Scroller(self.items, line_separator=True, spacing=0)

  @staticmethod
  def get_brand():
    if bundle := ui_state.params.get("CarPlatformBundle"):
      return bundle.get("brand", "") or ("landrover" if landrover_selected() else "")
    elif ui_state.CP is not None and ui_state.CP.carFingerprint != "MOCK":
      return ui_state.CP.brand
    return "landrover" if landrover_selected() else ""

  def _update_brand_settings(self):
    self._vehicle_item._title = self._platform_selector.text
    self._vehicle_item.title_color = self._platform_selector.color
    vehicle_text = tr("REMOVE") if ui_state.params.get("CarPlatformBundle") else tr("SELECT")
    self._vehicle_item.action_item.set_text(vehicle_text)

    brand = self.get_brand()
    if brand != self._current_brand:
      if self._shown:
        self._scroller.hide_event()
      self._focus_pending = None
      self._current_brand = brand
      self._brand_settings = BrandSettingsFactory.create_brand_settings(brand)
      if bind := getattr(self._brand_settings, 'bind_vehicle', None):
        bind(self)
      self._brand_items = self._brand_settings.items if self._brand_settings else []

      self.items = [self._vehicle_item, self._legend_widget] + self._brand_items
      self._scroller = Scroller(self.items, line_separator=True, spacing=0)
      if self._shown:
        self._scroller.show_event()

  def _update_state(self):
    self._update_brand_settings()
    if self._brand_settings:
      self._brand_settings.update_settings()
    self._platform_selector.refresh()

  def _render(self, rect):
    self._scroller.render(rect)
    if self._focus_pending is not None and self._focus_pending in self.items and self._focus_pending.is_visible:
      self._focus_pending.set_parent_rect(rect)
      visible = [item for item in self.items if item.is_visible]
      end = visible.index(self._focus_pending) + 1
      total = sum(item.rect.height for item in visible[:end]) + max(0, end - 1)
      self._scroller.scroll_panel.set_offset(-max(0, total - rect.height))
      self._focus_pending = None

  def focus_item(self, item):
    self._focus_pending = item

  def focus_fpga(self):
    self._update_brand_settings()
    if focus := getattr(self._brand_settings, 'focus_fpga', None):
      focus()

  def show_event(self):
    super().show_event()
    self._update_brand_settings()
    self._shown = True
    self._scroller.show_event()

  def hide_event(self):
    super().hide_event()
    self._shown = False
    self._focus_pending = None
    self._scroller.hide_event()
