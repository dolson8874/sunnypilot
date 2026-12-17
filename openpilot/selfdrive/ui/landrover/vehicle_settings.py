"""Adapt the existing Land Rover items to Vehicle's single scroller."""
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.landrover.settings import LandRoverLayout


class LandRoverSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self._vehicle = None
    self.panel = LandRoverLayout(on_focus=self.focus_fpga)
    self.items = self.panel.items

  def bind_vehicle(self, vehicle):
    self._vehicle = vehicle

  def update_settings(self):
    self.panel._update_state()

  def focus_fpga(self):
    if self._vehicle is not None and self.panel._fpga_card is not None:
      self._vehicle.focus_item(self.panel._fpga_card)
