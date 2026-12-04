from types import SimpleNamespace

import pytest

from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.ui.sunnypilot.onroad.landrover.stock_cruise import StockCruiseDisplay, stock_cruise_display


class CruiseMessages(dict):
  def __init__(self, active: bool, standby: bool, speed: float, gap: int):
    super().__init__(carState=SimpleNamespace(cruiseState=SimpleNamespace(enabled=active, available=active)),
                     carStateSP=SimpleNamespace(stockCruiseSetSpeedKph=speed, stockCruiseGap=gap, stockCruiseStandby=standby))
    self.alive = dict.fromkeys(self, True)
    self.valid = dict.fromkeys(self, True)
    self.recv_frame = dict.fromkeys(self, 10)


@pytest.mark.parametrize("active,standby,speed,gap,expected", [
  (True, False, 84.25, 4, StockCruiseDisplay(True, 84.25, 4)),
  (True, False, 0.0, 4, StockCruiseDisplay(True, 0.0, 4)),
  (True, False, 84.25, 0, StockCruiseDisplay(True, 84.25, 0)),
  (False, True, 84.25, 2, StockCruiseDisplay(True, 0.0, 2)),
  (False, False, 84.25, 3, StockCruiseDisplay()),
])
def test_rr2017_stock_fields_remain_independent(active, standby, speed, gap, expected):
  ui = SimpleNamespace(CP=SimpleNamespace(carFingerprint=CAR.RANGEROVER_VOGUE_2017),
                       started_frame=10, has_longitudinal_control=False, sm=CruiseMessages(active, standby, speed, gap))
  assert stock_cruise_display(ui) == expected
  ui.sm.recv_frame["carStateSP"] = 9
  assert stock_cruise_display(ui) == StockCruiseDisplay(available=active)
  ui.CP.carFingerprint = CAR.LANDROVER_DEFENDER_2023
  assert stock_cruise_display(ui) is None
