from typing import NamedTuple

from opendbc.car.landrover.values import CAR


class StockCruiseDisplay(NamedTuple):
  available: bool = False
  speed_kph: float = 0.0
  gap: int = 0


def stock_cruise_display(ui_state) -> StockCruiseDisplay | None:
  if ui_state.CP is None or ui_state.CP.carFingerprint != CAR.RANGEROVER_VOGUE_2017:
    return None

  sm = ui_state.sm
  if not (sm.alive["carState"] and sm.valid["carState"] and sm.recv_frame["carState"] >= ui_state.started_frame):
    return StockCruiseDisplay()

  cruise = sm["carState"].cruiseState
  if not (sm.alive.get("carStateSP", False) and sm.valid["carStateSP"] and sm.recv_frame["carStateSP"] >= ui_state.started_frame):
    return StockCruiseDisplay(available=cruise.available)

  stock = sm["carStateSP"]
  speed = stock.stockCruiseSetSpeedKph if cruise.enabled else 0.0
  show_gap = (cruise.enabled or stock.stockCruiseStandby) and not ui_state.has_longitudinal_control
  gap = stock.stockCruiseGap if show_gap and 1 <= stock.stockCruiseGap <= 4 else 0
  return StockCruiseDisplay(cruise.available or cruise.enabled or gap > 0, speed, gap)
