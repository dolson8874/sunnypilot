from openpilot.selfdrive.ui.sunnypilot.onroad.landrover.stock_cruise import stock_cruise_display
from openpilot.selfdrive.ui.ui_state import ui_state


def stock_cruise_gap() -> int:
  if (stock := stock_cruise_display(ui_state)) is not None:
    return stock.gap

  sm = ui_state.sm
  if (ui_state.has_longitudinal_control or not sm.alive.get("carStateSP", False) or not sm.valid["carStateSP"]
      or sm.recv_frame["carStateSP"] < ui_state.started_frame):
    return 0

  level = sm["carStateSP"].stockCruiseGap
  return level if 1 <= level <= 4 else 0
