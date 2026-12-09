"""Land Rover vehicle-specific steering settings."""
from openpilot.selfdrive.ui.landrover.steering import INDEPENDENT_PARAM, independent_item
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller_tici import Scroller


class LandRoverLayout(Widget):
  def __init__(self):
    super().__init__()
    self._independent_lkas = independent_item()
    self._scroller = Scroller([self._independent_lkas], line_separator=True, spacing=0)

  def _render(self, rect):
    self._scroller.render(rect)

  def _update_state(self):
    self._independent_lkas.action_item.set_state(ui_state.params.get_bool(INDEPENDENT_PARAM))

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._update_state()
