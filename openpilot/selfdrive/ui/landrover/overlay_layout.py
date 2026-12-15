"""Reserved icon/status stack for brand-specific read-only overlays."""
import pyray as rl
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.onroad.driver_state import BTN_SIZE


def indicator_rect(rect, bottom_debug=False, right_debug=False, alert_height=0):
  scale = .5 if rect.height < 700 else 1.
  margin = 24 * scale
  width = min(440 * scale, rect.width - 2 * margin - (224 if right_debug else 0))
  if width < 160 * scale:
    return None
  driver_space = UI_BORDER_SIZE + BTN_SIZE if scale == 1 else 0
  bottom_space = max((61 if bottom_debug else 0) + driver_space, alert_height)
  height = 112 * scale
  y = rect.y + rect.height - bottom_space - 12 * scale - height
  if y < rect.y + margin:
    return None
  return rl.Rectangle(rect.x + margin, y, width, height)
