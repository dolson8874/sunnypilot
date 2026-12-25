"""Display OEM request candidates without publishing control or audio events."""
import time

import raylib_nb as rl

try:
  from opendbc.car.landrover.oem_warning import TIMEOUT_NS, VERSION, SOURCE
except ModuleNotFoundError as error:
  if error.name != 'opendbc.car.landrover.oem_warning':
    raise
  TIMEOUT_NS, VERSION, SOURCE = 0, None, None  # Optional feature absent in an older submodule.
from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.label import gui_label


def warning_active(status, now_ns, event_ns):
  """Old schemas, old capture epochs and stale observations cannot light a banner."""
  if status is None or not 0 <= now_ns - event_ns < TIMEOUT_NS:
    return False
  try:
    w = status.oemSteeringWarning
    return bool(w.version == VERSION and w.source == SOURCE and w.sourceEpoch > 0 and w.valid and w.requested
                and w.sourceEpoch <= w.observedMonoTime <= event_ns
                and 0 <= now_ns - w.observedMonoTime < TIMEOUT_NS)
  except AttributeError:
    return False


class OemWarningRenderer:
  def render(self, rect, *, allowed=True):
    if not allowed or not ui_state.started:
      return
    sm = ui_state.sm
    if (not sm.valid['carParams'] or sm.recv_frame['carParams'] < ui_state.started_frame
        or sm['carParams'].carFingerprint != CAR.LANDROVER_DEFENDER_2023):
      return
    if not sm.valid['flexrayStatus'] or sm.recv_frame['flexrayStatus'] < ui_state.started_frame:
      return
    if not warning_active(sm['flexrayStatus'], time.monotonic_ns(), sm.logMonoTime['flexrayStatus']):
      return
    scale = .5 if rect.height < 700 else 1.
    width = min(1040 * scale, rect.width - 64 * scale)
    if width < 300 * scale:
      return
    box = rl.Rectangle(rect.x + (rect.width - width) / 2, rect.y + rect.height * .21, width, 150 * scale)
    rl.draw_rectangle_rounded(box, .12, 8, rl.Color(24, 25, 28, 240))
    rl.draw_rectangle_rounded_lines_ex(box, .12, 8, 3 * scale, rl.Color(255, 210, 80, 255))
    gui_label(rl.Rectangle(box.x + 24 * scale, box.y + 14 * scale, box.width - 48 * scale, 70 * scale),
              tr('Keep your hands on the wheel'), 60 * scale, rl.Color(255, 220, 90, 255), font_weight=FontWeight.BOLD)
    gui_label(rl.Rectangle(box.x + 24 * scale, box.y + 94 * scale, box.width - 48 * scale, 40 * scale),
              tr('Vehicle warning candidate'), 32 * scale, rl.Color(245, 245, 245, 255))
