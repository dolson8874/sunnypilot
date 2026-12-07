import math
import threading
import time

from capnp import KjException
import pyray as rl

from openpilot.cereal import messaging
from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans, model_target, select_radar_target
from openpilot.system.ui.lib.application import FontWeight, font_fallback, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.radar_dbc import RADAR_BUS
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS


COMMA_COLOR = rl.Color(100, 185, 255, 255)
RADAR_COLOR = rl.Color(255, 163, 63, 255)
DISPLAY_INTERVAL = 0.2
MARKER_HALF_WIDTH = 13
MARKER_HALF_HEIGHT = 7
MARKER_OUTLINE = 9.
MARKER_STROKE = 5.
MARKER_MARGIN = MARKER_HALF_WIDTH + MARKER_OUTLINE / 2 + 2


class DefenderLeadMarkers:
  def __init__(self):
    self._stop = threading.Event()
    self._thread = None
    self._targets = ()
    self._enabled = False
    self._next_update = 0.
    self._markers = ()

  def stop(self):
    self._enabled = False
    self._stop.set()
    self._markers = ()
    self._next_update = 0.

  def _run(self):
    try:
      drop_realtime()
      decoder = RadarMarkerScans()
      sock = messaging.sub_sock('can', timeout=50)
      while not self._stop.is_set():
        msg = messaging.recv_one(sock)
        if msg is None or not msg.valid:
          continue
        frames = [CanData(m.address, m.dat, m.src) for m in msg.can if m.src == RADAR_BUS and m.address in decoder.decoder.layout.messages]
        if frames:
          decoder.update(msg.logMonoTime, frames)
          self._targets = decoder.targets
    except (OSError, RuntimeError, KeyError, AttributeError, KjException):
      cloudlog.exception('Defender radar marker receiver stopped')
      self._targets = ()

  def _start(self):
    if self._enabled or (self._thread is not None and self._thread.is_alive()):
      return
    self._enabled = True
    self._stop.clear()
    self._targets = ()
    self._thread = threading.Thread(target=self._run, name='defender_radar_markers', daemon=True)
    self._thread.start()

  def draw(self, rect, renderer, sm):
    self._start()
    now_ns = time.monotonic_ns()
    now = now_ns / 1e9
    model = sm['modelV2']
    model_time = model.timestampEof or sm.logMonoTime['modelV2']
    if not sm.valid['modelV2'] or not 0 <= now_ns - model_time <= SCAN_TIMEOUT_NS:
      self._markers = ()
      self._next_update = 0.
      return
    expired = any(target is not None and now_ns - target.time_ns > SCAN_TIMEOUT_NS for target in self._markers[:2])
    if now >= self._next_update or expired:
      vision = model_target(model, model_time)
      radar, paired = select_radar_target(self._targets, vision, model.position.x, model.position.y, now_ns)
      self._markers = (vision, radar, paired)
      self._next_update = now + DISPLAY_INTERVAL
    if not self._markers:
      return
    vision, radar, paired = self._markers
    points = []
    for target, color, name in ((vision, COMMA_COLOR, tr('Comma')), (radar, RADAR_COLOR, tr('Radar candidate'))):
      if target is None or not 0 <= now_ns - target.time_ns <= SCAN_TIMEOUT_NS:
        continue
      point = renderer.project_defender_lead(target.distance + RADAR_TO_CAMERA, target.lateral)
      if (point is not None and rect.x + MARKER_MARGIN <= point[0] <= rect.x + rect.width - MARKER_MARGIN
          and rect.y + MARKER_MARGIN <= point[1] <= rect.y + rect.height - MARKER_MARGIN):
        points.append((point, (color, f'{name}  {target.distance:.0f} m  {target.speed:+.1f} m/s')))
    if paired and len(points) == 2 and math.dist(points[0][0], points[1][0]) < 40.:
      self._draw_marker(rect, points[0][0], [points[0][1], points[1][1]])
    else:
      for index, (point, label) in enumerate(points):
        self._draw_marker(rect, point, [label], below=index == 1 and math.dist(point, points[0][0]) < 180.)

  @staticmethod
  def _draw_marker(rect, point, labels, below=False):
    x, y = point
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    size = 29
    left = rl.Vector2(x - MARKER_HALF_WIDTH, y - MARKER_HALF_HEIGHT)
    tip = rl.Vector2(x, y + MARKER_HALF_HEIGHT)
    right = rl.Vector2(x + MARKER_HALF_WIDTH, y - MARKER_HALF_HEIGHT)
    rl.draw_line_ex(left, tip, MARKER_OUTLINE, rl.BLACK)
    rl.draw_line_ex(tip, right, MARKER_OUTLINE, rl.BLACK)
    rl.draw_line_ex(left, tip, MARKER_STROKE, labels[0][0])
    rl.draw_line_ex(tip, right, MARKER_STROKE, labels[-1][0])
    top = y + MARKER_MARGIN if below else y - len(labels) * (size + 2) - MARKER_MARGIN
    top = min(max(top, rect.y + 4), rect.y + rect.height - len(labels) * (size + 2) - 4)
    for i, (label_color, label) in enumerate(labels):
      width = measure_text_cached(font, label, size).x
      left_x = min(max(x - width / 2, rect.x + 6), rect.x + rect.width - width - 6)
      text_y = top + i * (size + 2)
      rl.draw_text_ex(font, label, rl.Vector2(left_x + 2, text_y + 2), size, 0, rl.BLACK)
      rl.draw_text_ex(font, label, rl.Vector2(left_x, text_y), size, 0, label_color)
