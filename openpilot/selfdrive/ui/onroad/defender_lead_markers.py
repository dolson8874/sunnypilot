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
RADAR_COLOR = rl.Color(255, 78, 78, 255)
SURROUNDING_COLOR = rl.Color(255, 163, 63, 255)
MAX_SURROUNDING_MARKERS = 4
DISPLAY_INTERVAL = 0.2
MARKER_HALF_WIDTH = 13
MARKER_HALF_HEIGHT = 7
MARKER_OUTLINE = 9.
MARKER_STROKE = 5.
MARKER_MARGIN = MARKER_HALF_WIDTH + MARKER_OUTLINE / 2 + 2
MARKER_MIN_SEPARATION = 2 * MARKER_MARGIN


class DefenderLeadMarkers:
  def __init__(self):
    self._stop = threading.Event()
    self._thread = None
    self._targets = ()
    self._enabled = False
    self._next_update = 0.
    self._markers = ()
    self._surrounding = ()

  def stop(self):
    self._enabled = False
    self._stop.set()
    self._markers = ()
    self._surrounding = ()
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

  def draw(self, rect, renderer, sm, show_surrounding=False):
    self._start()
    now_ns = time.monotonic_ns()
    now = now_ns / 1e9
    model = sm['modelV2']
    model_time = model.timestampEof or sm.logMonoTime['modelV2']
    if not sm.valid['modelV2'] or not self._is_fresh(model_time, now_ns):
      self._markers = ()
      self._surrounding = ()
      self._next_update = 0.
      return

    expired = any(target is not None and not self._is_fresh(target.time_ns, now_ns) for target in self._markers[:2])
    refresh = now >= self._next_update or expired
    if refresh:
      targets = self._targets
      vision = model_target(model, model_time)
      radar, paired = select_radar_target(targets, vision, model.position.x, model.position.y, now_ns)
      self._markers = (vision, radar, paired)
      self._next_update = now + DISPLAY_INTERVAL

    vision, radar, paired = self._markers
    vision_point = self._project(vision, now_ns, rect, renderer)
    radar_point = self._project(radar, now_ns, rect, renderer)
    occupied = [point for point in (vision_point, radar_point) if point is not None]
    readout_bounds = self._readout_bounds(rect) if occupied else None

    if show_surrounding:
      if refresh:
        self._surrounding = self._visible_surrounding(targets, radar, occupied, now_ns, rect, renderer)
      self._draw_surrounding(now_ns, rect, renderer, occupied, readout_bounds)
    else:
      self._surrounding = ()

    if paired and vision_point is not None and radar_point is not None and math.dist(vision_point, radar_point) < 40.:
      self._draw_marker(vision_point, COMMA_COLOR, RADAR_COLOR)
    else:
      if vision_point is not None:
        self._draw_marker(vision_point, COMMA_COLOR, COMMA_COLOR)
      if radar_point is not None:
        self._draw_marker(radar_point, RADAR_COLOR, RADAR_COLOR)

    if readout_bounds is not None:
      self._draw_readout(readout_bounds, vision if vision_point is not None else None, radar if radar_point is not None else None)

  @staticmethod
  def _is_fresh(time_ns, now_ns):
    return 0 <= now_ns - time_ns <= SCAN_TIMEOUT_NS

  @classmethod
  def _project(cls, target, now_ns, rect, renderer):
    if target is None or not cls._is_fresh(target.time_ns, now_ns):
      return None
    point = renderer.project_defender_lead(target.distance + RADAR_TO_CAMERA, target.lateral)
    if (point is not None and rect.x + MARKER_MARGIN <= point[0] <= rect.x + rect.width - MARKER_MARGIN
        and rect.y + MARKER_MARGIN <= point[1] <= rect.y + rect.height - MARKER_MARGIN):
      return point
    return None

  @classmethod
  def _visible_surrounding(cls, targets, radar, occupied, now_ns, rect, renderer):
    available = (target for target in targets if target.stable and (radar is None or target.slot != radar.slot))
    visible = []
    anchors = list(occupied)
    for target in sorted(available, key=lambda t: t.distance):
      point = cls._project(target, now_ns, rect, renderer)
      if point is not None and all(math.dist(point, other) >= MARKER_MIN_SEPARATION for other in anchors):
        visible.append(target)
        anchors.append(point)
        if len(visible) == MAX_SURROUNDING_MARKERS:
          break
    return tuple(visible)

  def _draw_surrounding(self, now_ns, rect, renderer, occupied, readout_bounds):
    markers = []
    for target in self._surrounding:
      point = self._project(target, now_ns, rect, renderer)
      if point is None or any(math.dist(point, other) < MARKER_MIN_SEPARATION for other in occupied):
        continue
      mark = rl.Rectangle(point[0] - MARKER_MARGIN, point[1] - MARKER_MARGIN, 2 * MARKER_MARGIN, 2 * MARKER_MARGIN)
      if readout_bounds is not None and rl.check_collision_recs(mark, readout_bounds):
        continue
      markers.append((target, point))
      occupied.append(point)

    if not markers:
      return
    reserved = [rl.Rectangle(x - MARKER_MARGIN, y - MARKER_MARGIN, 2 * MARKER_MARGIN, 2 * MARKER_MARGIN) for x, y in occupied]
    if readout_bounds is not None:
      reserved.append(readout_bounds)
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    size = 24.
    for target, (x, y) in markers:
      label = self._format_target(target)
      text_size = measure_text_cached(font, label, size)
      for left in (x + MARKER_MARGIN + 4., x - MARKER_MARGIN - 4. - text_size.x):
        top = y - text_size.y / 2
        if (left < rect.x + 4. or left + text_size.x > rect.x + rect.width - 4.
            or top < rect.y + 4. or top + text_size.y > rect.y + rect.height - 4.):
          continue
        text_bounds = rl.Rectangle(left - 2., top - 2., text_size.x + 4., text_size.y + 4.)
        if any(rl.check_collision_recs(text_bounds, bounds) for bounds in reserved):
          continue
        self._draw_marker((x, y), SURROUNDING_COLOR, SURROUNDING_COLOR)
        rl.draw_text_ex(font, label, rl.Vector2(left + 2., top + 2.), size, 0, rl.BLACK)
        rl.draw_text_ex(font, label, rl.Vector2(left, top), size, 0, SURROUNDING_COLOR)
        reserved.append(text_bounds)
        break

  @staticmethod
  def _format_target(target):
    return '—' if target is None else f'{target.distance:.0f} m  {target.speed:+.1f} m/s'

  @staticmethod
  def _draw_marker(point, left_color, right_color):
    x, y = point
    left = rl.Vector2(x - MARKER_HALF_WIDTH, y - MARKER_HALF_HEIGHT)
    tip = rl.Vector2(x, y + MARKER_HALF_HEIGHT)
    right = rl.Vector2(x + MARKER_HALF_WIDTH, y - MARKER_HALF_HEIGHT)
    rl.draw_line_ex(left, tip, MARKER_OUTLINE, rl.BLACK)
    rl.draw_line_ex(tip, right, MARKER_OUTLINE, rl.BLACK)
    rl.draw_line_ex(left, tip, MARKER_STROKE, left_color)
    rl.draw_line_ex(tip, right, MARKER_STROKE, right_color)

  @staticmethod
  def _readout_bounds(rect):
    width, height = 376., 84.
    # The cruise and next-speed signs occupy the upper left and the speedometer is centered.
    x = max(rect.width * .24, 500.)
    y = max(rect.height * .30, 275.)
    if x + width > rect.width * .47:
      x, y = 60., max(rect.height * .40, 435.)
    if x + width > rect.width * .47 or y + height > rect.height * .62:
      return None
    return rl.Rectangle(rect.x + x, rect.y + y, width, height)

  @classmethod
  def _draw_readout(cls, bounds, vision, radar):
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    rl.draw_rectangle_rounded(bounds, .24, 8, rl.Color(0, 0, 0, 150))
    for i, (name, target, color) in enumerate(((tr('Comma'), vision, COMMA_COLOR), (tr('Radar candidate'), radar, RADAR_COLOR))):
      label = f'{name}  {cls._format_target(target)}'
      width = measure_text_cached(font, label, 29.).x
      size = min(29., 29. * (bounds.width - 28.) / max(width, 1.))
      rl.draw_text_ex(font, label, rl.Vector2(bounds.x + 14., bounds.y + 10. + i * 35.), size, 0, color)
