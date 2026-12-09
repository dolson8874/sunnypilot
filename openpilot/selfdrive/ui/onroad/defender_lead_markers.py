import math
import threading
import time

from capnp import KjException
import pyray as rl

from openpilot.cereal import messaging
from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans, model_target, select_radar_target, target_is_current
from openpilot.system.ui.lib.application import FontWeight, font_fallback, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.radar_dbc import RADAR_BUS
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS


COMMA_COLOR = rl.Color(92, 235, 127, 255)
RADAR_COLOR = rl.Color(255, 78, 78, 255)
SURROUNDING_COLOR = rl.Color(255, 163, 63, 255)
MAX_SURROUNDING_MARKERS = 4
LEAD_MARKER_SIZE = (42., 32.)
SURROUNDING_MARKER_SIZE = (34., 26.)
MARKER_OUTLINE = 3.
READOUT_VALUE_SIZE = 38.


class DefenderLeadMarkers:
  def __init__(self):
    self._stop = threading.Event()
    self._thread = None
    self._targets = ()
    self._enabled = False
    self._last_targets = None
    self._last_model_time = 0
    self._markers = ()
    self._surrounding = ()

  def stop(self):
    self._enabled = False
    self._stop.set()
    self._markers = ()
    self._surrounding = ()
    self._last_targets = None
    self._last_model_time = 0

  def _run(self):
    try:
      drop_realtime()
      decoder = RadarMarkerScans()
      sock = messaging.sub_sock('can', timeout=50)
      while not self._stop.is_set():
        msg = messaging.recv_one(sock)
        if msg is None or not msg.valid:
          decoder.expire(time.monotonic_ns())
          self._targets = decoder.targets
          continue
        frames = [CanData(m.address, m.dat, m.src) for m in msg.can if m.src == RADAR_BUS and m.address in decoder.decoder.layout.messages]
        if frames:
          decoder.update(msg.logMonoTime, frames)
        else:
          decoder.expire(time.monotonic_ns())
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
    model = sm['modelV2']
    model_time = model.timestampEof or sm.logMonoTime['modelV2']
    if not sm.valid['modelV2'] or not self._is_fresh(model_time, now_ns):
      self._markers = ()
      self._surrounding = ()
      self._last_targets = None
      return

    targets = self._targets
    expired = any(target is not None and not target_is_current(target, now_ns) for target in self._markers[:2])
    refresh = targets is not self._last_targets or model_time != self._last_model_time or expired
    if refresh:
      vision = model_target(model, model_time)
      radar, paired = select_radar_target(targets, vision, model.position.x, model.position.y, now_ns)
      self._markers = (vision, radar, paired)
      self._last_targets = targets
      self._last_model_time = model_time

    vision, radar, paired = self._markers
    vision_point = self._project(vision, now_ns, rect, renderer)
    radar_point = self._project(radar, now_ns, rect, renderer)
    occupied = self._draw_leads(rect, vision_point, radar_point, paired)
    readout_bounds = self._readout_bounds(rect) if occupied else None

    if show_surrounding:
      if refresh:
        self._surrounding = self._visible_surrounding(targets, radar, occupied, now_ns, rect, renderer)
      self._draw_surrounding(now_ns, rect, renderer, occupied, readout_bounds)
    else:
      self._surrounding = ()

    if readout_bounds is not None:
      self._draw_readout(readout_bounds, vision if vision_point is not None else None, radar if radar_point is not None else None)

  @staticmethod
  def _is_fresh(time_ns, now_ns):
    return 0 <= now_ns - time_ns <= SCAN_TIMEOUT_NS

  @staticmethod
  def _marker_bounds(point, size, top_offset=0.):
    x, y = point
    width, height = size
    left = min(x, x + top_offset - width / 2)
    right = max(x, x + top_offset + width / 2)
    return rl.Rectangle(left, y - height, right - left, height)

  @classmethod
  def _project(cls, target, now_ns, rect, renderer, size=LEAD_MARKER_SIZE):
    if not target_is_current(target, now_ns):
      return None
    point = renderer.project_defender_lead(target.distance + RADAR_TO_CAMERA, target.lateral)
    if point is None:
      return None
    bounds = cls._marker_bounds(point, size)
    if (rect.x + 2. <= bounds.x and bounds.x + bounds.width <= rect.x + rect.width - 2.
        and rect.y + 2. <= bounds.y and bounds.y + bounds.height <= rect.y + rect.height - 2.):
      return point
    return None

  def _draw_leads(self, rect, vision_point, radar_point, paired):
    if paired and vision_point is not None and radar_point is not None and math.dist(vision_point, radar_point) < 40.:
      self._draw_marker(vision_point, COMMA_COLOR, RADAR_COLOR)
      return [self._marker_bounds(vision_point, LEAD_MARKER_SIZE)]

    leads = [(point, color) for point, color in ((vision_point, COMMA_COLOR), (radar_point, RADAR_COLOR)) if point is not None]
    offsets = [0.] * len(leads)
    if len(leads) == 2 and rl.check_collision_recs(*(self._marker_bounds(point, LEAD_MARKER_SIZE) for point, _ in leads)):
      leads.sort(key=lambda lead: lead[0][0])
      half_width = LEAD_MARKER_SIZE[0] / 2
      # Place the two triangle bodies next to each other without moving either tip.
      left_limit = rect.x + half_width + 2.
      right_limit = rect.x + rect.width - half_width - 2.
      left_x, right_x = leads[0][0][0], leads[1][0][0]
      center = (left_x + right_x) / 2
      left_center = max(left_limit, min(center - half_width - 2., right_limit - LEAD_MARKER_SIZE[0] - 4.))
      right_center = left_center + LEAD_MARKER_SIZE[0] + 4.
      offsets = [left_center - left_x, right_center - right_x]

    occupied = []
    for (point, color), offset in zip(leads, offsets, strict=True):
      self._draw_marker(point, color, color, top_offset=offset)
      occupied.append(self._marker_bounds(point, LEAD_MARKER_SIZE, offset))
    return occupied

  @classmethod
  def _visible_surrounding(cls, targets, radar, occupied, now_ns, rect, renderer):
    available = (target for target in targets if target.stable and (radar is None or target.slot != radar.slot))
    visible = []
    reserved = list(occupied)
    for target in sorted(available, key=lambda t: t.distance):
      point = cls._project(target, now_ns, rect, renderer, SURROUNDING_MARKER_SIZE)
      if point is None:
        continue
      bounds = cls._marker_bounds(point, SURROUNDING_MARKER_SIZE)
      if not any(rl.check_collision_recs(bounds, other) for other in reserved):
        visible.append(target)
        reserved.append(bounds)
        if len(visible) == MAX_SURROUNDING_MARKERS:
          break
    return tuple(visible)

  def _draw_surrounding(self, now_ns, rect, renderer, occupied, readout_bounds):
    reserved = list(occupied)
    if readout_bounds is not None:
      reserved.append(readout_bounds)

    markers = []
    for target in self._surrounding:
      point = self._project(target, now_ns, rect, renderer, SURROUNDING_MARKER_SIZE)
      if point is None:
        continue
      bounds = self._marker_bounds(point, SURROUNDING_MARKER_SIZE)
      if any(rl.check_collision_recs(bounds, other) for other in reserved):
        continue
      self._draw_marker(point, SURROUNDING_COLOR, SURROUNDING_COLOR, SURROUNDING_MARKER_SIZE)
      markers.append((target, bounds))
      reserved.append(bounds)

    if not markers:
      return
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    size = 24.
    for target, bounds in markers:
      label = self._format_target(target)
      text_size = measure_text_cached(font, label, size)
      top = bounds.y + (bounds.height - text_size.y) / 2
      for left in (bounds.x + bounds.width + 6., bounds.x - 6. - text_size.x):
        if (left < rect.x + 4. or left + text_size.x > rect.x + rect.width - 4.
            or top < rect.y + 4. or top + text_size.y > rect.y + rect.height - 4.):
          continue
        text_bounds = rl.Rectangle(left - 2., top - 2., text_size.x + 4., text_size.y + 4.)
        if any(rl.check_collision_recs(text_bounds, other) for other in reserved):
          continue
        rl.draw_text_ex(font, label, rl.Vector2(left + 2., top + 2.), size, 0, rl.BLACK)
        rl.draw_text_ex(font, label, rl.Vector2(left, top), size, 0, SURROUNDING_COLOR)
        reserved.append(text_bounds)
        break

  @staticmethod
  def _format_target(target):
    return '—' if target is None else f'{target.distance:.0f} m  {target.speed:+.1f} m/s'

  @staticmethod
  def _draw_marker(point, left_color, right_color, size=LEAD_MARKER_SIZE, top_offset=0.):
    x, y = point
    width, height = size
    top_x = x + top_offset
    top_y = y - height
    half_width = width / 2
    left = rl.Vector2(top_x - half_width, top_y)
    right = rl.Vector2(top_x + half_width, top_y)
    rl.draw_triangle(left, rl.Vector2(x, y), right, rl.BLACK)

    inset = MARKER_OUTLINE / height
    inner_y = top_y + MARKER_OUTLINE
    inner_left = rl.Vector2(left.x + (x - left.x) * inset + MARKER_OUTLINE, inner_y)
    inner_right = rl.Vector2(right.x + (x - right.x) * inset - MARKER_OUTLINE, inner_y)
    inner_tip = rl.Vector2(x + 1.7 * inset * top_offset, y - 1.7 * MARKER_OUTLINE)
    if left_color == right_color:
      rl.draw_triangle(inner_left, inner_tip, inner_right, left_color)
    else:
      middle = rl.Vector2((inner_left.x + inner_right.x) / 2, inner_y)
      rl.draw_triangle(inner_left, inner_tip, middle, left_color)
      rl.draw_triangle(middle, inner_tip, inner_right, right_color)

  @staticmethod
  def _readout_bounds(rect):
    width, height = 464., 112.
    # Keep the readout below the speed signs and left of the current speed.
    x = max(rect.width * .24, 500.)
    y = max(rect.height * .30, 275.)
    limit = rect.width * .47
    if limit - x < 400.:
      x, y = 60., max(rect.height * .40, 435.)
    width = min(width, limit - x)
    if width < 376. or y + height > rect.height * .62:
      return None
    return rl.Rectangle(rect.x + x, rect.y + y, width, height)

  @classmethod
  def _draw_readout(cls, bounds, vision, radar):
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    rl.draw_rectangle_rounded(bounds, .24, 8, rl.Color(0, 0, 0, 174))
    padding = 14.
    name_width = .32 * bounds.width
    value_left = bounds.x + padding + name_width + 10.
    value_width = bounds.x + bounds.width - padding - value_left
    for i, (name, target, color) in enumerate(((tr('Comma'), vision, COMMA_COLOR), (tr('Radar candidate'), radar, RADAR_COLOR))):
      value = cls._format_target(target)
      center_y = bounds.y + bounds.height * (.25 + i * .5)
      for text, x, max_width, size, right_aligned in (
        (name, bounds.x + padding, name_width, 26., False),
        (value, value_left, value_width, READOUT_VALUE_SIZE, True),
      ):
        text_width = measure_text_cached(font, text, size).x
        size *= min(1., max_width / max(text_width, 1.))
        text_size = measure_text_cached(font, text, size)
        left = x + max_width - text_size.x if right_aligned else x
        rl.draw_text_ex(font, text, rl.Vector2(left, center_y - text_size.y / 2), size, 0, color)
