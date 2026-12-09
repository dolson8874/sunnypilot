import threading
import time

from capnp import KjException
import pyray as rl

from openpilot.cereal import messaging
from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.onroad.flexray_status import indicator_rect
from openpilot.system.ui.lib.application import FontWeight, font_fallback, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.gear_candidate import GearCandidateDecoder, GearObservation
from opendbc.car.landrover.values import CanBus


FONT_SIZE = 72.
SELECTOR_LABELS = {'S Auto': 'SA', **{f'S{i}': str(i) for i in range(1, 9)}}


def readout_text(observation, now_ns):
  selector = observation.selector if observation.selector_current(now_ns) else '--'
  selector = SELECTOR_LABELS.get(selector, selector)
  candidate = str(observation.candidate_raw) if observation.candidate_current(now_ns) else '--'
  return f'{selector} / {candidate}'


def readout_rect(rect, width, *, bottom_debug=False, right_debug=False, alert_height=0, avoid=None):
  # Always reserve the status/icon stack so toggling FlexRay status does not move the gear.
  anchor = indicator_rect(rect, bottom_debug, right_debug, alert_height)
  if anchor is None:
    return None
  scale = .5 if rect.height < 700 else 1.
  height, gap = 100. * scale, 12. * scale
  bounds = rl.Rectangle(anchor.x, anchor.y - gap - height, width, height)
  if avoid is not None and rl.check_collision_recs(bounds, avoid):
    bounds.y = avoid.y - gap - height
  if width > min(anchor.width, rect.width * .4) or bounds.y < rect.y + 24. * scale:
    return None
  return bounds


class DefenderGearReadout:
  def __init__(self):
    self._stop = threading.Event()
    self._thread = None
    self._observation = GearObservation()
    self._failed = False

  def stop(self):
    self._stop.set()
    self._observation = GearObservation()
    self._failed = False

  def _run(self):
    try:
      drop_realtime()
      decoder = GearCandidateDecoder()
      addresses = (decoder.candidate.address, decoder.selector.address)
      sock = messaging.sub_sock('can', timeout=50)
      while not self._stop.is_set():
        msg = messaging.recv_one(sock)
        if self._stop.is_set():
          break
        if msg is not None and msg.valid:
          frames = [CanData(m.address, m.dat, m.src) for m in msg.can if m.src == CanBus.UNDERBODY and m.address in addresses]
          decoder.update(msg.logMonoTime, frames)
          self._observation = decoder.observation
    except (OSError, RuntimeError, ValueError, KeyError, AttributeError, KjException):
      cloudlog.exception('Defender gear candidate receiver stopped')
      self._failed = True
      self._observation = GearObservation()

  def _start(self):
    if self._failed or (self._thread is not None and self._thread.is_alive()):
      return
    self._stop.clear()
    self._observation = GearObservation()
    self._thread = threading.Thread(target=self._run, name='defender_gear_display', daemon=True)
    self._thread.start()

  def draw(self, rect, *, bottom_debug=False, right_debug=False, alert_height=0, avoid=None):
    self._start()
    text = readout_text(self._observation, time.monotonic_ns())
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    scale = .5 if rect.height < 700 else 1.
    size = FONT_SIZE * scale
    width = measure_text_cached(font, text, size).x + 32. * scale
    bounds = readout_rect(rect, width, bottom_debug=bottom_debug, right_debug=right_debug, alert_height=alert_height, avoid=avoid)
    if bounds is None:
      return
    rl.draw_rectangle_rounded(bounds, .12, 8, rl.Color(0, 0, 0, 190))
    rl.draw_text_ex(font, text, rl.Vector2(bounds.x + 16. * scale, bounds.y + 10. * scale), size, 0., rl.WHITE)
