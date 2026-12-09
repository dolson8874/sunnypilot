import threading
import time

from capnp import KjException
import pyray as rl

from openpilot.cereal import messaging
from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import FontWeight, font_fallback, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.gear_candidate import GearCandidateDecoder, GearObservation
from opendbc.car.landrover.values import CanBus


FONT_SIZE = 40.


def readout_lines(observation, now_ns):
  if observation.candidate_current(now_ns):
    candidate = str(observation.candidate_raw)
  else:
    candidate = tr('Waiting') if observation.candidate_raw is None else tr('Stale')
  selector = observation.selector if observation.selector_current(now_ns) else '--'
  return tr('Gear candidate') + ': ' + candidate, tr('Selector display') + ': ' + selector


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

  def draw(self, rect, *, right_debug=False):
    self._start()
    lines = readout_lines(self._observation, time.monotonic_ns())
    if self._failed:
      lines = (tr('Gear candidate') + ': ' + tr('Unavailable'), lines[1])
    font = font_fallback(gui_app.font(FontWeight.SEMI_BOLD))
    sizes = [measure_text_cached(font, text, FONT_SIZE) for text in lines]
    width, height = max(size.x for size in sizes) + 32., FONT_SIZE * 2 + 30.
    # Upper right, away from center speed/lane controls and upper-left radar values.
    right_space = 224. if right_debug else 0.
    bounds = rl.Rectangle(rect.x + rect.width - right_space - width - 24., rect.y + 180., width, height)
    if width > rect.width * .40 or bounds.y + height > rect.y + rect.height:
      return
    rl.draw_rectangle_rounded(bounds, .12, 8, rl.Color(0, 0, 0, 190))
    for i, text in enumerate(lines):
      rl.draw_text_ex(font, text, rl.Vector2(bounds.x + 16., bounds.y + 10. + i * (FONT_SIZE + 10.)), FONT_SIZE, 0., rl.WHITE)
