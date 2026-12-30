"""Developer-only display of observations; no driving events or permissions."""
import time

import raylib_nb as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.label import gui_label
from opendbc.car.landrover.values import CAR
from openpilot.common.params import Params

DISPLAY_PARAM = 'DefenderStockAccDisplay'


def display_enabled(params):
  value = params.get(DISPLAY_PARAM)
  return value is None or value is True

try:
  from opendbc.car.landrover.stock_acc_observation import (
    HUD, FRONT, REAR, VERSION, TIMEOUT_NS, RES_SEEN, GAS_SEEN,
  )
except ModuleNotFoundError as error:
  if error.name != 'opendbc.car.landrover.stock_acc_observation':
    raise
  VERSION, TIMEOUT_NS, HUD, FRONT, REAR = None, 0, 0, 1, 2


def display_lines(observation, now, event_ns):
  if (observation is None or VERSION is None or observation.version != VERSION or not observation.enabled
      or not 0 <= now - event_ns < 300_000_000 or not observation.sourceEpoch > 0
      or not observation.sourceEpoch <= observation.snapshotMonoTime <= event_ns):
    return None
  mask = observation.validMask
  stamps = list(observation.inputMonoTimes)

  def current(role):
    return bool(mask & (1 << role) and len(stamps) > role and 0 <= now - stamps[role] < TIMEOUT_NS)

  acc = observation.accState if current(HUD) else 'unknown'
  motion = observation.motionState if current(FRONT) and current(REAR) else 'unknown'
  main = {'active': tr('ACC active'), 'override': tr('ACC override'), 'inactive': tr('ACC inactive')}.get(acc, tr('ACC unconfirmed'))
  motion_text = {'stopped': tr('Stopped'), 'moving': tr('Moving'), 'mixed': tr('Wheel transition')}.get(motion, tr('Motion unconfirmed'))
  first = f'{main} / {motion_text}'
  if observation.historyState == 'closing':
    second = tr('Restart history pending')
  elif observation.historyState == 'tracking':
    flags = observation.historyInputMask
    if flags & RES_SEEN and flags & GAS_SEEN:
      second = tr('Stop: multiple input history')
    elif flags & RES_SEEN:
      second = tr('Stop: RES history')
    elif flags & GAS_SEEN:
      second = tr('Stop: pedal history')
    else:
      second = tr('Recording stop inputs')
    if not observation.historyComplete:
      second = second + ' / ' + tr('Partial history') if flags else tr('Partial stop history')
  else:
    kind = observation.departureKind
    labels = {'resHistory': tr('RES history'), 'pedalHistory': tr('Pedal history'),
              'noObservedInput': tr('No observed input'), 'multipleInputs': tr('Multiple input history'),
              'mixedContext': tr('Mixed ACC history'), 'otherInput': tr('Other input history')}
    partial = kind.endswith('Partial')
    base = kind.removesuffix('Partial')
    second = (tr('Last restart') + ': ' + labels[base] + (' / ' + tr('Partial history') if partial else '')) if base in labels else tr('No restart observed') if kind == 'none' else tr('Restart history unconfirmed')
  return first, second


class StockAccText:
  """Keep a labelled past departure readable; never hold current input state."""
  READ_NS = 2_000_000_000

  def __init__(self):
    self.reset()

  def reset(self):
    self.epoch = self.last_now = self.departure = None
    self.past_text = None
    self.until = 0

  def update(self, observation, now, event_ns):
    lines = display_lines(observation, now, event_ns)
    if lines is None:
      self.reset()
      return None
    if self.epoch != observation.sourceEpoch or (self.last_now is not None and now < self.last_now):
      self.reset()
    self.epoch, self.last_now = observation.sourceEpoch, now
    stamps = list(observation.inputMonoTimes)
    if any(not observation.validMask & (1 << role) or len(stamps) <= role or
           not 0 <= now - stamps[role] < TIMEOUT_NS for role in (HUD, FRONT, REAR)):
      self.past_text, self.until = None, 0
      return lines[0], tr('Waiting for current ACC data')

    # The historical classification can be invalidated by late/conflicting
    # observations. Such a correction bypasses the readability interval.
    kind = observation.departureKind
    if kind in ('none', 'unknown', ''):
      self.past_text, self.until, self.departure = None, 0, None
    elif observation.historyState not in ('tracking', 'closing'):
      key = (observation.departureStartMonoTime, observation.departureEndMonoTime, kind,
             observation.departureHistoryComplete)
      if key != self.departure:
        self.departure, self.past_text = key, lines[1]
        self.until = now + self.READ_NS
    if self.past_text is not None and now < self.until:
      return lines[0], self.past_text
    return lines


class StockAccRenderer:
  def __init__(self, params=None):
    self.params = Params() if params is None else params
    self.enabled = True
    self.next_poll = 0.
    self.text = StockAccText()

  def render(self, rect, *, allowed=True):
    if not allowed or not gui_app.sunnypilot_ui() or not ui_state.started or not ui_state.developer_ui:
      self.text.reset()
      return
    now = time.monotonic()
    if now >= self.next_poll:
      self.next_poll = now + .5
      self.enabled = display_enabled(self.params)
    if not self.enabled:
      self.text.reset()
      return
    sm = ui_state.sm
    if (not sm.valid['carParams'] or sm.recv_frame['carParams'] < ui_state.started_frame
        or sm['carParams'].carFingerprint != CAR.LANDROVER_DEFENDER_2023
        or not sm.valid['flexrayStatus'] or sm.recv_frame['flexrayStatus'] < ui_state.started_frame):
      self.text.reset()
      return
    try:
      lines = self.text.update(sm['flexrayStatus'].stockAccObservation, time.monotonic_ns(), sm.logMonoTime['flexrayStatus'])
    except AttributeError:
      self.text.reset()
      return  # Old schema/recording remains a valid UI input.
    if lines is None:
      return
    scale = .5 if rect.height < 700 else 1.
    width = min(1160 * scale, rect.width * .60)
    box = rl.Rectangle(rect.x + (rect.width - width) / 2, rect.y + rect.height * .105, width, 142 * scale)
    rl.draw_rectangle_rounded(box, .12, 8, rl.Color(0, 0, 0, 180))
    gui_label(rl.Rectangle(box.x + 12 * scale, box.y + 5 * scale, box.width - 24 * scale, 60 * scale),
              lines[0], 52 * scale, rl.WHITE, font_weight=FontWeight.BOLD)
    gui_label(rl.Rectangle(box.x + 12 * scale, box.y + 75 * scale, box.width - 24 * scale, 60 * scale),
              lines[1], 52 * scale, rl.WHITE, font_weight=FontWeight.BOLD)
