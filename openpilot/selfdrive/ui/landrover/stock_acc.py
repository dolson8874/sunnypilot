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
    HUD, FRONT, REAR, GAS, PEDAL, BRAKE, BRAKE_RAW, PROMPT, VERSION, TIMEOUT_NS, RES_SEEN, GAS_SEEN,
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
    if motion == 'stopped' and acc in ('active', 'override') and current(PROMPT) and list(observation.restartPromptRaw) == [1, 1]:
      second = tr('Restart prompt candidate') + ' (1/1)'
  else:
    kind = observation.departureKind
    labels = {'resHistory': tr('RES history'), 'pedalHistory': tr('Pedal history'),
              'noObservedInput': tr('No observed input'), 'multipleInputs': tr('Multiple input history'),
              'mixedContext': tr('Mixed ACC history'), 'otherInput': tr('Other input history')}
    partial = kind.endswith('Partial')
    base = kind.removesuffix('Partial')
    second = (tr('Last restart') + ': ' + labels[base] + (' / ' + tr('Partial history') if partial else '')) if base in labels else tr('No restart observed') if kind == 'none' else tr('Restart history unconfirmed')
  if ((current(BRAKE) and observation.brakeBinary) or (current(BRAKE_RAW) and observation.brakeRaw)):
    second = tr('Driver brake observed')
  elif ((current(GAS) and observation.gasBinary) or (current(PEDAL) and observation.pedalRaw)):
    second = tr('Pedal observed')
  return first, second


class StockAccRenderer:
  def __init__(self, params=None):
    self.params = Params() if params is None else params
    self.enabled = True
    self.next_poll = 0.

  def render(self, rect, *, allowed=True):
    if not allowed or not gui_app.sunnypilot_ui() or not ui_state.started or not ui_state.developer_ui:
      return
    now = time.monotonic()
    if now >= self.next_poll:
      self.next_poll = now + .5
      self.enabled = display_enabled(self.params)
    if not self.enabled:
      return
    sm = ui_state.sm
    if (not sm.valid['carParams'] or sm.recv_frame['carParams'] < ui_state.started_frame
        or sm['carParams'].carFingerprint != CAR.LANDROVER_DEFENDER_2023
        or not sm.valid['flexrayStatus'] or sm.recv_frame['flexrayStatus'] < ui_state.started_frame):
      return
    try:
      lines = display_lines(sm['flexrayStatus'].stockAccObservation, time.monotonic_ns(), sm.logMonoTime['flexrayStatus'])
    except AttributeError:
      return  # Old schema/recording remains a valid UI input.
    if lines is None:
      return
    scale = .5 if rect.height < 700 else 1.
    width = min(1160 * scale, rect.width * .60)
    box = rl.Rectangle(rect.x + (rect.width - width) / 2, rect.y + rect.height * .105, width, 132 * scale)
    rl.draw_rectangle_rounded(box, .12, 8, rl.Color(0, 0, 0, 180))
    gui_label(rl.Rectangle(box.x + 12 * scale, box.y + 5 * scale, box.width - 24 * scale, 60 * scale),
              lines[0], 52 * scale, rl.WHITE, font_weight=FontWeight.BOLD)
    gui_label(rl.Rectangle(box.x + 12 * scale, box.y + 73 * scale, box.width - 24 * scale, 48 * scale),
              lines[1], 42 * scale, rl.Color(220, 220, 220, 255))
