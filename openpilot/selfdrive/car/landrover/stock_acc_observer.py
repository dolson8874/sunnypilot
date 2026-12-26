"""Bounded, read-only stock ACC receiver; capture owns the status publisher."""
import queue
import threading
import time

from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from opendbc.car.landrover.values import CAR, CanBus

QUEUE_SIZE = 8
MAX_NATIVE_FRAMES = 64
MAX_EVENTS_PER_POLL = 64
MAX_CAN_FRAMES = 1024


def stock_acc_supported(params):
  """Only current CarParams, never a manual selection or persistent history."""
  from opendbc.car.structs import car

  try:
    raw = params.get('CarParams')
    if not isinstance(raw, bytes):
      return False
    with car.CarParams.from_bytes(raw) as cp:
      return cp.carFingerprint == CAR.LANDROVER_DEFENDER_2023
  except Exception:
    return False


class StockAccReceiver:
  def __init__(self, params=None):
    self._params = params
    self._queue = queue.Queue(maxsize=QUEUE_SIZE)
    self._stop = threading.Event()
    self._reset = threading.Event()
    self._reset_reason = 'CAPTURE_RESTART'
    self._drops = 0
    self._generation = 0
    self._latest = {'version': 0, 'enabled': False, 'receiverError': 'STARTING'}
    self._previous = self._latest
    self._native_addresses = frozenset()
    self._thread = threading.Thread(target=self._run, name='defender_stock_acc', daemon=True)
    self._thread.start()

  def invalidate_native(self, reason='CAPTURE_RESTART'):
    self._generation += 1
    self._reset_reason = reason
    self._reset.set()

  def submit_flexray(self, frames, stamp):
    selected = []
    for f in frames:
      if (f['src'], f['address']) in self._native_addresses:
        if len(selected) == MAX_NATIVE_FRAMES:
          self._drops += 1
          self.invalidate_native('NATIVE_BATCH_LIMIT')
          return
        selected.append((f['address'], f['dat'], f['src']))
    if selected:
      try:
        self._queue.put_nowait((stamp, tuple(selected), True, self._generation))
      except queue.Full:
        self._drops += 1
        self.invalidate_native('NATIVE_QUEUE_DROP')

  def snapshot(self, now):
    latest = self._latest
    if latest.get('snapshotMonoTime', 0) > now:
      latest = self._previous
    result = dict(latest, queueDrops=self._drops)
    if self._reset.is_set() and result.get('enabled'):
      result.update(validMask=result.get('validMask', 0) & ~((1 << 7) | (1 << 8) | (1 << 9)),
                    historyComplete=False, historyReason='CAPTURE_RESET_PENDING')
    if result.get('enabled') and not 0 <= now - result.get('snapshotMonoTime', 0) < 300_000_000:
      result.update(validMask=0, accState='unknown', motionState='unknown', receiverError='OBSERVER_TIMEOUT')
    return result

  def close(self):
    self._stop.set()
    self._thread.join(timeout=1.)
    self._latest = dict(self._latest, enabled=False, validMask=0, accState='unknown', motionState='unknown', receiverError='STOPPED')

  def _run(self):
    from openpilot.cereal import messaging

    core = None
    sock = None
    try:
      from opendbc.car.landrover.stock_acc_observation import StockAccObservation, TIMEOUT_NS

      drop_realtime()
      from openpilot.common.params import Params
      params = self._params if self._params is not None else Params()
      next_config = 0
      while not self._stop.is_set():
        now = time.monotonic_ns()
        if now >= next_config:
          supported = stock_acc_supported(params)
          if not supported:
            core, sock = None, None
            self._latest = {'version': 1, 'enabled': False, 'receiverError': 'AWAITING_DEFENDER'}
          elif core is None:
            core = StockAccObservation(epoch=now)
            self._native_addresses = core.native_addresses
            sock = messaging.sub_sock('can', conflate=False)
          next_config = now + 1_000_000_000
        events = []
        for _ in range(QUEUE_SIZE):
          try:
            events.append(self._queue.get_nowait())
          except queue.Empty:
            break
        if core is not None:
          if self._reset.is_set():
            core.invalidate_native(self._reset_reason)
            self._reset.clear()
          for _ in range(MAX_EVENTS_PER_POLL):
            event = messaging.recv_one_or_none(sock)
            if event is None:
              break
            if event.which() == 'can':
              age = time.monotonic_ns() - int(event.logMonoTime)
              if not 0 <= age < TIMEOUT_NS or len(event.can) > MAX_CAN_FRAMES:
                self._drops += 1
                core.invalidate_can('CAN_BACKLOG' if age >= TIMEOUT_NS else 'CAN_BATCH_OR_CLOCK')
                continue
              frames = [(m.address, bytes(m.dat), m.src) for m in event.can
                        if m.src in (CanBus.UNDERBODY, CanBus.CAN2FLEXRAY) and (m.src, m.address) in core.specs]
              if frames:
                events.append((int(event.logMonoTime), tuple(frames), bool(event.valid), None))
          events.sort(key=lambda e: e[0])
          for event in events:
            if event[3] is None or event[3] == self._generation:
              core.receive(event[0], event[1], now=time.monotonic_ns(), valid=event[2])
          self._previous = self._latest
          self._latest = core.snapshot(time.monotonic_ns()) | {'enabled': True, 'receiverError': ''}
        self._stop.wait(.01)
    except Exception:
      # An optional observer failure cannot stop SPI capture, logging, or controls.
      cloudlog.exception('Defender stock ACC observer stopped')
      self._latest = {'version': 1, 'enabled': False, 'receiverError': 'OBSERVER_ERROR'}
