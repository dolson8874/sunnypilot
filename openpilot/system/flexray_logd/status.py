"""Low-rate capture health; never infer valid frames from USB bytes or heartbeats."""
import time

try:
  from opendbc.car.landrover.oem_warning import OemSteeringWarning
except ModuleNotFoundError as error:
  if error.name != 'opendbc.car.landrover.oem_warning':
    raise
  OemSteeringWarning = None

from openpilot.cereal import messaging

FRAME_FRESH_SECONDS = 2.0
STATUS_FRESH_SECONDS = 3.0


class CaptureStatus:
  def __init__(self, pm, clock=time.monotonic, *, stock_acc=None):
    self.pm = pm
    self.clock = clock
    self.stock_acc = stock_acc
    self.phase = 'starting'
    self.pid = 0
    self.retry_count = 0
    self.last_read = 0.0
    self.last_frame = 0.0
    self.last_error = ''
    self.last_native_error = ''
    self.usb_bytes = 0
    self.logger = {'loggerReady': True, 'startupBufferedFrames': 0, 'startupBufferedBytes': 0,
                   'startupDroppedFrames': 0, 'startupDroppedBytes': 0}
    # Track selected originals for capture health without changing the UI schema.
    self.counts = {4: 0, 5: 0, 6: 0}
    self.arrival_counts = {4: 0, 5: 0, 6: 0}
    self.rates = {4: 0.0, 6: 0.0}
    self.previous_counts = dict(self.arrival_counts)
    self.sample_at = self.clock()
    self.published_at = None
    self.warning = None
    self.warning_error = ''
    self.warning_signature = None
    if OemSteeringWarning is None:
      self.warning_error = 'DBC_UNAVAILABLE'
    else:
      try:
        self.warning = OemSteeringWarning()
      except (KeyError, OSError, ValueError) as error:
        self.warning_error = f'DBC_UNAVAILABLE: {type(error).__name__}'

  def observe_frames(self, frames):
    if self.phase == 'suspended':
      return
    if self.stock_acc is not None:
      self.stock_acc.submit_flexray(frames, int(self.clock() * 1e9))
    if self.warning is None:
      return
    stamp = int(self.clock() * 1e9)
    try:
      for frame in frames:
        if frame.get('src') == 6 and frame.get('address') == self.warning.address:
          self.warning.receive(frame['address'], frame['src'], frame['dat'], stamp)
    except Exception:
      # Optional display observation cannot stop capture or the raw publisher.
      self.warning.reset()
      self.warning_error = 'OBSERVER_ERROR'

  def warning_snapshot(self, now):
    result = self.warning.snapshot(int(now * 1e9)) if self.warning is not None else {
      'version': 1, 'valid': False, 'requested': False, 'reason': self.warning_error}
    if self.phase in ('starting', 'retrying', 'stopped', 'suspended') or self.warning_error:
      result = dict(result, valid=False, c2Valid=False, reason=self.warning_error or self.phase.upper())
    return result

  def suspend_capture(self, reason):
    if self.stock_acc is not None:
      self.stock_acc.invalidate_native(reason)
    if self.warning is not None:
      self.warning.reset(int(self.clock() * 1e9))
    self.phase, self.last_error = 'suspended', reason
    self.last_read = self.last_frame = 0.
    self.rates = {4: 0., 6: 0.}
    self.publish(force=True)

  def starting(self, pid):
    if self.stock_acc is not None:
      self.stock_acc.invalidate_native('CAPTURE_STARTING')
    if self.warning is not None:
      self.warning.reset(int(self.clock() * 1e9))
    if self.warning_error == 'OBSERVER_ERROR':
      self.warning_error = ''
    self.phase = 'starting'
    self.pid = pid
    self.last_read = self.last_frame = 0.0
    self.usb_bytes = 0
    self.last_error = ''
    self.last_native_error = ''
    self.rates = {4: 0.0, 6: 0.0}
    self.previous_counts = dict(self.arrival_counts)
    self.sample_at = self.clock()
    self.publish(force=True)

  def received(self, frames):
    counts = {src: sum(frame['src'] == src for frame in frames) for src in self.counts}
    self.ingested_counts(counts)
    self.received_counts(counts, self.clock())

  def ingested_counts(self, counts):
    for src, count in counts.items():
      if src in self.arrival_counts:
        self.arrival_counts[src] += count

  def received_counts(self, counts, received_at):
    for src, count in counts.items():
      if src in self.counts:
        self.counts[src] += count
        if count:
          self.last_frame = max(self.last_frame, received_at)
    if self.phase not in ('retrying', 'stopped', 'suspended'):
      self.phase = 'waiting'

  def logger_state(self, ready, frames, byte_count, dropped_frames, dropped_bytes):
    self.logger = {'loggerReady': ready, 'startupBufferedFrames': frames, 'startupBufferedBytes': byte_count,
                   'startupDroppedFrames': dropped_frames, 'startupDroppedBytes': dropped_bytes}

  def native(self, health):
    self.last_read = health.get('last_successful_read_monotonic') or 0.0
    self.usb_bytes = health.get('delivered_bytes', 0)
    native_error = health.get('last_actual_error') or health.get('first_actual_error') or ''
    if native_error and native_error != self.last_native_error:
      self.last_error = native_error
    self.last_native_error = native_error
    if self.last_read and self.phase == 'starting':
      self.phase = 'waiting'

  def retrying(self, error):
    if self.stock_acc is not None:
      self.stock_acc.invalidate_native('CAPTURE_RETRYING')
    self.phase = 'retrying'
    self.retry_count += 1
    self.last_error = self.last_error or str(error)
    self.rates = {4: 0.0, 6: 0.0}
    self.publish(force=True)

  def snapshot(self, now=None, *, stock_acc_snapshot=None):
    now = self.clock() if now is None else now
    state = self.phase
    if state not in ('retrying', 'stopped', 'suspended') and not self.logger['loggerReady'] and self.logger['startupBufferedFrames']:
      state = 'buffering'
    elif state not in ('retrying', 'stopped', 'suspended') and self.last_frame and 0 <= now - self.last_frame < FRAME_FRESH_SECONDS:
      state = 'receiving'
    return {'state': state, 'pid': self.pid, 'retryCount': self.retry_count,
            'lastReadMonoTime': int(self.last_read * 1e9), 'lastFrameMonoTime': int(self.last_frame * 1e9),
            'src4Frames': self.counts[4], 'src6Frames': self.counts[6],
            'src4Rate': self.rates[4] if state == 'receiving' else 0.0,
            'src6Rate': self.rates[6] if state == 'receiving' else 0.0,
            'lastError': self.last_error[:1024], 'usbDeliveredBytes': self.usb_bytes,
            'src4ReceivedFrames': self.arrival_counts[4], 'src6ReceivedFrames': self.arrival_counts[6],
            'oemSteeringWarning': self.warning_snapshot(now),
            'stockAccObservation': (stock_acc_snapshot if stock_acc_snapshot is not None else
                                    self.stock_acc.snapshot(int(now * 1e9)) if self.stock_acc is not None else
                                    {'version': 0, 'enabled': False})} | self.logger

  def publish(self, force=False):
    now = self.clock()
    warning = self.warning_snapshot(now)
    signature = tuple(warning.get(k) for k in ('valid', 'requested', 'c2Valid', 'c2M94', 'c2M95', 'c2M97',
                                              'c2M96', 'c2RawVersion', 'reason'))
    changed = signature != self.warning_signature
    # Keep ordinary health at 1 Hz. Active warning heartbeat and bounded state
    # transitions use up to 10 Hz; raw packets are never duplicated in status.
    stock = self.stock_acc.snapshot(int(now * 1e9)) if self.stock_acc is not None else {}
    interval = .1 if changed or (warning.get('valid') and warning.get('requested')) or stock.get('enabled') else 1.
    if not force and self.published_at is not None and now - self.published_at < interval:
      return
    dt = now - self.sample_at
    if dt >= 1.0:
      self.rates = {src: (self.arrival_counts[src] - self.previous_counts[src]) / dt for src in self.rates}
      self.previous_counts = dict(self.arrival_counts)
      self.sample_at = now
    message = messaging.new_message('flexrayStatus')
    message.valid = True
    message.flexrayStatus = self.snapshot(now, stock_acc_snapshot=stock or {'version': 0, 'enabled': False})
    self.pm.send('flexrayStatus', message)
    self.published_at = now
    self.warning_signature = signature


def display_state(status, now, enabled=True, received_at=None):
  """UI state depends on fresh telemetry AND an actual recent valid frame."""
  if not enabled:
    return 'disabled'
  if status is None or received_at is None or not 0 <= now - received_at < STATUS_FRESH_SECONDS:
    return 'unavailable'
  if status.state in ('retrying', 'stopped', 'buffering', 'suspended'):
    return status.state
  last_frame = status.lastFrameMonoTime / 1e9
  if last_frame > 0 and 0 <= now - last_frame < FRAME_FRESH_SECONDS:
    return 'receiving'
  return 'starting' if status.state == 'starting' else 'waiting'
