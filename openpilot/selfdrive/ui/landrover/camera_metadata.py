"""Bounded observations of received camera metadata and camera draw calls."""
from dataclasses import dataclass, replace
import time

from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.ui.landrover.marker_costs import MarkerCosts

CAMERA_METADATA_REVISION = 2
STREAM_NAMES = {int(VisionStreamType.VISION_STREAM_NARROW_ROAD): 'narrowRoad',
                int(VisionStreamType.VISION_STREAM_WIDE_ROAD): 'wideRoad'}


def _number(value):
  if type(value) is not int or not 0 <= value < 1 << 64:
    raise ValueError('Invalid camera metadata integer')
  return value


@dataclass(frozen=True, slots=True)
class Receipt:
  client: int
  stream: int
  generation: int
  sequence: int
  observed_ns: int
  index: int
  frame_id: int
  frame_id_after: int
  client_frame_id: int
  sof: int
  eof: int
  reported_valid: bool
  reason: str | None


@dataclass(frozen=True, slots=True)
class Draw:
  receipt: Receipt | None
  client: int
  stream: int
  index: int
  before: int
  after: int | None
  stamp: int
  reused: bool
  complete: bool = False


class CameraFrameMetadata:
  """Retain scalar copies only, never camera/client objects or pixel buffers."""
  def __init__(self, clock=time.monotonic_ns):
    self.clock = clock
    self.costs = MarkerCosts(('native_camera_call',))
    self._cost_start = None
    self.receipt = None
    self.draw = None
    self._token = None
    self.generation = 0
    self.sequence = 0
    self.errors = 0
    self.reason = 'NO_RECEIVE_METADATA'
    self._last_draw_sequence = None

  def reset(self, reason='STOPPED'):
    self.receipt = self.draw = None
    self._cost_start = None
    self._token = None
    self._last_draw_sequence = None
    self.reason = reason

  def observe(self, event, frame=None, client=None, stream=None):
    # Optional diagnostics must never interrupt the camera render path.
    try:
      if event == 'render':
        self.draw = None
        self._cost_start = None
      elif event in ('DISCONNECTED', 'ONROAD_RECONNECT', 'CLOSED'):
        self.reset(event)
      elif event == 'received':
        self._receive(frame, client, stream)
      elif event == 'draw_begin':
        self._cost_start = (time.thread_time_ns(), time.perf_counter_ns())
        self.draw = Draw(self.receipt, id(client), _number(int(stream)), _number(frame.idx), _number(frame.frame_id),
                         None, _number(self.clock()), bool(self.receipt and self.receipt.sequence == self._last_draw_sequence))
      elif event == 'draw_end':
        if self._cost_start is not None:
          cpu, wall = self._cost_start
          self.costs.record('native_camera_call',time.thread_time_ns()-cpu,time.perf_counter_ns()-wall)
          self._cost_start = None
        if self.draw is None:
          raise ValueError('Camera draw has no beginning')
        if self.draw.client != id(client) or self.draw.stream != int(stream) or self.draw.index != frame.idx:
          self.reason = 'DRAW_BUFFER_CHANGED'
          self.draw = None
        else:
          self.draw = replace(self.draw, after=_number(frame.frame_id), complete=True)
          self._last_draw_sequence = self.draw.receipt.sequence if self.draw.receipt else None
    except Exception:
      self.errors += 1
      self.reset('METADATA_ERROR')

  def _receive(self, frame, client, stream):
    stamp = _number(self.clock())
    before = _number(frame.frame_id)
    client_id = _number(client.frame_id)
    sof, eof = _number(client.timestamp_sof), _number(client.timestamp_eof)
    valid, connected = bool(client.valid), bool(client.is_connected())
    index, after = _number(frame.idx), _number(frame.frame_id)
    token = (id(client), _number(int(stream)))
    if token != self._token:
      self.generation += 1
      self._token = token
    self.sequence += 1
    reason = ('DISCONNECTED' if not connected else
              'RECEIVE_ID_CHANGED' if before != after else
              'RECEIVE_ID_MISMATCH' if before != client_id else None)
    self.receipt = Receipt(token[0], token[1], self.generation, self.sequence, stamp, index,
                           before, after, client_id, sof, eof, valid, reason)
    self.reason = reason

  def context(self, frame, client, stream):
    try:
      return self._context(frame, client, stream)
    except Exception:
      self.errors += 1
      self.reset('METADATA_ERROR')
      return self._result(None, None, None, 'METADATA_ERROR', False)

  def _context(self, frame, client, stream):
    rx, draw = self.receipt, self.draw
    if self.reason in ('STOPPED', 'CLOSED', 'OPTION_OFF', 'ONROAD_RECONNECT', 'INACTIVE', 'METADATA_ERROR'):
      reason = self.reason
    elif client is None:
      reason = 'NO_CLIENT'
    elif not client.is_connected():
      self.reset('DISCONNECTED')
      rx, draw, reason = None, None, 'DISCONNECTED'
    elif frame is None:
      reason = 'NO_FRAME'
    elif int(stream) not in STREAM_NAMES:
      reason = 'UNSUPPORTED_STREAM'
    elif draw is None or not draw.complete:
      reason = self.reason or 'NO_CAMERA_DRAW'
    elif rx is None or draw.receipt is None:
      reason = self.reason or 'NO_RECEIVE_METADATA'
    elif draw.client != id(client) or rx.client != id(client) or draw.stream != int(stream) or rx.stream != int(stream):
      reason = 'STREAM_OR_CLIENT_CHANGED'
    elif draw.receipt is not rx:
      reason = 'RECEIPT_CHANGED_AFTER_DRAW'
    elif rx.reason:
      reason = rx.reason
    elif not (rx.index == draw.index == frame.idx and rx.frame_id == rx.client_frame_id == draw.before == draw.after == frame.frame_id):
      reason = 'BUFFER_ID_CHANGED'
    else:
      reason = None
    same = reason is None
    return self._result(rx, draw, stream, reason, same)

  def _result(self, rx, draw, stream, reason, same):
    timestamp_reason = None
    if same:
      if not rx.sof or not rx.eof:
        timestamp_reason = 'TIMESTAMP_UNAVAILABLE'
      elif rx.sof > rx.eof:
        timestamp_reason = 'TIMESTAMP_INVALID'
    times_known = same and timestamp_reason is None
    stream_id = int(stream) if stream is not None else None
    return {
      'stream': STREAM_NAMES.get(stream_id),
      'stream_id': stream_id,
      'frame_id': rx.frame_id if same else None,
      'timestamp_sof_ns': rx.sof if times_known else None,
      'timestamp_eof_ns': rx.eof if times_known else None,
      'unknown_reason': reason or timestamp_reason,
      'semantics': 'receive snapshot checked at camera draw; not a presentation acknowledgement',
      'metadata_revision': CAMERA_METADATA_REVISION,
      'metadata_source': 'visionipc_receive' if rx else None,
      'timestamp_clock': 'producer_reported_ns',
      'receipt_clock': 'CLOCK_MONOTONIC',
      'receipt_ns': rx.observed_ns if rx else None,
      'buffer_index': rx.index if rx else None,
      'received_frame_id': rx.frame_id if rx else None,
      'received_frame_id_after': rx.frame_id_after if rx else None,
      'client_frame_id': rx.client_frame_id if rx else None,
      'received_timestamp_sof_ns': rx.sof if rx else None,
      'received_timestamp_eof_ns': rx.eof if rx else None,
      'client_extra_valid': rx.reported_valid if rx else None,
      'host_generation': self.generation,
      'receive_sequence': rx.sequence if rx else None,
      'draw_called': bool(draw and draw.complete),
      'camera_draw_ns': draw.stamp if draw else None,
      'buffer_frame_id_before_draw': draw.before if draw else None,
      'buffer_frame_id_after_draw': draw.after if draw else None,
      'same_buffer_at_draw': same,
      'reused_buffer': draw.reused if draw else False,
      'metadata_errors': self.errors,
    }
