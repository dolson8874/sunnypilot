"""Private journal transport: worker-confirmed sampling and lossless compaction."""
import json
import select
import socket
import struct

from openpilot.selfdrive.ui.landrover.marker_audit import compact_audit_values
from openpilot.selfdrive.ui.landrover.marker_json import json_ready, JsonValueError

BRIDGE_REVISION = 2
ACK_LIMIT = 8192


def sample_signature(pending):
  latest = pending[1][0]
  decision = pending[3].get('decision') or {}
  candidate = pending[2].get('distance_candidate_display') or {}
  return (pending[0], latest[9], latest[6], pending[2].get('distance_comparison_enabled', False),
          candidate.get('drawn'), candidate.get('reason'), decision.get('selected_slot'), decision.get('selection_reason'),
          decision.get('pairing_reason'), tuple((i.role, i.target.slot if i.target else None,
            i.triangle.drawn, i.label.drawn, i.numbers.drawn) for i in latest[8] if i.role in ('model', 'radar', 'radar_alternative')))


def sample_due(pending, profile, stamp, signature, current_signature=None):
  now = pending[1][0][1]
  transition = (sample_signature(pending) if current_signature is None else current_signature) != signature
  return now > stamp and now-stamp >= (profile.transition_ns if transition else profile.sample_ns)


def compact_pending(pending, receipt=None):
  """Never mutate the handoff or discard any field used by JSON serialization.

  History projections are not included in transition rows; the latest draw keeps
  its full audit. Only worker-confirmed history may be pruned. Value references
  use the same exact-deduplication function already used by the JSON worker.
  """
  instance, snapshot, context, selection, lifecycles = pending
  latest, sequence, history, evictions, failures = snapshot
  if len(history) > 16 or any(len(event[5]) > 41 for event in history):
    raise ValueError('Unbounded journal history')
  after = receipt[5] if receipt is not None and receipt[4] == instance else None
  kept = tuple(e for e in history if after is None or e[0] > after)
  count = sum(i.projection is not None for e in kept for i in e[5])
  compact = tuple((*e[:5], tuple(i._replace(projection=None) if i.projection is not None else i for i in e[5]), *e[6:]) for e in kept)
  return (instance, (latest, sequence, compact, evictions, failures), context, compact_audit_values(selection), lifecycles), (len(history)-len(kept), count)


def encode_receipt(number, journal):
  value = [BRIDGE_REVISION, number, journal._last_sample_ns, journal._last_signature,
           journal._record_instance, journal._sequence, journal._draw]
  try:
    data = json.dumps(json_ready(value), separators=(',', ':'), allow_nan=False).encode()
    if len(data) > ACK_LIMIT or (value[4] is not None and len(value[4]) > 128):
      raise ValueError('Journal receipt exceeds bound')
  except (JsonValueError, TypeError, ValueError):
    # Unsupported audit metadata must not turn a recoverable record omission
    # into a stopped journal. An unknown state simply disables preselection.
    journal.counts['unavailable_receipts'] += 1
    data = json.dumps([BRIDGE_REVISION, number, 0, None, None, 0, 0]).encode()
  return struct.pack('!I', len(data))+data


def decode_receipt(data):
  value = json.loads(data)
  if (not isinstance(value, list) or len(value) != 7 or value[0] != BRIDGE_REVISION
      or any(type(value[i]) is not int or not 0 <= value[i] < 1 << 64 for i in (1, 2, 5, 6))
      or (value[4] is not None and (not isinstance(value[4], str) or len(value[4]) > 128))):
    raise ValueError('Invalid journal receipt')
  def frozen(v, depth=0):
    if depth > 6:
      raise ValueError('Journal receipt depth')
    if isinstance(v, list):
      if len(v) > 64:
        raise ValueError('Journal receipt size')
      return tuple(frozen(x, depth+1) for x in v)
    if v is None or type(v) in (str, bool, int):
      return v
    raise ValueError('Invalid journal receipt signature')
  value[3] = frozen(value[3])
  return tuple(value)


class Receipts:
  def __init__(self):
    self.buffer = bytearray()
    self.latest = None

  def feed(self, data):
    self.buffer.extend(data)
    while len(self.buffer) >= 4:
      size, = struct.unpack('!I', self.buffer[:4])
      if not 0 < size <= ACK_LIMIT:
        raise ValueError('Journal receipt frame exceeds bound')
      if len(self.buffer) < size+4:
        break
      value = decode_receipt(self.buffer[4:size+4])
      if self.latest is not None and value[1] <= self.latest[1]:
        raise ValueError('Journal receipt order')
      self.latest = value
      del self.buffer[:size+4]
    if len(self.buffer) > ACK_LIMIT+4:
      raise ValueError('Journal receipt buffer exceeds bound')

  def read(self, channel):
    # Small private acknowledgements only; never wait or drain an unbounded
    # stream in the parent bridge, and never call this from UI rendering.
    for _ in range(32):
      if not select.select([channel], [], [], 0)[0]:
        break
      try:
        data = channel.recv(4096, socket.MSG_DONTWAIT)
      except BlockingIOError:
        break
      if not data:
        break
      self.feed(data)
    return self.latest
