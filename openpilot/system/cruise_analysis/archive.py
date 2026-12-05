"""Decode offline inputs and reproduce archived cruise-analysis snapshots."""
import json
import math

from openpilot.cereal import messaging
from openpilot.cereal.services import QueueSize
from openpilot.system.cruise_analysis.observer import MAX_EVENT_BYTES


def json_value(value):
  if isinstance(value, bytes):
    return {'bytesHex': value.hex()}
  if isinstance(value, float) and not math.isfinite(value):
    return {'nonFinite': str(value)}
  if isinstance(value, dict):
    return {k: json_value(v) for k, v in value.items()}
  if isinstance(value, (list, tuple)):
    return [json_value(v) for v in value]
  return value


# Preserve the size limits of the archived live format when recreating snapshots.
LEGACY_QUEUE_SIZE = QueueSize.MEDIUM
MAX_SNAPSHOT_BYTES = 200000


def message_fits(size):
  aligned = (size + 8 + 7) // 8 * 8
  return size <= MAX_SNAPSHOT_BYTES and 3 * aligned <= LEGACY_QUEUE_SIZE


def make_message(observer, now_ns):
  message = None
  snapshot = json_value(observer.snapshot(now_ns))

  def encode():
    nonlocal message
    # Allocate a fresh arena: replacing Text leaves the old allocation serialized.
    message = messaging.new_message('cruiseAnalysis')
    message.valid = True
    message.cruiseAnalysis.version = 1
    message.cruiseAnalysis.snapshotJson = json.dumps(snapshot, separators=(',', ':'), allow_nan=False, ensure_ascii=False)
    size = len(message.to_bytes())
    message.clear_write_flag()
    return size

  if not message_fits(encode()):
    observer.counts['budgetExceeded'] += 1
    snapshot['counts'] = dict(observer.counts)
    snapshot['context'] = {}
    snapshot['frames'] = {}
    snapshot['snapshotOmitted'] = 'sizeBudget;seeOriginalRlogEvents'
    if not message_fits(encode()):
      # Any field, including radar diagnostics or an error string, may grow.
      snapshot = {'version': 1, 'epoch': str(observer.epoch)[:64], 'snapshotMonoTime': now_ns,
                  'counts': dict(observer.counts), 'snapshotOmitted': 'sizeBudget;seeOriginalRlogEvents'}
      if not message_fits(encode()):
        raise ValueError('cruiseAnalysis transport budget cannot hold a minimal snapshot')
  return message


def consume_raw(observer, name, raw, receive_ns):
  if len(raw) > MAX_EVENT_BYTES:
    observer.counts['budgetExceeded'] += 1
    return
  try:
    event = messaging.log_from_bytes(raw)
    if event.which() != ('can' if name == 'flexray' else name):
      observer.counts['rejected'] += 1
      return
    observer.consume(event, receive_ns, name)
  except Exception as exc:
    observer.counts['errors'] += 1
    observer.last_error = f'{type(exc).__name__}: {exc}'[:256]
