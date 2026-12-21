"""Bounded, read-only draw provenance. Serialize on background workers."""
import json
import math
from typing import NamedTuple
import uuid


RENDER_HISTORY = 16
READOUT_LAYOUT_REVISION = 3
PROJECTION_READOUT_REVISION = 1
LEAD_SOURCE_REVISION = 2
NORMAL_BYTES = 8192
ALL_SLOT_BYTES = 32768


class Element(NamedTuple):
  drawn: bool = False
  reason: str | None = 'NOT_ATTEMPTED'
  text: str | None = None
  anchor: tuple | None = None
  bounds: tuple | None = None


class Connector(NamedTuple):
  drawn: bool = False
  reason: str | None = 'NOT_REQUIRED'
  start: tuple | None = None
  end: tuple | None = None


class Source(NamedTuple):
  publication: tuple | None = None
  receipt: tuple | None = None


class Item(NamedTuple):
  role: str
  target: tuple | None
  source: Source = Source()
  triangle: Element = Element()
  label: Element = Element()
  numbers: Element = Element()
  projected_anchor: tuple | None = None
  connector: Connector = Connector()
  projection: dict | None = None


def source_for(target, snapshot):
  if target is None or snapshot is None or target.slot is None:
    return Source()
  receipt = snapshot[1].get(target.slot)
  # Never substitute a newer receipt for the target in a cached observation.
  if receipt is not None and receipt.member2_ns != target.time_ns:
    receipt = None
  return Source(snapshot[3], receipt)


class RenderDiagnostics:
  def __init__(self):
    self.instance = uuid.uuid4().hex
    self.draw_sequence = 0
    self.sequence = 0
    self.history = ()
    self.signature = None
    self.latest = None
    self.evictions = 0
    self.failures = 0

  def record(self, now_ns, model_ns, model_event_ns, decision_ns, metric, merged, publication, items,
             *, gate=None, all_slots=False, slots=(), surrounding_enabled=False, extra_signature=None):
    self.draw_sequence += 1
    items = tuple(items)
    if len(items) > 41 or len(slots) > 40:
      raise ValueError('Unbounded radar render diagnostic')
    # Values, coordinates and publications change continuously: they update the
    # latest sample but must not create a transition on every video frame.
    statuses = tuple((i.role, i.target.slot if i.target is not None else None,
                      i.triangle.drawn, i.triangle.reason, i.label.drawn, i.label.reason,
                      i.numbers.drawn, i.numbers.reason) for i in items)
    signature = (gate, metric, merged, all_slots, surrounding_enabled, statuses,
                 tuple((item.connector.drawn, item.connector.reason) for item in items),
                 tuple((bool(edge := (item.projection or {}).get('edge_proxy')),
                        edge.get('connector_drawn') if edge else None,
                        edge.get('connector_reason') if edge else None) for item in items), extra_signature)
    if signature != self.signature:
      self.sequence += 1
      if len(self.history) == RENDER_HISTORY:
        self.evictions += 1
      self.history = (*self.history, (self.sequence, self.draw_sequence, now_ns, gate, statuses, items, metric, model_ns, decision_ns))[-RENDER_HISTORY:]
      self.signature = signature
    self.latest = (self.draw_sequence, now_ns, model_ns, model_event_ns, decision_ns, metric, merged,
                   publication, items, gate, all_slots, tuple(slots), surrounding_enabled)

  def snapshot(self):
    return self.latest, self.sequence, self.history, self.evictions, self.failures


def render_payload(snapshot, instance, after_sequence, after_draw, *, byte_limit=None):
  """Worker-only JSON-compatible payload; no output claims beyond draw calls."""
  latest, sequence, history, evictions, failures = snapshot
  publications = []

  def publication_index(value):
    if value is None:
      return None
    if value not in publications:
      publications.append(value)
    return publications.index(value)

  def item_row(item):
    row = {'role': item.role, 'target': item.target._asdict() if item.target is not None else None,
            'source': [publication_index(item.source.publication), item.source.receipt],
            'triangle': item.triangle, 'label': item.label, 'numbers': item.numbers, 'projected_anchor': item.projected_anchor, 'connector': item.connector}
    if byte_limit is not None:  # Detailed journal; keep legacy diagnostic byte budgets unchanged.
      row['projection'] = item.projection
    return row

  report = None
  if latest is not None:
    draw, now, model, model_event, decision, metric, merged, publication, items, gate, all_slots, slots, surrounding_enabled = latest
    report = {'draw_sequence': draw, 'draw_ns': now, 'model_ns': model, 'model_event_ns': model_event,
              'decision_ns': decision, 'metric': metric, 'distance_unit': 'm' if metric else 'ft',
              'relative_speed_unit': 'm/s' if metric else 'mph', 'merged': merged, 'gate': gate,
              'draw_publication': publication_index(publication), 'all_slots': all_slots,
              'surrounding_gate': None if surrounding_enabled else 'OPTION_OFF',
              'items': [item_row(item) for item in items],
              'slots': [[s.slot, s.state, s.reason, s.target, s.receipt] for s in slots]}
  events = [event for event in history if event[0] > after_sequence]
  result = {'version': 1, 'lead_source_revision': LEAD_SOURCE_REVISION, 'instance': instance, 'semantics': 'draw_calls_not_present',
            'element_columns': ['drawn', 'reason', 'text', 'anchor', 'bounds'],
            'connector_columns': ['drawn', 'reason', 'start', 'end'],
            'element_state_columns': ['role', 'slot', 'triangle_drawn', 'triangle_reason', 'label_drawn', 'label_reason',
                                      'numbers_drawn', 'numbers_reason'],
            'source_columns': ['publication_index', 'member2_member3_completed_closed_ns'],
            'slot_columns': ['slot', 'state', 'reason', 'target', 'member2_member3_completed_closed_ns'],
            'target_columns': ['time_ns', 'distance', 'lateral', 'speed', 'stable', 'slot', 'valid_until_ns'],
            'transition_columns': ['sequence', 'draw_sequence', 'draw_ns', 'gate', 'element_states', 'items', 'metric', 'model_ns', 'decision_ns'],
            'transition_item_columns': ['role', 'target', 'publication', 'receipt', 'triangle', 'label', 'numbers', 'projected_anchor'],
            'transition_connectors_columns': ['sequence', 'role_slot_connector_rows'],
            'latest': report, 'publications': [p._asdict() for p in publications], 'transitions': [], 'transition_connectors': [],
            'transition_sequence': sequence, 'history_evictions_total': evictions, 'failures_total': failures,
            'draws_coalesced': max(0, (latest[0] if latest is not None else 0) - after_draw - 1),
            'transition_gap': 0, 'omitted_transition_rows': 0, 'latest_omitted': False}
  # Reserve room for cumulative counters attached by the reporting worker.
  if byte_limit is not None and (type(byte_limit) is not int or not 1024 <= byte_limit <= 65536):
    raise ValueError('Invalid render serialization byte limit')
  limit = (byte_limit if byte_limit is not None else ALL_SLOT_BYTES if latest is not None and latest[10] else NORMAL_BYTES) - 256

  def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
      return None
    if isinstance(value, dict):
      return {key: clean(v) for key, v in value.items()}
    if isinstance(value, (tuple, list)):
      return [clean(v) for v in value]
    return value

  result = clean(result)
  def encoded_size(value):
    return len(json.dumps(value, allow_nan=False).encode())
  if encoded_size(result) > limit:
    result.update(latest=None, publications=[], latest_omitted=True)
  # Serialize newest history rows once, stopping when the byte budget is used.
  # Re-encoding the entire history for every eviction would hold the GIL for
  # unnecessarily long periods with the 40-slot mode.
  budget = limit - encoded_size(result) - 128
  retained, retained_connectors = [], []
  for event in reversed(events):
    row = clean([*event[:5], [[item.role, item.target, item.source.publication._asdict() if item.source.publication else None,
                             item.source.receipt, item.triangle, item.label, item.numbers, item.projected_anchor] for item in event[5]], *event[6:]])
    connectors = clean([event[0], [[item.role, item.target.slot if item.target is not None else None, item.connector]
                                   for item in event[5]]])
    size = encoded_size(row) + encoded_size(connectors) + 2
    if size > budget:
      break
    retained.append(row)
    retained_connectors.append(connectors)
    budget -= size
  result['transitions'] = retained[::-1]
  result['transition_connectors'] = retained_connectors[::-1]
  result['omitted_transition_rows'] = len(events) - len(retained)
  first = result['transitions'][0][0] if result['transitions'] else sequence + 1
  result['transition_gap'] = max(0, first - after_sequence - 1)
  return result
