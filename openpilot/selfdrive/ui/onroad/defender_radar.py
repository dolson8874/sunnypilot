import math
from collections import Counter, deque
from typing import NamedTuple

import numpy as np

from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from opendbc.car import Bus
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS
from openpilot.selfdrive.ui.landrover.marker_scan_diagnostics import MarkerScanDecoder
from opendbc.car.landrover.radar_dbc import RADAR_SLOT_COUNT
from opendbc.car.landrover.values import CAR, DBC


RADAR_DBC_NAME = DBC[CAR.LANDROVER_DEFENDER_2023][Bus.radar]
# Display-only receive watchdog: allow three observed scan periods, bounded even
# if headers or unrelated CAN traffic continue without a complete radar scan.
MAX_RECEIVE_GAP_NS = 500_000_000
MISSED_SCAN_PERIODS = 3
SCAN_PERIOD_WINDOW = 16
AUDIT_SAMPLE_PERIOD_NS = 100_000_000
DISPLAY_TRANSITION_HISTORY = 16
CONTINUITY_COLUMNS = ('slot', 'member2_ns', 'generation', 'boundary_reason', 'stability_reason',
                      'previous_member2_ns', 'delta_ns', 'range_delta_m', 'predicted_range_delta_m',
                      'lateral_delta_m', 'stable')


class Target(NamedTuple):
  time_ns: int
  distance: float
  lateral: float  # Left positive
  speed: float
  stable: bool = True
  slot: int | None = None
  valid_until_ns: int = 0  # Radar snapshot deadline; time_ns remains the original member2 receipt time.


class SlotObservation(NamedTuple):
  slot: int
  state: str
  reason: str | None
  target: Target | None
  receipt: tuple | None


class SlotLifecycle(NamedTuple):
  slot: int
  generation: int
  boundary_reason: str | None
  index_raw: int
  classification_raw: int
  reinitialized: bool
  consecutive_publication: bool
  publication_counter_u8: int


def target_is_current(target, now_ns):
  if target is None or now_ns < target.time_ns:
    return False
  deadline = target.valid_until_ns or target.time_ns + SCAN_TIMEOUT_NS
  return now_ns <= deadline


def select_radar_target(targets, vision, path_x, path_y, now_ns, *, audit=None, receipts=None, decision=None):
  # Diagnostics describe the existing selector; they do not add an age gate or
  # promote a farther candidate when a nearer observation becomes invalid.
  rows = []
  candidates = []
  def finish(radar, paired, reason, pairing):
    if decision is not None:
      decision.update(selected_slot=radar.slot if radar is not None else None, selection_reason=reason,
                      pairing_reason=pairing, paired=paired)
    if audit is not None:
      audit.update(selected_slot=radar.slot if radar is not None else None, selection_reason=reason, pairing_reason=pairing,
                   paired=paired, ranked_slots=[target.slot for target in candidates], candidates=rows,
                   reason_counts=dict(Counter(row['reason'] for row in rows)))
      for rank, candidate in enumerate(candidates):
        row = next(row for row in rows if row['slot'] == candidate.slot and row['distance_m'] == candidate.distance)
        row['rank'] = rank
        row['selected'] = candidate is radar
    return radar, paired
  if len(path_x) < 2 or len(path_x) != len(path_y):
    return finish(None, False, 'INVALID_PATH', 'NO_RADAR')
  path_x, path_y = np.asarray(path_x), np.asarray(path_y)
  if (not np.isfinite(path_x).all() or not np.isfinite(path_y).all() or not (np.diff(path_x) > 0).all()):
    return finish(None, False, 'INVALID_PATH', 'NO_RADAR')
  fresh_targets = []
  for target in targets:
    current = target_is_current(target, now_ns)
    x = target.distance + RADAR_TO_CAMERA
    in_path = path_x[0] <= x <= path_x[-1]
    residual = float(target.lateral + np.interp(x, path_x, path_y)) if in_path else None
    reason = ('FUTURE_RECEIPT' if now_ns < target.time_ns else 'EXPIRED' if not current else
              'OUTSIDE_PATH_RANGE' if not in_path else 'OUTSIDE_CORRIDOR' if not abs(residual) <= 1.15 else 'ELIGIBLE')
    if current:
      fresh_targets.append(target)
    if reason == 'ELIGIBLE':
      candidates.append(target)
    if audit is not None:
      receipt = (receipts or {}).get(target.slot)
      row = {'slot': target.slot, 'distance_m': target.distance, 'stable': target.stable,
             'reason': reason, 'path_residual_m': residual if residual is not None and math.isfinite(residual) else None,
             'm2_age_ms': (now_ns - target.time_ns) / 1e6,
             'm3_age_ms': (now_ns - receipt.member3_ns) / 1e6 if receipt is not None else None,
             'rank': None, 'selected': False}
      if vision is not None:
        dt = (vision.time_ns - target.time_ns) / 1e9
        row['model_numeric'] = {
          'dt_s': dt, 'range_residual_m': target.distance + target.speed * dt - vision.distance,
          'speed_residual_mps': target.speed - vision.speed, 'lateral_residual_m': target.lateral - vision.lateral,
        }
      rows.append(row)
  candidates.sort(key=lambda target: target.distance)
  if not candidates:
    return finish(None, False, 'NO_CORRIDOR_CANDIDATE', 'NO_RADAR')
  if not candidates[0].stable:
    return finish(None, False, 'NEAREST_UNSTABLE', 'NO_RADAR')
  if len(candidates) > 1 and candidates[1].distance - candidates[0].distance <= 3.:
    return finish(None, False, 'NEAR_RANGE_AMBIGUITY', 'NO_RADAR')

  # Select by radar position/history first; model comparison never ranks candidates.
  radar = candidates[0]
  if len(candidates) != 1:
    return finish(radar, False, 'NEAREST_STABLE', 'MULTIPLE_CANDIDATES')
  if vision is None:
    return finish(radar, False, 'NEAREST_STABLE', 'NO_MODEL_LEAD')
  occluded = any(other.distance < radar.distance and abs(other.lateral - radar.lateral * other.distance / radar.distance) <= 1.
                 for other in fresh_targets)
  if occluded:
    return finish(radar, False, 'NEAREST_STABLE', 'OCCLUDED')

  dt = (vision.time_ns - radar.time_ns) / 1e9
  paired = (abs(dt) <= SCAN_TIMEOUT_NS / 1e9
            and abs(radar.distance + radar.speed * dt - vision.distance) <= max(5., vision.distance * .20)
            and abs(radar.speed - vision.speed) <= 2.
            and abs(radar.lateral - vision.lateral) <= 1.25)
  return finish(radar, paired, 'NEAREST_STABLE', 'PAIRED' if paired else 'MODEL_NUMERIC_MISMATCH')


class MarkerDiagnostics:
  """Bounded diagnostics only; never changes selector or tracking state."""
  def __init__(self):
    self.sample = None
    self.sample_ns = None
    self.decision = None
    self.last_selector_slot = None
    self.last_valid_radar_slot = None
    self.last_selection_change = None
    self.display_state = 'UNOBSERVED'
    self.display_slot = None
    self.display_since_ns = None
    self.transitions = ()
    self.transition_sequence = 0
    self.history_evictions = 0

  def audit_due(self, now_ns):
    return self.sample_ns is None or now_ns < self.sample_ns or now_ns - self.sample_ns >= AUDIT_SAMPLE_PERIOD_NS

  def record_sample(self, sample):
    self.sample = sample
    self.sample_ns = sample['audit_ns']

  def record_selection(self, decision, slot_states):
    slot = decision['selected_slot']
    if slot != self.last_selector_slot:
      previous = self.last_selector_slot
      old_state = slot_states[previous] if previous is not None and 0 <= previous < len(slot_states) else None
      self.last_selection_change = {'time_ns': decision['decision_ns'], 'from_slot': previous, 'to_slot': slot,
                                    'previous_slot_state': old_state, 'reason': decision['selection_reason']}
      self.last_selector_slot = slot
    if slot is not None:
      self.last_valid_radar_slot = slot
    self.decision = decision

  def record_model_stale(self, now_ns, model_ns):
    # Preserve the last valid evaluation/history; this is display invalidation.
    self.decision = {'decision_ns': now_ns, 'model_ns': model_ns, 'selected_slot': None,
                     'selection_reason': 'MODEL_STALE', 'pairing_reason': 'MODEL_STALE', 'paired': False}
    self.record_display('MODEL_STALE', None, now_ns)

  def record_display(self, state, slot, now_ns):
    if (state, slot) == (self.display_state, self.display_slot):
      return
    self.transition_sequence += 1
    event = {'seq': self.transition_sequence, 'time_ns': now_ns, 'from_state': self.display_state,
             'to_state': state, 'from_slot': self.display_slot, 'to_slot': slot, 'previous_since_ns': self.display_since_ns}
    if len(self.transitions) == DISPLAY_TRANSITION_HISTORY:
      self.history_evictions += 1
    self.transitions = (*self.transitions, event)[-DISPLAY_TRANSITION_HISTORY:]
    self.display_state, self.display_slot, self.display_since_ns = state, slot, now_ns

  def snapshot(self):
    return {'decision': self.decision, 'sample': self.sample,
            'trace': {'last_selector_slot': self.last_selector_slot, 'last_valid_radar_slot': self.last_valid_radar_slot,
                      'last_selection_change': self.last_selection_change, 'display_state': self.display_state,
                      'display_slot': self.display_slot, 'display_since_ns': self.display_since_ns,
                      'transition_sequence': self.transition_sequence, 'history_evictions_total': self.history_evictions},
            'display_transitions': self.transitions}



class RadarMarkerScans:
  def __init__(self):
    self.decoder = MarkerScanDecoder(RADAR_DBC_NAME, capture_slot_metadata=True)
    self.previous_scan = None
    self.previous_targets = {}
    self.targets = ()
    self.received_ns = 0
    self.deadline_ns = 0
    self._tracking_deadline_ns = 0
    self._periods = deque(maxlen=SCAN_PERIOD_WINDOW)
    self.receipts = {}
    self.slot_states = tuple(('incomplete', 'NO_PUBLICATION') for _ in range(RADAR_SLOT_COUNT))
    self.publication = None
    self.observations = tuple(SlotObservation(i, "incomplete", "NO_PUBLICATION", None, None) for i in range(RADAR_SLOT_COUNT))
    # Display provenance only; these are observed boundaries, not vehicle IDs.
    self._generations = [0] * RADAR_SLOT_COUNT
    self._previous_metadata = [None] * RADAR_SLOT_COUNT
    self.lifecycles = ()
    self.continuity = ()
    self.receive_counts = Counter()
    self.last_processed_ns = self.last_event_ns = 0
    self.max_event_to_process_ns = 0

  def expire(self, time_ns):
    """Advance the assembler only on the ordered CAN Event timeline."""
    self.decoder.expire(time_ns)
    if self._tracking_deadline_ns and time_ns > self._tracking_deadline_ns:
      self.previous_scan = None
      self.previous_targets = {}
      self._periods.clear()
      self._tracking_deadline_ns = 0
    self.expire_display(time_ns)

  def expire_display(self, now_ns):
    # A host idle tick must hide stale display data, but cannot consume the
    # assembler's deadline: delayed CAN members may still precede that deadline.
    # The pending assembler remains bounded to one scan and expires when its
    # Event watermark advances. It is never treated as fresh display evidence.
    if (self.deadline_ns and now_ns > self.deadline_ns and
        self.slot_states[0] != ('stale', 'RECEIVE_TIMEOUT')):
      self.targets = ()
      self.deadline_ns = 0
      self.receipts = {}
      self.slot_states = tuple(('stale', 'RECEIVE_TIMEOUT') for _ in range(RADAR_SLOT_COUNT))
      self.observations = tuple(SlotObservation(i, 'stale', 'RECEIVE_TIMEOUT', None, None) for i in range(RADAR_SLOT_COUNT))
      self.lifecycles = ()
      self.continuity = ()

  def timing(self):
    pending = self.decoder.current
    return {'event_ns': self.last_event_ns or None, 'processed_ns': self.last_processed_ns or None,
            'event_to_process_ns': self.last_processed_ns-self.last_event_ns if self.last_processed_ns else None,
            'max_event_to_process_ns': self.max_event_to_process_ns,
            'pending_start_ns': pending.start_ns if pending is not None else None,
            'tracking_event_deadline_ns': self._tracking_deadline_ns or None,
            'event_watermark_ns': self.decoder.last_ns, 'counts': dict(self.receive_counts),
            'continuity_revision': 1, 'continuity_columns': CONTINUITY_COLUMNS, 'continuity': self.continuity,
            'continuity_publication_start_ns': self.publication.start_ns if self.continuity and self.publication else None,
            'continuity_semantics': 'last accepted observation history, not physical target identity or cached draw provenance',
            'scan_diagnostics': self.decoder.diagnostics(),
            'clock': 'processed=CLOCK_MONOTONIC; event=producer Event.logMonoTime',
            'semantics': 'signed host processing age, not physical CAN/USB latency; clock origins must be aligned'}

  def snapshot(self):
    # Published objects are replaced atomically by the receiver, never edited by UI.
    return (self.targets, self.receipts, self.slot_states, self.publication, self.decoder.last_result,
            tuple(sorted(self.decoder.result_counts.items())), self.observations)

  def update(self, time_ns, frames, *, processed_ns=None):
    if processed_ns is not None:
      self.last_event_ns, self.last_processed_ns = time_ns, processed_ns
      self.max_event_to_process_ns = max(self.max_event_to_process_ns, processed_ns-time_ns)
      self.receive_counts['chunks'] += 1
      self.receive_counts['radar_frames'] += len(frames)
      if not frames:
        self.receive_counts['no_radar_chunks'] += 1
    # An unrelated/invalid CAN Event is not a radar time watermark. Retain one
    # bounded assembly until relevant Event time advances, even after idle or
    # delivery delay. Display freshness is enforced independently below.
    if not frames:
      self.expire_display(processed_ns if processed_ns is not None else time_ns)
      return
    if time_ns < self.decoder.last_ns:
      self.receive_counts['reordered_chunks'] += 1
      return
    self.decoder.processed_ns = processed_ns
    try:
      self.expire(time_ns)
      self.decoder.update([(time_ns, frames)])
    finally:
      self.decoder.processed_ns = None
    scan = self.decoder.latest
    if scan is None:
      # A partial/corrupt scan is unknown, not an observed vacant slot. Keep
      # the last complete snapshot only until its independent receive deadline.
      return
    if scan is self.previous_scan:
      return

    previous = self.previous_scan
    consecutive = previous is not None and ((scan.counter - previous.counter) & 0xf) == 1
    if consecutive:
      period = scan.start_ns - previous.start_ns
      consecutive = 0 < period <= MAX_RECEIVE_GAP_NS
      if consecutive:
        self._periods.append(period)
    if not consecutive:
      self._periods.clear()
    receive_gap = min(MAX_RECEIVE_GAP_NS, MISSED_SCAN_PERIODS * max(self._periods)) if self._periods else MAX_RECEIVE_GAP_NS
    self.received_ns = time_ns
    self.deadline_ns = time_ns + receive_gap
    self._tracking_deadline_ns = self.deadline_ns
    targets = {}
    receipts = {}
    states = []
    all_targets = {}
    lifecycles = []
    publication_u8 = self.decoder.layout.publication_counter(scan.raw)
    self.publication = self.decoder.last_result
    for slot, address in enumerate(self.decoder.slot_member2):
      estimate = self.decoder.slot_estimate(slot)
      receipts[slot] = self.decoder.slot_receipt(slot)
      metadata = self.decoder.slot_metadata(slot)
      old = self._previous_metadata[slot]
      boundary = None
      if metadata.index_raw == slot + 1:
        if old is None:
          boundary = 'FIRST_OBSERVATION'
        elif not consecutive:
          boundary = 'PUBLICATION_CONTINUITY_LOST'
        elif old.index_raw != slot + 1:
          boundary = 'OCCUPIED_AFTER_EMPTY_OR_UNKNOWN'
        elif old.classification_raw != metadata.classification_raw:
          boundary = 'CLASSIFICATION_CHANGED'
        elif metadata.reinitialized and not old.reinitialized:
          boundary = 'REINITIALIZATION_OBSERVED'
        if boundary is not None:
          self._generations[slot] += 1
      lifecycles.append(SlotLifecycle(slot, self._generations[slot], boundary, metadata.index_raw,
                                      metadata.classification_raw, metadata.reinitialized, consecutive, publication_u8))
      self._previous_metadata[slot] = metadata
      signal = self.decoder.layout.messages[address].sigs['LATERAL_EST_M']
      lateral = estimate.lateral_raw * signal.factor + signal.offset
      receipt = receipts[slot]
      member_deadline = (min(receipt.member2_ns, receipt.member3_ns) + MAX_RECEIVE_GAP_NS
                         if receipt is not None else estimate.mono_time_ns)
      target = Target(estimate.mono_time_ns, estimate.range_est_m, lateral, estimate.relative_speed_est_mps,
                      slot=slot, stable=False, valid_until_ns=min(self.deadline_ns, member_deadline))
      all_targets[slot] = target
      if metadata.index_raw == 0:
        states.append(('observed-empty', 'ZERO_SLOT_INDEX'))
        continue
      if metadata.index_raw != slot + 1:
        states.append(('invalid', 'SLOT_INDEX_MISMATCH'))
        continue
      if receipt is None:
        states.append(('incomplete', 'MISSING_MEMBER_RECEIPT'))
        continue
      if min(receipt.member2_ns, receipt.member3_ns) < scan.start_ns or max(receipt.member2_ns, receipt.member3_ns) > time_ns:
        states.append(('invalid', 'MEMBER_RECEIPT_OUTSIDE_PUBLICATION'))
        continue
      classification, restarted = metadata.classification_raw, metadata.reinitialized
      if not all(math.isfinite(v) for v in (target.distance, target.speed, target.lateral)) or target.distance <= 0:
        states.append(('invalid', 'INVALID_RADAR_POSITION'))
        continue
      states.append(('incomplete', 'REINITIALIZED') if restarted else ('occupied', None))
      targets[slot] = (target._replace(stable=True), None if restarted else classification)

    observations, continuity = [], []
    for slot, (target, classification) in targets.items():
      stable = False
      previous_slot = self.previous_targets.get(slot)
      old_ns = delta_ns = range_delta = prediction = lateral_delta = None
      reason = ('REINITIALIZED' if classification is None else 'PUBLICATION_CONTINUITY_LOST' if not consecutive else
                'NO_PREVIOUS_OCCUPIED_OBSERVATION' if previous_slot is None else
                'PREVIOUS_REINITIALIZATION' if previous_slot[1] is None else 'CLASSIFICATION_CHANGED')
      if previous_slot is not None:
        old = previous_slot[0]
        dt = (target.time_ns - old.time_ns) / 1e9
        old_ns, delta_ns = old.time_ns, target.time_ns-old.time_ns
        range_delta, prediction = target.distance-old.distance, old.speed*dt
        lateral_delta = target.lateral-old.lateral
      if consecutive and classification is not None and previous_slot is not None and previous_slot[1] == classification:
        stable = (0 < dt <= MAX_RECEIVE_GAP_NS / 1e9 and abs(target.distance - old.distance) <= 2. + dt * abs(old.speed)
                  and abs(target.lateral - old.lateral) <= 1.25)
        reason = ('NONINCREASING_MEMBER_TIME' if dt <= 0 else 'MEMBER_GAP' if dt > MAX_RECEIVE_GAP_NS / 1e9 else
                  'RANGE_DISCONTINUITY' if abs(range_delta) > 2. + dt * abs(old.speed) else
                  'LATERAL_DISCONTINUITY' if abs(lateral_delta) > 1.25 else 'CONTINUOUS_OBSERVATIONS')
        # Reuse the existing stability limits. A discontinuity is a new observed
        # history even without an explicit init pattern, never a vehicle ID.
        if not stable and lifecycles[slot].boundary_reason is None:
          self._generations[slot] += 1
          lifecycles[slot] = lifecycles[slot]._replace(generation=self._generations[slot], boundary_reason='KINEMATIC_DISCONTINUITY')
          self.receive_counts['kinematic_boundaries'] += 1
      life = lifecycles[slot]
      continuity.append((slot, target.time_ns, life.generation, life.boundary_reason, reason,
                         old_ns, delta_ns, range_delta, prediction, lateral_delta, stable))
      # Unstable occupied slots may block a pairing while they gather a new history.
      observations.append(target._replace(stable=stable))
    self.previous_scan = scan
    self.previous_targets = targets
    self.targets = tuple(observations)
    self.receipts = receipts
    self.slot_states = tuple(states)
    all_targets.update((target.slot, target) for target in observations)
    self.observations = tuple(SlotObservation(slot, state, reason, all_targets.get(slot), receipts.get(slot))
                              for slot, (state, reason) in enumerate(states))
    self.lifecycles = tuple(lifecycles)
    self.continuity = tuple(continuity)
