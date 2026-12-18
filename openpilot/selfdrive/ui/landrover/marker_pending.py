"""Hide contradicted old display observations, never publish an unclosed scan.

The native decoder still owns acceptance, CRC, sequence and boundary checks.
A complete pending scan can only revoke old display evidence. It cannot become
an occupied observation or a lead until normal next-header acceptance.
"""
from collections import Counter
import math

from openpilot.selfdrive.ui.onroad.defender_radar import MAX_RECEIVE_GAP_NS, SlotObservation

REVISION = 1
REASON = 'PENDING_HISTORY_CHANGE'
COLUMNS = ('slot', 'reason', 'old_member2_ns', 'new_member2_ns', 'new_member3_ns',
           'old_range_m', 'pending_range_m', 'old_lateral_m', 'pending_lateral_m')


class PendingDisplay:
  def __init__(self):
    self.decoder = None
    self.publication = None
    self.checked = None
    self.retired = {}
    self.state = 'NO_PENDING_SCAN'
    self.details = None
    self.counts = Counter()
    self.checked_state, self.checked_details = None, {}
    self.view_targets = self.view_observations = None
    self.view_active = None
    self.view = None

  def _checked(self, state, **details):
    self.state = self.checked_state = state
    self.checked_details = details
    self.details.update(details)

  def _observe(self, scans, now_ns):
    if scans is not self.decoder:
      self.decoder = scans
      self.publication = self.checked = None
      self.retired = {}
    if scans.publication != self.publication:
      self.publication = scans.publication
      self.retired = {}
      self.checked = None
    pending = scans.decoder.current
    if pending is None:
      self.state, self.details = 'NO_PENDING_SCAN', None
      return
    self.details = {'start_ns': pending.start_ns, 'completed_ns': pending.completed_ns or None,
                    'closed_ns': pending.closed_ns, 'seen_members': len(pending.seen)}
    key = (pending.start_ns, pending.counter, pending.completed_ns, pending.corrupt)
    if pending.corrupt:
      self.state = 'CORRUPT_PENDING_SCAN'
      return
    if not pending.completed_ns or len(pending.raw) != len(scans.decoder.layout.messages):
      self.state = 'INCOMPLETE_PENDING_SCAN'
      return
    if not 0 <= now_ns-pending.completed_ns <= MAX_RECEIVE_GAP_NS:
      self.state = 'PENDING_TIME_INVALID'
      return
    # Do not repeat the 40-slot integrity check for an unchanged complete scan.
    if key == self.checked:
      self.state = self.checked_state
      self.details.update(self.checked_details)
      return
    self.checked = key
    self.counts['complete_checks'] += 1
    previous = scans.previous_scan
    if (previous is None or self.publication is None or previous.closed_ns != pending.start_ns or
        ((pending.counter-previous.counter) & 15) != 1):
      self._checked('NO_CONSECUTIVE_ACCEPTED_BASELINE')
      return
    layout = scans.decoder.layout
    issue = layout.integrity_error(pending.raw)
    if issue is not None:
      self._checked('PENDING_INTEGRITY_ERROR', integrity_error=issue)
      self.counts['integrity_errors'] += 1
      return
    sequence = layout.publication_counter(pending.raw)
    if ((sequence-layout.publication_counter(previous.raw)) & 255) != 1:
      self._checked('PENDING_PUBLICATION_SEQUENCE', publication_counter_u8=sequence)
      self.counts['sequence_errors'] += 1
      return
    self._checked('VERIFIED_MEMBERS_AWAITING_BOUNDARY', publication_counter_u8=sequence)
    for old in scans.targets:
      slot = old.slot
      m2 = layout.slots[slot][2]
      m3 = layout.slots[slot][3]
      stamp, data = pending.member2[m2]
      stamp3 = pending.member3_time_ns[m3]
      if not (old.time_ns < stamp and pending.start_ns <= min(stamp, stamp3) <= max(stamp, stamp3) <= pending.completed_ns):
        continue
      if now_ns-min(stamp, stamp3) > MAX_RECEIVE_GAP_NS:
        continue
      sigs = layout.messages[m2].sigs
      distance = sigs['RANGE_EST_M']
      lateral = sigs['LATERAL_EST_M']
      x = distance.get_raw_value(data)*distance.factor+distance.offset
      y = lateral.get_raw_value(data)*lateral.factor+lateral.offset
      if not all(math.isfinite(v) for v in (x, y, old.distance, old.lateral, old.speed)):
        continue
      metadata = layout.slot_metadata(pending.raw, slot)
      before = scans.lifecycles[slot] if scans.lifecycles else None
      dt = (stamp-old.time_ns)/1e9
      reason = None
      if metadata.index_raw != slot+1:
        reason = 'PENDING_SLOT_INDEX_CHANGED'
      elif metadata.reinitialized:
        reason = 'PENDING_REINITIALIZATION'
      elif before is not None and metadata.classification_raw != before.classification_raw:
        reason = 'PENDING_CLASSIFICATION_CHANGED'
      elif x <= 0:
        reason = 'PENDING_POSITION_INVALID'
      elif not 0 < dt <= MAX_RECEIVE_GAP_NS/1e9:
        reason = 'PENDING_MEMBER_GAP'
      elif abs(x-old.distance) > 2.+dt*abs(old.speed):
        reason = 'PENDING_RANGE_DISCONTINUITY'
      elif abs(y-old.lateral) > 1.25:
        reason = 'PENDING_LATERAL_DISCONTINUITY'
      if reason is not None and slot not in self.retired:
        self.retired[slot] = (slot, reason, old.time_ns, stamp, stamp3, old.distance, x, old.lateral, y)
        self.counts['retired_observations'] += 1

  def snapshot(self, scans, now_ns):
    self._observe(scans, now_ns)
    snap = scans.snapshot()
    active = frozenset(t.slot for t in snap[0] if t.slot in self.retired)
    if active:
      if self.view_targets is not snap[0] or self.view_observations is not snap[6] or self.view_active != active:
        self.view_targets, self.view_observations, self.view_active = snap[0], snap[6], active
        # Preserve old ranking/ambiguity inputs. The renderer rejects a retired
        # winner after selection; deleting it here could promote a farther one.
        self.view = (tuple(list(snap[0])),
                     tuple(('incomplete', REASON) if i in active else state for i, state in enumerate(snap[2])),
                     tuple(SlotObservation(o.slot, 'incomplete', REASON, None, o.receipt) if o.slot in active else o
                           for o in snap[6]))
      snap = (self.view[0], snap[1], self.view[1], *snap[3:6], self.view[2])
    timing = scans.timing()
    timing['pending_display'] = {'revision': REVISION, 'state': self.state, 'pending': dict(self.details) if self.details else None,
      'accepted_start_ns': self.publication.start_ns if self.publication else None,
      'retirement_columns': COLUMNS, 'retirements': tuple(self.retired.values()), 'active_slots': tuple(sorted(active)),
      'counts': dict(self.counts), 'semantics': 'suppressed old display evidence only; no pending target or vacancy is published'}
    # Retirement remains until a new accepted publication or decoder epoch. An
    # invalid closing header cannot revive a superseded stationary reference.
    return (*snap, scans.lifecycles, timing)


def reject_pending_selection(target, snapshot, decision, audit=None, stationary=None):
  """Reject a contradicted winner without reranking or promoting another slot."""
  if (target is None or snapshot is None or len(snapshot) <= 6 or target.slot is None or
      snapshot[2][target.slot] != ('incomplete', REASON)):
    return target
  evidence = {'reason': REASON, 'rejected_slot': target.slot, 'rejected_target': target._asdict(),
              'previous_selection_reason': decision.get('selection_reason'),
              'semantics': 'old observation blocked; pending members are not an accepted replacement'}
  decision.update(selected_slot=None, selection_reason=REASON, selection_status='unconfirmed', pending_display=evidence)
  if stationary is not None:
    stationary.clear(REASON)
  if 'stationary_tracking' in decision:
    decision['stationary_tracking'] = {**decision['stationary_tracking'], 'used': False, 'reason': REASON, 'key': None, 'stop_ns': None}
  if audit is not None:
    audit.update(selected_slot=None, selection_reason=REASON, selection_status='unconfirmed', pending_display=evidence)
    if 'stationary_tracking' in decision:
      audit['stationary_tracking'] = decision['stationary_tracking']
    for row in audit.get('candidates', ()):
      if row['slot'] == target.slot:
        row.update(selected=False, reason=REASON)
  return None
