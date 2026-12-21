"""Bounded display continuity. Never retain old coordinates or receive lifetimes."""

from opendbc.car.landrover.radar_dbc import RADAR_SLOT_COUNT
from openpilot.selfdrive.ui.landrover.distance_comparison import forward_distance

REVISION = 2  # Legacy receive-proof version; independent of display styling.
UNCONFIRMED_DISPLAY_REVISION = 4
GENERAL_REORDER_MARGIN_M = 2.


def accepted_lifecycle(snapshot, target):
  if (snapshot is None or target is None or type(target.slot) is not int or
      not 0 <= target.slot < RADAR_SLOT_COUNT or len(snapshot) <= 7):
    return None
  rows = snapshot[7]
  if 0 <= target.slot < len(rows) and rows[target.slot].slot == target.slot:
    return rows[target.slot]
  return next((row for row in rows if row.slot == target.slot), None)


def observation_key(snapshot, target):
  if snapshot is None or target is None or target.slot is None or len(snapshot) <= 9 or snapshot[9] is None:
    return None
  lifecycle = accepted_lifecycle(snapshot, target)
  if lifecycle is None or lifecycle.reinitialized or lifecycle.index_raw != target.slot+1:
    return None
  return (snapshot[9], target.slot, lifecycle.generation)


def unconfirmed_current_slot(snapshot, motion, now_ns, recent_key, initial_key=None):
  """Current normal receive evidence for an ordinary display, never a selection.

  Keep uncertainty visible with a distinct role. A different current winner,
  receive conflict, stale input or a new lifecycle cannot inherit this style.
  """
  from openpilot.selfdrive.ui.landrover.radar_motion import MOTION_AGE_NS
  from openpilot.selfdrive.ui.onroad.defender_radar import target_is_current

  if snapshot is None or len(snapshot) <= 10:
    return None
  proof, publication = snapshot[10], snapshot[3]
  validation = proof.get('selection_validation') or {}
  reason = validation.get('reason')
  if (proof.get('source') != 'normal_accepted_observations_current_path' or proof.get('revision') != 5
      or reason not in ('UNCERTAINTY_OVERLAP_AMBIGUITY', 'ORDER_INTERVAL_AMBIGUITY',
                        'NO_MOTION_CORRIDOR_CANDIDATE', 'STOPPED_WITHOUT_RECENT_HEADING', 'CURRENT_CANDIDATE_CONFLICT')
      or publication is None or publication.state != 'complete' or publication.closed_ns > now_ns
      or proof.get('normal_display_publication') != (publication.start_ns, publication.counter, publication.closed_ns)
      or proof.get('normal_display_epoch') != snapshot[9]
      or motion.reason not in (None, 'STOPPED_WITHOUT_RECENT_HEADING')
      or not 0 <= now_ns-motion.time_ns <= MOTION_AGE_NS or not 0 <= now_ns-motion.car_ns <= MOTION_AGE_NS):
    return None
  valid = tuple(target for target in snapshot[0] if target.stable and target_is_current(target, now_ns)
    and forward_distance(target.distance) is not None
    and target.slot in proof.get('normal_display_slots', ()) and snapshot[2][target.slot] == ('occupied', None)
    and (life := accepted_lifecycle(snapshot, target)) is not None and life.consecutive_publication
    and life.boundary_reason is None and not life.reinitialized)
  if reason == 'CURRENT_CANDIDATE_CONFLICT':
    checked = validation.get('validated_ns')
    if (type(checked) is not int or not publication.closed_ns <= checked <= now_ns
        or now_ns-checked > MOTION_AGE_NS or motion.reason is not None
        or validation.get('motion_ns') != motion.time_ns or validation.get('car_ns') != motion.car_ns):
      return None
    # Display a current nominal hypothesis with exact receive provenance, not
    # the old winner or a new accepted selection manufactured by motion polls.
    for slot, key, member2, member3, count in validation.get('motion_display_evidence', ())[:2]:
      target = next((t for t in valid if t.slot == slot), None)
      receipt = snapshot[1].get(slot)
      if (target is not None and receipt is not None and key == observation_key(snapshot, target)
          and type(count) is int and count == 2 and member2 == receipt.member2_ns == target.time_ns
          and member3 == receipt.member3_ns and receipt.closed_ns == publication.closed_ns
          and publication.start_ns <= min(member2, member3) <= max(member2, member3) <= publication.completed_ns):
        return target
    return None
  # A previous highlighted slot may remain an ordinary current observation.
  # A never-highlighted slot instead needs current nominal-path membership
  # attested by the receiver at a real acceptance and rechecked on motion polls.
  if recent_key is not None:
    for target in valid:
      if observation_key(snapshot, target) == recent_key:
        return target
  initial = proof.get('unconfirmed_candidate_slots', ())
  preferred = next((t.slot for t in valid if t.slot in initial and observation_key(snapshot, t) == initial_key), None)
  for slot in dict.fromkeys((preferred, *initial)):
    if slot in initial and (target := next((t for t in valid if t.slot == slot), None)) is not None:
      return target
  return None


class DisplayMemory:
  def __init__(self):
    self.positions = {}
    self.body_sides = {}
    self.proxy_sides = {}
    self.members = ()
    self.recent_emphasis = None
    self.recent_unconfirmed = None
    self.reasons = {}

  def clear(self):
    self.positions.clear()
    self.body_sides.clear()
    self.proxy_sides.clear()
    self.members = ()
    self.recent_emphasis = None
    self.recent_unconfirmed = None
    self.reasons = {}

  def prune(self, snapshot, targets):
    live = {key for target in targets if (key := observation_key(snapshot, target)) is not None}
    self.positions = {k: v for k, v in self.positions.items() if k in live}
    self.body_sides = {k: v for k, v in self.body_sides.items() if k in live}
    self.proxy_sides = {k: v for k, v in self.proxy_sides.items() if k in live}
    self.members = tuple(k for k in self.members if k in live)
    if self.recent_unconfirmed not in live:
      self.recent_unconfirmed = None
    if self.recent_emphasis not in live:
      self.recent_emphasis = None

  def order(self, snapshot, targets, limit, waiting=None):
    available = sorted(targets, key=lambda t: (t.distance, t.slot))
    by_key = {key: t for t in available if (key := observation_key(snapshot, t)) is not None}
    waiting_key = observation_key(snapshot, waiting)
    preferred = tuple(k for k in (waiting_key, self.recent_emphasis) if k in by_key)
    chosen = [by_key[k] for k in dict.fromkeys((*preferred, *self.members)) if k in by_key][:limit]
    reasons = {t.slot: 'RETAINED_VALID_MEMBERSHIP' for t in chosen}
    for target in available:
      if target in chosen:
        continue
      if len(chosen) < limit:
        chosen.append(target)
        reasons[target.slot] = 'AVAILABLE_PLACE'
      else:
        replaceable = [t for t in chosen if observation_key(snapshot, t) not in preferred]
        if not replaceable:
          continue
        farthest = max(replaceable, key=lambda t: t.distance)
        if target.distance+GENERAL_REORDER_MARGIN_M < farthest.distance:
          chosen[chosen.index(farthest)] = target
          reasons[farthest.slot] = 'REPLACED_BY_CLEARLY_NEARER_SLOT'
          reasons[target.slot] = 'CLEAR_DISTANCE_ADVANTAGE'
    for key in preferred:
      reasons[by_key[key].slot] = ('CURRENT_SELECTED_WAITING_NORMAL_CONFIRMATION' if key == waiting_key
                                  else 'CURRENT_RECENT_EMPHASIS')
    self.reasons = reasons
    # Unprojectable members do not consume a place: remaining slots can fill it.
    return (*chosen, *(t for t in available if t not in chosen))

  def remember(self, snapshot, targets):
    self.members = tuple(key for t in targets if (key := observation_key(snapshot, t)) is not None)[:5]

  def preferred(self, snapshot, target):
    key = observation_key(snapshot, target)
    return self.positions.get(key) if key is not None else None

  def placed(self, snapshot, target, index):
    key = observation_key(snapshot, target)
    if key is not None:
      if key not in self.positions:
        self.positions = {k: v for k, v in self.positions.items() if k[1] != target.slot}
      self.positions[key] = index


class EmphasisTracker:
  """Qualify distinct accepted scans. A lost qualification is released immediately."""
  def __init__(self, required_scans=2):
    if required_scans not in (2, 3):
      raise ValueError('Only reviewed scan counts are supported')
    self.required_scans = required_scans
    self.history = ()
    self.sequence_number = self.evictions = 0
    self.signature = None
    self.clear()

  def clear(self, reason='NO_CANDIDATE'):
    self.key = self.publication = self.sequence = None
    self.count = 0
    self.first_ns = None
    self.first_closed_ns = None
    self.confirmed_ns = None
    self.highlighted = None
    self.report = {'state': 'released', 'reason': reason, 'required_scans': self.required_scans,
                   'count': 0, 'highlighted_slot': None, 'candidate_slot': None}

  def update(self, target, snapshot, now_ns, gate=None, *, evidence=None):
    from openpilot.selfdrive.ui.onroad.defender_radar import target_is_current, MAX_RECEIVE_GAP_NS
    previous_highlight = self.highlighted
    key = observation_key(snapshot, target)
    publication = snapshot[3] if snapshot is not None else None
    lifecycle = accepted_lifecycle(snapshot, target)
    reason = gate
    if reason is None:
      if target is None:
        reason = 'NO_CANDIDATE'
      elif not target_is_current(target, now_ns):
        reason = 'EXPIRED_OR_FUTURE'
      elif key is None:
        reason = 'UNKNOWN_SOURCE_OR_GENERATION'
      elif snapshot[2][target.slot][0] != 'occupied' or snapshot[2][target.slot][1] not in (None, 'RANGE_FILTER'):
        reason = snapshot[2][target.slot][1] or 'SLOT_NOT_OCCUPIED'
      elif (publication is None or publication.state != 'complete' or not lifecycle.consecutive_publication or
            publication.closed_ns is None or publication.closed_ns > now_ns):
        reason = 'NOT_CONSECUTIVE_NORMAL_ACCEPTANCE'
    if reason is not None:
      self.clear(reason)
      self.report.update(evaluated_ns=now_ns, released_key=previous_highlight, candidate_slot=target.slot if target else None)
      self._record(now_ns)
      return None
    current = (publication.start_ns, publication.counter, publication.closed_ns)
    same = key == self.key and current == self.publication
    observation_event = 'REPEATED_PUBLICATION'
    normal_support = False
    if evidence is not None:
      # Selection details are recorded separately; do not multiply their IPC/
      # JSON size by embedding the full accepted decision in every transition.
      evidence = {k: v for k, v in evidence.items() if k not in ('selection_decision', 'selection_validation', 'selection_audit', 'alternatives')} if isinstance(evidence, dict) else evidence
      normal_support = (isinstance(evidence, dict) and evidence.get('revision') == 5 and
                        evidence.get('source') == 'normal_accepted_observations_current_path' and
                        evidence.get('qualification_basis') == 'consecutive_accepted_normal_observations' and
                        evidence.get('current_path_eligible') is True)
      timing = ({'first_eligible_ns': evidence.get('first_observed_ns'),
                 'first_eligible_closed_ns': evidence.get('first_observed_closed_ns'),
                 'first_emphasized_ns': evidence.get('observation_confirmed_ns')} if normal_support else evidence)
      # A coalesced UI snapshot is not a missing CAN scan. Only the independent
      # ordered receiver may attest qualification across unobserved UI frames.
      matches = (isinstance(evidence, dict) and
                 ((evidence.get('revision') == REVISION and evidence.get('source') == 'normal_accepted_receiver_scans') or
                  (evidence.get('revision') == 3 and evidence.get('source') == 'normal_accepted_ranked_candidates' and
                   evidence.get('qualification_basis') == 'consecutive_accepted_candidate_membership') or
                  (evidence.get('revision') == 4 and evidence.get('source') == 'normal_accepted_eligible_observations' and
                   evidence.get('qualification_basis') == 'consecutive_accepted_eligible_observations') or normal_support) and
                 evidence.get('key') == key and evidence.get('publication') == current and
                 evidence.get('candidate_slot') == target.slot and type(evidence.get('count')) is int and
                 1 <= evidence['count'] <= self.required_scans and
                 type(timing.get('first_eligible_ns')) is int and 0 < timing['first_eligible_ns'] <= now_ns and
                 (evidence['count'] < self.required_scans or
                  (type(timing.get('first_emphasized_ns')) is int and
                   timing['first_eligible_ns'] <= timing['first_emphasized_ns'] <= now_ns)))
      if not matches:
        self.clear('ACCEPTED_CANDIDATE_MISMATCH')
        self.report.update(evaluated_ns=now_ns, candidate_slot=target.slot,
                           evidence_source='normal_accepted_receiver_scans', accepted_evidence=evidence)
        self._record(now_ns)
        return None
      self.key, self.publication, self.sequence = key, current, lifecycle.publication_counter_u8
      self.count = evidence['count']
      self.first_ns = timing['first_eligible_ns']
      self.first_closed_ns = timing.get('first_eligible_closed_ns')
      self.confirmed_ns = timing.get('first_emphasized_ns') if self.count >= self.required_scans else None
      observation_event = evidence.get('observation_event')
    elif not same:
      consecutive = (key == self.key and self.publication is not None and
                     0 < publication.start_ns-self.publication[0] <= MAX_RECEIVE_GAP_NS and
                     ((publication.counter-self.publication[1]) & 15) == 1 and
                     ((lifecycle.publication_counter_u8-self.sequence) & 255) == 1)
      if consecutive:
        self.count += 1
        observation_event = 'CONSECUTIVE_ACCEPTED_OBSERVATION'
      else:
        observation_event = ('FIRST_ELIGIBLE_OBSERVATION' if self.key is None else
                             'SOURCE_EPOCH_CHANGED' if key[0] != self.key[0] else
                             'OBSERVATION_KEY_CHANGED' if key != self.key else
                             'PUBLICATION_TIME_DISCONTINUITY' if not 0 < publication.start_ns-self.publication[0] <= MAX_RECEIVE_GAP_NS else
                             'PUBLICATION_COUNTER_DISCONTINUITY' if ((publication.counter-self.publication[1]) & 15) != 1 else
                             'SLOT_COUNTER_DISCONTINUITY')
        self.count, self.first_ns, self.first_closed_ns = 1, now_ns, publication.closed_ns
        self.confirmed_ns = None
      self.key, self.publication, self.sequence = key, current, lifecycle.publication_counter_u8
    self.count = min(self.count, self.required_scans)
    ready = self.count >= self.required_scans
    self.highlighted = key if ready else None
    if ready and self.confirmed_ns is None:
      self.confirmed_ns = now_ns
    self.report = {'state': 'emphasized' if ready else 'waiting', 'reason': 'CONSECUTIVE_ACCEPTED_SCANS' if ready else 'WAITING_CONSECUTIVE_SCANS',
                   'evaluated_ns': now_ns, 'required_scans': self.required_scans, 'count': self.count,
                   'key': key, 'candidate_target': target._asdict(), 'candidate_slot': target.slot, 'highlighted_slot': target.slot if ready else None,
                   'publication': current, 'publication_counter_u8': self.sequence,
                   'first_eligible_ns': self.first_ns, 'first_eligible_closed_ns': self.first_closed_ns,
                   'confirmation_delay_ns': self.confirmed_ns-self.first_ns if ready else None,
                   'first_emphasized_ns': self.confirmed_ns,
                   'released_key': previous_highlight if previous_highlight != self.highlighted else None,
                   'observation_event': observation_event,
                   'counted_new_publication': not same,
                   'semantics': 'distinct normal accepted scans; not repeated draws or physical target identity'}
    if evidence is not None:
      self.report.update(evidence_source=evidence.get('source'), accepted_evidence=evidence,
                         eligibility_restart=evidence.get('eligibility_restart'),
                         qualification_basis=evidence.get('qualification_basis', 'consecutive_accepted_single_candidate'),
                         counted_new_publication=False)
    if normal_support:
      # These receive timestamps must not masquerade as first path eligibility
      # or actual highlight/draw times in the existing JSON fields.
      self.report.update(first_observed_ns=self.first_ns, first_observed_closed_ns=self.first_closed_ns,
                         observation_confirmed_ns=self.confirmed_ns,
                         observation_confirmation_delay_ns=self.report['confirmation_delay_ns'],
                         observation_restart=evidence.get('observation_restart'),
                         first_eligible_ns=None, first_eligible_closed_ns=None,
                         first_emphasized_ns=None, confirmation_delay_ns=None, eligibility_restart=None,
                         qualification_time_basis='normal_receive_support_current_path_checked_separately')
    self._record(now_ns)
    return target if ready else None

  def _record(self, now_ns):
    signature = (self.report['state'], self.report['reason'], self.key,
                 self.report['candidate_slot'], self.report['highlighted_slot'])
    if signature != self.signature:
      self.sequence_number += 1
      self.evictions += int(len(self.history) == 16)
      self.history = (*self.history, (self.sequence_number, now_ns, *signature, self.count))[-16:]
      self.signature = signature
    self.report.update(transition_sequence=self.sequence_number, history=self.history, history_evictions=self.evictions,
                       history_columns=('sequence', 'ns', 'state', 'reason', 'observation_key', 'candidate_slot', 'highlighted_slot', 'count'))


def accepted_candidate(snapshot, motion, now_ns, *, decision):
  """Resolve only the receiver-owned current choice; never carry old coordinates."""
  from openpilot.selfdrive.ui.landrover.radar_motion import MOTION_AGE_NS
  from openpilot.selfdrive.ui.onroad.defender_radar import target_is_current
  proof = snapshot[10]
  accepted = proof.get('selection_decision') or {}
  validation = proof.get('selection_validation') or {}
  decision.update(accepted, selection_authority='accepted_publication_receiver',
                  accepted_decision_ns=accepted.get('decision_ns'), accepted_selected_slot=accepted.get('selected_slot'),
                  accepted_selection_reason=accepted.get('selection_reason'), decision_ns=now_ns, draw_validation_ns=now_ns,
                  receiver_validation=validation)
  reason = validation.get('reason')
  if not accepted:
    reason = 'NO_ACCEPTED_SELECTION'
  if validation.get('current_selection_status') == 'trial':
    decision['selection_status'] = 'trial'
  target = next((t for t in snapshot[0] if t.slot == accepted.get('selected_slot')), None)
  publication = snapshot[3]
  current = (publication.start_ns, publication.counter, publication.closed_ns) if publication is not None else None
  if reason is None:
    if (proof.get('source') not in ('normal_accepted_receiver_scans', 'normal_accepted_ranked_candidates',
                                  'normal_accepted_eligible_observations', 'normal_accepted_observations_current_path') or proof.get('publication') != current
        or proof.get('key') != observation_key(snapshot, target)):
      reason = 'ACCEPTED_SELECTION_IDENTITY_MISMATCH'
    elif (proof.get('source') == 'normal_accepted_observations_current_path' and
          (proof.get('revision') != 5 or proof.get('current_path_eligible') is not True)):
      reason = 'ACCEPTED_PATH_EVIDENCE_INVALID'
    elif target is None or not target_is_current(target, now_ns):
      reason = 'EXPIRED_OR_FUTURE'
    elif (type(validation.get('validated_ns')) is not int or
          not 0 <= now_ns-validation['validated_ns'] <= MOTION_AGE_NS or
          not 0 <= now_ns-motion.time_ns <= MOTION_AGE_NS or not 0 <= now_ns-motion.car_ns <= MOTION_AGE_NS):
      reason = 'STALE_SELECTION_VALIDATION'
    elif motion.reason not in (None, 'STOPPED_WITHOUT_RECENT_HEADING'):
      reason = motion.reason
    elif validation.get('selected_slot') != target.slot:
      reason = 'CURRENT_SELECTION_REVOKED'
  decision['current_selection_veto'] = reason
  if reason is not None:
    decision.update(selected_slot=None, selection_reason=reason, selection_status='unconfirmed')
    return None
  return target


def accepted_alternatives(snapshot, motion, now_ns):
  """Only current members of the receiver's accepted pair, never a UI rerank."""
  if snapshot is None or len(snapshot) <= 10:
    return ()
  outer = snapshot[10]
  if outer.get('selection_revision') != 2 or outer.get('selection_validation', {}).get('reason') is not None:
    return ()
  valid = outer.get('selection_validation', {}).get('valid_slots', ())
  result = []
  for proof in outer.get('alternatives', ())[:1]:
    slot = proof.get('candidate_slot')
    if slot not in valid:
      continue
    alternate = {**outer, **proof,
      'selection_decision': {**outer['selection_decision'], 'selected_slot': slot},
      'selection_validation': {**outer['selection_validation'], 'selected_slot': slot}}
    view = (*snapshot[:10], alternate)
    target = accepted_candidate(view, motion, now_ns, decision={})
    if target is not None and snapshot[2][slot] == ('occupied', None):
      result.append((target, proof))
  return tuple(result)
