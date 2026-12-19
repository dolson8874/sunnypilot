"""Bounded display continuity. Never retain old coordinates or receive lifetimes."""

from opendbc.car.landrover.radar_dbc import RADAR_SLOT_COUNT

REVISION = 2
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


class DisplayMemory:
  def __init__(self):
    self.positions = {}
    self.members = ()
    self.reasons = {}

  def clear(self):
    self.positions.clear()
    self.members = ()
    self.reasons = {}

  def prune(self, snapshot, targets):
    live = {key for target in targets if (key := observation_key(snapshot, target)) is not None}
    self.positions = {k: v for k, v in self.positions.items() if k in live}
    self.members = tuple(k for k in self.members if k in live)

  def order(self, snapshot, targets, limit):
    available = sorted(targets, key=lambda t: (t.distance, t.slot))
    by_key = {key: t for t in available if (key := observation_key(snapshot, t)) is not None}
    chosen = [by_key[k] for k in self.members if k in by_key][:limit]
    reasons = {t.slot: 'RETAINED_VALID_MEMBERSHIP' for t in chosen}
    for target in available:
      if target in chosen:
        continue
      if len(chosen) < limit:
        chosen.append(target)
        reasons[target.slot] = 'AVAILABLE_PLACE'
      else:
        farthest = max(chosen, key=lambda t: t.distance)
        if target.distance+GENERAL_REORDER_MARGIN_M < farthest.distance:
          chosen[chosen.index(farthest)] = target
          reasons[farthest.slot] = 'REPLACED_BY_CLEARLY_NEARER_SLOT'
          reasons[target.slot] = 'CLEAR_DISTANCE_ADVANTAGE'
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
    if evidence is not None:
      # A coalesced UI snapshot is not a missing CAN scan. Only the independent
      # ordered receiver may attest qualification across unobserved UI frames.
      matches = (isinstance(evidence, dict) and evidence.get('revision') == REVISION and evidence.get('source') == 'normal_accepted_receiver_scans' and
                 evidence.get('key') == key and evidence.get('publication') == current and
                 evidence.get('candidate_slot') == target.slot and type(evidence.get('count')) is int and
                 1 <= evidence['count'] <= self.required_scans and
                 type(evidence.get('first_eligible_ns')) is int and 0 < evidence['first_eligible_ns'] <= now_ns and
                 (evidence['count'] < self.required_scans or
                  (type(evidence.get('first_emphasized_ns')) is int and
                   evidence['first_eligible_ns'] <= evidence['first_emphasized_ns'] <= now_ns)))
      if not matches:
        self.clear('ACCEPTED_CANDIDATE_MISMATCH')
        self.report.update(evaluated_ns=now_ns, candidate_slot=target.slot,
                           evidence_source='normal_accepted_receiver_scans', accepted_evidence=evidence)
        self._record(now_ns)
        return None
      self.key, self.publication, self.sequence = key, current, lifecycle.publication_counter_u8
      self.count = evidence['count']
      self.first_ns = evidence['first_eligible_ns']
      self.first_closed_ns = evidence.get('first_eligible_closed_ns')
      self.confirmed_ns = evidence.get('first_emphasized_ns') if self.count >= self.required_scans else None
    elif not same:
      consecutive = (key == self.key and self.publication is not None and
                     0 < publication.start_ns-self.publication[0] <= MAX_RECEIVE_GAP_NS and
                     ((publication.counter-self.publication[1]) & 15) == 1 and
                     ((lifecycle.publication_counter_u8-self.sequence) & 255) == 1)
      if consecutive:
        self.count += 1
      else:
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
                   'counted_new_publication': not same,
                   'semantics': 'distinct normal accepted scans; not repeated draws or physical target identity'}
    if evidence is not None:
      self.report.update(evidence_source='normal_accepted_receiver_scans', accepted_evidence=evidence,
                         counted_new_publication=False)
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
