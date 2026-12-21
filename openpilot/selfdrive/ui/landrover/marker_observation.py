"""Reuse two actual accepted observations; never synthesize a receive event."""
from openpilot.selfdrive.ui.landrover.marker_stability import accepted_lifecycle, observation_key
from openpilot.selfdrive.ui.onroad.defender_radar import MAX_RECEIVE_GAP_NS, target_is_current


class NormalPairEvidence:
  def __init__(self):
    self.clear()

  def clear(self):
    self.snapshot = None
    self.observed_ns = 0
    self.slots = frozenset()
    self.points = {}
    self.keys = {}

  def restrict(self, snapshot):
    if self.snapshot is None or snapshot[9] != self.snapshot[9]:
      self.clear()
      return
    live = {t.slot: t for t in snapshot[0] if snapshot[2][t.slot] == ('occupied', None)}
    self.slots = frozenset(slot for slot in self.slots if slot in live and
      observation_key(snapshot, live[slot]) == self.keys[slot])

  def seed(self, tracker, target, snapshot, now_ns):
    old = self.snapshot
    if old is None or target.slot not in self.slots or tracker.count:
      return None
    before = self.points.get(target.slot)
    a, b = accepted_lifecycle(old, before), accepted_lifecycle(snapshot, target)
    pub, previous = snapshot[3], old[3]
    continuity = next((r for r in snapshot[8].get('continuity', ()) if r[0] == target.slot), None)
    def received(view, point):
      receipt, publication = view[1].get(target.slot), view[3]
      return (receipt is not None and publication is not None and point is not None
        and receipt.member2_ns == point.time_ns and receipt.closed_ns == publication.closed_ns
        and publication.start_ns <= min(receipt.member2_ns, receipt.member3_ns)
        <= max(receipt.member2_ns, receipt.member3_ns) <= publication.completed_ns)
    if (before is None or a is None or b is None or pub is None or previous is None
        or pub.state != 'complete' or previous.state != 'complete' or not target.stable
        or not b.consecutive_publication or b.reinitialized or b.boundary_reason is not None
        or a.reinitialized or a.classification_raw != b.classification_raw
        or not received(old, before) or not received(snapshot, target)
        or observation_key(old, before) != observation_key(snapshot, target)
        or not target_is_current(before, now_ns) or not target_is_current(target, now_ns)
        or not 0 < pub.start_ns-previous.start_ns <= MAX_RECEIVE_GAP_NS
        or ((pub.counter-previous.counter) & 15) != 1
        or continuity is None or continuity[1] != target.time_ns or continuity[2] != b.generation
        or continuity[3] is not None or continuity[4] != 'CONTINUOUS_OBSERVATIONS'
        or continuity[5] != before.time_ns or continuity[-1] is not True):
      return None
    # The older point may be the first normal occupied observation, before
    # native continuity becomes stable. Current native continuity must prove
    # this exact pair. A first publication without a predecessor is not seeded.
    tracker.update(before, old, self.observed_ns)
    if tracker.count != 1 or tracker.key != observation_key(snapshot, target):
      tracker.clear('PAIR_EVIDENCE_NOT_REUSABLE')
      return None
    return (previous.start_ns, previous.counter, previous.closed_ns, before.time_ns)

  def observe(self, snapshot, now_ns, motion_current):
    if not motion_current or snapshot[3] is None or snapshot[3].state != 'complete':
      self.clear()
      return
    self.snapshot, self.observed_ns = snapshot, now_ns
    self.points = {t.slot: t for t in snapshot[0] if snapshot[2][t.slot] == ('occupied', None)
      and observation_key(snapshot, t) is not None and target_is_current(t, now_ns)}
    self.keys = {slot: observation_key(snapshot, t) for slot,t in self.points.items()}
    self.slots = frozenset(self.points)
