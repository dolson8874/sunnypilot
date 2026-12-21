"""Two exact accepted scans, including a first normal occupied observation."""
import pytest

from openpilot.selfdrive.ui.landrover.marker_observation import NormalPairEvidence
from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker, observation_key
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import observation, NOW, PERIOD


def pair():
  before, old = observation(NOW, 6)
  before = before._replace(stable=False)
  old = (before,), *old[1:]
  current, new = observation(NOW+PERIOD, 7)
  row = (4, current.time_ns, 1, None, 'CONTINUOUS_OBSERVATIONS', before.time_ns,
         PERIOD, 0., 0., 0., True)
  new = (*new[:8], {'continuity': (row,)}, new[9])
  return before, old, current, new


def test_first_normal_point_and_current_native_pair_count_as_two_not_one_draw():
  before, old, current, new = pair()
  evidence = NormalPairEvidence()
  evidence.observe(old, NOW, True)
  tracker = EmphasisTracker()
  proof = evidence.seed(tracker, current, new, NOW+PERIOD)
  assert proof == (old[3].start_ns, old[3].counter, old[3].closed_ns, before.time_ns)
  assert tracker.count == 1 and not before.stable
  assert tracker.update(current, new, NOW+PERIOD) is current
  assert tracker.count == 2 and tracker.first_ns == NOW
  for _ in range(20):
    assert evidence.seed(tracker, current, new, NOW+PERIOD) is None
    tracker.update(current, new, NOW+PERIOD)
  assert tracker.count == 2 and tracker.key == observation_key(new, current)


@pytest.mark.parametrize('fault', ('epoch','generation','reinitialized','boundary','classification','old_reinitialized',
  'skip','partial','old_partial','expired','wrong_receipt','wrong_old_receipt','wrong_previous_member',
  'unstable','invalid_motion','pending_conflict','first_publication'))
def test_no_reuse_without_both_exact_normal_receipts(fault):
  before, old, current, new = pair()
  old, new = list(old), list(new)
  if fault == 'epoch': new[9] = (2, 1, 0)
  if fault in ('generation','reinitialized','boundary','classification'):
    changes = {'generation':2} if fault == 'generation' else {'reinitialized':True} if fault == 'reinitialized' else {'boundary_reason':'KINEMATIC_DISCONTINUITY'} if fault == 'boundary' else {'classification_raw':1}
    new[7] = (new[7][0]._replace(**changes),)
  if fault == 'old_reinitialized': old[7] = (old[7][0]._replace(reinitialized=True),)
  if fault == 'skip': new[3] = new[3]._replace(counter=8)
  if fault == 'partial': new[3] = new[3]._replace(state='incomplete')
  if fault == 'old_partial': old[3] = old[3]._replace(state='incomplete')
  if fault == 'expired': old[0] = (before._replace(valid_until_ns=NOW),)
  if fault == 'wrong_receipt': new[1] = {4:new[1][4]._replace(member2_ns=1)}
  if fault == 'wrong_old_receipt': old[1] = {4:old[1][4]._replace(member2_ns=1)}
  if fault == 'wrong_previous_member': new[8] = {'continuity': (new[8]['continuity'][0][:5]+(1,)+new[8]['continuity'][0][6:],)}
  if fault == 'unstable': current = current._replace(stable=False)
  if fault == 'first_publication': old[7] = (old[7][0]._replace(consecutive_publication=False),)
  evidence = NormalPairEvidence()
  evidence.observe(tuple(old), NOW, fault != 'invalid_motion')
  if fault == 'pending_conflict':
    conflict = list(old)
    conflict[2] = tuple(('incomplete','PENDING_CONFLICT') if i == 4 else v for i,v in enumerate(old[2]))
    evidence.restrict(tuple(conflict))
  tracker = EmphasisTracker()
  assert evidence.seed(tracker, current, tuple(new), NOW+PERIOD) is None
  assert tracker.count == 0


def test_waiting_current_selection_has_an_ordinary_place_without_being_highlighted():
  from openpilot.selfdrive.ui.landrover.marker_stability import DisplayMemory
  target, snap = observation()
  near = tuple(target._replace(slot=i,distance=float(i+1)) for i in range(4))
  lives = (*snap[7], *(snap[7][0]._replace(slot=i,index_raw=i+1) for i in range(4)))
  snap = (*snap[:7],lives,snap[8],snap[9])
  memory = DisplayMemory()
  ordered = memory.order(snap, (*near,target), 4, waiting=target)
  assert ordered[0] == target
  assert memory.reasons[target.slot] == 'CURRENT_SELECTED_WAITING_NORMAL_CONFIRMATION'
  assert memory.recent_emphasis is None
