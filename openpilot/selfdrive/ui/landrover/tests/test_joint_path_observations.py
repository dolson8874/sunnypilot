"""Normal accepted pair geometry cannot be replaced by repeated polls or old keys."""
import pytest

from openpilot.selfdrive.ui.landrover.radar_motion import CorridorHistory, Motion, select_motion_target
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import NOW, PERIOD, observation as raw_observation


def observation(*args, **kwargs):
  # This module's trajectories are expressed in analysis coordinates. Construct
  # a raw sensor observation so the unchanged geometry tests retain that scene.
  kwargs['distance'] = kwargs.get('distance',30.)+4.82
  return raw_observation(*args, **kwargs)


def choose(history, i, *, generation=1, distance=50., lateral=.95, other_lateral=3., curvature=0., accept=True, stale=False, other_stable=True):
  t = NOW+i*PERIOD
  chosen, a = observation(t, 6+i, slot=4, distance=distance, lateral=lateral, generation=generation)
  other, b = observation(t, 6+i, slot=5, distance=30., lateral=other_lateral, generation=generation)
  other = other._replace(stable=other_stable)
  motion = Motion(time_ns=t-200_000_000 if stale else t, car_ns=t, speed=20., curvature=curvature,
                  yaw=20.*curvature, curvature_error=.005, reason=None)
  decision = {}
  target, _ = select_motion_target((chosen, other), motion, t, decision=decision, history=history,
    lifecycles=(*a[7], *b[7]), publication=a[3], accept_history=accept)
  return target, decision


def test_three_accepted_joint_pairs_survive_nominal_category_changes_without_shrinking_uncertainty():
  history = CorridorHistory()
  assert choose(history, 0, curvature=.0001)[0] is None
  assert choose(history, 1, curvature=0.)[0] is None
  selected, decision = choose(history, 2, curvature=.0001)
  assert selected.slot == 4 and decision['selection_status'] == 'trial'
  evidence = decision['shared_path_evidence']['checks'][0]
  assert evidence['reason'] == 'CONTINUOUS_JOINT_CURVATURE_SEPARATION'
  assert evidence['joint_observation_counts'] == (3, 3)
  assert evidence['current_geometry_rechecked']
  assert decision['motion']['curvature_error'] == .005
  assert len(history.observations) == 2
  assert all(len(h) == 3 for h in history.observations.values())


def test_repeated_publication_or_motion_poll_is_not_a_new_normal_pair():
  history = CorridorHistory()
  for _ in range(20):
    assert choose(history, 0)[0] is None
    assert choose(history, 0, accept=False)[0] is None
  assert all(len(values) == 1 for values in history.observations.values())


@pytest.mark.parametrize('fault', ['generation', 'skip', 'lateral_jump', 'range_jump', 'stale', 'partial'])
def test_joint_evidence_cannot_cross_real_observation_breaks(fault):
  history = CorridorHistory()
  choose(history, 0); choose(history, 1)
  args = {'generation': 2} if fault == 'generation' else {'lateral': .55} if fault == 'lateral_jump' else {'stale': True} if fault == 'stale' else {}
  if fault == 'partial':
    _, snap = observation(NOW+2*PERIOD, 8)
    history.observe([], snap[3]._replace(state='incomplete'))
    assert not history.observations
  if fault == 'range_jump':
    args = {'distance': 52.}  # A new received point, not a mutation of an internal cache.
  selected, _ = choose(history, 4 if fault == 'skip' else 2, **args)
  assert selected is None


def test_current_overlap_cutin_and_generation_reuse_are_not_masked_by_past_separation():
  history = CorridorHistory()
  for i in range(3):
    choose(history, i)
  assert choose(history, 2, accept=False)[0].slot == 4
  # A current, closer nominal in-path object wins even on a revalidation;
  # receiver ownership will veto the old choice rather than promote on a poll.
  selected, _ = choose(history, 2, other_lateral=.5, accept=False)
  assert selected.slot == 5
  assert choose(history, 2, generation=2, accept=False)[0] is None
  assert choose(history, 2, other_stable=False, accept=False)[0] is None
  history.clear()
  assert not history.observations


def test_resolving_one_overlap_must_still_examine_a_second_unstable_blocker():
  from openpilot.selfdrive.ui.landrover.candidate_ranking import CandidateRanker

  history, ranker = CorridorHistory(), CandidateRanker()
  for i in range(3):
    t = NOW+i*PERIOD
    lead, a = observation(t, 6+i, slot=4, distance=50., lateral=.95)
    outside, b = observation(t, 6+i, slot=5, distance=30., lateral=3.)
    unstable, c = observation(t, 6+i, slot=6, distance=30.5, lateral=-3.)
    unstable = unstable._replace(stable=False)
    motion = Motion(time_ns=t, car_ns=t, speed=20., curvature_error=.005, reason=None)
    decision = {}
    target, _ = select_motion_target((lead, outside, unstable), motion, t, decision=decision, history=history,
      ranker=ranker, lifecycles=(*a[7], *b[7], *c[7]), publication=a[3], accept_history=True)
  assert target is None
  assert decision['shared_path_evidence']['checks'][0]['reason'] == 'CONTINUOUS_JOINT_CURVATURE_SEPARATION'
  assert decision['ambiguity_summary']['blocking_slot'] == 6
  assert decision['candidate_ranking']['state'] == 'unavailable'


def test_real_ego_rotation_is_not_mistaken_for_a_lateral_target_jump():
  import math

  history = CorridorHistory()
  x, y = 50., 1.
  speed, yaw = 20., .12
  dt = PERIOD/1e9
  theta = yaw*dt
  dx, dy = speed*math.sin(theta)/yaw, speed*(1-math.cos(theta))/yaw
  previous_y = y
  for i in range(4):
    if i:
      x, y = math.cos(theta)*(x-dx)+math.sin(theta)*(y-dy), -math.sin(theta)*(x-dx)+math.cos(theta)*(y-dy)
      assert abs(y-previous_y) > .25
    t = NOW+i*PERIOD
    target, snap = observation(t, 6+i, slot=4, distance=x, lateral=y)
    target = target._replace(speed=-speed)
    motion = Motion(time_ns=t, car_ns=t, sensor_ns=t, speed=speed, yaw=yaw,
                    curvature=yaw/speed, curvature_error=.005, reason=None)
    select_motion_target((target,), motion, t, history=history, publication=snap[3], lifecycles=snap[7], accept_history=True)
    assert len(history.observations[(4, 1)]) == min(i+1, 3)
    if i:
      witness = history.innovations[(4, 1)]
      assert witness[3] == 'EGO_ALIGNED_CONTINUITY'
      assert abs(witness[1]) < 1e-8 and abs(witness[2]) < 1e-8
    previous_y = y
