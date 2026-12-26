"""Read-only selection authority, correlated-path trials and marker-body layout."""
from dataclasses import replace

import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.landrover.marker_stability import accepted_candidate, EmphasisTracker, observation_key
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, CorridorHistory, select_motion_target
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import NOW, PERIOD, observation
from openpilot.selfdrive.ui.landrover.tests.test_marker_followup import evidence
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, draw, snapshot

scene = marker_scene


def accepted():
  tracker = EmphasisTracker()
  target, snap = observation()
  tracker.update(target, snap, NOW)
  target, snap = observation(NOW+PERIOD, 7)
  tracker.update(target, snap, NOW+PERIOD)
  proof = {**evidence(tracker), 'selection_revision': 1,
           'selection_decision': {'decision_ns': NOW+PERIOD, 'selected_slot': target.slot,
                                  'selection_reason': 'NEAREST_STABLE_MOTION_CANDIDATE', 'selection_status': 'candidate'},
           'selection_validation': {'validated_ns': NOW+PERIOD, 'selected_slot': target.slot, 'reason': None}}
  motion = Motion(time_ns=NOW+PERIOD, car_ns=NOW+PERIOD, reason=None)
  return target, (*snap, proof), motion


def test_one_publication_selection_is_receiver_owned_and_never_relabels_a_different_slot():
  target, snap, motion = accepted()
  decision = {}
  assert accepted_candidate(snap, motion, NOW+PERIOD, decision=decision) is target
  assert decision['selection_authority'] == 'accepted_publication_receiver'
  assert decision['accepted_decision_ns'] == NOW+PERIOD
  assert observation_key(snap, target) == snap[10]['key']


@pytest.mark.parametrize('change,reason', [
  ('expired', 'EXPIRED_OR_FUTURE'), ('stale', 'STALE_SELECTION_VALIDATION'),
  ('epoch', 'ACCEPTED_SELECTION_IDENTITY_MISMATCH'), ('generation', 'ACCEPTED_SELECTION_IDENTITY_MISMATCH'),
  ('veto', 'CURRENT_CANDIDATE_CONFLICT'), ('motion', 'INVALID_MOTION_INPUT'),
])
def test_publication_authority_cannot_keep_invalid_observations(change, reason):
  target, snap, motion = accepted()
  if change == 'expired':
    snap = ((target._replace(valid_until_ns=NOW),), *snap[1:])
  elif change == 'stale':
    snap[10]['selection_validation']['validated_ns'] = NOW-1_000_000_000
  elif change == 'epoch':
    snap = (*snap[:9], (99, 2, 0), snap[10])
  elif change == 'generation':
    snap = (*snap[:7], tuple(l._replace(generation=99) for l in snap[7]), *snap[8:])
  elif change == 'veto':
    snap[10]['selection_validation']['reason'] = reason
  else:
    motion = replace(motion, reason=reason)
  decision = {}
  assert accepted_candidate(snap, motion, NOW+PERIOD, decision=decision) is None
  assert decision['current_selection_veto'] == reason


def choose(history, i, *, side=3., other_distance=30., gen=1, stamp=None):
  stamp = stamp or NOW+i*PERIOD
  lead, snap = observation(stamp, 6+i, distance=54.08, slot=4, generation=gen)
  other, other_snap = observation(stamp, 6+i, distance=other_distance+4.08, lateral=side, slot=5, generation=gen)
  motion = Motion(time_ns=stamp, car_ns=stamp, speed=20., curvature_error=.005, reason=None)
  decision = {}
  candidate, _ = select_motion_target((lead, other), motion, stamp, decision=decision,
    lifecycles=(*snap[7], *other_snap[7]), history=history, publication=snap[3], accept_history=True)
  return candidate, decision


def test_shared_path_trial_needs_three_distinct_actual_scans_not_repeated_draws():
  history = CorridorHistory()
  for _ in range(20):
    candidate, decision = choose(history, 0)
    assert candidate is None and decision['selection_reason'] == 'UNCERTAINTY_OVERLAP_AMBIGUITY'
  assert max(v[3] for v in history.rows.values()) == 1
  assert choose(history, 1)[0] is None
  target, decision = choose(history, 2)
  assert target.slot == 4 and target.distance == 54.08 and target.lateral == 0.
  assert decision['selection_reason'] == 'TRIAL_SHARED_CURVATURE_PATH_CANDIDATE'
  assert decision['selection_status'] == 'trial'
  assert decision['shared_path_evidence']['uncertainty_values_changed'] is False
  assert decision['motion']['curvature_error'] == .005
  assert len(history.rows) == 2


@pytest.mark.parametrize('change', ['generation', 'cutin', 'lateral_jump', 'skipped_scan', 'reset'])
def test_shared_path_history_does_not_hide_conflicting_or_reused_current_targets(change):
  history = CorridorHistory()
  choose(history, 0); choose(history, 1)
  args = {'gen': 2} if change == 'generation' else {'side': .4} if change == 'cutin' else {'side': 2.6} if change == 'lateral_jump' else {}
  if change == 'reset':
    history.clear()
  candidate, decision = choose(history, 3 if change == 'skipped_scan' else 2, **args)
  if change == 'cutin':
    assert candidate.slot == 5  # Current nominal nearer candidate, not an old lead hold.
  else:
    assert candidate is None
  assert decision['shared_path_evidence']['trial'] is False


def test_common_curvature_intersection_and_longitudinal_order_remain_ambiguous():
  history = CorridorHistory()
  # A farther nominal path interval cannot resolve overlapping longitudinal order.
  for i in range(4):
    candidate, decision = choose(history, i, side=.5, other_distance=50.1)
    assert candidate is None and decision['selection_reason'] == 'ORDER_INTERVAL_AMBIGUITY'


def test_generic_body_can_separate_from_green_without_moving_projected_tip(scene):
  scene.widget._emphasis.clear()  # Not qualified: eligible ordinary slot only.
  p = draw(scene, show_surrounding=True)
  ordinary = next(i for i in p['latest']['items'] if i['role'] == 'surrounding')
  assert ordinary['triangle'][0]
  expected = scene.renderer.project_defender_lead(scene.target.distance-4.08+1.52, scene.target.lateral)
  assert ordinary['triangle'][3] == list(expected)
  detailed = next(i for i in scene.widget._render_pending[1][0][8] if i.role == 'surrounding')
  assert detailed.projection['marker_top_offset_px'] != 0.
  assert detailed.projection['source_pairing'] is False
  assert next(i for i in p['latest']['items'] if i['role'] == 'model')['triangle'][0]
  assert not p['latest']['merged']
  assert not [i for i in draw(scene)['latest']['items'] if i['role'] == 'surrounding']


def test_generic_body_never_bypasses_warning_or_screen_bounds(scene):
  w = scene.widget
  lead = rl.Rectangle(972., 496., 56., 44.)
  w._lead_marker_bounds = (lead,)
  protected = rl.Rectangle(900., 450., 200., 150.)
  assert w._general_marker_geometry((1000., 540.), scene.rect, [lead, protected]) is None
  assert w._general_marker_geometry((3., 3.), scene.rect, [rl.Rectangle(0., 0., 56., 44.)]) is None


def test_recent_highlight_membership_is_only_current_generation_and_within_four(scene):
  from openpilot.selfdrive.ui.landrover.marker_stability import DisplayMemory
  memory = DisplayMemory()
  targets = tuple(scene.target._replace(slot=i, distance=10.+i) for i in range(6))
  snap = snapshot(targets)
  memory.remember(snap, targets[:4])
  memory.recent_emphasis = observation_key(snap, targets[5])
  ordered = memory.order(snap, targets, 4)
  assert ordered[0].slot == 5 and len(ordered[:4]) == 4
  assert memory.reasons[5] == 'CURRENT_RECENT_EMPHASIS'
  memory.prune(snap, targets[:5])
  assert memory.recent_emphasis is None


def test_receiver_veto_never_counts_motion_as_an_accepted_scan(monkeypatch):
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.ui.landrover import marker_receiver as receiver
  from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, START
  core = receiver.OrderedReceiver(epoch=(17, START))
  stamp = [START]
  monkeypatch.setattr(receiver.time, 'monotonic_ns', lambda: stamp[0])
  for i in range(6):
    stamp[0] = START+i*PERIOD
    core.set_motion(Motion(time_ns=stamp[0], car_ns=stamp[0], checked_ns=stamp[0], speed=20., curvature_error=.00001, reason=None))
    core.consume(NS(logMonoTime=stamp[0], valid=True,
      can=[NS(address=a, dat=d, src=b) for a, d, b in scan_frames(core.decoder, i)]), stamp[0])
  proof = core.qualification()
  assert proof['count'] == 2
  scans, publication = core.counts['qualified_scans'], proof['publication']
  for _ in range(20):
    core.set_motion(core.motion)
  assert core.counts['qualified_scans'] == scans and core.qualification()['publication'] == publication
  good = core.motion
  core.set_motion(replace(good, curvature=.09, yaw=.9))
  snap = (*core.snapshot(stamp[0]), (*core.epoch, 0), core.qualification())
  assert accepted_candidate(snap, core.motion, stamp[0], decision={}) is None
  assert core.counts['qualified_scans'] == scans
  core.set_motion(Motion(time_ns=stamp[0], checked_ns=stamp[0], reason='INVALID_MOTION_INPUT'))
  assert core.qualification()['count'] == 0 and not core.corridor_history.rows


def test_trial_path_history_and_emphasis_are_distinct_scan_requirements():
  history, emphasis = CorridorHistory(), EmphasisTracker()
  for i in range(4):
    candidate, _ = choose(history, i)
    _, snap = observation(NOW+i*PERIOD, 6+i, slot=4, distance=50.)
    result = emphasis.update(candidate, snap, NOW+i*PERIOD)
    assert (result is not None) == (i == 3)
  assert emphasis.count == 2 and emphasis.report['confirmation_delay_ns'] == PERIOD


def test_upper_body_side_remains_stable_but_does_not_bypass_protection(scene):
  w = scene.widget
  lead = rl.Rectangle(970., 496., 56., 44.)
  w._lead_marker_bounds = (lead,)
  key = observation_key(w._snapshot, scene.target)
  w._display_snapshot = w._snapshot
  w._display_memory.body_sides[key] = 1
  first = w._general_marker_geometry((990., 540.), scene.rect, [lead], scene.target)
  second = w._general_marker_geometry((1010., 540.), scene.rect, [lead], scene.target)
  assert first[1] > 0 and second[1] > 0
  obstacle = rl.Rectangle(1028., 490., 100., 70.)
  third = w._general_marker_geometry((990., 540.), scene.rect, [lead, obstacle], scene.target)
  assert third is None or third[1] < 0
  w._display_memory.prune(w._snapshot, ())
  assert not w._display_memory.body_sides


def test_authoritative_decision_and_independent_audit_are_distinct_in_json(scene):
  from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
  w = scene.widget
  assert w._emphasis.update(scene.target, w._snapshot, NOW) is scene.target
  proof = {**evidence(w._emphasis), 'selection_revision': 1,
           'selection_decision': {'decision_ns': NOW-1, 'selected_slot': 4,
                                  'selection_reason': 'NEAREST_STABLE_MOTION_CANDIDATE',
                                  'selection_status': 'candidate', 'motion': w._motion.record()},
           'selection_validation': {'validated_ns': NOW, 'selected_slot': 4, 'reason': None}}
  w._snapshot = (*w._snapshot, proof)
  draw(scene)
  record = bounded_record(w._journal_pending)
  assert record['selection']['decision']['accepted_decision_ns'] == NOW-1
  assert record['selection']['decision']['decision_ns'] == record['draw_ns'] == NOW
  assert record['selection']['sample'] is None
  assert record['selection']['decision']['observer_audit_reason']=='NO_OBSERVER_AUDIT'
  assert record['selection_audit_matches_decision'] is False
  assert record['selection_decision_matches_draw'] is True
  trace = record['context']['receiver_observation']['accepted_candidate']
  assert 'selection_decision' not in trace and trace['selection_decision_location'].startswith('selection.decision:')
  assert 'selection_decision' not in record['context']['emphasis']['accepted_evidence']
