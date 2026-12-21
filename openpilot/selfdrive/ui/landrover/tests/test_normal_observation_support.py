"""Normal receive support never overrides current path or source validity."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.ui.landrover import marker_receiver
from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker, accepted_candidate
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import NOW, PERIOD
from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene, frames


def deliver(core, counter, stamp, *, second=True):
  core.consume(NS(valid=True, logMonoTime=stamp,
                  can=[NS(address=a, dat=d, src=b) for a, d, b in frames(core, counter, second=second)]), stamp)


def view(core, stamp):
  return (*core.snapshot(stamp), (*core.epoch, core.counts['stream_epoch']), core.qualification())


def test_receive_support_continues_outside_path_but_only_new_in_path_acceptance_can_select(monkeypatch):
  core = receiver_scene(monkeypatch)
  clock = [NOW]
  monkeypatch.setattr(marker_receiver.time, 'monotonic_ns', lambda: clock[0])
  normal = core.motion
  original = core.observation_qualifiers[4].key
  for counter in (7, 8):
    clock[0] += PERIOD
    core.set_motion(replace(normal, time_ns=clock[0], car_ns=clock[0], sensor_ns=clock[0], checked_ns=clock[0],
                            curvature=.09, yaw=.9))
    deliver(core, counter, clock[0])
    snap = view(core, clock[0])
    assert accepted_candidate(snap, core.motion, clock[0], decision={}) is None
    assert not core.selection_decision['eligible_observation_slots']
    assert 4 in core.selection_decision['normal_observation_slots']
    assert core.observation_qualifiers[4].key == original
    assert core.observation_qualifiers[4].count == 2
  # A motion poll alone cannot promote a slot that the last acceptance vetoed.
  clock[0] += PERIOD
  core.set_motion(replace(normal, time_ns=clock[0], car_ns=clock[0], sensor_ns=clock[0], checked_ns=clock[0]))
  assert accepted_candidate(view(core, clock[0]), core.motion, clock[0], decision={}) is None
  deliver(core, 9, clock[0])
  snap = view(core, clock[0])
  target = accepted_candidate(snap, core.motion, clock[0], decision={})
  assert target.slot == 4 and target.time_ns > NOW
  tracker = EmphasisTracker()
  assert tracker.update(target, snap, clock[0], evidence=snap[10]) is target
  assert snap[10]['first_observed_ns'] < NOW
  assert 'first_eligible_ns' not in snap[10]
  assert tracker.report['first_eligible_ns'] is None and tracker.report['first_emphasized_ns'] is None
  assert tracker.report['first_observed_ns'] == snap[10]['first_observed_ns']


def test_invalid_motion_is_not_normal_support_and_recovery_does_not_inherit_it(monkeypatch):
  core = receiver_scene(monkeypatch)
  clock = [NOW+PERIOD]
  monkeypatch.setattr(marker_receiver.time, 'monotonic_ns', lambda: clock[0])
  original = core.motion
  core.set_motion(replace(original, time_ns=clock[0], checked_ns=clock[0], reason='INVALID_MOTION_INPUT'))
  deliver(core, 7, clock[0])
  assert not core.observation_qualifiers and not core.selection_decision['normal_observation_slots']
  clock[0] += PERIOD
  core.set_motion(replace(original, time_ns=clock[0], car_ns=clock[0], sensor_ns=clock[0], checked_ns=clock[0]))
  deliver(core, 8, clock[0])
  assert core.observation_qualifiers[4].count == 1
  proof = core.qualification()
  target = accepted_candidate(view(core, clock[0]), core.motion, clock[0], decision={})
  assert target is not None
  assert EmphasisTracker().update(target, view(core, clock[0]), clock[0], evidence=proof) is None
  assert len(core.observation_qualifiers) <= 40


def test_unchanged_motion_object_cannot_keep_support_past_its_source_deadline(monkeypatch):
  core = receiver_scene(monkeypatch)
  clock = [NOW]
  monkeypatch.setattr(marker_receiver.time, 'monotonic_ns', lambda: clock[0])
  assert core.motion.reason is None  # It was valid when observed, but is now old.
  for counter in (7, 8):
    clock[0] += PERIOD
    deliver(core, counter, clock[0])
  assert core.selection_decision['motion_input_reason'] == 'STALE_MOTION'
  assert not core.observation_qualifiers and not core.selection_decision['normal_observation_slots']


@pytest.mark.parametrize('changes', [
  {'revision': 4}, {'qualification_basis': 'draw_count'}, {'current_path_eligible': False},
  {'first_observed_ns': NOW+1}, {'observation_confirmed_ns': 1},
])
def test_normal_support_proof_needs_current_path_and_valid_observation_timing(monkeypatch, changes):
  core = receiver_scene(monkeypatch)
  snap = view(core, NOW)
  target = accepted_candidate(snap, core.motion, NOW, decision={})
  assert target is not None
  proof = {**snap[10], **changes}
  assert EmphasisTracker().update(target, snap, NOW, evidence=proof) is None


def test_normal_proof_current_path_flag_cannot_be_omitted_at_selection_boundary(monkeypatch):
  core = receiver_scene(monkeypatch)
  snap = view(core, NOW)
  snap[10]['current_path_eligible'] = False
  decision = {}
  assert accepted_candidate(snap, core.motion, NOW, decision=decision) is None
  assert decision['selection_reason'] == 'ACCEPTED_PATH_EVIDENCE_INVALID'
