from dataclasses import replace

import pytest

from openpilot.selfdrive.ui.landrover.radar_motion import Motion, MotionEstimator, StationaryTrack, select_motion_target, STOP_TRACK_NS
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion import inputs, NOW, motion
from openpilot.selfdrive.ui.onroad.defender_radar import Target, SlotLifecycle


def lifecycle(slot=4, generation=1, **changes):
  item = SlotLifecycle(slot, generation, None, slot+1, 7, False, True, 1)
  return item._replace(**changes)


def test_small_negative_is_only_normalized_for_forward_explicit_standstill():
  sm = inputs(vEgo=-.07, standstill=True)
  sm['deviceMotion'].angularVelocityDevice.z = 0.
  m = MotionEstimator().update(sm, NOW)
  assert m.reason == 'STOPPED_WITHOUT_RECENT_HEADING'
  assert m.standstill_speed_normalized and sm['carState'].vEgo == -.07
  for changes in ({'standstill': False}, {'gearShifter': 'reverse'}, {'gearShifter': 'park'}, {'vEgo': -.10001}):
    bad = inputs(vEgo=-.07, standstill=True)
    bad['deviceMotion'].angularVelocityDevice.z = 0.
    for k, v in changes.items(): setattr(bad['carState'], k, v)
    assert MotionEstimator().update(bad, NOW).reason != 'STOPPED_WITHOUT_RECENT_HEADING'


def tracked_stop():
  track = StationaryTrack()
  target = Target(NOW, 8., 0., 0., slot=4)
  select_motion_target((target,), motion(), NOW, stationary=track, lifecycles=(lifecycle(),))
  assert track.target is target
  stop = Motion(time_ns=NOW, car_ns=NOW, standstill=True, reason='STOPPED_WITHOUT_RECENT_HEADING')
  return track, target, stop


def step(track, target, stop, t, **changes):
  target = target._replace(time_ns=t, **changes)
  m = replace(stop, time_ns=t, car_ns=t)
  decision = {}
  selected, _ = select_motion_target((target,), m, t, stationary=track, lifecycles=(lifecycle(),), decision=decision)
  return target, selected, decision


def test_fresh_stop_track_is_finite_and_does_not_extend_raw_lifetime():
  track, target, stop = tracked_stop()
  for index in range(1, 303):
    t = NOW+index*100_000_000
    target, selected, decision = step(track, target, stop, t)
    if index <= 301:
      assert selected is target and decision['selection_reason'] == 'STATIONARY_TRACK_CONTINUITY'
      assert decision['stationary_tracking']['stop_ns'] == NOW+100_000_000
    else:
      assert selected is None and track.target is None
  assert STOP_TRACK_NS == 30_000_000_000


@pytest.mark.parametrize('failure', ['vacant', 'expired', 'unstable', 'generation', 'restart', 'nonconsecutive',
                                    'jump', 'lateral_drift', 'moving_away', 'ambiguous', 'stale', 'legacy_blinker_reason', 'rotation'])
def test_stop_continuity_is_discarded_on_missing_or_ambiguous_evidence(failure):
  track, target, stop = tracked_stop()
  now = NOW+100_000_000
  target = target._replace(time_ns=now)
  m = replace(stop, time_ns=now, car_ns=now)
  targets = (target,)
  life = lifecycle()
  if failure == 'vacant': targets = ()
  if failure == 'expired': targets = (target._replace(valid_until_ns=now-1),)
  if failure == 'unstable': targets = (target._replace(stable=False),)
  if failure == 'generation': life = lifecycle(generation=2)
  if failure == 'restart': life = lifecycle(reinitialized=True)
  if failure == 'nonconsecutive': life = lifecycle(consecutive_publication=False)
  if failure == 'jump': targets = (target._replace(distance=11.),)
  if failure == 'lateral_drift': targets = (target._replace(lateral=.751),)
  if failure == 'moving_away': targets = (target._replace(speed=1.01),)
  if failure == 'ambiguous': targets = (target, target._replace(slot=5, distance=6.))
  if failure == 'stale': m = replace(m, car_ns=now-150_000_001)
  if failure == 'legacy_blinker_reason': m = replace(m, reason='TURN_OR_LANE_CHANGE')
  if failure == 'rotation': m = replace(m, reason='STOPPED_ROTATION_UNCERTAIN')
  assert select_motion_target(targets, m, now, stationary=track, lifecycles=(life,))[0] is None
  assert track.target is None
  # Returning the original position and lifecycle must not revive discarded state.
  assert select_motion_target((target,), replace(stop, time_ns=now, car_ns=now), now,
                              stationary=track, lifecycles=(lifecycle(),))[0] is None


def test_startup_stopped_has_no_new_candidate_or_synthetic_heading():
  track = StationaryTrack()
  target = Target(NOW, 8., 0., 0., slot=4)
  stop = Motion(time_ns=NOW, car_ns=NOW, standstill=True, reason='STOPPED_WITHOUT_RECENT_HEADING')
  assert select_motion_target((target,), stop, NOW, stationary=track, lifecycles=(lifecycle(),))[0] is None


def test_same_slot_large_jump_cannot_continue_after_a_new_stable_observation():
  track, target, stop = tracked_stop()
  target, selected, _ = step(track, target, stop, NOW+100_000_000, distance=103.6, stable=False)
  assert selected is None
  target, selected, _ = step(track, target, stop, NOW+200_000_000, distance=6.9, stable=True)
  assert selected is None


def test_departure_requires_fresh_geometry_and_a_new_stop_can_track_again():
  track, target, stop = tracked_stop()
  _, selected, _ = step(track, target, stop, NOW+100_000_000)
  assert selected is not None
  t = NOW+200_000_000
  target = target._replace(time_ns=t, distance=9.)
  moving = replace(motion(), time_ns=t, car_ns=t)
  assert select_motion_target((target,), moving, t, stationary=track, lifecycles=(lifecycle(),))[0] is target
  assert track.stop_ns == 0
  _, selected, decision = step(track, target, stop, NOW+300_000_000)
  assert selected is not None and decision['stationary_tracking']['stop_ns'] == NOW+300_000_000
