"""Current ground evidence, fresh creeping reference and scan-owned emphasis."""
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.ui.landrover.marker_projection import GroundSurface
from openpilot.selfdrive.ui.landrover.radar_motion import MotionEstimator
from openpilot.selfdrive.ui.landrover.tests.test_marker_projection import project
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion import inputs, NOW


def consensus(*, height_error=0., edge_std=1., lane_std=.3, prob=.3):
  x = np.array([0., 10., 30.])
  lanes = [np.column_stack((x, np.full(3, y), 1.4+.002*x)) for y in (-4.5, -1.5, 1.5, 4.5)]
  edges = [np.column_stack((x, np.full(3, y), 1.4+.002*x+height_error)) for y in (-5., 5.)]
  return GroundSurface([[0., 0., 0.], [.3, 0., .01]], lanes, (prob,)*4, (lane_std,)*4, 0.,
                       edges=edges, edge_stds=(edge_std, edge_std))


def test_current_height_agreement_can_project_without_claiming_a_painted_lane():
  point, audit = project(consensus(), distance=6.32)
  assert point is not None and audit['source'] == 'road_ground_consensus' and audit['display_trial']
  assert audit['ground_height_m'] == pytest.approx(1.4+.002*6.32)
  assert audit['height_disagreement_m'] == pytest.approx(0.)
  assert audit['support_range_m'] == (0., 30.)


@pytest.mark.parametrize('lateral_std', [.61, 1., 1.49])
def test_lateral_std_is_an_enclosure_bound_not_a_height_sigma(lateral_std):
  point, audit = project(consensus(lane_std=lateral_std), distance=6.32)
  assert point is not None and audit['source'] == 'road_ground_consensus'
  assert audit['display_trial'] and audit['ground_height_m'] == pytest.approx(1.41264)
  assert audit['lateral_enclosure_stds'][:2] == (lateral_std, lateral_std)
  assert audit['vertical_uncertainty'] == 'NOT_PUBLISHED_FOR_LANE_OR_EDGE_CURVES'
  # The road's observed height can support an uncertain lane membership;
  # lateral uncertainty still cannot justify extrapolation or bad z evidence.
  assert project(consensus(lane_std=lateral_std), distance=31.)[0] is None
  extra, road = project(consensus(lane_std=lateral_std), lateral=1.49)
  assert extra is not None and road['lane_membership'] == 'UNCERTAIN'
  assert road['ground_support_policy'].endswith('and_road_enclosure')
  assert project(consensus(lane_std=lateral_std), lateral=4.01)[0] is None
  assert project(consensus(lane_std=lateral_std, height_error=.151))[0] is None
  missing = consensus(lane_std=lateral_std)
  missing.edges = ()
  assert project(missing)[0] is None


@pytest.mark.parametrize('options', [{'height_error': .151}, {'edge_std': 5.01}, {'lane_std': -1.},
                                     {'edge_std': float('nan')}, {'prob': float('nan')}])
def test_consensus_rejects_bad_height_enclosure_and_invalid_inputs(options):
  assert project(consensus(**options))[0] is None


def test_consensus_never_extends_observed_range_or_crosses_road_enclosure():
  assert project(consensus(), distance=31.)[0] is None
  assert project(consensus(), lateral=4.01)[0] is None
  assert project(consensus(), height=float('nan'))[0] is None
  s = consensus()
  s.edges = ()
  assert project(s)[1]['reason'] == 'NO_CONFIDENT_GROUND_SUPPORT'
  s = consensus()
  s.edges[0][0][:, 2] += .4
  assert project(s)[0] is None


def test_observed_road_height_is_separate_from_painted_lane_membership():
  point, audit = project(consensus(lane_std=1.6, edge_std=4.), distance=6.32)
  assert point is not None and audit['lane_membership'] == 'UNCERTAIN'
  assert audit['road_encloses_lane_uncertainty'] is False
  assert audit['ground_height_m'] == pytest.approx(1.41264)
  assert audit['display_trial']
  assert project(consensus(lane_std=1.6, edge_std=4.), lateral=1.01)[0] is None


def test_road_height_interpolates_inside_current_edges_without_extrapolating_inner_lanes():
  s = consensus()
  # Adjacent observed road point: interpolate the two enclosing road edges,
  # after checking the inner curves agree with that same local surface.
  for line, _ in s.height_lanes.values():
    line[:, 2] += .02*line[:, 1]
  for line, _ in s.edges:
    line[:, 2] += .02*line[:, 1]
  point, audit = project(s, lateral=3., distance=10.)
  assert point is not None and audit['ground_height_m'] == pytest.approx(1.36)
  assert audit['ground_support_policy'].endswith('and_road_enclosure')
  s.edges[0][0][:, 1] = 0.  # Crossing/reversed geometry is never road evidence.
  assert project(s, lateral=0.)[0] is None


@pytest.mark.parametrize('fault', ['grade', 'cross_slope', 'height', 'range'])
def test_road_only_support_preserves_all_vertical_and_range_vetoes(fault):
  s = consensus(lane_std=1.6)
  if fault == 'grade':
    s.edges[0][0][:, 2] += .3*s.edges[0][0][:, 0]
  elif fault == 'cross_slope':
    s.edges[0][0][:, 2] -= 2.
  elif fault == 'height':
    s.edges[0][0][:, 2] += .4
  else:
    s.edges[0] = (s.edges[0][0][:2], s.edges[0][1])
  assert project(s, distance=20.)[0] is None


def test_path_segment_must_be_unique_observed_and_have_valid_grade():
  s = GroundSurface([[0., 0., 0.], [5., 0., .01], [2., 0., .0], [20., 0., .02]], (), (), (), 0.)
  assert project(s, distance=9.)[1]['source'] == 'motion_segment_ground'
  assert project(s, distance=3.)[0] is None  # Two observed crossings: do not sort a folded path.
  assert project(s, distance=21.)[0] is None
  s = GroundSurface([[0., 0., 0.], [1., 0., 0.], [.5, 0., 0.], [20., 0., 20.]], (), (), (), 0.)
  assert project(s, distance=9.)[0] is None


def creep_inputs():
  sm = inputs(vEgo=.3)
  sm['deviceMotion'].orientationNED = NS(valid=True, x=0., y=0., z=0., xStd=.01, yStd=.01, zStd=.01)
  sm['deviceMotion'].angularVelocityDevice.z = 0.
  sm['carState'].yawRate = 0.
  sm.logMonoTime = dict(sm.logMonoTime)
  return sm


def step(estimator, sm, delta, *, speed=.3, stopped=False):
  t = NOW+delta
  sm['carState'].vEgo, sm['carState'].standstill = speed, stopped
  sm.logMonoTime.update(dict.fromkeys(sm.logMonoTime, t))
  sm['deviceMotion'].timestamp = t-1_000_000
  return estimator.update(sm, t)


def test_long_creep_approach_can_anchor_at_actual_stop_without_resetting_saved_settings():
  sm, estimator = creep_inputs(), MotionEstimator()
  for i in range(70):
    value = step(estimator, sm, i*50_000_000)
    assert value.stopped_approach is None
  value = step(estimator, sm, 3_500_000_000, speed=0., stopped=True)
  assert value.reason == 'STOPPED_WITHOUT_RECENT_HEADING'
  assert value.stopped_approach is not None and value.stopped_approach.moving_ns == NOW+3_450_000_000
  assert value.stationary_reference['seed_source'] == 'observed_forward_creep'
  assert value.stopped_approach.curvature_error >= 2*.001/.3  # Never suppress low-speed uncertainty.
  assert estimator._creep_count == 2


def test_repeated_poll_startup_standstill_and_expired_creep_cannot_make_a_seed():
  sm, estimator = creep_inputs(), MotionEstimator()
  first = step(estimator, sm, 0)
  for _ in range(20):
    estimator.update(sm, NOW)
  assert estimator._creep_count == 1
  assert step(estimator, sm, 50_000_000, speed=0., stopped=True).stopped_approach is None
  assert step(MotionEstimator(), sm, 100_000_000, speed=0., stopped=True).stopped_approach is None
  step(estimator, sm, 150_000_000)
  assert step(estimator, sm, 2_200_000_000, speed=0., stopped=True).stopped_approach is None
  assert first.reason == 'STOPPED_WITHOUT_RECENT_HEADING'


def test_consumed_budget_needs_new_creep_observations_and_a_quiet_anchor():
  sm, estimator = creep_inputs(), MotionEstimator()
  step(estimator, sm, 0); step(estimator, sm, 50_000_000)
  original = step(estimator, sm, 100_000_000, speed=0., stopped=True).stopped_approach
  assert original is not None
  # Explicit movement, without pretending each poll grants a new travel budget.
  lost = None
  for i in range(1, 31):
    lost = step(estimator, sm, 100_000_000+i*50_000_000)
  assert lost.stopped_approach is None
  assert lost.stationary_reference['reason'] in ('STATIONARY_TRAVEL_BUDGET', 'STILL_CREEPING')
  new = step(estimator, sm, 1_650_000_000, speed=0., stopped=True).stopped_approach
  assert new is not None and new.anchor_ns > original.anchor_ns and new.moving_ns > original.moving_ns
  sm.valid = dict(sm.valid, deviceMotion=False)
  step(estimator, sm, 1_700_000_000, speed=0., stopped=True)
  sm.valid['deviceMotion'] = True
  assert step(estimator, sm, 1_750_000_000, speed=0., stopped=True).stopped_approach is None


def test_current_veto_does_not_promote_an_ordinary_slot_or_count_motion_polls(monkeypatch):
  from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene
  from openpilot.selfdrive.ui.landrover.marker_stability import accepted_candidate
  core = receiver_scene(monkeypatch)
  count, scans = core.qualification()['count'], core.counts['qualified_scans']
  old = core.motion
  for _ in range(20):
    core.set_motion(old)
  assert core.qualification()['count'] == count and core.counts['qualified_scans'] == scans
  assert len(core.observation_qualifiers) <= 40
  core.set_motion(replace(old, curvature=.09, yaw=.9))
  snap = (*core.snapshot(NOW), (*core.epoch, 0), core.qualification())
  assert accepted_candidate(snap, core.motion, NOW, decision={}) is None
  assert core.observation_qualifiers and core.qualification()['count'] == count
  assert core.counts['qualified_scans'] == scans
  core.set_motion(replace(old, reason='INVALID_MOTION_INPUT'))
  assert not core.observation_qualifiers


def test_third_eligible_slot_is_qualified_before_it_enters_selected_pair(monkeypatch):
  from opendbc.car.can_definitions import CanData
  from opendbc.car.landrover.tests.radar_test_messages import seal_frames
  from openpilot.selfdrive.ui.landrover import marker_receiver
  from openpilot.selfdrive.ui.landrover.radar_motion import Motion
  from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import PERIOD
  core = marker_receiver.OrderedReceiver(epoch=(17, NOW))
  clock = [NOW]
  monkeypatch.setattr(marker_receiver.time, 'monotonic_ns', lambda: clock[0])
  first_third_count = None
  for counter in range(10):
    clock[0] = NOW+counter*PERIOD
    core.set_motion(Motion(time_ns=clock[0], car_ns=clock[0], sensor_ns=clock[0], checked_ns=clock[0],
                           speed=20., curvature_error=.005, reason=None))
    payloads = {}
    for slot in (4, 5, 6):
      _, _, m2, _, m4, _ = core.decoder.decoder.layout.slots[slot]
      payloads[m2] = (300+(slot-4)*10) << 28 | 2048 << 39 | 1024 << 51
      payloads[m4] = (0 if counter >= 7 and slot == 4 else slot+1) << 20 | 7 << 16
    fs = [CanData(a, ((counter & 15) | payloads.get(a, 0)).to_bytes(m.size, 'little'), 1)
          for a, m in sorted(core.decoder.decoder.layout.messages.items())]
    fs = seal_frames(fs, counter)
    core.consume(NS(valid=True, logMonoTime=clock[0], can=[NS(address=a, dat=d, src=b) for a, d, b in fs]), clock[0])
    proof = core.qualification()
    if counter == 6:
      assert 6 in core.observation_qualifiers and core.observation_qualifiers[6].count == 2
      assert 6 not in core.candidate_qualifiers  # Not an emphasized or published alternative yet.
    if counter > 7 and 6 in core.candidate_qualifiers and first_third_count is None:
      first_third_count = core.candidate_qualifiers[6].count
    assert len(core.observation_qualifiers) <= 40
  assert first_third_count == 2  # No additional membership-only delay.
  assert proof['candidate_slot'] != 4  # Vacant old primary is never held.


def test_road_edge_geometry_mutation_invalidates_cached_ground_projection():
  from openpilot.selfdrive.ui.landrover.marker_cache import ProjectionCache
  from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer
  from openpilot.selfdrive.ui.landrover.tests.test_marker_projection import surface, renderer_for
  r = renderer_for(surface())
  r._lane_line_probs = np.array([.3]*4)
  x = np.array([0., 10., 30.])
  r._road_edges = [NS(raw_points=np.column_stack((x, np.full(3, y), np.full(3, 1.4)))) for y in (-5., 5.)]
  r._road_edge_stds = np.array([1., 1.])
  r.defender_projection_cache_key = ModelRenderer.defender_projection_cache_key.__get__(r)
  cache = ProjectionCache()
  first = {}
  assert cache.bind(r).project_defender_lead(9.52, 0., audit=first) is not None
  assert first['source'] == 'road_ground_consensus'
  r._road_edges[0].raw_points[:, 2] += 1.
  second = {}
  assert cache.bind(r).project_defender_lead(9.52, 0., audit=second) is None
  assert second['reason'] == 'NO_CONFIDENT_GROUND_SUPPORT'
