"""Ground/seed/qualification diagnostics never grant extra display eligibility."""
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker
from openpilot.selfdrive.ui.landrover.radar_motion import Motion
from openpilot.selfdrive.ui.landrover.stationary_geometry import seed_diagnostics
from openpilot.selfdrive.ui.landrover.tests.test_marker_ground_stop import consensus
from openpilot.selfdrive.ui.landrover.tests.test_marker_projection import project
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import observation, NOW, PERIOD


@pytest.mark.parametrize('options,reason', [
  ({'lane_std': -1.}, 'INNER_CURVE_OR_STD_INVALID'),
  ({'edge_std': float('nan')}, 'INVALID_EDGE_UNCERTAINTY'),
  ({'edge_std': 5.01}, 'POINT_OUTSIDE_ROAD_UNCERTAINTY_ENCLOSURE'),
  ({'height_error': .151}, 'LANE_EDGE_HEIGHT_DISAGREEMENT'),
])
def test_ground_failures_have_bounded_specific_reasons(options, reason):
  point, audit = project(consensus(**options), distance=6.32)
  assert point is None and audit['reason'] == 'NO_CONFIDENT_GROUND_SUPPORT'
  checks = audit['ground_checks']
  assert checks['revision'] == 1 and checks['consensus'] == reason
  assert len(checks['lanes']) <= 7


def test_ground_range_and_road_enclosure_remain_failures():
  point, audit = project(consensus(), distance=31.)
  assert point is None and audit['ground_checks']['consensus'] == 'OUTSIDE_OBSERVED_RANGE'
  point, audit = project(consensus(), lateral=4.01)
  assert point is None and audit['ground_checks']['consensus'] == 'POINT_OUTSIDE_ROAD_UNCERTAINTY_ENCLOSURE'
  s = consensus()
  s.edges = ()
  assert project(s)[1]['ground_checks']['consensus'] == 'MISSING_ROAD_EDGES'


def test_valid_height_is_unchanged_and_projection_failure_is_separate():
  _, audit = project(consensus(), distance=6.32)
  assert audit['ground_height_m'] == pytest.approx(1.41264)
  assert audit['ground_checks']['consensus'] == 'ACCEPTED'
  s = consensus()
  audit = {}
  assert s.project(6.32, 0., 1.4, np.zeros((3, 3)), None, audit=audit) is None
  assert audit['reason'] == 'INVALID_PROJECTION_TRANSFORM' and 'ground_checks' not in audit


def test_accepted_scan_events_distinguish_real_reset_and_repeated_draw():
  tracker = EmphasisTracker()
  first, snap = observation()
  tracker.update(first, snap, NOW)
  assert tracker.report['observation_event'] == 'FIRST_ELIGIBLE_OBSERVATION'
  tracker.update(first, snap, NOW+1)
  assert tracker.count == 1 and tracker.report['observation_event'] == 'REPEATED_PUBLICATION'
  second, snap = observation(NOW+PERIOD, 7)
  assert tracker.update(second, snap, NOW+PERIOD) is second
  assert tracker.report['observation_event'] == 'CONSECUTIVE_ACCEPTED_OBSERVATION'
  third, snap = observation(NOW+2*PERIOD, 8, generation=2)
  assert tracker.update(third, snap, NOW+2*PERIOD) is None
  assert tracker.count == 1 and tracker.report['observation_event'] == 'OBSERVATION_KEY_CHANGED'


def test_seed_comparison_reports_conditioning_without_changing_either_seed():
  moving = Motion(time_ns=NOW-500_000_000, speed=10., curvature=.003, curvature_error=.002)
  creep = replace(moving, time_ns=NOW-50_000_000, speed=.15, curvature=.02, curvature_error=.2)
  report = seed_diagnostics(moving, creep, 2, creep, None, NOW, 2_000_000_000)
  assert report['selected_seed_ns'] == creep.time_ns and report['active_reference_seed_ns'] is None
  assert report['curvature_intervals_overlap'] is True
  assert report['candidates'][1][3:6] == (.15, .02, .2)
  assert creep.curvature_error == .2 and moving.curvature_error == .002
  expired = seed_diagnostics(moving, creep, 1, moving, None, NOW+3_000_000_000, 2_000_000_000)
  assert expired['curvature_intervals_overlap'] is None
  assert expired['selected_seed_ns'] is None  # An old fallback variable is not a fresh selected seed.
  assert all(row[-1] == 'EXPIRED_OR_FUTURE' for row in expired['candidates'])


def test_receiver_reports_real_break_but_motion_polls_cannot_requalify(monkeypatch):
  from openpilot.selfdrive.ui.landrover import marker_receiver
  from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene, frames
  core = receiver_scene(monkeypatch)
  core.set_motion(Motion(time_ns=NOW, checked_ns=NOW, reason='INVALID_MOTION_INPUT'))
  assert not core.observation_qualifiers
  for i in (7, 8):
    stamp = NOW+(i-6)*PERIOD
    monkeypatch.setattr(marker_receiver.time, 'monotonic_ns', lambda: stamp)
    value = Motion(time_ns=stamp, car_ns=stamp, sensor_ns=stamp, checked_ns=stamp,
                   speed=20., curvature_error=.005, reason=None)
    core.set_motion(value)
    core.consume(NS(valid=True, logMonoTime=stamp, can=[NS(address=a, dat=d, src=b) for a, d, b in frames(core, i)]), stamp)
    tracker = core.observation_qualifiers[4]
    if i == 7:
      assert tracker.count == 1
      assert tracker.report['eligibility_restart'] == (NOW, 'INVALID_MOTION_INPUT')
      for _ in range(20):
        core.set_motion(value)
      assert tracker.count == 1
    else:
      assert tracker.count == 2 and tracker.report['eligibility_restart'] is None
    assert len(core.observation_breaks) <= 40
