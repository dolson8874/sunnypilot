"""Display-only assignment uses separate longitudinal and lateral bounds."""
from dataclasses import replace
import json
import math

import pytest

from openpilot.selfdrive.ui.landrover.radar_motion import select_motion_target
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import motion, NOW
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion_stationary import lifecycle
from openpilot.selfdrive.ui.onroad.defender_radar import Target


def select(targets, estimate=None, **kw):
  audit = {}
  result, paired = select_motion_target(targets, estimate or motion(curvature_error=.002), NOW,
                                        lifecycles=tuple(lifecycle(slot=t.slot) for t in targets), audit=audit, **kw)
  assert not paired
  return result, audit


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('distance', [41., 70., 150.])
def test_large_lateral_envelope_does_not_make_separate_longitudinal_intervals_overlap(side, distance):
  front = Target(NOW, 40., 0., 0., slot=4)
  other = front._replace(slot=5, distance=distance, lateral=side*2.)
  originals = (tuple(front), tuple(other))
  chosen, audit = select((front, other), motion(curvature_error=.005))
  assert chosen is front and audit['selection_status'] == 'trial'
  geometry = audit['assignment_geometry']
  assert geometry['method'] == 'axis_interval_intersection' and geometry['separated_farther_count'] == 1
  slot, gap, x_margin, _, y_margin = geometry['separated_farther'][0]
  assert slot == 5 and gap > x_margin and y_margin > x_margin
  assert (tuple(front), tuple(other)) == originals
  assert audit['motion']['model_lead_or_path_used'] is False


@pytest.mark.parametrize('distance', [30., 39.9, 40.3, 40.5])
@pytest.mark.parametrize('side', [-1, 1])
def test_closer_or_overlapping_longitudinal_alternative_still_blocks(distance, side):
  front = Target(NOW, 40., 0., 0., slot=4)
  other = front._replace(slot=5, distance=distance, lateral=side*2.)
  chosen, audit = select((front, other), motion(curvature_error=.005))
  assert chosen is None
  assert audit['selection_reason'] == 'UNCERTAINTY_OVERLAP_AMBIGUITY'
  assert audit['ambiguity_summary']['reason'] == 'POSSIBLY_CLOSER_CORRIDOR_OVERLAP'


@pytest.mark.parametrize('sign', [-1, 1])
def test_curved_path_and_real_in_corridor_order_uncertainty_are_preserved(sign):
  k = sign*.004
  def center(x):
    return k*x*x/(1+math.sqrt(1-(k*x)**2))
  front = Target(NOW, 30., center(30.), 0., slot=4)
  other = front._replace(slot=5, distance=33., lateral=center(33.)+sign*2.)
  estimate = replace(motion(curvature_error=.002), curvature=k, yaw=k*20.)
  assert select((front, other), estimate)[0] is front
  close = front._replace(slot=6, distance=30.2, lateral=center(30.2))
  chosen, audit = select((front, close), estimate)
  assert chosen is None and audit['selection_reason'] == 'ORDER_INTERVAL_AMBIGUITY'


def test_separation_diagnostics_are_bounded_and_do_not_claim_all_alternatives_are_stored():
  front = Target(NOW, 40., 0., 0., slot=0)
  targets = (front, *(front._replace(slot=i, distance=40.+i, lateral=2.) for i in range(1, 40)))
  chosen, audit = select(targets, motion(curvature_error=.005))
  assert chosen is front
  geometry = audit['assignment_geometry']
  assert geometry['separated_farther_count'] == 39
  assert len(geometry['separated_farther']) == 4 and geometry['omitted'] == 35
  assert len(json.dumps(geometry, allow_nan=False)) < 1200


@pytest.mark.parametrize('change', [{'valid_until_ns': NOW-1}, {'stable': False}, {'distance': float('nan')}])
def test_axis_correction_does_not_make_expired_unstable_or_invalid_target_a_candidate(change):
  front = Target(NOW, 40., 0., 0., slot=4)._replace(**change)
  assert select((front,))[0] is None


def test_exact_axis_boundary_is_not_promoted_by_rounding():
  front = Target(NOW, 40., 0., 0., slot=4)
  other = front._replace(slot=5, distance=40.5, lateral=2.)
  assert select((front, other), motion(curvature_error=.005))[0] is None
  assert select((front, other._replace(distance=40.500001)), motion(curvature_error=.005))[0] is front


def test_previous_assignment_policy_ipc_cannot_be_mixed_with_new_ui():
  import pickle
  import socket
  from openpilot.selfdrive.ui.landrover import marker_receiver
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  try:
    left.send(pickle.dumps((4, NOW, None, None, {}, {})))
    with pytest.raises(ValueError):
      marker_receiver.receive_latest(right)
  finally:
    left.close()
    right.close()
