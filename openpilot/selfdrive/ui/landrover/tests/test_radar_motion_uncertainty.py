from dataclasses import replace

import pytest

from openpilot.selfdrive.ui.landrover.radar_motion import Motion, select_motion_target
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion import NOW
from openpilot.selfdrive.ui.onroad.defender_radar import Target
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, snapshot

scene = marker_scene


def route03d_motion():
  # Route 03d/4, draw 291370458764ns: observed display inputs, not truth labels.
  return Motion(time_ns=NOW-29_525_461, car_ns=NOW-22_061_185, sensor_ns=NOW-45_662_083,
                speed=13.787166595458984, yaw=-.00009699980258480726, yaw_std=.015769767431908634,
                vehicle_yaw=-.00227455236017704, curvature=-.0000070355139261721575,
                curvature_error=.002287600910995396, curvature_rate=.0023326359715014153, reason=None)


def test_route03d_stable_22m_is_not_rejected_by_extrapolated_derivative(scene):
  target = Target(NOW-222_726_743, 22., 0., -.6, slot=21, valid_until_ns=NOW+277_273_257)
  original = tuple(target)
  audit = {}
  assert select_motion_target((target,), route03d_motion(), NOW, audit=audit)[0] is target
  row = audit['candidates'][0]
  assert row['reason'] == 'ELIGIBLE' and abs(row['motion_residual_m']) < .01
  assert row['corrected_distance_m'] == pytest.approx(17.92)
  # The unchanged curvature-error formula uses the new corrected range.
  assert row['uncertainty_envelope_m'] == pytest.approx(.7400580192128176)
  assert audit['corridor']['uncertainty_motion_age_s'] == pytest.approx(.045662083)
  assert tuple(target) == original
  scene.widget._snapshot = snapshot((target,))
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import prime_emphasis
  prime_emphasis(scene.widget, scene.widget._snapshot)
  scene.widget._motion = route03d_motion()
  original_green = scene.sm['radarState'].leadOne.dRel
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  record = bounded_record(scene.widget._journal_pending)
  radar = next(i for i in record['render']['latest']['items'] if i['role'] == 'radar')
  assert radar['triangle'][0] and radar['numbers'][2] == '17.9'
  assert radar['target'] == target._asdict()
  assert scene.sm['radarState'].leadOne.dRel == original_green


@pytest.mark.parametrize('changes', [{'curvature_error': .01}, {'curvature_rate': 1.},
                                     {'time_ns': NOW-150_000_001}, {'car_ns': NOW+1}])
def test_bad_motion_cannot_be_rescued_by_new_uncertainty_formula(changes):
  target = Target(NOW-20_000_000, 22., 0., 0., slot=21)
  assert select_motion_target((target,), replace(route03d_motion(), **changes), NOW)[0] is None


@pytest.mark.parametrize('sign', [-1., 1.])
def test_curved_corridor_does_not_pull_in_adjacent_traffic(sign):
  m = replace(route03d_motion(), curvature=sign*.005, yaw=sign*.1, speed=20.,
              curvature_error=.0002, curvature_rate=.001)
  center = sign*.005*20**2/(1+(1-(.005*20)**2)**.5)
  same = Target(NOW-20_000_000, 20., center, 0., slot=2)
  adjacent = same._replace(distance=18., lateral=center+sign*3.5, slot=1)
  assert select_motion_target((adjacent, same), m, NOW)[0] is same
