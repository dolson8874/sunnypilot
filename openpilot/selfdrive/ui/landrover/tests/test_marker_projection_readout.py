import raylib_nb as rl
import pytest

from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import (
  NOW, draw, payload, scene as marker_scene, snapshot,
)

scene = marker_scene


@pytest.mark.parametrize('reason', ['NO_CONFIDENT_GROUND_SUPPORT', 'OUTSIDE_VIEW', 'CALIBRATION_UNAVAILABLE'])
def test_fresh_qualified_numbers_are_independent_of_marker_projection(scene, reason):
  if reason == 'CALIBRATION_UNAVAILABLE':
    scene.widget.projection_gate_reason = reason
  else:
    def project(*args, audit=None):
      if audit is not None: audit['reason'] = reason
      return None
    scene.renderer.project_defender_lead = project
  p = draw(scene)
  radar = next(i for i in p['latest']['items'] if i['role'] == 'radar')
  assert radar['target']['time_ns'] == scene.target.time_ns
  assert radar['target']['distance'] == 30.
  assert radar['numbers'][:3] == [True, None, '25.9']
  assert not radar['triangle'][0] and radar['triangle'][1] == reason
  assert scene.widget._emphasis.report['count'] == 2
  assert scene.widget._highlighted is None
  # A repeated valid snapshot is not an additional accepted scan.
  draw(scene)
  assert scene.widget._emphasis.report['count'] == 2
  scene.widget.projection_gate_reason = None
  scene.renderer.project_defender_lead = lambda *a, **kw: (1000., 540.)
  assert next(i for i in draw(scene)['latest']['items'] if i['role'] == 'radar')['triangle'][0]


def test_projection_failure_never_preserves_numbers_after_expiry_or_alert(scene):
  scene.widget.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
  draw(scene)
  scene.widget._snapshot = snapshot((scene.target._replace(valid_until_ns=NOW-1),))
  radar = next(i for i in draw(scene)['latest']['items'] if i['role'] == 'radar')
  assert radar['target'] is None and radar['numbers'][2] == '-'
  scene.widget.suppress('ALERT_PRIORITY')
  assert payload(scene.widget)['latest']['gate'] == 'ALERT_PRIORITY'


def test_general_marker_bodies_are_reserved_before_lead_slot_number_placement(scene):
  other = scene.target._replace(slot=5, distance=58.)
  scene.widget._snapshot = snapshot((scene.target, other))
  p = draw(scene, show_surrounding=True)
  radar = next(i for i in p['latest']['items'] if i['role'] == 'radar')
  ordinary = next(i for i in p['latest']['items'] if i['role'] == 'surrounding')
  assert ordinary['triangle'][0]
  if radar['label'][0]:
    assert not rl.check_collision_recs(rl.Rectangle(*ordinary['triangle'][4]), rl.Rectangle(*radar['label'][4]))


def test_protected_region_rejection_keeps_bounded_actual_blocker_metadata(scene):
  audit = {}
  reserved = [rl.Rectangle(980., 490., 100., 70.)]
  result = scene.widget._visible_surrounding((scene.target,), None, reserved, NOW, scene.rect, scene.renderer,
                                            audit=audit, reservation_kinds=['alert_or_bottom_debug'])
  assert not result
  assert audit[4]['reason'] == 'NORMAL_LAYOUT_OVERLAP'
  assert audit[4]['blocked_by'] == [('alert_or_bottom_debug', (980., 490., 100., 70.))]
