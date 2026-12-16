import math

import pytest

from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, select_motion_target
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, NOW

scene = marker_scene


def draw(scene, **kwargs):
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, **kwargs)
  return bounded_record(scene.widget._journal_pending)


@pytest.mark.parametrize('case', ['no_lead', 'unrelated_lead', 'short_path', 'invalid_path', 'expired_model'])
def test_model_changes_cannot_reselect_radar_and_model_expiry_only_hides_projection(scene, case):
  original = scene.target
  if case == 'no_lead': scene.model.leadsV3 = []
  if case == 'unrelated_lead': scene.model.leadsV3[0].x[0] = 80.
  if case == 'short_path': scene.model.position.x = [0., 1.]
  if case == 'invalid_path': scene.model.position.y = [math.nan]
  if case == 'expired_model': scene.sm.valid['modelV2'] = False
  record = draw(scene)
  assert scene.widget._markers[1] is original
  decision = record['selection']['decision']
  assert decision['selection_source'] == 'vehicle_motion_corridor'
  assert decision['motion']['model_lead_or_path_used'] is False
  assert not decision['paired']
  radar = next(i for i in record['render']['latest']['items'] if i['role'] == 'radar')
  assert radar['target']['distance'] == original.distance and radar['source'][1][0] == original.time_ns
  assert radar['numbers'][0] and radar['numbers'][2] == '30'
  if case == 'expired_model':
    assert not radar['triangle'][0]
    assert radar['projection']['reason'] == 'MODEL_GROUND_UNAVAILABLE'
    assert record['context']['projection_gate'] == 'MODEL_GROUND_UNAVAILABLE'
  else:
    assert radar['triangle'][0]


def test_calibration_failure_keeps_numeric_evidence_but_cannot_call_projection(scene):
  scene.widget.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
  scene.renderer.project_defender_lead = lambda *a, **kw: pytest.fail('Invalid calibration must not project')
  record = draw(scene, all_slots=True)
  radar = next(i for i in record['render']['latest']['items'] if i['role'] == 'radar')
  assert radar['numbers'][0] and not radar['triangle'][0]
  assert radar['projection']['reason'] == 'CALIBRATION_UNAVAILABLE'
  assert record['render']['latest']['gate'] is None


def test_missing_motion_has_no_model_fallback_and_preserves_general_slots(scene):
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import install_all_slots
  install_all_slots(scene)
  scene.widget._motion = Motion()
  record = draw(scene, all_slots=True)
  assert scene.widget._markers[1] is None
  assert record['selection']['decision']['selection_reason'] == 'NO_MOTION'
  assert len(record['render']['latest']['slots']) == 40
  assert any(i['role'] == 'surrounding' and i['label'][0] for i in record['render']['latest']['items'])


@pytest.mark.parametrize('field', ['speed', 'yaw', 'curvature', 'curvature_error', 'curvature_rate'])
def test_nonfinite_motion_cannot_admit_a_candidate(scene, field):
  import json
  from dataclasses import replace
  motion = replace(scene.widget._motion, **{field: math.nan})
  decision = {}
  assert select_motion_target((scene.target,), motion, NOW, decision=decision)[0] is None
  assert decision['selection_reason'] == 'INVALID_MOTION_VALUE'
  json.dumps(decision, allow_nan=False)


def test_unavailable_motion_observer_does_not_stop_raw_radar_receiver(scene, monkeypatch):
  from types import SimpleNamespace
  from unittest.mock import Mock
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  monkeypatch.setattr(markers, 'drop_realtime', lambda: None)
  monkeypatch.setattr(markers, 'MarkerJournal', lambda: SimpleNamespace(start=lambda: None, close=lambda: None, submit=lambda *a: False))
  monkeypatch.setattr(markers.messaging, 'SubMaster', Mock(side_effect=RuntimeError('observer unavailable')))
  monkeypatch.setattr(markers.messaging, 'sub_sock', lambda *a, **kw: object())
  monkeypatch.setattr(markers.cloudlog, 'exception', Mock())
  monkeypatch.setattr(markers.cloudlog, 'event', Mock())
  calls = []
  def receive(sock):
    calls.append(sock)
    scene.widget._stop.set()
    return None
  monkeypatch.setattr(markers.messaging, 'recv_one', receive)
  scene.widget._run()
  assert len(calls) == 1
  assert scene.widget._motion.reason == 'MOTION_OBSERVER_UNAVAILABLE'


def test_unknown_motion_record_does_not_invent_zero_sensor_measurements():
  record = Motion().record()
  assert record['yaw'] is record['speed'] is record['sensor_ns'] is record['source'] is None
  assert record['standstill'] is None


def test_projection_recovery_rediscovers_normal_slots_without_reselecting(scene):
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import snapshot
  other = scene.target._replace(slot=7, distance=35., lateral=3.)
  scene.widget._snapshot = snapshot((scene.target, other))
  before = draw(scene, show_surrounding=True)
  assert any(i['role'] == 'surrounding' for i in before['render']['latest']['items'])
  decision_ns = scene.widget._marker_decision_ns
  scene.widget.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
  draw(scene, show_surrounding=True)
  scene.widget.projection_gate_reason = None
  after = draw(scene, show_surrounding=True)
  assert any(i['role'] == 'surrounding' for i in after['render']['latest']['items'])
  assert scene.widget._marker_decision_ns == decision_ns


def test_missing_model_does_not_force_selection_on_every_ui_frame(scene, monkeypatch):
  from unittest.mock import Mock
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  selector = Mock(wraps=select_motion_target)
  monkeypatch.setattr(markers, 'select_motion_target', selector)
  scene.sm.valid['modelV2'] = False
  for _ in range(10):
    draw(scene)
  assert selector.call_count == 1
  assert scene.widget._markers[1] is scene.target
