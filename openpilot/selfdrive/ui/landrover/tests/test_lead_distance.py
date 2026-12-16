import math
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from openpilot.selfdrive.ui.landrover.lead_distance import read_lead_one
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import NOW, install_all_slots, scene as marker_scene
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS

scene = marker_scene


def install(sm, distance=42., stamp=NOW):
  sm['radarState'] = NS(mdMonoTime=stamp-100, leadOne=NS(present=True, dRel=distance, yRel=.8, vRel=-2., radar=False))
  sm.valid = {**sm.valid, 'radarState': True}
  sm.logMonoTime = {**sm.logMonoTime, 'radarState': stamp}
  sm.recv_frame = {'radarState': 25}
  return sm


def record(scene, **kwargs):
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, **kwargs)
  return bounded_record(scene.widget._journal_pending)


def test_debug_distance_speed_and_position_preserved(scene):
  result = read_lead_one(install(scene.sm, 41.2), NOW, 20)
  assert result.distance_m == 41.2 and result.event_ns == NOW and result.reason is None
  assert result.relative_speed_mps == -2. and result.lateral_m == .8
  assert result.record()['source'] == 'radarState.leadOne'
  assert result.target.time_ns == NOW and result.target.distance == 41.2


@pytest.mark.parametrize('distance', [0., -1., math.nan, math.inf, -math.inf])
def test_reject_invalid_distance(scene, distance):
  assert read_lead_one(install(scene.sm, distance), NOW).reason == 'INVALID_PROCESSED_DISTANCE'


@pytest.mark.parametrize('age,accepted', [(0, True), (SCAN_TIMEOUT_NS-100, True), (SCAN_TIMEOUT_NS+1, False), (-1, False)])
def test_expiry_and_future(scene, age, accepted):
  result = read_lead_one(install(scene.sm, stamp=NOW-age), NOW)
  assert (result.target is not None) == accepted


def test_event_boundary_and_model_input_freshness(scene):
  install(scene.sm, stamp=NOW-SCAN_TIMEOUT_NS)
  scene.sm['radarState'].mdMonoTime = scene.sm.logMonoTime['radarState']
  assert read_lead_one(scene.sm, NOW).target is not None
  install(scene.sm)
  scene.sm['radarState'].mdMonoTime = NOW-SCAN_TIMEOUT_NS-1
  assert read_lead_one(scene.sm, NOW).reason == 'STALE_RADAR_MODEL_INPUT'
  scene.sm['radarState'].mdMonoTime = NOW+1
  assert read_lead_one(scene.sm, NOW).reason == 'STALE_RADAR_MODEL_INPUT'
  scene.sm['radarState'].mdMonoTime = 0
  assert read_lead_one(scene.sm, NOW).model_input_ns is None


def test_missing_invalid_absent_and_previous_onroad(scene):
  scene.sm.valid = {**scene.sm.valid, 'radarState': False}
  assert read_lead_one(scene.sm, NOW).reason == 'INVALID_RADAR_STATE'
  install(scene.sm)
  scene.sm['radarState'].leadOne.present = False
  assert read_lead_one(scene.sm, NOW).reason == 'NO_PROCESSED_LEAD'
  scene.sm['radarState'].leadOne.present = True
  assert read_lead_one(scene.sm, NOW, 26).reason == 'OLD_ONROAD_RADAR_STATE'
  scene.sm.recv_frame.clear()
  assert read_lead_one(scene.sm, NOW, 20).target is None
  scene.sm.pop('radarState')
  assert read_lead_one(scene.sm, NOW).reason == 'RADAR_STATE_UNAVAILABLE'


@pytest.mark.parametrize('metric,text,speed', [(True, '42.0', '-2.0'), (False, '137.8', '-4.5')])
def test_all_green_values_and_marker_come_from_one_observation(scene, metric, text, speed):
  install(scene.sm)
  # Contradictory direct-model values must not leak into either row or marker.
  scene.model.leadsV3[0].x[0] = 90.
  scene.model.leadsV3[0].v[0] = 70.
  result = record(scene, metric=metric)
  cells = [c for c in result['context']['readout_cells'] if c['role'] == 'model']
  assert [c['text'] for c in cells] == [text, speed] and all(c['reason'] is None for c in cells)
  item = next(i for i in result['render']['latest']['items'] if i['role'] == 'model')
  assert item['target']['distance'] == 42. and item['target']['speed'] == -2.
  assert item['target']['lateral'] == .8 and item['triangle'][0]
  expected = scene.renderer.project_defender_lead(42.+1.52, .8)
  assert item['projected_anchor'] == pytest.approx(expected)
  lead = result['context']['lead_one']
  assert lead['numbers_drawn'] and lead['marker_drawn'] and lead['event_ns'] == NOW and lead['distance_m'] == 42.
  assert result['lead_source_revision'] == 2 and scene.widget._markers[1] is scene.target
  assert result['lead_distance_comparison']['model_distance_m'] == 42.
  assert result['lead_distance_comparison']['green_source'] == 'radarState.leadOne'


def test_lead_changes_and_expiry_do_not_reselect_can_candidate(scene, monkeypatch):
  from openpilot.selfdrive.ui.landrover.radar_motion import select_motion_target
  selector = Mock(wraps=select_motion_target)
  monkeypatch.setattr(markers, 'select_motion_target', selector)
  install(scene.sm)
  record(scene)
  scene.sm['radarState'].leadOne.dRel = 44.
  result = record(scene)
  assert next(c['text'] for c in result['context']['readout_cells'] if c['role'] == 'model' and c['row'] == 0) == '44.0'
  scene.sm['radarState'].leadOne.present = False
  result = record(scene)
  assert result['render']['latest']['items'][0]['target'] is None
  install(scene.sm, stamp=NOW-SCAN_TIMEOUT_NS-1)
  result = record(scene)
  assert result['context']['lead_one']['reason'] == 'STALE_RADAR_STATE'
  assert not result['context']['lead_one']['numbers_drawn']
  assert selector.call_count == 1


@pytest.mark.parametrize('field,reason', [('yRel', 'INVALID_PROCESSED_LATERAL'), ('vRel', 'INVALID_PROCESSED_SPEED')])
def test_invalid_position_or_speed_preserves_valid_numbers_but_hides_marker(scene, field, reason):
  install(scene.sm)
  setattr(scene.sm['radarState'].leadOne, field, math.nan)
  result = record(scene)
  item = result['render']['latest']['items'][0]
  assert item['target'] is None and not item['triangle'][0] and item['numbers'][2] == '42.0'
  assert item['projection']['reason'] == reason
  cells = [c['text'] for c in result['context']['readout_cells'] if c['role'] == 'model']
  assert cells == ['42.0', '-' if field == 'vRel' else '-2.0']


def test_numbers_survive_ground_failure_and_warning_suppresses_everything(scene):
  install(scene.sm)
  scene.sm.valid['modelV2'] = False
  scene.widget.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
  result = record(scene)
  assert result['context']['lead_one']['numbers_drawn']
  assert all(not i['triangle'][0] for i in result['render']['latest']['items'])
  scene.widget.suppress('ALERT_PRIORITY')
  result = bounded_record(scene.widget._journal_pending)
  assert not result['context']['lead_one']['numbers_drawn'] and not result['context']['lead_one']['marker_drawn']
  assert not result['context']['readout_cells']


def test_full_slots_plus_processed_lead_stays_bounded(scene):
  install(scene.sm)
  install_all_slots(scene)
  from openpilot.selfdrive.ui.landrover.radar_motion import Motion
  scene.widget._motion = Motion()
  result = record(scene, all_slots=True)
  assert len(result['render']['latest']['items']) <= 41
  assert result['context']['lead_one']['numbers_drawn']
  item = next(i for i in result['render']['latest']['items'] if i['role'] == 'model')
  assert item['target']['distance'] == 42. and item['numbers'][2] == '42.0'


def test_real_producer_low_probability_lead_is_the_display_source(scene):
  from openpilot.cereal import messaging
  from openpilot.selfdrive.controls.radard import get_RadarState_from_vision
  lead = NS(prob=.55, x=[43.52], y=[.8], v=[9.], a=[0.])
  scene.model.leadsV3 = []
  event = messaging.new_message('radarState')
  event.radarState.leadOne = get_RadarState_from_vision(lead, 10., 10., lead.prob)
  install(scene.sm)
  scene.sm['radarState'] = event.radarState
  result = read_lead_one(scene.sm, NOW)
  assert result.distance_m == pytest.approx(42.) and result.relative_speed_mps == -1.
  assert result.lateral_m == pytest.approx(-.8) and result.radar_matched is False
  assert record(scene)['context']['lead_one']['marker_drawn']


def test_draw_freezes_one_observation_even_if_ui_subscription_changes_mid_draw(scene, monkeypatch):
  install(scene.sm)
  original = scene.widget._draw_leads
  def draw_then_receive(*args, **kwargs):
    result = original(*args, **kwargs)
    scene.sm['radarState'].leadOne.dRel = 80.
    scene.sm['radarState'].leadOne.vRel = 8.
    return result
  monkeypatch.setattr(scene.widget, '_draw_leads', draw_then_receive)
  result = record(scene)
  assert result['context']['lead_one']['distance_m'] == 42.
  assert [c['text'] for c in result['context']['readout_cells'] if c['role'] == 'model'] == ['42.0', '-2.0']
  item = result['render']['latest']['items'][0]
  assert item['target']['distance'] == 42. and item['target']['speed'] == -2.


def test_green_offscreen_is_hidden_without_discarding_numeric_observation(scene):
  install(scene.sm)
  scene.renderer.project_defender_lead = lambda *a, **kw: (-100., -100.)
  result = record(scene)
  assert result['context']['lead_one']['numbers_drawn'] and not result['context']['lead_one']['marker_drawn']
  assert result['render']['latest']['items'][0]['projection']['reason'] == 'OUTSIDE_VIEW'


def test_trial_yellow_and_other_colors_are_unchanged(scene):
  scene.widget.distance_comparison = True
  result = record(scene)
  cells = result['context']['readout_cells']
  assert next(c['color_rgba'] for c in cells if c['role'] == 'trial') == (255, 235, 65, 255)
  assert next(c['color_rgba'] for c in cells if c['role'] == 'model') == (45, 255, 85, 255)
  assert next(c['color_rgba'] for c in cells if c['role'] == 'radar') == (0, 220, 255, 255)


def test_distance_has_one_decimal_only_on_screen_json_preserves_source_precision(scene):
  install(scene.sm, 23.4731)
  result = record(scene)
  assert result['context']['lead_one']['distance_m'] == 23.4731
  item = result['render']['latest']['items'][0]
  assert item['numbers'][2] == '23.5' and item['target']['distance'] == 23.4731
