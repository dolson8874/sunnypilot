"""Current unconfirmed annotations never become retained or selected leads."""
from dataclasses import replace

import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker, observation_key, unconfirmed_current_slot
from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, draw, NOW

scene = marker_scene


def ambiguous_snapshot(core):
  core.selection_validation = {'validated_ns': NOW, 'reason': 'UNCERTAINTY_OVERLAP_AMBIGUITY'}
  core.qualifier = EmphasisTracker()
  core.candidate_qualifiers = {}
  return (*core.snapshot(NOW), (*core.epoch, 0), core.qualification())


def test_current_normal_slot_is_distinct_from_selection_and_option_gated(scene, monkeypatch):
  core = receiver_scene(monkeypatch)
  w = scene.widget
  w._snapshot = (*core.snapshot(NOW), (*core.epoch, 0), core.qualification())
  w._motion = core.motion
  draw(scene, show_surrounding=True)
  assert w._highlighted.slot == 4
  w._snapshot = ambiguous_snapshot(core)
  w.distance_comparison = True
  draw(scene, show_surrounding=True)
  record = bounded_record(w._journal_pending)
  items = record['render']['latest']['items']
  item = next(i for i in items if i['role'] == 'radar_unconfirmed')
  assert w._highlighted is None and w._markers[1] is None
  assert item['triangle'][0] and item['label'][2] == '?04' and item['numbers'][0]
  assert w._journal_pending[2]['colors_rgba']['radar_unconfirmed'] == (255, 160, 25, 255)
  assert item['projection']['selection_eligible'] is False
  assert item['target']['distance'] == 30.
  assert sum(i['target'] is not None and i['target']['slot'] == 4 for i in items) == 1
  assert sum(i['role'] in ('surrounding', 'radar_unconfirmed') and i['triangle'][0] for i in items) <= 4
  assert record['lead_distance_comparison'] is None
  assert 'raw' not in w._ccm_comparison and w._ccm_comparison['reason'] == 'NO_QUALIFIED_PRIMARY'
  draw(scene, show_surrounding=False)
  assert w._unconfirmed_display is None
  assert not any(i['role'] == 'radar_unconfirmed' for i in bounded_record(w._journal_pending)['render']['latest']['items'])


@pytest.mark.parametrize('failure', ('epoch', 'publication', 'expired', 'motion', 'generation', 'reinitialized', 'pending', 'vacant', 'unqualified', 'unknown'))
def test_uncertainty_annotation_rejects_old_or_conflicting_evidence(monkeypatch, failure):
  core = receiver_scene(monkeypatch)
  snap = ambiguous_snapshot(core)
  target = snap[0][0]
  key = observation_key(snap, target)
  assert unconfirmed_current_slot(snap, core.motion, NOW, key) == target
  motion = core.motion
  changed = list(snap)
  changed[10] = {**snap[10]}
  if failure == 'epoch': changed[9] = (*core.epoch, 1)
  if failure == 'publication': changed[3] = snap[3]._replace(counter=(snap[3].counter+1) & 15)
  if failure == 'expired': changed[0] = tuple(t._replace(valid_until_ns=NOW-1) if t.slot == target.slot else t for t in snap[0])
  if failure == 'motion': motion = replace(motion, sensor_ns=1, time_ns=1)
  if failure in ('generation', 'reinitialized'):
    changed[7] = tuple(t._replace(**({'generation': t.generation+1} if failure == 'generation' else {'reinitialized': True})) if t.slot == target.slot else t for t in snap[7])
  if failure in ('pending', 'vacant'):
    changed[2] = tuple((('occupied', 'PENDING_CONFLICT') if failure == 'pending' else ('empty', None)) if i == target.slot else t for i, t in enumerate(snap[2]))
  if failure == 'unqualified': changed[10]['normal_display_slots'] = ()
  if failure == 'unknown': changed[10]['selection_validation'] = {'reason': 'INVALID_MOTION_INPUT'}
  assert unconfirmed_current_slot(tuple(changed), motion, NOW, key) is None


@pytest.mark.parametrize('location', ('bottom', 'right'))
def test_information_proxy_records_actual_projection_separately_from_annotation(scene, location):
  scene.sm['radarState'].leadOne.present = False
  point = (1000., 1050.) if location == 'bottom' else (2100., 500.)
  scene.renderer.project_defender_lead = lambda *args, **kwargs: point
  draw(scene, bottom_debug=location == 'bottom', right_debug=location == 'right')
  item = next(i for i in bounded_record(scene.widget._journal_pending)['render']['latest']['items'] if i['role'] == 'radar')
  edge = item['projection']['edge_proxy']
  assert item['triangle'][0] and edge['kind'] == 'information_overlay_proxy'
  assert item['projected_anchor'] == list(point) and edge['display_anchor'] != list(point)
  assert edge['connector_drawn']
  bounds = rl.Rectangle(*item['triangle'][4])
  assert not any(rl.check_collision_recs(bounds, r) for r in scene.widget._information_reserved)


def test_actual_warning_cannot_be_avoided_with_information_proxy(scene):
  scene.renderer.project_defender_lead = lambda *args, **kwargs: (1000., 1050.)
  draw(scene, bottom_debug=True, alert_height=150.)
  item = next(i for i in bounded_record(scene.widget._journal_pending)['render']['latest']['items'] if i['role'] == 'radar')
  assert not item['triangle'][0] and item['projection']['reason'] == 'ALERT_PRIORITY'
