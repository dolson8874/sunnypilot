"""Fixed readout cells and explicit below-viewport proxies, never radar correction."""
import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.landrover.marker_edge_layout import bottom_proxy
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, draw, snapshot, NOW

scene = marker_scene


@pytest.mark.parametrize('metric', (True, False))
def test_missing_or_changing_radar_never_reflows_other_readout_columns(scene, metric):
  scene.widget.distance_comparison = True
  bounds = scene.widget._readout_bounds(scene.rect)
  layouts = []
  for distance in (2.2, 30., 99.9, None, 120.):
    target = scene.target._replace(distance=distance) if distance is not None else None
    layouts.append(scene.widget._readout_layout(bounds, scene.target, target, comparison=True, metric=metric))
  first = {(c[0], c[1]): (c[6][0], c[6][1], c[5]) for c in layouts[0]['cells']}
  for layout in layouts:
    assert (layout['bounds'].x, layout['bounds'].y, layout['bounds'].width, layout['bounds'].height) == (bounds.x, bounds.y, bounds.width, bounds.height)
    assert {(c[0], c[1]): (c[6][0], c[6][1], c[5]) for c in layout['cells']} == first
  assert [c[3] for c in layouts[3]['cells'] if c[0] == 'radar'] == ['-', '-']


def project_below(rect, *, side=1000., y=None):
  def project(*args, audit=None):
    if audit is not None:
      audit.update(reason='OUTSIDE_PROJECTION_CLIP', source='lane_ground', ground_height_m=1.4,
                   unclipped_anchor=(side, y if y is not None else rect.y+rect.height+200.))
    return None
  return project


def test_below_viewport_primary_has_explicit_proxy_line_and_original_anchor(scene):
  scene.sm['radarState'].leadOne.present = False
  scene.renderer.project_defender_lead = project_below(scene.rect)
  p = draw(scene)
  item = next(i for i in p['latest']['items'] if i['role'] == 'radar')
  assert item['triangle'][0] and item['numbers'][0]
  from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
  item = next(i for i in bounded_record(scene.widget._journal_pending)['render']['latest']['items'] if i['role'] == 'radar')
  edge = item['projection']['edge_proxy']
  assert edge['kind'] == 'below_viewport_proxy' and edge['connector_drawn']
  assert item['projected_anchor'] == edge['original_anchor']
  assert item['triangle'][3] == edge['display_anchor']
  assert item['triangle'][3] != item['projected_anchor']
  assert item['label'][0] and '*' in item['label'][2]
  assert scene.calls['draw_line_ex'].called
  assert item['target']['distance'] == scene.target.distance  # Not a changed range/origin.


@pytest.mark.parametrize('failure', ('expired', 'empty', 'calibration', 'warning', 'left', 'top', 'ground'))
def test_proxy_never_revives_invalid_or_unprojectable_observations(scene, failure):
  scene.renderer.project_defender_lead = project_below(scene.rect)
  if failure == 'expired':scene.widget._snapshot = snapshot((scene.target._replace(valid_until_ns=NOW-1),))
  if failure == 'empty':scene.widget._snapshot = snapshot(())
  if failure == 'calibration':scene.widget.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
  if failure == 'warning':
    scene.widget.suppress('ALERT_PRIORITY')
    assert not scene.widget._render_pending[1][0][8]
    return
  if failure == 'left':scene.renderer.project_defender_lead = project_below(scene.rect, side=scene.rect.x-10.)
  if failure == 'top':scene.renderer.project_defender_lead = project_below(scene.rect, y=scene.rect.y-100.)
  if failure == 'ground':
    def no_ground(*args, audit=None):
      if audit is not None:audit.update(reason='NO_CONFIDENT_GROUND_SUPPORT')
      return None
    scene.renderer.project_defender_lead = no_ground
  p = draw(scene)
  assert not next(i for i in p['latest']['items'] if i['role'] == 'radar')['triangle'][0]


def test_bottom_placement_avoids_protected_overlays_and_fails_when_no_space():
  rect = rl.Rectangle(0., 0., 1920., 1080.)
  protected = [rl.Rectangle(940., 990., 120., 90.)]
  edge = bottom_proxy((1000., 1400.), rect, (56., 44.), protected)
  assert edge is not None
  assert not rl.check_collision_recs(rl.Rectangle(edge['display_anchor'][0]-28., edge['display_anchor'][1]-44., 56., 44.), protected[0])
  assert bottom_proxy((1000., 1400.), rect, (56., 44.), [rect]) is None


def test_all_slot_proxy_attempts_keep_bounded_json_and_current_original_fields(scene):
  import json
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import install_all_slots
  from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
  install_all_slots(scene)
  scene.renderer.project_defender_lead = project_below(scene.rect)
  draw(scene, all_slots=True)
  record = bounded_record(scene.widget._journal_pending)
  assert record is not None and len(json.dumps(record, allow_nan=False).encode()) <= 131072
  assert len(record['render']['latest']['items']) <= 41
  for item in record['render']['latest']['items']:
    edge = (item.get('projection') or {}).get('edge_proxy')
    if edge and item['triangle'][0]:
      assert item['projected_anchor'] == edge['original_anchor']
      assert edge['display_anchor'] != edge['original_anchor']


def test_proxy_mode_and_edge_connector_changes_are_transitions_not_every_coordinate():
  from openpilot.selfdrive.ui.landrover.marker_diagnostics import RenderDiagnostics, Item, Element
  diagnostic = RenderDiagnostics()
  def record(projection):
    item = Item('radar', None, triangle=Element(drawn=True, reason=None), projection=projection)
    diagnostic.record(NOW, NOW, NOW, NOW, True, False, None, (item,))
    return diagnostic.sequence
  assert record({}) == 1
  assert record({'edge_proxy': {'connector_drawn': True, 'connector_reason': None}}) == 2
  assert record({'edge_proxy': {'connector_drawn': True, 'connector_reason': None, 'display_anchor': (10., 20.)}}) == 2
  assert record({'edge_proxy': {'connector_drawn': False, 'connector_reason': 'PROTECTED_OVERLAY'}}) == 3


def returned_below(rect, *, x=935.18, y=1092.62):
  def project(*args, audit=None):
    if audit is not None:
      audit.update(reason=None, source='lane_ground', ground_height_m=1.4)
    return x, y
  return project


def test_04a_expanded_clip_information_failure_tries_existing_bottom_proxy(scene):
  from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
  scene.rect = rl.Rectangle(30., 30., 2100., 1020.)
  scene.sm['radarState'].leadOne.present = False
  scene.renderer.project_defender_lead = returned_below(scene.rect)
  draw(scene, bottom_debug=True, right_debug=True)
  item = next(i for i in bounded_record(scene.widget._journal_pending)['render']['latest']['items'] if i['role'] == 'radar')
  assert item['triangle'][0] and item['numbers'][0]
  p = item['projection']; edge = p['edge_proxy']
  assert p['information_proxy_reason'] == 'INFORMATION_OVERLAY_NO_SPACE'
  assert edge['kind'] == 'below_viewport_proxy' and edge['connector_drawn']
  assert p['anchor'] == edge['original_anchor'] == [935.18, 1092.62]
  assert item['triangle'][3] == edge['display_anchor'] != edge['original_anchor']
  assert item['target']['distance'] == scene.target.distance


@pytest.mark.parametrize('failure', ('expired', 'empty', 'calibration', 'warning', 'left', 'right', 'top', 'ground', 'no_space'))
def test_returned_below_projection_cannot_bypass_current_or_placement_guards(scene, failure):
  scene.renderer.project_defender_lead = returned_below(scene.rect)
  if failure == 'expired': scene.widget._snapshot = snapshot((scene.target._replace(valid_until_ns=NOW-1),))
  if failure == 'empty': scene.widget._snapshot = snapshot(())
  if failure == 'calibration': scene.widget.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
  if failure == 'left': scene.renderer.project_defender_lead = returned_below(scene.rect, x=scene.rect.x-10.)
  if failure == 'right': scene.renderer.project_defender_lead = returned_below(scene.rect, x=scene.rect.x+scene.rect.width+10.)
  if failure == 'top': scene.renderer.project_defender_lead = project_below(scene.rect, y=scene.rect.y-100.)
  if failure == 'ground': scene.renderer.project_defender_lead = lambda *args, **kwargs: None
  if failure == 'no_space':
    scene.widget._full_mode_reserved = lambda *args: [scene.rect]
  p = draw(scene, bottom_debug=True, right_debug=True, alert_height=150. if failure == 'warning' else 0.)
  assert not next(i for i in p['latest']['items'] if i['role'] == 'radar')['triangle'][0]
