from unittest.mock import Mock

import raylib_nb as rl
import pytest

from openpilot.selfdrive.ui.onroad.defender_lead_markers import (
  CONNECTOR_WIDTH, RADAR_COLOR, SURROUNDING_COLOR, DefenderLeadMarkers, LabelConnection,
)
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import draw, install_all_slots, scene as scene


def request(slot=0, anchor=(100., 100.), bounds=(80., 20., 40., 30.), *, owner=None, adjacent=False):
  return LabelConnection(slot, anchor, bounds, SURROUNDING_COLOR, owner, adjacent)


def test_displaced_label_line_uses_original_anchor_and_same_color(monkeypatch):
  line = Mock()
  monkeypatch.setattr(rl, 'draw_line_ex', line)
  result = DefenderLeadMarkers._draw_connections([request()], [rl.Rectangle(80., 20., 40., 30.)])[0]
  assert result.drawn and result.reason is None
  assert result.start == (100., 98.) and result.end == (100., 52.)
  outline, colored = line.call_args_list
  assert outline.args[2:] == (CONNECTOR_WIDTH + 2., rl.BLACK)
  assert colored.args[2:] == (CONNECTOR_WIDTH, SURROUNDING_COLOR)
  assert (colored.args[0].x, colored.args[0].y) == result.start
  assert (colored.args[1].x, colored.args[1].y) == result.end


@pytest.mark.parametrize('adjacent,bounds', [(False,(80.,70.,40.,30.)), (True,(80.,20.,40.,30.))])
def test_attached_or_standard_lead_label_has_no_unnecessary_line(monkeypatch, adjacent, bounds):
  line = Mock()
  monkeypatch.setattr(rl, 'draw_line_ex', line)
  result = DefenderLeadMarkers._draw_connections([request(bounds=bounds,adjacent=adjacent)], [])[0]
  assert not result.drawn and result.reason == 'ADJACENT'
  line.assert_not_called()


@pytest.mark.parametrize('obstacle', [(90.,65.,20.,10.), (98.,60.,1.,10.), (85.,95.,30.,20.)])
def test_connectors_do_not_cross_protected_overlays_or_anchors_inside_labels(monkeypatch, obstacle):
  line = Mock()
  monkeypatch.setattr(rl, 'draw_line_ex', line)
  result = DefenderLeadMarkers._draw_connections([request()], [rl.Rectangle(*obstacle)])[0]
  assert not result.drawn and result.reason == 'PROTECTED_OVERLAY'
  line.assert_not_called()


def test_owner_triangle_is_clipped_but_other_triangle_is_still_protected(monkeypatch):
  line = Mock()
  monkeypatch.setattr(rl, 'draw_line_ex', line)
  owner = (80.,60.,40.,40.)
  requested = request(anchor=(100.,100.),bounds=(80.,0.,40.,30.),owner=owner)
  result = DefenderLeadMarkers._draw_connections([requested], [rl.Rectangle(*owner)])[0]
  assert result.drawn and result.start[1] < owner[1] - 2.
  assert DefenderLeadMarkers._segment_rect_interval(result.start,result.end,owner,2.) is None
  line.reset_mock()
  result = DefenderLeadMarkers._draw_connections([requested], [rl.Rectangle(*owner),rl.Rectangle(90.,40.,20.,5.)])[0]
  assert not result.drawn and result.reason == 'PROTECTED_OVERLAY'
  line.assert_not_called()


def test_line_is_checked_against_a_later_slots_label(monkeypatch):
  line = Mock()
  monkeypatch.setattr(rl, 'draw_line_ex', line)
  result = DefenderLeadMarkers._draw_connections([request()], [rl.Rectangle(80.,20.,40.,30.),rl.Rectangle(90.,70.,20.,10.)])[0]
  assert not result.drawn and result.reason == 'PROTECTED_OVERLAY'


def test_zero_slot_and_multiple_colors_are_independent(monkeypatch):
  line = Mock()
  monkeypatch.setattr(rl, 'draw_line_ex', line)
  red = LabelConnection(4,(200.,100.),(180.,20.,40.,30.),RADAR_COLOR)
  results = DefenderLeadMarkers._draw_connections([request(),red],[])
  assert results[0].drawn and results[4].drawn
  assert [c.args[-1] for c in line.call_args_list] == [rl.BLACK,SURROUNDING_COLOR,rl.BLACK,RADAR_COLOR]


@pytest.mark.parametrize('point', [(float('nan'),100.), (100.,float('inf'))])
def test_nonfinite_connector_does_not_reach_gpu(monkeypatch, point):
  line = Mock()
  monkeypatch.setattr(rl,'draw_line_ex',line)
  result = DefenderLeadMarkers._draw_connections([request(anchor=point)],[])[0]
  assert not result.drawn and result.reason == 'INVALID_GEOMETRY'
  line.assert_not_called()


def test_all_slot_connectors_are_bounded_and_record_actual_draw_calls(scene):
  install_all_slots(scene)
  p = draw(scene,all_slots=True)
  drawn = [item['connector'] for item in p['latest']['items'] if item['connector'][0]]
  assert drawn
  assert len(drawn) <= 40
  assert scene.calls['draw_line_ex'].call_count == 2 * len(drawn)
  assert p['connector_columns'] == ['drawn','reason','start','end']
  for line in drawn:
    assert line[1] is None and line[2] is not None and line[3] is not None


def test_normal_slot_labels_use_clipped_connectors_for_separate_small_markers(scene):
  extra = scene.target._replace(slot=7,distance=40.,lateral=3.)
  original = scene.widget._snapshot
  scene.widget._snapshot = ((scene.target,extra),original[1],original[2],*original[3:])
  p = draw(scene,show_surrounding=True)
  ordinary = [item for item in p['latest']['items'] if item['role'] == 'surrounding']
  assert any(item['triangle'][0] and item['connector'][0] for item in ordinary)
  scene.calls['draw_line_ex'].assert_called()


def test_existing_diagnostic_array_shapes_are_preserved(scene):
  install_all_slots(scene)
  p = draw(scene,all_slots=True)
  assert len(p['element_columns']) == 5
  assert len(p['transition_item_columns']) == 8
  for event in p['transitions']:
    assert len(event) == 9
    assert all(len(state) == 8 for state in event[4])
    assert all(len(item) == 8 for item in event[5])
  assert [event[0] for event in p['transitions']] == [event[0] for event in p['transition_connectors']]
