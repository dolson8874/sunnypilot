"""Layout before CPU paint calls, with bounded current connector routes."""
from unittest.mock import Mock

import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.landrover.marker_paint import PaintPlan, emit, connector_detour
from openpilot.selfdrive.ui.onroad.defender_lead_markers import DefenderLeadMarkers
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, draw

scene = marker_scene


def test_paint_is_deferred_in_order_and_overflow_does_not_paint_a_prefix():
  plan, fn = PaintPlan(), Mock()
  emit(plan, fn, 1)
  emit(plan, fn, 2)
  fn.assert_not_called()
  plan.flush()
  assert [c.args for c in fn.call_args_list] == [(1,), (2,)]
  assert plan.record()['executed'] == 2
  plan, fn = PaintPlan(), Mock()
  for i in range(plan.maximum+10): emit(plan, fn, i)
  assert len(plan.calls) == plan.maximum and plan.overflow
  with pytest.raises(ValueError): plan.flush()
  fn.assert_not_called()


def test_failed_paint_never_executes_later_commands():
  plan, later = PaintPlan(), Mock()
  plan.add(Mock(side_effect=RuntimeError('renderer failure')))
  plan.add(later)
  with pytest.raises(RuntimeError): plan.flush()
  later.assert_not_called()


def test_all_layout_and_lines_are_planned_before_any_paint(scene, monkeypatch):
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers

  class CheckedPlan(PaintPlan):
    def flush(self):
      assert self.calls and all(not c.called for c in scene.calls.values())
      assert not hasattr(scene.widget, '_ccm_comparison')
      super().flush()
  monkeypatch.setattr(markers, 'PaintPlan', CheckedPlan)
  draw(scene, show_surrounding=True)
  assert scene.calls['draw_triangle_fan'].called
  assert scene.widget._paint_report['commands'] == scene.widget._paint_report['executed']
  assert scene.widget._active_paint is None


def test_renderer_failure_does_not_publish_a_fully_drawn_record_and_next_frame_recovers(scene):
  scene.calls['draw_triangle_fan'].side_effect = RuntimeError('renderer failure')
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  assert scene.widget._render_pending is None and scene.widget._journal_pending is None
  assert scene.widget._render_diagnostics.failures == 1 and scene.widget._active_paint is None
  scene.calls['draw_triangle_fan'].side_effect = None
  draw(scene)
  assert scene.widget._render_pending is not None and scene.widget._journal_pending is not None


def test_bounded_detour_avoids_every_final_label_and_preserves_endpoints():
  start, end = (10., 50.), (90., 50.)
  blocked = ((40., 40., 20., 20.),)
  f = DefenderLeadMarkers._segment_rect_interval
  points = connector_detour(start, end, rl.Rectangle(0.,0.,100.,100.), blocked, f, 2.)
  assert points is not None and points[0] == start and points[-1] == end and len(points) <= 4
  assert all(f(a,b,r,2.) is None for a,b in zip(points,points[1:]) for r in blocked)
  assert connector_detour(start, end, rl.Rectangle(0.,0.,100.,100.), ((40.,0.,20.,100.),), f, 2.) is None
  assert connector_detour((float('nan'),50.), end, rl.Rectangle(0.,0.,100.,100.), blocked, f, 2.) is None


def test_number_placement_checks_current_proxy_line_before_it_is_painted(scene):
  plan, audit, placement = PaintPlan(), [], {}
  segment = ((1000.,490.),(1000.,540.))
  bounds = DefenderLeadMarkers._draw_slot_label(scene.target,(1000.,600.),scene.rect,[],rl.ORANGE,56.,
    alternates=True,audit=audit,placement_audit=placement,paint=plan,protected_segments=(segment,))
  assert bounds is not None and placement['used'] == 1
  assert DefenderLeadMarkers._segment_rect_interval(*segment,(bounds.x,bounds.y,bounds.width,bounds.height),2.) is None
  assert all(not c.called for c in scene.calls.values())
  plan.flush()
  assert scene.calls['draw_text_ex'].called


def test_proxy_line_reservations_are_bounded_and_cleared_with_suppression(scene):
  for i in range(200):
    scene.widget._protect_proxy_segment({'edge_proxy':{'display_anchor':(float(i),1.),'boundary_anchor':(float(i),2.)}})
  assert len(scene.widget._proxy_segments) <= 84
  scene.widget.suppress('ALERT_PRIORITY')
  assert scene.widget._proxy_segments == []
