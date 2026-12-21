"""Pure cache checks may be reused; current draw validity and source never are."""
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from openpilot.selfdrive.ui.landrover.marker_costs import CaptureCadence
from openpilot.selfdrive.ui.landrover.marker_projection import GroundSurface


def test_transform_reuse_rechecks_inplace_changes_and_clip_each_call():
  surface=GroundSurface(np.array([[0.,0.,0.],[100.,0.,0.]]),(),(),(),0.)
  matrix=np.array([[0.,1.,0.],[0.,0.,1.],[1.,0.,0.]])
  clip=NS(x=-100.,y=-100.,width=200.,height=200.)
  real=np.linalg.det
  with patch('openpilot.selfdrive.ui.landrover.marker_projection.np.linalg.det',wraps=real) as det:
    for i in range(40):assert surface.project(10.+i,0.,1.5,matrix,clip) is not None
    assert det.call_count == 1
    assert surface.project(10.,0.,1.5,matrix,None) is None
    matrix[2,0]=0.
    audit={};assert surface.project(10.,0.,1.5,matrix,clip,audit=audit) is None
    assert audit['reason']=='INVALID_PROJECTION_TRANSFORM' and det.call_count==2
    matrix[2,0]=1.
    assert surface.project(10.,0.,1.5,matrix,clip) is not None
    assert det.call_count==3
    matrix[0,0]=float('nan')
    assert surface.project(10.,0.,1.5,matrix,clip) is None


def test_capture_cadence_is_bounded_but_source_clock_restart_and_final_stop_capture():
  cadence=CaptureCadence()
  accepted=[n for n in range(0,1_000_000_000,10_000_000) if cadence.due(n)]
  assert accepted==list(range(0,1_000_000_000,100_000_000))
  assert cadence.captured==10 and cadence.coalesced==90
  assert cadence.due(1) and cadence.due(2,force=True)


from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, NOW
scene=marker_scene


def test_live_journal_caps_context_but_keeps_current_draw_and_warning(scene,monkeypatch):
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  clock=[NOW]
  monkeypatch.setattr(markers.time,'monotonic_ns',lambda:clock[0])
  w=scene.widget
  w._journal=NS(report=lambda:{'state':'test'})
  w.draw(scene.rect,scene.renderer,scene.sm)
  pending=w._journal_pending
  draw=w._render_diagnostics.draw_sequence
  for i in range(1,5):
    clock[0]=NOW+i*20_000_000
    w.draw(scene.rect,scene.renderer,scene.sm)
  assert w._journal_pending is pending and w._render_diagnostics.draw_sequence==draw+4
  # Freshness/visibility update every draw, even between context samples.
  w.suppress('WARNING_PRIORITY')
  assert w._render_pending[1][0][9]=='WARNING_PRIORITY'
  clock[0]=NOW+100_000_000
  w.suppress('WARNING_PRIORITY')
  assert w._journal_pending is not pending and w._journal_pending[1][0][9]=='WARNING_PRIORITY'
  latest=w._journal_pending
  w.stop()
  assert w._journal_pending is not latest and w._journal_pending[1][0][9]=='STOPPED'
  assert w._capture_cadence.coalesced>=4
  w._journal=None  # Fixture does not own a real recording worker.


def test_connection_broad_phase_matches_closed_segment_reference():
  from openpilot.selfdrive.ui.onroad.defender_lead_markers import DefenderLeadMarkers
  # Independent Liang-Barsky reference, including contact at boundaries.
  def reference(a,b,r,padding):
    lo=(r[0]-padding,r[1]-padding);hi=(r[0]+r[2]+padding,r[1]+r[3]+padding)
    t0,t1=0.,1.
    for i in (0,1):
      delta=b[i]-a[i]
      if abs(delta)<1e-9:
        if not lo[i]<=a[i]<=hi[i]:return None
      else:
        v=sorted(((lo[i]-a[i])/delta,(hi[i]-a[i])/delta))
        t0,t1=max(t0,v[0]),min(t1,v[1])
        if t0>t1:return None
    return t0,t1
  rng=np.random.default_rng(108)
  for _ in range(5000):
    a,b=rng.uniform(-100.,100.,(2,2));r=(*rng.uniform(-100.,100.,2),*rng.uniform(0.,20.,2))
    assert DefenderLeadMarkers._segment_rect_interval(a,b,r,2.)==reference(a,b,r,2.)
  for a,b in (((0.,0.),(0.,10.)),((-2.,-2.),(-2.,12.)),((5.,5.),(5.,5.))):
    assert DefenderLeadMarkers._segment_rect_interval(a,b,(0.,0.,10.,10.),2.)==reference(a,b,(0.,0.,10.,10.),2.)
