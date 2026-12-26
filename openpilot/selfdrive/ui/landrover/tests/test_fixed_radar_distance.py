"""One user-selected range basis, original observations and permissions preserved."""
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from openpilot.selfdrive.ui.landrover.distance_comparison import candidate_distance, forward_distance, distance_basis
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, select_motion_target
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, NOW, draw

scene = marker_scene


@pytest.mark.parametrize('raw,expected', [(4.08,0.),(4.07,-.01),(4.09,.01),(6.9,2.82),(23.6,19.52),(30.,25.92),(100.,95.92)])
def test_fixed_distance_exact_vectors_and_no_clamping(raw,expected):
  assert candidate_distance(raw)==pytest.approx(expected,abs=1e-12)
  assert (forward_distance(raw) is not None)==(expected>0)


@pytest.mark.parametrize('raw',[None,0.,-1.,float('nan'),float('inf')])
def test_missing_invalid_wire_range_is_not_turned_into_a_forward_point(raw):
  assert candidate_distance(raw) is None and forward_distance(raw) is None


def test_readout_projection_and_selector_share_one_value_and_keep_original_target(scene):
  w=scene.widget;raw=tuple(scene.target);draw(scene)
  record=bounded_record(w._journal_pending);radar=next(i for i in record['render']['latest']['items'] if i['role']=='radar')
  cell=next(c for c in record['context']['readout_cells'] if c['role']=='radar' and c['quantity']=='distance')
  row=record['selection']['sample']['candidates'][0]
  assert cell['text']=='25.9' and cell['raw_distance_m']==30. and cell['corrected_distance_m']==pytest.approx(25.92)
  assert row['distance_m']==30. and row['corrected_distance_m']==pytest.approx(25.92)
  assert radar['target']['distance']==30. and tuple(scene.target)==raw
  assert radar['projection']['radar_corrected_distance_m']==pytest.approx(25.92)
  assert radar['projected_anchor']==pytest.approx(scene.renderer.project_defender_lead(27.44,scene.target.lateral))
  assert w._calculated_candidate is scene.target and record['radar_distance_basis']==distance_basis()
  assert record['context']['lead_one']['distance_m']==30.  # Model lead is never offset.


@pytest.mark.parametrize('raw',[1.,4.07,4.08])
def test_nonpositive_corrected_range_has_no_candidate_or_projection_but_keeps_raw_audit(scene,raw):
  target=scene.target._replace(distance=raw)
  motion=Motion(time_ns=NOW,car_ns=NOW,speed=20.,reason=None)
  audit={};decision={}
  assert select_motion_target((target,),motion,NOW,audit=audit,decision=decision)[0] is None
  row=audit['candidates'][0]
  assert row['reason']=='INVALID_RADAR_POSITION' and row['distance_m']==raw
  assert row['corrected_distance_m']==pytest.approx(raw-4.08)
  renderer=NS(project_defender_lead=Mock(side_effect=AssertionError('nonpositive range projected')))
  projection={}
  assert scene.widget._project(target,NOW,scene.rect,renderer,audit=projection) is None
  assert projection['reason']=='NONPOSITIVE_OR_INVALID_CORRECTED_DISTANCE'


def test_curve_selection_uses_corrected_forward_distance_not_raw_distance(scene):
  import math
  curvature=.008;x=40.;y=curvature*x*x/(1+math.sqrt(1-(curvature*x)**2))
  target=scene.target._replace(time_ns=NOW,speed=0.,distance=44.08,lateral=y)
  motion=Motion(time_ns=NOW,car_ns=NOW,speed=20.,curvature=curvature,yaw=20.*curvature,curvature_error=.00001,reason=None)
  audit={};chosen,_=select_motion_target((target,),motion,NOW,audit=audit)
  assert chosen is target and audit['candidates'][0]['motion_residual_m']==pytest.approx(0.,abs=1e-10)
  assert target.distance==44.08 and target.lateral==y


@pytest.mark.parametrize('fault',['expired','future','invalid_motion'])
def test_correction_does_not_extend_received_validity_or_reenable_bad_motion(scene,fault):
  target=scene.target;motion=Motion(time_ns=NOW,car_ns=NOW,speed=20.,reason=None)
  if fault=='expired':target=target._replace(valid_until_ns=NOW-1)
  elif fault=='future':target=target._replace(time_ns=NOW+1)
  else:motion=replace(motion,reason='INVALID_MOTION_INPUT')
  decision={}
  assert select_motion_target((target,),motion,NOW,decision=decision)[0] is None
  assert decision['radar_distance_basis']['offset_m']==4.08


@pytest.mark.parametrize('raw',[1.,4.07,4.08])
def test_recent_unconfirmed_display_cannot_restore_a_nonforward_corrected_slot(monkeypatch,raw):
  from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene
  from openpilot.selfdrive.ui.landrover.tests.test_marker_current_uncertainty import ambiguous_snapshot
  from openpilot.selfdrive.ui.landrover.marker_stability import observation_key, unconfirmed_current_slot
  core=receiver_scene(monkeypatch);snap=ambiguous_snapshot(core);target=snap[0][0]
  key=observation_key(snap,target)
  assert unconfirmed_current_slot(snap,core.motion,NOW,key) is target
  changed=list(snap);changed[0]=(target._replace(distance=raw),)
  assert unconfirmed_current_slot(tuple(changed),core.motion,NOW,key) is None
  assert changed[0][0].distance==raw
