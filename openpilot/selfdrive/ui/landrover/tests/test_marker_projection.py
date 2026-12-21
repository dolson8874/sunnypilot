from types import SimpleNamespace

import numpy as np
import raylib_nb as rl
import pytest

from openpilot.selfdrive.ui.landrover.marker_projection import GroundSurface
from openpilot.selfdrive.ui.landrover.marker_diagnostics import render_payload
from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer
from openpilot.selfdrive.ui.onroad.defender_radar import Target, select_radar_target
from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, snapshot, NOW

scene = marker_scene


def surface(*, end=1.843, probabilities=(.9,)*4, stds=(.2,)*4, bend=0., bank=0.):
  x = np.array([0., 10., 30.])
  lanes = [np.column_stack((x, y+bend*x*x, 1.4+bank*(y+bend*x*x))) for y in (-4.5,-1.5,1.5,4.5)]
  return GroundSurface([[0.,0.,0.],[end,0.,.01]], lanes, probabilities, stds, 0.)


MATRIX = np.array([[1080.,900.,0.],[540.,0.,900.],[1.,0.,0.]])
CLIP = rl.Rectangle(-500.,-500.,3160.,2080.)


def project(s, distance=9.52, lateral=0., height=1.4, transform=MATRIX):
  audit = {}
  point = s.project(distance,lateral,height,transform,CLIP,audit=audit)
  return point,audit


def test_short_motion_path_uses_observed_lane_ground_without_extending_path():
  s = surface()
  point,audit = project(s)
  assert point == pytest.approx((1080.,540.+900.*1.4/9.52))
  assert audit['source'] == 'lane_ground' and audit['lane_indices'] == (1,2)
  assert audit['ground_height_m'] == 1.4  # No second camera-height addition.
  assert s.path[-1,0] == 1.843
  target = Target(NOW,8.,0.,0.,True,22)
  diagnostics = {}
  assert select_radar_target((target,),target,[0.,1.843],[0.,0.],NOW,audit=diagnostics) == (None,False)
  assert diagnostics['candidates'][0]['reason'] == 'OUTSIDE_PATH_RANGE'


def test_normal_motion_path_projection_preserves_existing_height():
  point,audit = project(surface(end=100.))
  z = 1.4+np.interp(9.52,[0.,100.],[0.,.01])
  assert point == pytest.approx((1080.,540.+900.*z/9.52))
  assert audit['source'] == 'motion_path_ground'


@pytest.mark.parametrize('options', [{'probabilities':(.1,)*4}, {'stds':(1.,)*4},
                                     {'probabilities':(.9,.1,.1,.9)}, {'bend':.1}])
def test_no_projection_from_uncertain_or_unbracketed_lanes(options):
  point,audit = project(surface(**options))
  assert point is None and audit['reason'] == 'NO_CONFIDENT_GROUND_SUPPORT'


def test_curve_and_bank_are_observed_at_target_range_not_straight_extension():
  point,audit = project(surface(bend=.002,bank=.05),lateral=-.5)
  assert point is not None and audit['source'] == 'lane_ground'
  assert audit['ground_height_m'] == pytest.approx(1.425)
  assert project(surface(bank=.3))[0] is None


@pytest.mark.parametrize('height', [0.,float('nan'),10.])
def test_invalid_calibrated_height_is_hidden(height):
  point,audit = project(surface(),height=height)
  assert point is None and audit['reason'] == 'INVALID_GROUND_CALIBRATION'


def test_no_ground_or_position_extrapolation_and_finite_positive_depth():
  assert project(surface(),distance=35.)[0] is None
  assert project(surface(),lateral=9.)[0] is None
  assert project(surface(),distance=float('nan'))[1]['reason'] == 'INVALID_PROJECTION_POSITION'
  assert project(surface(),transform=np.zeros((3,3)))[1]['reason'] == 'INVALID_PROJECTION_TRANSFORM'
  assert project(surface(),transform=-MATRIX)[1]['reason'] == 'BEHIND_CAMERA'
  assert project(surface(),distance=.1)[1]['reason'] == 'OUTSIDE_PROJECTION_CLIP'


@pytest.mark.parametrize('points', [[[0,0,0],[0,0,0]], [[0,0,0],[2,float('nan'),0]], [[2,0,0],[1,0,0]]])
def test_invalid_path_is_not_used_to_rank_candidates(points):
  audit = {}
  t = Target(NOW,8.,0.,0.,slot=22)
  select_radar_target((t,),None,[p[0] for p in points],[p[1] for p in points],NOW,audit=audit)
  assert audit['selection_reason'] == 'INVALID_PATH'


def renderer_for(s):
  class Renderer:
    _prepare_defender_surface = ModelRenderer._prepare_defender_surface
    project_defender_lead = ModelRenderer.project_defender_lead
    defender_ccm_ground_inputs = ModelRenderer.defender_ccm_ground_inputs
    project_defender_point = ModelRenderer.project_defender_point
  r = Renderer()
  r._path = SimpleNamespace(raw_points=s.path)
  r._lane_lines = [SimpleNamespace(raw_points=l) for _,l in s.lanes]
  r._lane_line_probs = (.9,)*len(r._lane_lines)
  r._defender_lane_stds = (.2,)*len(r._lane_lines)
  r._camera_offset,r._path_offset_z,r._car_space_transform,r._clip_region = 0.,1.4,MATRIX,CLIP
  return r


def detailed(widget):
  instance,report = widget._render_pending
  return render_payload(report,instance,0,0,byte_limit=65536)


def test_stationary_start_stop_and_slot_retirement_preserve_general_display(scene, monkeypatch):
  from openpilot.selfdrive.ui.onroad.defender_radar import SlotObservation
  from openpilot.selfdrive.ui.landrover.radar_motion import Motion
  clock = [NOW]
  monkeypatch.setattr(markers.time,'monotonic_ns',lambda: clock[0])
  for i,end in enumerate((1.843,100.,1.843)):
    clock[0] = NOW+i*100_000_000
    scene.model.timestampEof = clock[0]
    scene.model.position.x = [0.,end]
    scene.model.position.y = [0.,0.]
    scene.sm['radarState'].leadOne.present = False
    target = Target(clock[0]-20,8.,0.,0.,True,22,clock[0]+200_000_000)
    obs = SlotObservation(22,'occupied',None,target,None)
    scene.widget._snapshot = snapshot((target,),stamp=clock[0],observations=(obs,),counter=7+i)
    scene.widget._motion = Motion(time_ns=clock[0],car_ns=clock[0],standstill=True,
                                  curvature_error=.0001,reason=None,moving_ns=NOW)
    scene.widget.draw(scene.rect,renderer_for(surface(end=end)),scene.sm,all_slots=True)
    p = detailed(scene.widget)
    assert scene.widget._markers[1].slot == 22
    # One accepted scan is ordinary; only a second normal scan can emphasize.
    role = 'surrounding' if i == 0 else 'radar'
    item = next(row for row in p['latest']['items'] if row['role'] == role)
    assert item['triangle'][0]
    assert item['projection']['source'] == ('lane_ground' if end < 8. else 'motion_path_ground')
    assert item['target']['time_ns'] == target.time_ns
  # Empty publication removes it immediately; reusing the number starts at the
  # new receipt/value, without a cached old label or a new lead promotion.
  scene.widget._snapshot = snapshot((),stamp=clock[0],observations=(SlotObservation(22,'vacant','VACANT',None,None),))
  scene.widget.draw(scene.rect,renderer_for(surface()),scene.sm,all_slots=True)
  assert not any(i['role']=='surrounding' for i in detailed(scene.widget)['latest']['items'])
  # A reused slot needs new trajectory history, not the old distance horizon.
  target = target._replace(time_ns=clock[0]-10,distance=20.,stable=False)
  scene.widget._snapshot = snapshot((target,),stamp=clock[0],observations=(SlotObservation(22,'occupied',None,target,None),))
  scene.widget.draw(scene.rect,renderer_for(surface()),scene.sm,all_slots=True)
  item = next(i for i in detailed(scene.widget)['latest']['items'] if i['role']=='surrounding')
  assert item['target']['distance'] == 20. and item['source'][1][0] == target.time_ns
  clock[0] += 300_000_000
  scene.model.timestampEof = clock[0]
  scene.widget.draw(scene.rect,renderer_for(surface()),scene.sm,all_slots=True)
  item = next(i for i in detailed(scene.widget)['latest']['items'] if i['role']=='surrounding')
  assert not item['label'][0] and item['projection']['reason'] == 'EXPIRED_OR_FUTURE'


@pytest.mark.parametrize('field,value,wide', [('height',[],False),('height',[float('nan')],False),
                                            ('rpyCalib',[0.,float('inf'),0.],False),
                                            ('wideFromDeviceEuler',[0.,float('nan'),0.],True)])
def test_bad_calibration_values_do_not_reach_marker_drawing(field,value,wide):
  from openpilot.selfdrive.ui.landrover.marker_projection import valid_ground_calibration
  cal = SimpleNamespace(height=[1.4],rpyCalib=[0.,0.,0.],wideFromDeviceEuler=[0.,0.,0.])
  assert valid_ground_calibration(cal,wide)
  setattr(cal,field,value)
  assert not valid_ground_calibration(cal,wide)


def test_new_model_rebuilds_surface_and_keeps_the_old_snapshot_immutable():
  r = renderer_for(surface())
  first = {};r.project_defender_lead(9.52,0.,audit=first)
  previous = r._defender_surface
  r._path.raw_points = np.array([[0.,0.,0.],[100.,0.,.2]])
  second = {};r.project_defender_lead(9.52,0.,audit=second)
  assert first['source'] == 'lane_ground' and second['source'] == 'motion_path_ground'
  assert r._defender_surface is not previous and previous.path[-1,0] == 1.843


def test_projection_diagnostics_are_separate_from_selection_exclusion(scene):
  scene.model.position.x = [0.,1.843]
  scene.sm['radarState'].leadOne.present = False
  target = scene.target._replace(distance=8.)
  from openpilot.selfdrive.ui.onroad.defender_radar import SlotObservation
  scene.widget._snapshot = snapshot((target,),observations=(SlotObservation(target.slot,'occupied',None,target,None),))
  scene.widget.draw(scene.rect,renderer_for(surface(probabilities=(.1,)*4)),scene.sm,all_slots=True)
  decision = scene.widget._diagnostics.snapshot()
  assert decision['sample']['candidates'][0]['reason'] == 'ELIGIBLE'
  item = next(i for i in detailed(scene.widget)['latest']['items'] if i['role']=='radar')
  assert item['projection']['reason'] == 'NO_CONFIDENT_GROUND_SUPPORT' and not item['triangle'][0]
  assert scene.widget._calculated_candidate is target
  assert item['numbers'][:3] == [True, None, '3.2']  # Qualified current radar values do not require ground projection.


def test_real_projection_details_fit_the_existing_40_slot_journal_budget(scene):
  import json
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import install_all_slots
  from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
  install_all_slots(scene)
  scene.model.position.x = [0.,1.843]
  scene.sm['radarState'].leadOne.present = False
  scene.widget.draw(scene.rect,renderer_for(surface()),scene.sm,all_slots=True)
  pending = scene.widget._journal_pending
  record = bounded_record(pending)
  assert record['render']['latest'] is not None
  assert len(record['render']['latest']['slots']) == 40
  assert all('projection' in item for item in record['render']['latest']['items'])
  assert len(json.dumps(record,allow_nan=False).encode()) <= 131072
