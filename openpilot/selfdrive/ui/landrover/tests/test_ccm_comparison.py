"""Same-subject experiment and actual drawing calls, not final presentation."""
import json
from types import SimpleNamespace as NS

import pytest
import raylib_nb as rl

from opendbc.car.landrover.radar_ccm_comparison import header_angles, horizontal_trial
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.landrover.ccm_comparison import display_mode, primary_comparison
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene, frames
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, NOW
from openpilot.selfdrive.ui.landrover.tests.test_settings import panel as settings_panel

scene, panel = marker_scene, settings_panel


def attach_angle(scene, horizontal=None):
  snap = scene.widget._snapshot
  angle = {**header_angles(168631, 12573718), 'publication': snap[3],
           'event_ns': (snap[3].start_ns+1, snap[3].start_ns+2), 'direct_diagnostic_observation': False}
  if horizontal is not None:
    angle['horizontal_deg'] = horizontal
  snap[8]['ccm_alignment'] = angle


def draw(scene, **kwargs):
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, **kwargs)
  return bounded_record(scene.widget._journal_pending)


def test_off_still_logs_both_trials_without_extra_draw_or_target_change(scene):
  attach_angle(scene)
  r = draw(scene)
  c = r['ccm_primary_comparison']
  assert c['reason'] is None and c['display']['reason'] == 'OPTION_OFF'
  assert not c['display']['drawn'] and c['h_plus'] != c['h_minus']
  assert c['subject']['member2_ns'] == scene.target.time_ns
  assert c['subject']['source_epoch'] == scene.widget._snapshot[9]
  assert c['subject']['lifecycle'].generation == 1
  assert c['rotated_velocity_mps'] is None and c['vertical_transform'] is None
  assert c['raw']['relative_speed_mps'] == scene.target.speed
  assert not c['physical_correction_confirmed']
  assert c['raw_triangle']['drawn']
  assert 'ccm_primary_comparison' not in r['context']  # Not duplicated in JSON.


@pytest.mark.parametrize('mode,sign,key', [(1,1,'h_plus'), (2,-1,'h_minus')])
def test_selected_white_up_marker_has_same_frame_tip_and_does_not_replace_raw(scene, mode, sign, key):
  attach_angle(scene)
  before = draw(scene)
  scene.widget.ccm_comparison_mode = mode
  scene.calls['draw_triangle_fan'].reset_mock()
  after = draw(scene)
  c = after['ccm_primary_comparison']
  q = horizontal_trial(scene.target.distance, scene.target.lateral, c['angle']['horizontal_deg'], sign)
  assert c[key] == q and c['display']['drawn']
  assert c['display']['anchor'] == pytest.approx((1000+q['trial_left_m']*150,600-(q['trial_forward_m']+RADAR_TO_CAMERA)*2))
  assert c['display']['bounds'][1] == pytest.approx(c['display']['anchor'][1], abs=.0001)
  assert c['draw_ns'] == after['draw_ns'] and c['model_ns'] == after['render']['latest']['model_ns']
  assert after['selection'] == before['selection']
  assert after['context']['readout_cells'] == before['context']['readout_cells']
  for field in ('target','source','triangle','projected_anchor','numbers'):
    assert after['render']['latest']['items'][1][field] == before['render']['latest']['items'][1][field]
  white = [call for call in scene.calls['draw_triangle_fan'].call_args_list if call.args[-1] == rl.WHITE]
  assert len(white) == 1
  assert all(v.y >= c['display']['anchor'][1] for v in white[0].args[0])
  assert len(after['render']['latest']['items']) == 2  # No extra top-level Item.


@pytest.mark.parametrize('case,reason', [('absent','NO_ANGLE'),('mismatch','ANGLE_PUBLICATION_MISMATCH'),
                                      ('domain','OUTSIDE_PROFILE_DOMAIN'),('expired','EXPIRED_OR_FUTURE')])
def test_unknown_or_old_input_never_reuses_comparison(scene,case,reason):
  attach_angle(scene)
  scene.widget.ccm_comparison_mode = 1
  assert draw(scene)['ccm_primary_comparison']['display']['drawn']
  snap = scene.widget._snapshot
  if case == 'absent':
    snap[8].pop('ccm_alignment')
  elif case == 'mismatch':
    snap[8]['ccm_alignment']['publication'] = snap[3]._replace(start_ns=0)
  elif case == 'domain':
    snap[8]['ccm_alignment'].update(header_angles(0,0))
  if case == 'expired':
    c = primary_comparison(scene.target,snap,scene.target.valid_until_ns+1,1)
  else:
    c = draw(scene)['ccm_primary_comparison']
  assert c['reason'] == reason and c['h_plus'] is None and not c['display']['drawn']


def test_zero_angle_never_invents_pixel_separation_and_winding_matches_original(scene):
  attach_angle(scene,0.)
  scene.widget.ccm_comparison_mode = 1
  r = draw(scene)['ccm_primary_comparison']
  assert r['display']['anchor'] == r['raw_triangle']['anchor']
  assert r['display']['drawn']
  def area(v):
    return (v[1].x-v[0].x)*(v[2].y-v[0].y)-(v[1].y-v[0].y)*(v[2].x-v[0].x)
  calls = scene.calls['draw_triangle_fan'].call_args_list
  assert area(calls[0].args[0])*area(calls[-1].args[0]) > 0


def test_suppression_clears_pair_and_keeps_original_reason(scene):
  attach_angle(scene)
  scene.widget.ccm_comparison_mode = 1
  draw(scene)
  scene.widget.suppress('WARNING_PRIORITY')
  r = bounded_record(scene.widget._journal_pending)
  assert not r['ccm_primary_comparison']['display']['drawn']
  assert r['ccm_primary_comparison']['display']['reason'] == 'WARNING_PRIORITY'
  assert r['ccm_primary_comparison']['h_plus'] is None


def test_receiver_angle_comes_only_from_same_accepted_scan_not_pending(monkeypatch):
  from opendbc.car.can_definitions import CanData
  from opendbc.car.landrover.tests.radar_test_messages import seal_frames
  from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import PERIOD
  core = receiver_scene(monkeypatch)
  stamp = [NOW]
  monkeypatch.setattr('openpilot.selfdrive.ui.landrover.marker_receiver.time.monotonic_ns', lambda: stamp[0])
  def send(index, y):
    out = frames(core,index)
    a,b = core.decoder.decoder.layout.alignment_headers
    out = [CanData(addr, ((int.from_bytes(dat,'little') & ~(262143 << 35)) | y << 35).to_bytes(8,'little') if addr == a
                   else ((int.from_bytes(dat,'little') & ~(33554431 << 7)) | 12573718 << 7).to_bytes(8,'little') if addr == b else dat,src)
           for addr,dat,src in out]
    out = seal_frames(out,index)
    stamp[0] += PERIOD
    core.consume(NS(valid=True,logMonoTime=stamp[0],can=[NS(address=a,dat=d,src=b) for a,d,b in out]),stamp[0])
  send(7,168631)
  send(8,170000)
  s = core.snapshot(stamp[0])
  a = s[8]['ccm_alignment']
  assert a['y_raw'] == 168631 and a['publication'] == s[3]
  assert a['event_ns'] == (s[3].start_ns, s[3].start_ns)
  assert a['direct_diagnostic_observation'] is False
  assert len(core.decoder.decoder.alignment_times) <= 8
  # Next pending angle does not overwrite the normally accepted publication.
  assert a['horizontal_deg'] == header_angles(168631,12573718)['horizontal_deg']


@pytest.mark.parametrize('value', [None,-1,3,True,1.5,'garbage','1.0'])
def test_bad_setting_falls_off(value):
  assert display_mode(value) == 0


def test_menu_keeps_original_settings_and_only_exposes_supported_vehicle(panel):
  from opendbc.car.landrover.values import CAR
  view,state = panel
  row = view._ccm_comparison_mode
  assert row.action_item.selected_button == 0
  before = {k: state.params.get_bool(k) for k in ('DefenderLeadMarkers','Mads','MadsUnifiedEngagementMode')}
  for i in (1,2,0):
    row.action_item.callback(i)
    assert state.params.get('DefenderCcmComparison') == i
    view._refresh_at = 0
    view._update_state()
    assert row.action_item.selected_button == i
  assert before == {k:state.params.get_bool(k) for k in before}
  for car,visible in [(CAR.LANDROVER_DEFENDER_2023,True),(CAR.RANGEROVER_VOGUE_2017,False),('OTHER',False)]:
    state.params.put('CarPlatformBundle', {'platform':car}, block=True)
    assert row.is_visible == visible


def test_record_is_bounded_and_json_finite_with_no_video(scene):
  attach_angle(scene)
  scene.widget.ccm_comparison_mode = 2
  r = draw(scene,all_slots=True)
  assert len(json.dumps(r,allow_nan=False).encode()) < 131072
  assert r['ccm_primary_comparison']['display']['drawn']
  assert scene.widget._journal is None  # Fixture observes draw; no encoder/journal thread started.


@pytest.mark.parametrize('cause', ['CALIBRATION_INVALID','NO_GROUND_SUPPORT','OUTSIDE_VIEW'])
def test_trial_projection_failure_does_not_change_selection_or_numbers(scene,cause):
  attach_angle(scene)
  original = draw(scene)
  project = scene.renderer.project_defender_lead
  def reject_trial(x,y,*,audit=None):
    if abs(y) > .001:
      if audit is not None:
        audit['reason'] = cause
      return None
    return project(x,y,audit=audit)
  scene.renderer.project_defender_lead = reject_trial
  scene.widget.ccm_comparison_mode = 1
  r = draw(scene)
  assert r['ccm_primary_comparison']['display']['reason'] == cause
  assert not r['ccm_primary_comparison']['display']['drawn']
  assert r['selection'] == original['selection']
  assert r['context']['readout_cells'] == original['context']['readout_cells']


def test_forty_slots_remain_41_render_items_with_one_separate_comparison(scene):
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import install_all_slots
  install_all_slots(scene)
  attach_angle(scene)
  scene.widget.ccm_comparison_mode = 1
  r = draw(scene,all_slots=True)
  assert len(r['render']['latest']['items']) == 41
  assert len(r['render']['latest']['slots']) == 40
  assert r['ccm_primary_comparison']['subject']['slot'] == 4
  assert len(json.dumps(r,allow_nan=False).encode()) < 131072


def test_trial_bottom_proxy_reports_true_and_layout_anchors_separately(scene):
  attach_angle(scene)
  scene.widget.ccm_comparison_mode = 1
  def below(x,y,*,audit=None):
    if audit is not None:
      audit.update(reason='OUTSIDE_VIEW',unclipped_anchor=(1400.+y,1300.))
    return None
  scene.renderer.project_defender_lead = below
  r = draw(scene)['ccm_primary_comparison']
  assert r['display']['drawn']
  edge = r['display']['projection']['edge_proxy']
  assert edge['original_anchor'][1] == 1300. and edge['display_anchor'][1] < 1080.
  assert edge['display_anchor'] == r['display']['anchor']
  assert r['display']['bounds'][1] == pytest.approx(edge['display_anchor'][1],abs=.0001)


def test_comparison_transition_is_sampled_without_changing_render_item_cap(scene):
  attach_angle(scene)
  before = draw(scene)['render']['transition_sequence']
  scene.widget.ccm_comparison_mode = 1
  after = draw(scene)
  assert after['render']['transition_sequence'] == before+1
  assert len(after['render']['latest']['items']) == 2


@pytest.mark.parametrize('case,reason', [('time','ANGLE_TIME_UNKNOWN_OR_INVALID'),('future','ANGLE_TIME_UNKNOWN_OR_INVALID'),
                                      ('receipt','NO_MATCHING_SLOT_RECEIPT'),('epoch','NO_SOURCE_EPOCH'),
                                      ('reuse','NO_OBSERVATION_GENERATION')])
def test_source_identity_and_angle_time_cannot_be_borrowed_from_another_observation(scene,case,reason):
  attach_angle(scene)
  snap = scene.widget._snapshot
  if case == 'time':
    snap[8]['ccm_alignment']['event_ns'] = (None,None)
  elif case == 'future':
    snap[8]['ccm_alignment']['event_ns'] = (NOW+1,NOW+1)
  elif case == 'receipt':
    snap[1][scene.target.slot] = snap[1][scene.target.slot]._replace(closed_ns=NOW-1)
  elif case == 'epoch':
    snap = (*snap[:9],None)
  else:
    snap = (*snap[:7],tuple(l._replace(reinitialized=True) for l in snap[7]),*snap[8:])
  r = primary_comparison(scene.target,snap,NOW,1)
  assert r['reason'] == reason and not r['display']['drawn'] and r['h_plus'] is None


def test_comparison_can_avoid_green_body_without_changing_the_trial_projection(scene):
  attach_angle(scene,0.)
  scene.widget.ccm_comparison_mode=1
  point=(1000.,600.)
  target=scene.target
  scene.renderer.project_defender_lead=lambda *a,**k: point
  w=scene.widget
  w._ccm_comparison=primary_comparison(target,w._snapshot,NOW,1)
  w._marker_origin=w._snapshot
  # A separate green body's rectangle crosses the natural UP triangle.
  green=rl.Rectangle(980.,590.,56.,44.)
  w._draw_ccm_comparison(target,NOW,scene.rect,scene.renderer,None,[green],[],False,False,0)
  c=w._ccm_comparison
  assert c['display']['drawn'] and c['display']['layout']['connector_drawn']
  assert c['display']['projection']['anchor']==point
  assert c['display']['anchor']!=point
  assert c['raw']['forward_m']==target.distance
  assert c['display']['layout']['offset_px']!=(0.,0.)
  first=c['display']['layout']['choice']
  w._ccm_comparison=primary_comparison(target,w._snapshot,NOW,1)
  w._draw_ccm_comparison(target,NOW,scene.rect,scene.renderer,None,[green],[],False,False,0)
  assert w._ccm_comparison['display']['layout']['choice']==first
  assert w._ccm_comparison['display']['layout']['reason']=='KEPT_RELATIVE_PLACEMENT'


@pytest.mark.parametrize('occupied', (False, True))
def test_comparison_has_no_offset_when_a_protected_region_blocks_the_connector(scene, occupied):
  attach_angle(scene,0.)
  scene.widget.ccm_comparison_mode=1
  point=(1000.,600.)
  scene.renderer.project_defender_lead=lambda *a,**k: point
  w=scene.widget
  w._marker_origin=w._snapshot
  w._ccm_comparison=primary_comparison(scene.target,w._snapshot,NOW,1)
  # Every path away from the true point starts inside protected numbers.
  protected=rl.Rectangle(985.,585.,30.,30.)
  green = [rl.Rectangle(970.,570.,70.,70.)] if occupied else []
  w._draw_ccm_comparison(scene.target,NOW,scene.rect,scene.renderer,None,green,[protected],False,False,0)
  assert not w._ccm_comparison['display']['drawn']
  assert w._ccm_comparison['display']['reason']=='TRIAL_LAYOUT_OVERLAP'
  assert w._ccm_comparison['display']['layout']['reason']=='SOURCE_ANCHOR_PROTECTED'


@pytest.mark.parametrize('sign', [1,-1])
def test_ground_pitch_uses_reported_height_and_preserves_raw_norm(sign):
  import math
  from openpilot.selfdrive.ui.landrover.ccm_comparison import ground_vertical_comparison
  calls=[]
  def ground(*args):
    calls.append(args)
    return {'target_ground_model_z_m':1.6,'sensor_ground_model_z_m':1.6}
  raw={'forward_m':20.,'left_m':.3,'relative_speed_mps':-2.}
  c={'raw':dict(raw),'reason':None,'angle':{'vertical_deg':1.,'vertical_reason':None},
     'h_plus':horizontal_trial(20.,.3,2.,1),'h_minus':horizontal_trial(20.,.3,2.,-1)}
  q=ground_vertical_comparison(c,NS(defender_ccm_ground_inputs=ground),RADAR_TO_CAMERA)
  r=q['plus' if sign==1 else 'minus']
  # Independent homogeneous rotation; sensor is .95m ABOVE observed ground.
  import numpy as np
  h,v=map(math.radians,(sign*2.,sign*1.))
  yaw=np.array([[math.cos(h),-math.sin(h),0.],[math.sin(h),math.cos(h),0.],[0.,0.,1.]])
  pitch=np.array([[math.cos(v),0.,math.sin(v)],[0.,1.,0.],[-math.sin(v),0.,math.cos(v)]])
  expected=pitch@yaw@np.array([20.,.3,-.95])
  assert (r['trial_forward_m'],r['trial_left_m'],r['trial_z_up_m'])==pytest.approx(expected)
  assert r['trial_model_z_m']==pytest.approx(.65-expected[2])
  assert r['norm3d_m']==pytest.approx(math.sqrt(20.**2+.3**2+.95**2))
  assert c['raw']==raw and c['raw']['relative_speed_mps']==-2.
  assert calls==[(20.+RADAR_TO_CAMERA,.3,RADAR_TO_CAMERA,.275)]
  assert q['raw_lateral_translation_m']==0 and q['reflector_height_m'] is None


@pytest.mark.parametrize('vertical', [None,float('nan'),float('inf'),True])
def test_unknown_vertical_does_not_make_a_ground_trial(vertical):
  from openpilot.selfdrive.ui.landrover.ccm_comparison import ground_vertical_comparison
  q=ground_vertical_comparison({'angle':{'vertical_deg':vertical}},NS(),RADAR_TO_CAMERA)
  assert q['reason']=='NO_VERTICAL_ANGLE' and q['plus'] is None


def test_zero_pitch_and_missing_ground_do_not_invent_height():
  from openpilot.selfdrive.ui.landrover.ccm_comparison import ground_vertical_comparison
  c={'raw':{'forward_m':20.,'left_m':.3},'reason':None,'angle':{'vertical_deg':0.},
     'h_plus':horizontal_trial(20.,.3,0.,1),'h_minus':horizontal_trial(20.,.3,0.,-1)}
  assert ground_vertical_comparison(c,NS(),RADAR_TO_CAMERA)['reason']=='NO_OBSERVED_GROUND_SUPPORT'
  q=ground_vertical_comparison(c,NS(defender_ccm_ground_inputs=lambda *a:{
    'target_ground_model_z_m':1.7,'sensor_ground_model_z_m':1.6}),RADAR_TO_CAMERA)
  assert q['plus']['trial_model_z_m']==pytest.approx(1.7)
  assert q['plus']['trial_forward_m']==20. and q['plus']['trial_left_m']==.3


def test_ground_pitch_draw_uses_explicit_height_and_keeps_original_primary(scene):
  attach_angle(scene)
  scene.widget.ccm_comparison_mode=1
  before=draw(scene)
  scene.renderer.defender_ccm_ground_inputs=lambda *a:{'target_ground_model_z_m':1.6,'sensor_ground_model_z_m':1.6}
  calls=[]
  def point(x,y,z,*,audit=None):
    calls.append((x,y,z))
    return (1000+y*150,600-x*2+z)
  scene.renderer.project_defender_point=point
  after=draw(scene)
  c=after['ccm_primary_comparison']
  q=c['vertical_ground_trial']['plus']
  assert c['display']['applied_axes']=='horizontal_and_ground_pitch_trial'
  assert calls==[(q['trial_forward_m']+RADAR_TO_CAMERA,q['trial_left_m'],q['trial_model_z_m'])]
  assert c['display']['drawn'] and after['selection']==before['selection']
  for field in ('target','source','triangle','numbers'):
    assert after['render']['latest']['items'][1][field]==before['render']['latest']['items'][1][field]


def test_real_surface_explicit_point_does_not_replace_rotated_z_with_ground():
  from openpilot.selfdrive.ui.landrover.tests.test_marker_projection import surface,renderer_for
  r=renderer_for(surface(end=100.))
  r._car_space_transform=r._car_space_transform.copy()
  ground=r.defender_ccm_ground_inputs(21.52,0.,1.52,.275)
  assert ground is not None
  z=ground['target_ground_model_z_m']-.2
  a={};point=r.project_defender_point(21.52,0.,z,audit=a)
  assert point[1]==pytest.approx(540.+900.*z/21.52)
  assert a['source']=='explicit_display_trial_point'
  r._car_space_transform[:]=0
  a={};assert r.project_defender_point(21.52,0.,z,audit=a) is None
  assert a['reason']=='INVALID_PROJECTION_TRANSFORM'
