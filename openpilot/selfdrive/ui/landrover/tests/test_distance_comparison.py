import gzip
import json

import raylib_nb as rl
import pytest

from openpilot.selfdrive.ui.landrover.distance_comparison import OFFSET_M, candidate_distance, candidate_text
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, snapshot, NOW
from openpilot.selfdrive.ui.onroad.defender_radar import Target, SlotLifecycle

scene = marker_scene


@pytest.mark.parametrize('raw,expected', [(23.6,18.78),(22.8,17.98),(22.4,17.58),(16.6,11.78),(2.2,-2.62)])
def test_diagnostic_arithmetic_is_separate_and_preserves_negative_values(raw,expected):
  assert candidate_distance(raw) == pytest.approx(expected)
  assert candidate_text(raw,True) == f'{expected:.1f}'
  assert candidate_text(raw,False) == f'{expected/.3048:.1f}'


@pytest.mark.parametrize('value', [None,0.,-1.,float('nan'),float('inf')])
def test_unknown_is_not_a_corrected_object(value):
  assert candidate_distance(value) is None and candidate_text(value,True) is None


def draw(scene, **kwargs):
  scene.widget.draw(scene.rect,scene.renderer,scene.sm,**kwargs)
  return bounded_record(scene.widget._journal_pending)


@pytest.mark.parametrize('metric', [True,False])
def test_two_rows_put_trial_first_and_preserve_original_values(scene,metric):
  baseline = draw(scene,metric=metric)
  original = {i['role']:i for i in baseline['render']['latest']['items']}
  scene.calls['draw_text_ex'].reset_mock()
  scene.widget.distance_comparison = True
  active = draw(scene,metric=metric)
  items = {i['role']:i for i in active['render']['latest']['items']}
  for role in ('model','radar'):
    for field in ('target','source','triangle','projected_anchor'):
      assert items[role][field] == original[role][field]
    assert items[role]['numbers'][2] == original[role]['numbers'][2]
    assert items[role]['projection'].get('anchor') == original[role]['projection'].get('anchor')
    assert items[role]['projection']['reason'] == original[role]['projection']['reason']
  cells = active['context']['readout_cells']
  assert [(c['role'],c['row'],c['column']) for c in cells] == [
    ('trial',0,0),('model',0,1),('radar',0,2),('model',1,1),('radar',1,2)]
  calls = [c.args for c in scene.calls['draw_text_ex'].call_args_list]
  for cell in cells:
    assert any(c[1] == cell['text'] and c[2].x == cell['bounds'][0] and c[2].y == cell['bounds'][1] for c in calls)
    assert cell['font_size'] == 56.
  for role in ('model','radar'):
    column = [c for c in cells if c['role'] == role]
    assert column[0]['bounds'][0] == column[1]['bounds'][0]
    assert column[0]['bounds'][1]+column[0]['bounds'][3] <= column[1]['bounds'][1]
    assert column[1]['unit'] == ('m/s' if metric else 'mph')
  display = active['distance_candidate_comparison']['display']
  assert display['drawn'] and display['text'] == candidate_text(scene.target.distance,metric)
  assert not display['text'].startswith('C') and (display['row'],display['column']) == (0,0)
  assert display['bounds'][0] < items['model']['numbers'][4][0] < items['radar']['numbers'][4][0]
  assert display['distance_unit'] == ('m' if metric else 'ft')
  for row,background in active['context']['readout_backgrounds']:
    row_cells = [c for c in cells if c['row'] == row]
    assert background[0] == pytest.approx(min(c['bounds'][0] for c in row_cells)-14.)
    assert background[0]+background[2] == pytest.approx(max(c['bounds'][0]+c['bounds'][2] for c in row_cells)+14.)
  comparison = active['distance_candidate_comparison']
  assert comparison['uncorrected_distance_m'] == scene.target.distance
  assert comparison['candidate_distance_m'] == pytest.approx(scene.target.distance-OFFSET_M)
  assert comparison['candidate_minus_model_m'] == pytest.approx(-OFFSET_M)
  assert comparison['same_physical_vehicle'] is None and comparison['time_extrapolation']=='none'
  assert active['lead_distance_comparison'] == baseline['lead_distance_comparison']
  assert comparison['source']['member2_member3_completed_closed_ns'][0] == scene.target.time_ns
  assert scene.widget._markers[1] is scene.target


def test_option_off_has_two_columns_and_no_hidden_trial_speed(scene):
  base = draw(scene)
  assert [(c['role'],c['row'],c['column']) for c in base['context']['readout_cells']] == [
    ('model',0,0),('radar',0,1),('model',1,0),('radar',1,1)]
  scene.widget.distance_comparison = True
  active = draw(scene)
  cells = active['context']['readout_cells']
  assert not any(c['role']=='trial' and c['row']==1 for c in cells)
  bgs = active['context']['readout_backgrounds']
  assert len(bgs) == 2 and bgs[1][1][0] > bgs[0][1][0]
  assert active['readout_layout_revision'] == active['context']['readout_layout_revision'] == 1
  assert active['context']['readout_cells_draw_sequence'] == active['render']['latest']['draw_sequence']
  assert active['context']['readout_cells_draw_ns'] == active['render']['latest']['draw_ns']


@pytest.mark.parametrize('metric', [True,False])
@pytest.mark.parametrize('raw,speed', [(2.2,-102.4),(60.,102.3),(99.9,-8.4)])
def test_large_negative_and_imperial_cells_stay_legible_aligned_and_inside_panel(scene,metric,raw,speed):
  model=scene.target._replace(distance=99.9,speed=-102.4,slot=None)
  radar=scene.target._replace(distance=raw,speed=speed)
  bounds=scene.widget._readout_bounds(scene.rect)
  cells=[];original=[];trial={};background=[]
  scene.widget._draw_readout(bounds,model,radar,metric=metric,comparison=True,audit=original,
                            cells_audit=cells,comparison_audit=trial,background_audit=background)
  assert len(cells)==5 and all(c['font_size']>=40. for c in cells)
  for cell in cells:
    x,y,w,h=cell['bounds']
    assert bounds.x<=x and x+w<=bounds.x+bounds.width
    assert bounds.y<=y and y+h<=bounds.y+bounds.height
  for row in (0,1):
    c=[c for c in cells if c['row']==row]
    assert all(a['bounds'][0]+a['bounds'][2] < b['bounds'][0] for a,b in zip(c,c[1:]))
  assert trial['text']==candidate_text(raw,metric)
  assert not trial['text'].startswith('C')
  assert original[0].text in [c['text'] for c in cells if c['role']=='model' and c['row']==0]


def test_missing_radar_uses_explicit_trial_placeholder_without_invented_speed(scene):
  scene.widget.distance_comparison=True
  scene.widget._snapshot=snapshot(())
  record=draw(scene)
  cells=record['context']['readout_cells']
  trial=next(c for c in cells if c['role']=='trial')
  display=record['distance_candidate_comparison']['display']
  assert trial['text']=='-' and trial['reason']=='NO_RADAR_CANDIDATE'
  assert not any(c['role']=='trial' and c['row']==1 for c in cells)
  assert display['placeholder_drawn'] and not display['drawn']
  assert record['distance_candidate_comparison']['candidate_distance_m'] is None


def test_insufficient_width_hides_numeric_panel_without_changing_targets(scene):
  base = rl.Rectangle(100.,400.,80.,128.)
  audit = {};original=[];cells=[]
  target = tuple(scene.target)
  scene.widget._draw_readout(base,scene.target,scene.target,audit=original,
                            comparison=True,comparison_audit=audit,cells_audit=cells)
  assert len(original)==2 and not any(i.drawn for i in original)
  assert not audit['drawn'] and audit['reason']=='INSUFFICIENT_READOUT_SPACE' and not cells
  assert tuple(scene.target) == target


def test_missing_model_and_missing_radar_are_independent(scene):
  scene.widget.distance_comparison = True
  scene.sm['radarState'].leadOne.present = False
  c = draw(scene)['distance_candidate_comparison']
  assert c['model_distance_m'] is None and c['candidate_distance_m'] is not None
  scene.widget._snapshot = snapshot(())
  c = draw(scene)['distance_candidate_comparison']
  assert c['state']=='NO_RADAR_CANDIDATE' and c['candidate_distance_m'] is None


def test_source_is_cached_draw_not_new_receiver_and_generation_is_not_vehicle_id(scene,monkeypatch):
  lifecycle = tuple(SlotLifecycle(i,5,None,i+1,7,False,True,7) for i in range(40))
  scene.widget._snapshot = (*scene.widget._snapshot[:7],lifecycle,*scene.widget._snapshot[8:])
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import prime_emphasis
  prime_emphasis(scene.widget, scene.widget._snapshot)
  original = scene.widget._draw_leads
  newer = scene.target._replace(time_ns=NOW+1,distance=96.)
  def receive_during_draw(*args,**kwargs):
    scene.widget._snapshot = snapshot((newer,),stamp=NOW+20)
    return original(*args,**kwargs)
  monkeypatch.setattr(scene.widget,'_draw_leads',receive_during_draw)
  scene.widget.distance_comparison = True
  c = draw(scene)['distance_candidate_comparison']
  assert c['uncorrected_distance_m']==scene.target.distance and c['radar_time_ns']==scene.target.time_ns
  assert c['source']['host_generation']==5
  assert c['source']['publication']['closed_ns']==NOW


def test_toggle_does_not_reselect_and_off_or_suppression_does_not_reuse_visible_trial(scene):
  scene.widget.distance_comparison = True
  assert draw(scene)['distance_candidate_comparison']['display']['drawn']
  selection = scene.widget._marker_decision_ns
  scene.widget.distance_comparison = False
  c = draw(scene)['distance_candidate_comparison']
  assert c['state']=='OPTION_OFF' and not c['display']['drawn'] and c['candidate_distance_m'] is None
  assert scene.widget._marker_decision_ns==selection
  scene.widget.distance_comparison = True
  scene.widget.suppress('ALERT_PRIORITY')
  c = bounded_record(scene.widget._journal_pending)['distance_candidate_comparison']
  assert c['state']=='ALERT_PRIORITY' and c['display']['reason']=='ALERT_PRIORITY' and not c['display']['drawn']


def test_expired_and_40_slot_placeholder_cases_do_not_manufacture_candidate(scene):
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import install_all_slots
  scene.widget.distance_comparison = True
  expired = scene.target._replace(valid_until_ns=NOW-1)
  scene.widget._snapshot=snapshot((expired,))
  assert draw(scene)['distance_candidate_comparison']['candidate_distance_m'] is None
  install_all_slots(scene)
  scene.model.position.x=[0.,1.843]
  scene.sm['radarState'].leadOne.present=False
  r=draw(scene,all_slots=True)
  assert len(r['render']['latest']['slots'])==40 and len(r['render']['latest']['items'])<=41
  assert scene.widget._calculated_candidate is scene.target  # Short model path does not alter selection.
  assert r['context']['emphasis']['state'] == 'waiting'  # Expiry discarded the old emphasis.
  assert len(json.dumps(r,allow_nan=False).encode())<=131072


def test_experiment_header_and_gzip_roundtrip_keep_revision_and_scalar_separate(scene,tmp_path):
  from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import writer,ROUTE
  scene.widget.distance_comparison=True;draw(scene)
  journal=writer(tmp_path)
  journal._accept(scene.widget._journal_pending)
  journal._finish_file(True)
  rows=[json.loads(line) for line in gzip.open(next((tmp_path/ROUTE).glob('*.jsonl.gz')),'rt')]
  assert rows[0]['schema_version']==1 and rows[0]['distance_candidate_experiment']['offset_m']==4.82
  sample=next(r for r in rows if r['kind']=='sample')
  assert sample['distance_candidate_comparison']['candidate_distance_m']==pytest.approx(scene.target.distance-4.82)
  assert sample['render']['latest']['items'][1]['target']['distance']==scene.target.distance
  assert journal.profile.queue_size==8 and rows[-1]['complete']


# Exercise the existing real parameter/menu path; no vehicle or developer menu.
from openpilot.selfdrive.ui.landrover.tests.test_settings import panel as settings_panel

panel = settings_panel


def test_menu_option_defaults_off_is_defender_only_and_preserves_other_preferences(panel):
  from opendbc.car.landrover.values import CAR
  view,state=panel
  control=view._distance_comparison_toggle
  assert not control.action_item.get_state()
  assert not state.params.get_bool('DefenderDistanceComparison')
  for platform,visible in [(CAR.LANDROVER_DEFENDER_2023,True),(CAR.RANGEROVER_VOGUE_2017,False),('OTHER',False)]:
    state.params.put('CarPlatformBundle',{'platform':platform},block=True)
    assert control.is_visible==visible
  before={k:state.params.get_bool(k) for k in ('DefenderLeadMarkers','Mads','MadsUnifiedEngagementMode')}
  control.action_item.toggle._callback(True)
  assert state.params.get_bool('DefenderDistanceComparison')
  assert {k:state.params.get_bool(k) for k in before}==before
  control.action_item.toggle._callback(False)
  assert not state.params.get_bool('DefenderDistanceComparison')


def test_two_row_panel_protects_labels_without_moving_marker_anchors(scene):
  from openpilot.selfdrive.ui.onroad.defender_radar import SlotObservation
  other=Target(NOW-20,50.,-6.,0.,True,8,NOW+200_000_000)
  observations=tuple(SlotObservation(t.slot,'occupied',None,t,None) for t in (scene.target,other))
  scene.widget._snapshot=snapshot((scene.target,other),observations=observations)
  off=draw(scene,all_slots=True)
  scene.widget.distance_comparison=True
  on=draw(scene,all_slots=True)
  a=next(i for i in off['render']['latest']['items'] if i['role']=='surrounding')
  b=next(i for i in on['render']['latest']['items'] if i['role']=='surrounding')
  assert a['projected_anchor']==b['projected_anchor'] and a['target']==b['target']
  if b['label'][0]:
    assert all(not rl.check_collision_recs(rl.Rectangle(*b['label'][4]),rl.Rectangle(*box))
               for _,box in on['context']['readout_backgrounds'])
  else:
    assert b['label'][1] in ('LABEL_COLLISION','NO_LABEL_PLACEMENT','GENERAL_MARKER_OVERLAP')


def test_mode_visibility_transitions_use_existing_10Hz_cap_not_value_changes(tmp_path):
  from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import pending,writer,STAMP,ROUTE
  journal=writer(tmp_path)
  for delta,enabled in [(0,False),(100,False),(150,True),(200,True),(250,False)]:
    p=pending(STAMP+delta*1_000_000)
    context=dict(p[2],distance_comparison_enabled=enabled,
                 distance_candidate_display={'drawn':enabled,'reason':None if enabled else 'OPTION_OFF'})
    journal._accept((p[0],p[1],context,p[3],p[4]))
  journal._finish_file(True)
  rows=[json.loads(line) for line in gzip.open(next((tmp_path/ROUTE).glob('*.jsonl.gz')),'rt')]
  samples=[r for r in rows if r['kind']=='sample']
  assert len(samples)==3 and all(r['trigger']=='transition' for r in samples)
  assert [r['distance_candidate_comparison']['enabled'] for r in samples]==[False,True,False]
  assert journal.profile.transition_ns==100_000_000 and journal.profile.sample_ns==200_000_000
