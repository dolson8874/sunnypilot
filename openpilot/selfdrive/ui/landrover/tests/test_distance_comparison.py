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
def test_model_row_above_radar_row_without_separate_trial_and_with_correct_units(scene,metric):
  baseline=draw(scene,metric=metric);scene.widget.distance_comparison=True;active=draw(scene,metric=metric)
  assert active['context']['readout_cells']==baseline['context']['readout_cells']
  cells=active['context']['readout_cells']
  assert [(c['role'],c['row'],c['column']) for c in cells]==[('model',0,0),('model',0,1),('radar',1,0),('radar',1,1)]
  assert [c['quantity'] for c in cells]==['distance','relative_speed']*2
  assert [c['unit'] for c in cells]==(['m','m/s']*2 if metric else ['ft','mph']*2)
  for c in cells:assert c['font_size']==56.
  assert cells[0]['bounds'][0]+cells[0]['bounds'][2]==pytest.approx(cells[2]['bounds'][0]+cells[2]['bounds'][2],abs=1e-4)
  assert cells[1]['bounds'][0]==cells[3]['bounds'][0]
  assert cells[0]['bounds'][1]+cells[0]['bounds'][3]<cells[2]['bounds'][1]
  assert not active['distance_candidate_comparison']['display']['drawn']
  assert active['distance_candidate_comparison']['display']['reason']=='SEPARATE_TRIAL_READOUT_REMOVED'
  assert active['distance_candidate_comparison']['candidate_distance_m']==pytest.approx(scene.target.distance-OFFSET_M)
  assert active['lead_distance_comparison']==baseline['lead_distance_comparison']
  for a,b in zip(baseline['render']['latest']['items'],active['render']['latest']['items']):
    for field in ('target','source','triangle','projected_anchor','numbers'):assert a[field]==b[field]
  for row,bg in active['context']['readout_backgrounds']:
    c=next(c for c in cells if c['row']==row and abs(c['bounds'][0]-14-bg[0])<.001)
    assert bg[2]==pytest.approx(c['bounds'][2]+28)


def test_legacy_comparison_toggle_does_not_reintroduce_a_third_column(scene):
  base=draw(scene);scene.widget.distance_comparison=True;active=draw(scene)
  assert len(active['context']['readout_cells'])==4
  assert active['context']['readout_cells']==base['context']['readout_cells']
  assert not any(c['role']=='trial' for c in active['context']['readout_cells'])
  assert active['readout_layout_revision']==active['context']['readout_layout_revision']==4
  assert active['context']['readout_cells_draw_sequence']==active['render']['latest']['draw_sequence']
  assert active['context']['readout_cells_draw_ns']==active['render']['latest']['draw_ns']


@pytest.mark.parametrize('metric', [True,False])
@pytest.mark.parametrize('raw,speed', [(2.2,-102.4),(60.,102.3),(99.9,-8.4)])
def test_large_negative_and_imperial_cells_stay_legible_aligned_and_inside_panel(scene,metric,raw,speed):
  model=scene.target._replace(distance=99.9,speed=-102.4,slot=None);radar=scene.target._replace(distance=raw,speed=speed)
  bounds=scene.widget._readout_bounds(scene.rect);cells=[];original=[];trial={};background=[]
  scene.widget._draw_readout(bounds,model,radar,metric=metric,comparison=True,audit=original,
                           cells_audit=cells,comparison_audit=trial,background_audit=background)
  assert len(cells)==4 and all(c['font_size']>=40 for c in cells)
  for c in cells:
    x,y,w,h=c['bounds'];assert bounds.x<=x and x+w<=bounds.x+bounds.width and bounds.y<=y and y+h<=bounds.y+bounds.height
  for row in (0,1):
    a,b=[c for c in cells if c['row']==row];assert a['bounds'][0]+a['bounds'][2]<b['bounds'][0]
  assert not trial['drawn'] and trial['reason']=='SEPARATE_TRIAL_READOUT_REMOVED'
  assert original[0].text==cells[0]['text'] and original[1].text==cells[2]['text']


def test_missing_radar_keeps_its_row_placeholders_without_moving_model(scene):
  baseline=draw(scene);scene.widget.distance_comparison=True;scene.widget._snapshot=snapshot(())
  record=draw(scene);cells=record['context']['readout_cells']
  assert [c['text'] for c in cells if c['role']=='radar']==['-','-']
  assert [c['bounds'] for c in cells if c['role']=='model']==[c['bounds'] for c in baseline['context']['readout_cells'] if c['role']=='model']
  assert not record['distance_candidate_comparison']['display']['drawn']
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
  assert not draw(scene)['distance_candidate_comparison']['display']['drawn']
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


def test_compact_columns_keep_only_a_small_gap_and_do_not_move_speed_for_missing_values(scene):
  first=draw(scene);scene.widget._snapshot=snapshot(())
  second=draw(scene)
  for record in (first,second):
    cells=record['context']['readout_cells']
    for row in (0,1):
      distance,speed=[c for c in cells if c['row']==row]
      assert speed['bounds'][0]-(distance['bounds'][0]+distance['bounds'][2])==pytest.approx(12.,abs=1e-4)
      assert distance['alignment']=='right' and speed['alignment']=='left'
  assert [c['bounds'][0] for c in first['context']['readout_cells'] if c['column']==1]==[c['bounds'][0] for c in second['context']['readout_cells'] if c['column']==1]


def test_long_trial_distance_keeps_its_number_and_minimum_font_without_reopening_the_gap(scene):
  radar=scene.target._replace(distance=3000.)
  bounds=scene.widget._readout_bounds(scene.rect)
  layout=scene.widget._readout_layout(bounds,None,radar,metric=False,radar_label='?39',unconfirmed=True)
  cells=layout['cells'];distance,speed=cells[2:4]
  assert distance[3].startswith('?39 ') and distance[7] is None and distance[5]>=40.
  assert speed[6][0]-sum((distance[6][0],distance[6][2]))==pytest.approx(12.,abs=1e-4)
