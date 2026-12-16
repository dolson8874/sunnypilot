import gzip
import json

import pyray as rl
import pytest

from openpilot.selfdrive.ui.landrover.distance_comparison import OFFSET_M, candidate_distance, candidate_text
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene, snapshot, NOW
from openpilot.selfdrive.ui.onroad.defender_radar import Target, SlotLifecycle


@pytest.mark.parametrize('raw,expected', [(23.6,18.78),(22.8,17.98),(22.4,17.58),(16.6,11.78),(2.2,-2.62)])
def test_diagnostic_arithmetic_is_separate_and_preserves_negative_values(raw,expected):
  assert candidate_distance(raw) == pytest.approx(expected)
  assert candidate_text(raw,True) == f'C{expected:.1f}'
  assert candidate_text(raw,False) == f'C{expected/.3048:.1f}'


@pytest.mark.parametrize('value', [None,0.,-1.,float('nan'),float('inf')])
def test_unknown_is_not_a_corrected_object(value):
  assert candidate_distance(value) is None and candidate_text(value,True) is None


def draw(scene, **kwargs):
  scene.widget.draw(scene.rect,scene.renderer,scene.sm,**kwargs)
  return bounded_record(scene.widget._journal_pending)


@pytest.mark.parametrize('metric', [True,False])
def test_numeric_experiment_is_above_existing_rows_with_compact_backgrounds(scene,metric):
  baseline = draw(scene,metric=metric)
  old = baseline['render']['latest']
  original = {i['role']:i for i in old['items']}
  texts = [c.args for c in scene.calls['draw_text_ex'].call_args_list if c.args[1] in {i['numbers'][2] for i in old['items']}]
  scene.calls['draw_text_ex'].reset_mock()
  scene.widget.distance_comparison = True
  active = draw(scene,metric=metric)
  latest = active['render']['latest'];items = {i['role']:i for i in latest['items']}
  for role in ('model','radar'):
    for field in ('target','source','triangle','label','numbers','projected_anchor','connector','projection'):
      assert items[role][field] == original[role][field]
  after = [c.args for c in scene.calls['draw_text_ex'].call_args_list]
  original_values = {c[1] for c in texts}
  for old_call,new_call in zip(texts,[c for c in after if c[1] in original_values],strict=True):
    assert (new_call[2].x,new_call[2].y,new_call[3]) == (old_call[2].x,old_call[2].y,old_call[3])
  display = active['distance_candidate_comparison']['display']
  assert display['drawn'] and display['text'] == candidate_text(scene.target.distance,metric)
  first_top = items['model']['numbers'][4][1]
  assert display['bounds'][1]+display['bounds'][3] <= first_top
  assert display['distance_unit'] == ('m' if metric else 'ft')
  # Both original rows retain their reserved area but paint only actual text.
  for row,background in active['context']['readout_backgrounds']:
    item = items[('model','radar')[row]]
    text_bounds = item['numbers'][4]
    assert background[2] == pytest.approx(text_bounds[2]+28.)
    assert background[2] < scene.widget._readout_bounds(scene.rect).width
  comparison = active['distance_candidate_comparison']
  assert comparison['uncorrected_distance_m'] == scene.target.distance
  assert comparison['candidate_distance_m'] == pytest.approx(scene.target.distance-OFFSET_M)
  assert comparison['candidate_minus_model_m'] == pytest.approx(-OFFSET_M)
  assert comparison['model_distance_m'] == old['items'][0]['target']['distance']
  assert comparison['same_physical_vehicle'] is None and comparison['time_extrapolation']=='none'
  assert active['lead_distance_comparison'] == baseline['lead_distance_comparison']
  assert comparison['source']['member2_member3_completed_closed_ns'][0] == scene.target.time_ns
  assert scene.widget._markers[1] is scene.target


def test_comparison_row_does_not_move_existing_panel_and_is_hidden_if_no_space(scene,monkeypatch):
  existing = scene.widget._readout_bounds(scene.rect)
  extra = scene.widget._comparison_bounds(scene.rect,existing)
  assert extra.y+extra.height <= existing.y-4.
  scene.widget.distance_comparison = True
  monkeypatch.setattr(scene.widget,'_comparison_bounds',lambda *args:None)
  record = draw(scene)
  c = record['distance_candidate_comparison']
  assert c['state']=='AVAILABLE' and not c['display']['drawn']
  assert c['display']['reason']=='NO_COMPARISON_ROW_SPACE'
  assert c['candidate_distance_m'] == pytest.approx(scene.target.distance-OFFSET_M)
  assert scene.widget._comparison_bounds(scene.rect,None) is None


def test_candidate_width_failure_hides_only_the_trial_value(scene):
  base = rl.Rectangle(100.,400.,80.,112.)
  extra = rl.Rectangle(100.,344.,80.,56.)
  audit = {};original=[]
  scene.widget._draw_readout(base,scene.target,scene.target,audit=original,
                            comparison_bounds=extra,comparison_audit=audit)
  assert len(original)==2 and all(i.drawn for i in original)
  assert not audit['drawn'] and audit['reason']=='INSUFFICIENT_READOUT_SPACE'


def test_missing_model_and_missing_radar_are_independent(scene):
  scene.widget.distance_comparison = True
  scene.model.leadsV3 = []
  c = draw(scene)['distance_candidate_comparison']
  assert c['model_distance_m'] is None and c['candidate_distance_m'] is not None
  scene.widget._snapshot = snapshot(())
  c = draw(scene)['distance_candidate_comparison']
  assert c['state']=='NO_RADAR_CANDIDATE' and c['candidate_distance_m'] is None


def test_source_is_cached_draw_not_new_receiver_and_generation_is_not_vehicle_id(scene,monkeypatch):
  lifecycle = tuple(SlotLifecycle(i,5,None,i+1,7,False,True,8) for i in range(40))
  scene.widget._snapshot = (*scene.widget._snapshot,lifecycle)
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
  scene.model.leadsV3=[]
  r=draw(scene,all_slots=True)
  assert len(r['render']['latest']['slots'])==40 and len(r['render']['latest']['items'])<=41
  assert r['distance_candidate_comparison']['state']=='NO_RADAR_CANDIDATE'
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
from openpilot.selfdrive.ui.landrover.tests.test_settings import panel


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


def test_extra_row_protects_its_space_without_moving_marker_anchors(scene):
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
  assert a['label'][0] and not b['label'][0]
  assert b['label'][1] in ('LABEL_COLLISION','NO_LABEL_PLACEMENT')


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
