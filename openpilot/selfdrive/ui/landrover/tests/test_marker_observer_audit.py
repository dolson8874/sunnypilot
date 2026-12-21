"""An observer audit is source-time evidence, never draw-time permission."""
from copy import deepcopy
from unittest.mock import Mock

import pytest

from openpilot.selfdrive.ui.landrover.marker_audit import publication_audit
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.landrover.tests.test_marker_followup import evidence
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, NOW, draw

scene=marker_scene


def install(scene):
  w=scene.widget
  assert w._emphasis.update(scene.target,w._snapshot,NOW) is scene.target
  proof={**evidence(w._emphasis),'selection_revision':2,
    'selection_decision':{'decision_ns':NOW-1,'selected_slot':4,'selection_reason':'NEAREST_STABLE_MOTION_CANDIDATE',
                          'selection_status':'candidate','motion':w._motion.record()},
    'selection_validation':{'validated_ns':NOW,'selected_slot':4,'reason':None}}
  audit={'audit_ns':NOW-1,'model_ns':None,'selection_audit_publication':w._snapshot[3]._asdict(),
    'source_epoch':w._snapshot[9],'authoritative_selection':False,'audit_source':'observer_accepted_publication',
    'candidates':[{'slot':4,'reason':'ELIGIBLE','distance_m':30.,'stable':True,'selected':True,'rank':0}]}
  proof['selection_audit']=audit;w._snapshot=(*w._snapshot,proof)
  return audit


def test_ui_does_not_rerun_selector_or_mutate_received_audit(scene,monkeypatch):
  audit=install(scene);original=deepcopy(audit)
  duplicate=Mock(side_effect=AssertionError('duplicate UI selector'))
  monkeypatch.setattr('openpilot.selfdrive.ui.onroad.defender_lead_markers.select_motion_target',duplicate)
  draw(scene);r=bounded_record(scene.widget._journal_pending)
  assert r['selection']['sample']['audit_ns']==NOW-1 and r['draw_ns']==NOW
  assert r['selection']['sample']['audit_source']=='observer_accepted_publication'
  assert not r['selection_audit_matches_decision'] and r['selection_decision_matches_draw']
  assert audit==original and duplicate.call_count==0
  proof=r['context']['receiver_observation']['accepted_candidate']
  assert 'selection_audit' not in proof and proof['selection_audit_location'].startswith('selection.sample:')
  assert 'selection_audit' not in r['context']['emphasis']['accepted_evidence']


@pytest.mark.parametrize('change,reason', [('future','INVALID_OBSERVER_AUDIT_TIME'),('epoch','OBSERVER_AUDIT_IDENTITY_MISMATCH'),
                                          ('publication','OBSERVER_AUDIT_IDENTITY_MISMATCH'),('size','INVALID_OBSERVER_AUDIT_BOUND')])
def test_bad_diagnostic_does_not_change_current_selection(scene,change,reason):
  audit=install(scene)
  if change=='future':audit['audit_ns']=NOW+1
  elif change=='epoch':audit['source_epoch']=(99,99,99)
  elif change=='publication':audit['selection_audit_publication']={}
  else:audit['candidates']*=41
  assert publication_audit(scene.widget._snapshot,NOW)==(None,reason)
  draw(scene);r=bounded_record(scene.widget._journal_pending)
  assert r['selection']['sample'] is None
  assert r['selection']['decision']['selected_slot']==4
  assert r['selection']['decision']['observer_audit_reason']==reason


def test_pending_veto_changes_display_decision_not_historical_source_audit(scene):
  audit=install(scene);before=deepcopy(audit)
  states=list(scene.widget._snapshot[2]);states[4]=('incomplete','PENDING_HISTORY_CHANGE')
  scene.widget._snapshot=(*scene.widget._snapshot[:2],tuple(states),*scene.widget._snapshot[3:])
  draw(scene);r=bounded_record(scene.widget._journal_pending)
  assert r['selection']['decision']['selected_slot'] is None
  assert audit==before and r['selection']['sample']['candidates'][0]['selected'] is True
  # Diagnostic selection is explicitly historical, never promoted into display.
  assert not r['render']['latest']['items'][1]['triangle'][0]


def test_real_receiver_audit_roundtrip_keeps_publication_and_current_veto_separate(monkeypatch):
  import pickle
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.ui.landrover import marker_receiver as receiver
  from openpilot.selfdrive.ui.landrover.radar_motion import Motion
  from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, START, PERIOD
  core=receiver.OrderedReceiver(epoch=(17,START));stamp=[START]
  monkeypatch.setattr(receiver.time,'monotonic_ns',lambda:stamp[0])
  for i in range(6):
    stamp[0]=START+i*PERIOD
    core.set_motion(Motion(time_ns=stamp[0],car_ns=stamp[0],checked_ns=stamp[0],speed=20.,curvature_error=.00001,reason=None))
    core.consume(NS(logMonoTime=stamp[0],valid=True,can=[NS(address=a,dat=d,src=b) for a,d,b in scan_frames(core.decoder,i)]),stamp[0])
  snap=(*core.snapshot(stamp[0]),(*core.epoch,core.counts['stream_epoch']),core.qualification())
  audit,reason=publication_audit(snap,stamp[0]);assert reason is None and audit is not None
  assert len(audit['candidates'])==1 and audit['accepted_selected_slot']==4
  payload=pickle.dumps((receiver.IPC_VERSION,snap,core.motion),protocol=5)
  assert len(payload)<receiver.MAX_PACKET
  assert publication_audit(pickle.loads(payload)[1],stamp[0])==(audit,None)
  # Diagnostic row bound stress is synthetic, distinct from the one occupied slot.
  expanded={**audit,'candidates':[{**audit['candidates'][0],'slot':i} for i in range(40)]}
  assert len(pickle.dumps((*snap[:10],{**snap[10],'selection_audit':expanded}),protocol=5))<receiver.MAX_PACKET
  before=deepcopy(audit)
  core.set_motion(Motion(time_ns=stamp[0],checked_ns=stamp[0],reason='INVALID_MOTION_INPUT'))
  assert core.qualification()['selection_audit']==before
  assert core.qualification()['count']==0
  # Old source geometry is diagnostic only; expired input resets its epoch.
  core.consume(NS(logMonoTime=stamp[0],valid=True,can=[]),stamp[0]+2_000_000_000)
  assert core.selection_audit is None


def test_worker_value_references_are_exact_reversible_and_never_mutate_ui_graph():
  from openpilot.selfdrive.ui.landrover.marker_audit import compact_audit_values
  source={'audit_source':'observer_accepted_publication','audit_ns':NOW-1,'motion':{'time_ns':NOW-2},
          'candidate_ranking':{'primary_slot':4},'shared_path_evidence':{'scans':3},'candidates':[{'slot':4}]}
  decision={'decision_ns':NOW,'motion':{'time_ns':NOW},'candidate_ranking':{'primary_slot':4},'shared_path_evidence':{'scans':3}}
  selection={'sample':source,'decision':decision};before=deepcopy(selection)
  compact=compact_audit_values(selection)
  assert selection==before and compact['sample']['audit_ns']==NOW-1
  assert compact['sample']['motion']==source['motion']  # Different times never collapse.
  assert compact['sample']['value_references']=={'candidate_ranking':'selection.decision.candidate_ranking',
                                              'shared_path_evidence':'selection.decision.shared_path_evidence'}
  restored={k:v for k,v in compact['sample'].items() if k not in ('value_references','value_reference_revision')}
  for key,path in compact['sample']['value_references'].items():
    assert path=='selection.decision.'+key
    restored[key]=compact['decision'][key]
  assert restored==source and compact_audit_values(compact)==compact
