"""A motion-only hypothesis may be annotated, never promoted to an accepted lead."""
from dataclasses import replace

import pytest

from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.landrover.marker_stability import observation_key, unconfirmed_current_slot
from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, draw, NOW

scene = marker_scene


def conflict(monkeypatch):
  core = receiver_scene(monkeypatch)
  # Model an accepted scan without a winner, while keeping its real normal
  # receive pool. A new motion evaluation must not turn it into a selection.
  core.selection_decision = {**core.selection_decision,'selected_slot':None,'candidate_ranking':{}}
  core.validate_selection(NOW)
  assert core.selection_validation['reason'] == 'CURRENT_CANDIDATE_CONFLICT'
  return core, (*core.snapshot(NOW),(*core.epoch,0),core.qualification())


def test_current_normal_motion_hypothesis_draws_as_unknown_only(scene,monkeypatch):
  core,snap = conflict(monkeypatch)
  point = unconfirmed_current_slot(snap,core.motion,NOW,None)
  assert point is not None and point.slot == core.selection_validation['current_candidate_slot']
  before = core.qualification()
  scene.widget._snapshot,scene.widget._motion = snap,core.motion
  draw(scene,show_surrounding=True)
  record = bounded_record(scene.widget._journal_pending)
  item = next(i for i in record['render']['latest']['items'] if i['role']=='radar_unconfirmed')
  assert item['triangle'][0] and item['label'][2] == f'?{point.slot:02d}'
  assert item['projection']['selection_reason'].startswith('MOTION_REVALIDATED_NORMAL_SLOT_DISPLAY_ONLY')
  assert item['projection']['selection_eligible'] is False
  assert scene.widget._highlighted is None and scene.widget._markers[1] is None
  assert record['selection']['decision']['selected_slot'] is None
  assert record['ccm_primary_comparison']['reason'] == 'NO_QUALIFIED_PRIMARY'
  assert core.qualification() == before
  draw(scene,show_surrounding=False)
  assert scene.widget._unconfirmed_display is None
  scene.widget.suppress('ALERT_PRIORITY')
  assert scene.widget._unconfirmed_display is None


@pytest.mark.parametrize('bad',('no_proof','generation','receipt','member3','count','old_motion','old_validation','future','pending','empty','epoch','publication','boundary','expired','unnormal','unknown_reason'))
def test_no_reason_whitelist_can_bypass_exact_current_slot_evidence(monkeypatch,bad):
  core,snap = conflict(monkeypatch)
  proof={**snap[10],'selection_validation':dict(snap[10]['selection_validation'])}
  validation=proof['selection_validation'];rows=list(validation['motion_display_evidence'])
  slot=rows[0][0];point=next(t for t in snap[0] if t.slot==slot)
  changed=list(snap);changed[10]=proof;motion=core.motion
  if bad=='no_proof':validation['motion_display_evidence']=()
  if bad in ('generation','receipt','member3','count'):
    for index,row in enumerate(rows):
      s,key,m2,m3,count=row
      rows[index]=(s,(key[0],s,key[2]+1) if bad=='generation' else key,
                   m2+1 if bad=='receipt' else m2,m3+1 if bad=='member3' else m3,1 if bad=='count' else count)
    validation['motion_display_evidence']=tuple(rows)
  if bad=='old_motion':motion=replace(motion,time_ns=motion.time_ns-1)
  if bad=='old_validation':validation['validated_ns']=1
  if bad=='future':validation['validated_ns']=NOW+1
  if bad in ('pending','empty'):changed[2]=tuple(('incomplete','PENDING_HISTORY_CHANGE') if bad=='pending' else ('observed-empty','ZERO_SLOT_INDEX') for _ in changed[2])
  if bad=='epoch':changed[9]=(*core.epoch,1)
  if bad=='publication':changed[3]=changed[3]._replace(counter=(changed[3].counter+1)&15)
  if bad=='boundary':changed[7]=tuple(l._replace(boundary_reason='KINEMATIC_DISCONTINUITY') for l in changed[7])
  if bad=='expired':changed[0]=tuple(t._replace(valid_until_ns=NOW-1) for t in changed[0])
  if bad=='unnormal':proof['normal_display_slots']=()
  if bad=='unknown_reason':validation['reason']='NEAREST_UNSTABLE'
  assert unconfirmed_current_slot(tuple(changed),motion,NOW,observation_key(snap,point)) is None
