"""An initially unconfirmed current observation is not a selected lead."""
from dataclasses import replace
from types import SimpleNamespace as NS

from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.tests.radar_test_messages import seal_frames
from openpilot.selfdrive.ui.landrover import marker_receiver
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene, frames
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import NOW, PERIOD
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, draw

scene = marker_scene


def test_never_highlighted_normal_pair_is_orange_but_actual_unstable_blocker_still_vetoes_selection(scene, monkeypatch):
  core = receiver_scene(monkeypatch)
  clock = [NOW]
  monkeypatch.setattr(marker_receiver.time, 'monotonic_ns', lambda: clock[0])
  for i in (7, 8):
    clock[0] += PERIOD
    core.set_motion(replace(core.motion,time_ns=clock[0],car_ns=clock[0],sensor_ns=clock[0],checked_ns=clock[0]))
    wire = frames(core,i)
    _, _, m2, _, m4, _ = core.decoder.decoder.layout.slots[6]
    data = {m2:200<<28 | 2048<<39 | 1036<<51, m4:7<<20 | 7<<16}
    wire = [CanData(a, ((i & 15) | data[a]).to_bytes(len(d),'little') if a in data else d, b) for a,d,b in wire]
    wire = seal_frames(wire,i)
    core.consume(NS(valid=True,logMonoTime=clock[0],can=[NS(address=a,dat=d,src=b) for a,d,b in wire]),clock[0])
  assert core.selection_decision['selected_slot'] is None
  assert core.selection_decision['ambiguity_summary']['blocking_slot'] == 6
  assert 4 in core.qualification()['unconfirmed_candidate_slots']
  w = scene.widget
  w._snapshot = (*core.snapshot(clock[0]),(*core.epoch,0),core.qualification())
  w._motion = core.motion
  scene.model.timestampEof = clock[0]
  assert w._display_memory.recent_emphasis is None
  draw(scene,show_surrounding=True)
  record = bounded_record(w._journal_pending)
  item = next(i for i in record['render']['latest']['items'] if i['role']=='radar_unconfirmed')
  assert item['target']['slot'] == 4 and item['label'][2] == '?04' and item['triangle'][0]
  assert item['projection']['selection_reason'].startswith('INITIAL_CURRENT_NOMINAL')
  assert w._highlighted is None and w._markers[1] is None
  assert record['ccm_primary_comparison']['reason'] == 'NO_QUALIFIED_PRIMARY'
  assert record['selection']['decision']['selected_slot'] is None
  # A motion poll can remove this current display membership, never choose
  # another fresh slot or retain the old point after a current path veto.
  core.set_motion(replace(core.motion,curvature=.09,yaw=1.8))
  w._snapshot = (*core.snapshot(clock[0]),(*core.epoch,0),core.qualification())
  w._motion = core.motion
  draw(scene,show_surrounding=True)
  assert w._unconfirmed_display is None
  assert not core.qualification()['unconfirmed_candidate_slots']
