"""Read-only marker pipeline: ordered CAN time, bounded work and independent motion."""
from dataclasses import replace
from types import SimpleNamespace as NS
import threading

import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.tests.radar_test_messages import seal_frames
from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans, Target, SlotObservation
from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, START, PERIOD
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, snapshot
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, select_motion_target
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion import motion, inputs, NOW
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion_stationary import lifecycle
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record

scene = marker_scene


def test_idle_host_expiration_cannot_destroy_delayed_in_progress_members():
  good, old_behavior = RadarMarkerScans(), RadarMarkerScans()
  first = scan_frames(good, 0)
  for decoder in (good, old_behavior):
    decoder.update(START, first[:100])
  good.expire_display(START+300_000_000)
  old_behavior.expire(START+300_000_000)  # Reproduce the previous host-clock path.
  for decoder in (good, old_behavior):
    decoder.update(START+10_000_000, first[100:])
    decoder.update(START+PERIOD, scan_frames(decoder, 1))
  assert good.decoder.result_counts['complete'] == 1
  assert old_behavior.decoder.result_counts['SCAN_TIMEOUT'] == 1
  assert old_behavior.decoder.result_counts['complete'] == 0
  assert good.decoder.current.start_ns == START+PERIOD


def test_irrelevant_delayed_event_does_not_advance_the_radar_watermark(scene, monkeypatch):
  decoder = RadarMarkerScans()
  frames = scan_frames(decoder, 0)
  decoder.update(START, frames[:100])
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: START+800_000_000)
  scene.widget._consume_can(decoder, NS(valid=True, logMonoTime=START+1, can=[]))
  assert decoder.decoder.current is not None
  assert decoder.timing()['event_to_process_ns'] == 799_999_999
  scene.widget._consume_can(decoder, NS(valid=True, logMonoTime=START+10_000_000, can=frames[100:]))
  scene.widget._consume_can(decoder, NS(valid=True, logMonoTime=START+PERIOD, can=scan_frames(decoder,1)))
  assert decoder.decoder.result_counts['complete'] == 1
  decoder.expire_display(START+800_000_000)
  assert not decoder.targets
  # A real gap between relevant Events still expires the bounded pending scan.
  scene.widget._consume_can(decoder, NS(valid=True, logMonoTime=START+1_000_000_000,
                                      can=scan_frames(decoder,2)[:1]))
  assert decoder.decoder.result_counts['SCAN_TIMEOUT'] == 1


def test_large_can_event_is_chunked_without_loss_or_reordering(scene):
  chunks=[]
  decoder=NS(decoder=NS(layout=NS(messages={1})),receive_counts={},update=lambda *a,**kw:None)
  from collections import Counter
  decoder.receive_counts=Counter()
  def update(stamp,frames,**kwargs):
    assert stamp==NOW and len(frames)<=markers.CAN_FRAMES_PER_STEP
    chunks.extend(int.from_bytes(x.dat,'little') for x in frames)
  decoder.update=update
  frames=[CanData(1,i.to_bytes(4,'little'),1) for i in range(1000)]
  scene.widget._consume_can(decoder, NS(valid=True,logMonoTime=NOW,can=frames))
  assert chunks==list(range(1000))
  assert decoder.receive_counts['scheduling_yields']==1000//markers.CAN_FRAMES_PER_STEP


def test_motion_poll_continues_while_can_decoder_is_busy(scene):
  from collections import Counter
  entered, release, observed = threading.Event(),threading.Event(),threading.Event()
  sm=inputs();sm.update=lambda _: observed.set()
  # No physical clock claims: only exercise scheduling independence here.
  from openpilot.selfdrive.ui.landrover.radar_motion import MotionEstimator
  stop=threading.Event()
  def busy_can(*args, **kwargs):entered.set();release.wait(1.)
  decoder=NS(decoder=NS(layout=NS(messages={1})),receive_counts=Counter(),update=busy_can)
  msg=NS(valid=True,logMonoTime=NOW,can=[CanData(1,b'12345678',1)])
  can_thread=threading.Thread(target=scene.widget._consume_can,args=(decoder,msg))
  motion_thread=threading.Thread(target=scene.widget._motion_loop,args=(sm,MotionEstimator(),stop))
  try:
    can_thread.start();assert entered.wait(.5);motion_thread.start()
    assert observed.wait(.5) and not release.is_set()
    assert scene.widget._motion.checked_ns==NOW
  finally:
    stop.set();release.set();can_thread.join(1.);motion_thread.join(1.)
  assert not motion_thread.is_alive()


@pytest.mark.parametrize('distance',[.2,1.4,12.,65.,100.,150.,204.7])
def test_valid_occupied_range_has_no_host_distance_cut(distance):
  decoder=RadarMarkerScans();address=decoder.decoder.slot_member2[4]
  for counter in range(3):
    frames=[]
    for a,data,bus in scan_frames(decoder,counter):
      if a==address:
        signal=decoder.decoder.layout.messages[a].sigs['RANGE_EST_M']
        word=int.from_bytes(data,'little');mask=((1<<signal.size)-1)<<signal.start_bit
        raw=round((distance-signal.offset)/signal.factor)
        data=((word&~mask)|(raw<<signal.start_bit)).to_bytes(len(data),'little')
      frames.append(CanData(a,data,bus))
    decoder.update(START+counter*PERIOD,[CanData(*f) for f in seal_frames(frames,counter)])
  assert decoder.observations[4].state=='occupied' and decoder.observations[4].reason is None
  assert decoder.targets[0].distance==pytest.approx(distance) and decoder.targets[0].stable


@pytest.mark.parametrize('speed',[0.,5.,15.,30.])
def test_selection_distance_is_not_speed_horizon(speed):
  target=Target(NOW,65.,0.,0.,slot=4)
  m=replace(motion(),speed=speed,standstill=speed==0)
  audit={}
  assert select_motion_target((target,),m,NOW,audit=audit)[0] is target
  assert audit['corridor']['distance_limit_m'] is None
  assert audit['candidates'][0]['rank']==0 and audit['candidates'][0]['evaluation_rank']==0


def test_uncertain_nominal_track_is_explicit_trial_not_a_confirmed_lead(scene):
  target=scene.target
  m=replace(scene.widget._motion,curvature_error=.005)
  life=lifecycle(slot=target.slot)
  audit={}
  assert select_motion_target((target,),m,NOW,audit=audit,lifecycles=(life,))[0] is target
  assert audit['selection_status']=='trial' and audit['candidates'][0]['uncertainty']=='OVERLAPPING'
  scene.widget._snapshot=(*snapshot((target,)),(life,))
  scene.widget._motion=m
  scene.widget.draw(scene.rect,scene.renderer,scene.sm)
  record=bounded_record(scene.widget._journal_pending)
  radar=next(i for i in record['render']['latest']['items'] if i['role']=='radar')
  assert radar['label'][2]=='04?' and radar['triangle'][0]
  assert record['selection']['decision']['selection_status']=='trial'
  assert record['selection']['decision']['paired'] is False
  assert radar['target']==target._asdict()


@pytest.mark.parametrize('changes',[{'reinitialized':True},{'consecutive_publication':False},{'index_raw':0}])
def test_reuse_or_unknown_lifecycle_cannot_create_uncertain_trial(changes):
  target=Target(NOW,50.,0.,0.,slot=4)
  assert select_motion_target((target,),replace(motion(),curvature_error=.005),NOW,
    lifecycles=(lifecycle(**changes),))[0] is None


def test_ambiguous_and_adjacent_tracks_are_not_resolved_by_model_numbers():
  a=Target(NOW,40.,0.,0.,slot=4);b=a._replace(slot=5,distance=41.,lateral=2.)
  m=replace(motion(),curvature_error=.005)
  audit={}
  assert select_motion_target((a,b),m,NOW,audit=audit,lifecycles=(lifecycle(),lifecycle(slot=5)))[0] is None
  assert audit['selection_reason']=='UNCERTAINTY_OVERLAP_AMBIGUITY'
  assert audit['candidates'][1]['reason']=='OUTSIDE_MOTION_CORRIDOR'


def test_general_slots_do_not_require_selection_or_stable_track(scene):
  target=scene.target._replace(distance=150.,stable=False)
  scene.widget._motion=Motion()
  obs=SlotObservation(target.slot,'occupied',None,target,None)
  scene.widget._snapshot=snapshot((target,),observations=(obs,))
  scene.widget.draw(scene.rect,scene.renderer,scene.sm,show_surrounding=True)
  record=bounded_record(scene.widget._journal_pending)
  assert record['selection']['decision']['selected_slot'] is None
  item=next(i for i in record['render']['latest']['items'] if i['role']=='surrounding')
  assert item['label'][0] and item['target']['distance']==150.


@pytest.mark.parametrize('offset', [-1, 1_000_000_000])
def test_m3_outside_its_publication_is_not_a_usable_reading(monkeypatch, offset):
  decoder=RadarMarkerScans()
  decoder.update(START,scan_frames(decoder,0))
  original=decoder.decoder.slot_receipt
  def receipt(slot):
    value=original(slot)
    return value._replace(member3_ns=value.member2_ns+offset) if value is not None and slot==4 else value
  # A prior or future member outside its scan interval is not usable evidence.
  monkeypatch.setattr(decoder.decoder,'slot_receipt',receipt)
  decoder.update(START+PERIOD,scan_frames(decoder,1))
  assert decoder.observations[4].reason=='MEMBER_RECEIPT_OUTSIDE_PUBLICATION'
  assert not decoder.targets


def test_member_deadline_tracks_earlier_m3_without_changing_original_m2_time(monkeypatch):
  decoder=RadarMarkerScans()
  decoder.update(START,scan_frames(decoder,0)[:100])
  decoder.update(START+20_000_000,scan_frames(decoder,0)[100:])
  # All members of this fixture were in the first packet; independently adjust
  # the per-member observation within the valid scan interval.
  original=decoder.decoder.slot_receipt
  def receipt(slot):
    r=original(slot)
    return r._replace(member2_ns=START+20_000_000,member3_ns=START+10_000_000) if slot==4 else r
  original_estimate=decoder.decoder.slot_estimate
  def estimate(slot):
    value=original_estimate(slot)
    return value._replace(mono_time_ns=START+20_000_000) if slot==4 else value
  monkeypatch.setattr(decoder.decoder,'slot_receipt',receipt)
  monkeypatch.setattr(decoder.decoder,'slot_estimate',estimate)
  decoder.update(START+PERIOD,scan_frames(decoder,1))
  target=decoder.targets[0]
  assert target.time_ns==START+20_000_000
  assert target.valid_until_ns==START+510_000_000  # M3 + existing 500ms cap.


def test_normal_projection_exclusion_is_logged_separately_from_selection(scene):
  target=scene.target._replace(slot=7,distance=150.)
  scene.widget._snapshot=snapshot((scene.target,target),observations=(SlotObservation(7,'occupied',None,target,None),))
  def no_ground(*args,**kwargs):kwargs['audit']['reason']='NO_CONFIDENT_GROUND_SUPPORT';return None
  scene.renderer.project_defender_lead=no_ground
  scene.widget.draw(scene.rect,scene.renderer,scene.sm,show_surrounding=True)
  record=bounded_record(scene.widget._journal_pending)
  assert record['context']['general_slot_evaluation']['slots'][7]['reason']=='NO_CONFIDENT_GROUND_SUPPORT'
  assert record['selection']['decision']['selection_reason']!='NO_CONFIDENT_GROUND_SUPPORT'
  scene.widget.suppress('ALERT_PRIORITY')
  record=bounded_record(scene.widget._journal_pending)
  assert record['context']['general_slot_evaluation']['gate']=='ALERT_PRIORITY'
  assert record['render']['latest']['items']==[]


def test_beyond_100m_uses_observed_ground_and_never_extrapolates():
  import numpy as np
  import raylib_nb as rl
  from openpilot.selfdrive.ui.landrover.marker_projection import GroundSurface
  s=GroundSurface([[0.,0.,0.],[180.,0.,0.]],[],[],[],0.)
  matrix=np.array([[500.,-500.,0.],[300.,0.,500.],[1.,0.,0.]])
  audit={}
  assert s.project(150.,0.,1.4,matrix,rl.Rectangle(0,0,1000,600),audit=audit) is not None
  assert audit['source']=='motion_path_ground'
  assert s.project(190.,0.,1.4,matrix,rl.Rectangle(0,0,1000,600)) is None


def test_future_unrelated_event_cannot_poison_relevant_timestamp_order(scene, monkeypatch):
  decoder=RadarMarkerScans();frames=scan_frames(decoder,0)
  decoder.update(START,frames[:100])
  monkeypatch.setattr(markers.time,'monotonic_ns',lambda:START+2_000_000_000)
  scene.widget._consume_can(decoder,NS(valid=True,logMonoTime=START+1_000_000_000,can=[]))
  assert decoder.decoder.last_ns==START
  scene.widget._consume_can(decoder,NS(valid=True,logMonoTime=START+10_000_000,can=frames[100:]))
  scene.widget._consume_can(decoder,NS(valid=True,logMonoTime=START+PERIOD,can=scan_frames(decoder,1)))
  assert decoder.decoder.result_counts['complete']==1
  assert decoder.receive_counts['reordered_chunks']==0
  assert decoder.receive_counts['max_can_frames_per_step']<=64
