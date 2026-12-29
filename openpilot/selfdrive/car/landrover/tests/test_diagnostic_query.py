"""Live query-port inference with fake clocks/records; no transport is opened."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.car.landrover.diagnostic_query import LiveCan1Probe, prepare_query_policy, RESERVED, PROBE_NS

EPOCH = 10_000_000_000
PACKER = CANPacker('landrover_defender_2023')


class Store(dict):
  def put_bool(self, key, value, **kw): self[key] = value
  def get_bool(self, key): return bool(self.get(key, False))


class Clock:
  def __init__(self): self.now = EPOCH
  def __call__(self): return self.now
  def sleep(self, value): self.now += int(value * 1e9)


def hud(counter=0, *, corrupt=False, bus=1):
  values = {'ROLLING_COUNTER': counter, 'CRUISE_OFF': 1, 'GRAY': 1}
  a, data, _ = PACKER.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP', 1, values)
  values['CRC'] = defender_crc(data[1:5]) ^ int(corrupt)
  return NS(address=a, dat=PACKER.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP', 1, values)[1], src=bus)


def identity(*, bus=1, major=2, build=13):
  return NS(address=0x1fa, dat=bytes([0x2f, major, 0, 0])+build.to_bytes(4, 'little'), src=bus)


def record(t, *frames, valid=True):
  return NS(logMonoTime=t, valid=valid, can=frames)


def run(records, *, fixed=None, params=None, normal=None):
  clock=Clock();queue=list(records);params=Store() if params is None else params;logs=[];modes=[]
  def receive():
    if queue and queue[0].logMonoTime <= clock.now: return queue.pop(0)
    return None
  policy=prepare_query_policy(params, fixed, receive, normal or modes.append, epoch_ns=EPOCH,
                              clock_ns=clock, sleep=clock.sleep, logger=lambda *a,**k:logs.append(k))
  return policy,params,logs,modes,clock


def good():
  return [record(EPOCH,identity(),hud(0)),record(EPOCH+50_000_000,hud(1)),record(EPOCH+100_000_000,hud(2))]


def test_live_identity_and_three_current_sequenced_huds_reserve_only_the_port(monkeypatch):
  monkeypatch.delenv('FINGERPRINT',raising=False)
  policy,params,logs,modes,clock=run(good(),params=Store(CarParamsPersistent='old other car',ObdMultiplexingEnabled=True))
  assert policy.blocked_buses == frozenset({1}) and policy.obd_multiplexing is False
  assert params[RESERVED] is True and modes == [False]
  assert 'CarPlatformBundle' not in params
  assert logs[-1]['source']=='live_can1_protocol' and not logs[-1]['vehicleIdentityOverride']
  assert clock.now < EPOCH+PROBE_NS


@pytest.mark.parametrize('fixed,protected',[(CAR.LANDROVER_DEFENDER_2023,True),(CAR.RANGEROVER_VOGUE_2017,False),('TOYOTA_PRIUS',False)])
def test_explicit_selection_wins_and_never_runs_passive_probe(monkeypatch,fixed,protected):
  monkeypatch.delenv('FINGERPRINT',raising=False)
  policy,params,logs,modes,clock=run(good(),fixed=fixed,params=Store({RESERVED:True}))
  assert (policy.obd_multiplexing is False)==protected
  assert params[RESERVED] is False and modes==[] and clock.now==EPOCH


def test_old_reservation_or_automatic_vehicle_history_is_not_current_evidence(monkeypatch):
  monkeypatch.delenv('FINGERPRINT',raising=False)
  policy,params,logs,modes,clock=run([],params=Store({RESERVED:True,'CarParamsPersistent':'Defender'}))
  assert policy.obd_multiplexing is None and params[RESERVED] is False
  assert modes==[False] and clock.now==EPOCH+PROBE_NS


@pytest.mark.parametrize('variant',['wrong_bus','no_identity','unknown_family','stale_identity','future_identity','invalid_event'])
def test_unconfirmed_stream_cannot_reserve_a_port(monkeypatch,variant):
  monkeypatch.delenv('FINGERPRINT',raising=False)
  records=good()
  if variant=='wrong_bus': records=[record(EPOCH,identity(bus=0),hud(0,bus=0))]
  elif variant=='no_identity': records[0]=record(EPOCH,hud(0))
  elif variant=='unknown_family': records[0]=record(EPOCH,identity(major=3),hud(0))
  elif variant=='stale_identity': records[0]=record(EPOCH-2_000_000_000,identity())
  elif variant=='future_identity': records=[record(EPOCH+PROBE_NS+1,identity())]
  elif variant=='invalid_event': records[0]=record(EPOCH,identity(),hud(0),valid=False)
  policy,params,*_=run(records)
  assert policy.obd_multiplexing is None and params[RESERVED] is False


@pytest.mark.parametrize('variant',['duplicate','bad_crc','only_one','expired_gap','identity_changed'])
def test_partial_fpga_evidence_stops_query_instead_of_rerouting_occupied_port(monkeypatch,variant):
  monkeypatch.delenv('FINGERPRINT',raising=False)
  records=good()
  if variant=='duplicate': records=[record(EPOCH,identity(),hud(0)),record(EPOCH+50_000_000,hud(0)),record(EPOCH+100_000_000,hud(0))]
  elif variant=='bad_crc':records[1]=record(EPOCH+50_000_000,hud(1,corrupt=True))
  elif variant=='only_one':records=records[:1]
  elif variant=='expired_gap':records=[records[0],record(EPOCH+500_000_000,hud(1)),record(EPOCH+550_000_000,hud(2))]
  elif variant=='identity_changed':records[2]=record(EPOCH+100_000_000,identity(build=6),hud(2))
  params=Store()
  with pytest.raises(RuntimeError,match='query stopped'):run(records,params=params)
  assert params[RESERVED] is False


def test_initial_normal_mode_confirmation_failure_prevents_probe_and_queries(monkeypatch):
  monkeypatch.delenv('FINGERPRINT',raising=False)
  def failed(_):raise TimeoutError('normal mode not applied')
  with pytest.raises(TimeoutError):run(good(),normal=failed)


def test_out_of_order_and_duplicate_frames_do_not_create_three_observations():
  p=LiveCan1Probe(EPOCH)
  for f in (identity(),hud(0)):p.receive(f.address,f.src,f.dat,EPOCH,EPOCH)
  for t in (EPOCH,EPOCH-1,EPOCH+1):
    f=hud(0);p.receive(f.address,f.src,f.dat,t,EPOCH+1)
  assert not p.confirmed(EPOCH+1) and p.hud_samples==1


@pytest.mark.parametrize('variant', ['wrong_id', 'short_dlc', 'unknown_record', 'unsupported_version'])
def test_invalid_fixed_identity_records_never_confirm(variant):
  f=identity()
  if variant=='wrong_id': f.address+=1
  elif variant=='short_dlc': f.dat=f.dat[:-1]
  elif variant=='unknown_record': f.dat=bytes([0x28])+f.dat[1:]
  else: f.dat=bytes([0x3f])+f.dat[1:]
  records=good();records[0]=record(EPOCH,f,hud(0))
  assert run(records)[0].obd_multiplexing is None


def test_old_identity_cannot_replace_current_build():
  p=LiveCan1Probe(EPOCH)
  for t,build in ((EPOCH+10,13),(EPOCH+9,6)):
    f=identity(build=build);p.receive(f.address,f.src,f.dat,t,EPOCH+10)
  assert p.identity.build_id==13 and p.identity_stamp==EPOCH+10


def test_receive_failure_stops_before_any_query():
  def failed():raise OSError('CAN subscriber failed')
  params=Store({RESERVED:True});clock=Clock();modes=[]
  with pytest.raises(OSError):
    prepare_query_policy(params,None,failed,modes.append,epoch_ns=EPOCH,clock_ns=clock,sleep=clock.sleep)
  assert modes==[False] and params[RESERVED] is False


def test_busy_input_is_bounded_even_when_mock_clock_does_not_advance():
  from openpilot.selfdrive.car.landrover.diagnostic_query import MAX_PACKETS
  calls=[];clock=Clock()
  def receive():calls.append(1);return record(EPOCH)
  p=prepare_query_policy(Store(),None,receive,lambda _:None,epoch_ns=EPOCH,clock_ns=clock,sleep=clock.sleep)
  assert len(calls)==MAX_PACKETS and p.obd_multiplexing is None


@pytest.mark.parametrize('refused', [False, True])
def test_unstored_reservation_stops_queries(refused):
  class FailingStore(Store):
    def put_bool(self,key,value,**kw):
      if value != refused:super().put_bool(key,value,**kw)
  params=FailingStore({RESERVED:not refused})
  with pytest.raises(RuntimeError,match='not stored'):run(good(),params=params)


def test_transient_reservation_is_not_a_user_setting(tmp_path):
  from openpilot.common.params import Params, ParamKeyFlag
  params=Params(str(tmp_path))
  params.put_bool(RESERVED,True,block=True)
  for flag in (ParamKeyFlag.CLEAR_ON_MANAGER_START,ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION,ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION):
    assert RESERVED.encode() in params.all_keys(flag)
  assert RESERVED.encode() not in params.all_keys(ParamKeyFlag.PERSISTENT)


def test_card_passes_current_port_constraint_without_forcing_fingerprint(monkeypatch):
  from unittest.mock import Mock
  from openpilot.selfdrive.car import card
  from openpilot.selfdrive.car.landrover import diagnostic_query
  from openpilot.sunnypilot.selfdrive.car import interfaces as extension
  clock=Clock();params=Store();queue=good();modes=[];captured={}
  def receive():return queue.pop(0) if queue and queue[0].logMonoTime<=clock.now else None
  prepare=diagnostic_query.prepare_query_policy
  def current_policy(*args,**kwargs):
    return prepare(*args,**kwargs,clock_ns=clock,sleep=clock.sleep,logger=lambda *a,**kw:None)
  class IdentificationReached(Exception):pass
  def identify(*args,**kwargs):
    captured.update(fingerprint=args[6],policy=kwargs['query_policy'])
    raise IdentificationReached
  monkeypatch.delenv('FINGERPRINT',raising=False)
  monkeypatch.setattr(card,'Params',lambda:params)
  monkeypatch.setattr(card.time,'monotonic_ns',clock)
  monkeypatch.setattr(card.messaging,'sub_sock',lambda *a,**kw:None)
  monkeypatch.setattr(card.messaging,'SubMaster',lambda *a,**kw:{})
  monkeypatch.setattr(card.messaging,'PubMaster',lambda *a,**kw:NS(sock={'sendcan':None}))
  monkeypatch.setattr(card.messaging,'recv_one_retry',lambda *a:NS(can=[1]))
  monkeypatch.setattr(card.messaging,'recv_one_or_none',lambda *a:receive())
  monkeypatch.setattr(card,'can_comm_callbacks',lambda *a:(Mock(),Mock()))
  monkeypatch.setattr(card,'obd_callback',lambda *a:modes.append)
  monkeypatch.setattr(diagnostic_query,'prepare_query_policy',current_policy)
  monkeypatch.setattr(extension,'initialize_params',lambda *a:[])
  monkeypatch.setattr(card,'get_car',identify)
  with pytest.raises(IdentificationReached):card.Car()
  assert captured['fingerprint'] is None and captured['policy'].blocked_buses==frozenset({1})
  assert modes==[False] and params[RESERVED] is True
