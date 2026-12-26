"""No-log profile suppresses capture I/O, never grants a test or changes Params."""
from types import SimpleNamespace as NS

import pytest
from opendbc.car.landrover.warning_test_modes import BUILD6, BUILD7_TRIAL
from openpilot.selfdrive.car.landrover.fpga.capture_profile import CaptureProfile
from openpilot.selfdrive.car.landrover.warning_test import STATUS
from openpilot.selfdrive.car.landrover.tests.test_warning_test import Store, NOW
from openpilot.system.flexray_logd.status import CaptureStatus, display_state
from openpilot.cereal import messaging


def record(key=BUILD7_TRIAL, stamp=NOW, epoch=NOW-1):
  return dict(onroadDefender=True, updatedNs=stamp, firmwareObservedNs=stamp,
              controllerStartNs=epoch, firmwareIdentity=list(key))


def test_exact_live_trial_pause_latches_through_stale_io_and_only_known_product_resumes():
  params = Store(FlexrayLoggingEnabled=True)
  params[STATUS] = record()
  before = dict(params)
  p = CaptureProfile(params)
  p.poll(NOW)
  assert p.paused and p.reason(NOW) == 'NO_RAW_WARNING_TRIAL'
  assert dict(params) == before
  p.poll(NOW + 4_000_000_000)
  assert p.paused and p.reason(NOW + 4_000_000_000) == 'FIRMWARE_CONFIRMATION_REQUIRED'
  params[STATUS] = record((2,0,0,8), NOW+4_100_000_000)
  p.poll(NOW + 4_100_000_000)
  assert p.paused  # Unknown image is not evidence that raw capture is supported.
  params[STATUS] = record(BUILD6, NOW+4_200_000_000)
  p.poll(NOW + 4_200_000_000)
  assert not p.paused and params['FlexrayLoggingEnabled'] is True


@pytest.mark.parametrize('bad', ['missing','offroad','stale_report','stale_can','future','epoch','malformed','bool','unknown'])
def test_invalid_or_unknown_record_never_pauses_a_normal_capture(bad):
  value = record()
  if bad == 'missing': value = None
  elif bad == 'offroad': value['onroadDefender'] = False
  elif bad == 'stale_report': value['updatedNs'] = NOW-2_000_000_000;value['firmwareObservedNs'] = NOW-2_000_000_000
  elif bad == 'stale_can': value['controllerStartNs'] = NOW-5_000_000_000;value['firmwareObservedNs'] = NOW-4_000_000_000
  elif bad == 'future': value['updatedNs'] = NOW+1
  elif bad == 'epoch': value['controllerStartNs'] = NOW+1
  elif bad == 'malformed': value['firmwareIdentity'] = [2,0,7]
  elif bad == 'bool': value['firmwareIdentity'] = [2,0,0,True]
  else: value['firmwareIdentity'] = [2,0,0,8]
  params = Store();params[STATUS] = value
  p = CaptureProfile(params);p.poll(NOW)
  assert not p.paused


def test_suspension_invalidates_native_warning_and_keeps_optional_can_observer_alive():
  calls = []
  stock = NS(invalidate_native=calls.append, snapshot=lambda now:{'version':0,'enabled':False},
             submit_flexray=lambda *a:(_ for _ in ()).throw(AssertionError('raw after suspension')))
  sent = []
  t = CaptureStatus(NS(send=lambda *args:sent.append(args)), clock=lambda:NOW/1e9, stock_acc=stock)
  t.last_frame = NOW/1e9
  t.suspend_capture('NO_RAW_WARNING_TRIAL')
  t.observe_frames([{'address':0,'src':6,'dat':b''}])
  t.received_counts({6:1}, NOW/1e9)
  event = messaging.new_message('flexrayStatus');event.flexrayStatus = t.snapshot()
  assert display_state(event.flexrayStatus, NOW/1e9, received_at=NOW/1e9) == 'suspended'
  assert not event.flexrayStatus.oemSteeringWarning.valid
  assert event.flexrayStatus.src6Rate == 0.
  assert t.stock_acc is stock and calls == ['NO_RAW_WARNING_TRIAL']


@pytest.mark.parametrize('restore', [False,True])
def test_managed_loop_does_not_start_or_retry_native_while_trial_is_known(monkeypatch, restore):
  from openpilot.system.flexray_logd import flexrayd as module
  now = [NOW/1e9]
  params = Store(FlexrayLoggingEnabled=True);params[STATUS] = record()
  params.get_bool = lambda key: bool(params.get(key, False))
  handlers = {}
  monkeypatch.setattr(module.signal, 'signal', lambda sig,fn:handlers.__setitem__(sig,fn))
  monkeypatch.setattr(module, 'Params', lambda:params)
  monkeypatch.setattr(module, 'LoggerStartup', lambda *a,**k:NS(poll=lambda:None,close=lambda:None))
  monkeypatch.setattr(module, 'start_usb_inventory', lambda:None)
  monkeypatch.setattr(module, 'stock_acc_supported', lambda params:False)
  monkeypatch.setattr(module.time, 'monotonic', lambda:now[0])
  monkeypatch.setattr(module.time, 'monotonic_ns', lambda:int(now[0]*1e9))
  sent=[];monkeypatch.setattr(module.messaging, 'PubMaster', lambda channels:NS(send=lambda *a:sent.append(a)))
  sleeps=[];starts=[]
  def sleep(seconds):
    sleeps.append(seconds);now[0]+=seconds
    if restore and len(sleeps)==2:params[STATUS]=record(BUILD6,int(now[0]*1e9))
    if len(sleeps)==4:handlers[module.signal.SIGTERM](None,None)
  monkeypatch.setattr(module.time,'sleep',sleep)
  def start(*args, **kwargs):
    starts.append(1);assert restore and len(sleeps)>=2
    handlers[module.signal.SIGTERM](None,None)
  monkeypatch.setattr(module,'run_capture',start)
  module.main()
  assert len(starts)==int(restore)
  assert all(seconds==.1 for seconds in sleeps)
  assert params['FlexrayLoggingEnabled'] is True
  states=[args[1].flexrayStatus.to_dict() for args in sent if args[0]=='flexrayStatus']
  assert any(s['state']=='suspended' for s in states) and not any(s['retryCount'] for s in states)
