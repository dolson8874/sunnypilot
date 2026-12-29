"""No-log profile suppresses capture I/O, never grants a test or changes Params."""
from types import SimpleNamespace as NS

import pytest
from opendbc.car.landrover.warning_test_modes import BUILD6, BUILD7_TRIAL, BUILD9_LEGACY, BUILD10_TRIAL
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
@pytest.mark.parametrize('firmware', [BUILD6, BUILD9_LEGACY, BUILD10_TRIAL])
def test_managed_loop_does_not_start_or_retry_native_while_trial_is_known(monkeypatch, restore, firmware):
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
    if restore and len(sleeps)==2:params[STATUS]=record(firmware,int(now[0]*1e9))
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


@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('logging_firmware', [BUILD9_LEGACY, BUILD10_TRIAL])
def test_known_logging_resume_requires_fresh_identity_and_preserves_user_recording_choice(enabled, logging_firmware):
  params = Store(FlexrayLoggingEnabled=enabled)
  capture = CaptureProfile(params)
  for n, firmware in enumerate((BUILD7_TRIAL, logging_firmware, BUILD7_TRIAL, logging_firmware)):
    now = NOW + n * 4_000_000_000
    params[STATUS] = record(firmware, now)
    capture.poll(now)
    assert capture.paused == (firmware == BUILD7_TRIAL)
    assert params['FlexrayLoggingEnabled'] is enabled
  params[STATUS] = record(BUILD7_TRIAL, NOW + 16_000_000_000)
  capture.poll(NOW + 16_000_000_000)
  # Old controller/new identity ordering, stale, offroad and future data cannot resume.
  for value in (record(logging_firmware, NOW + 15_000_000_000),
                record(logging_firmware, NOW + 20_000_000_000) | {'onroadDefender': False},
                record(logging_firmware, NOW + 21_000_000_000)):
    params[STATUS] = value
    capture.poll(NOW + 20_000_000_000)
    assert capture.paused


def test_build10_logging_profile_does_not_imply_test_support_for_other_builds():
  from opendbc.car.landrover.warning_test_modes import raw_logging_supported, supported_modes
  assert raw_logging_supported(BUILD10_TRIAL) is True
  assert raw_logging_supported(BUILD7_TRIAL) is False
  assert raw_logging_supported((2, 0, 0, 5)) is True and supported_modes((2, 0, 0, 5)) == ()
  assert raw_logging_supported((2, 0, 0, 11)) is True and supported_modes((2, 0, 0, 11)) == ()
  for unknown in ((2, 0, 0, 8), (2, 0, 1, 9), (2, 0, 0, True), None):
    assert raw_logging_supported(unknown) is None and supported_modes(unknown) == ()


def test_fresh_build14_resumes_known_raw_capture_without_old_trial_permission():
  from opendbc.car.landrover.warning_test_modes import raw_logging_supported, supported_modes
  params = Store(FlexrayLoggingEnabled=True)
  params[STATUS] = record(BUILD7_TRIAL)
  profile = CaptureProfile(params)
  profile.poll(NOW)
  assert profile.paused
  identity = (2, 0, 0, 14)
  params[STATUS] = record(identity, NOW + 200_000_000)
  profile.poll(NOW + 200_000_000)
  assert not profile.paused and params['FlexrayLoggingEnabled']
  assert raw_logging_supported(identity) is True and supported_modes(identity) == ()
