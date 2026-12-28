"""Real HUD/controller API, local Params fixtures; never opens CAN or USB."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.structs import car
from opendbc.car.landrover.landrovercan import create_hud_command_defender, defender_crc
from opendbc.car.landrover.warning_runtime_can import RuntimeCommand, BUILD11
from openpilot.selfdrive.car.landrover.tests.test_warning_test import setup, NOW
from openpilot.selfdrive.car.landrover.vehicle_warning import VehicleWarningBridge, REQUEST, STATUS, MENU_TIME, TOKEN, BOUND_NS
from openpilot.selfdrive.ui.landrover.warning_test import WarningTestMenu


class Alerts(dict):
  def all_checks(self, keys): return self.valid
  def update(self, timeout): pass


@pytest.fixture
def ready():
  cp, cs, sm, params, _ = setup()
  alerts = Alerts(selfdriveState=NS(alertType=''));alerts.valid = True
  sm['onroadEvents'] = []
  x = VehicleWarningBridge(params, started_ns=NOW, alert_source=alerts)
  return cp, cs, sm, params, alerts, x


def step(f, offset=0, *, identity=BUILD11, events=(), alert='', controller_ready=True):
  cp, cs, sm, params, alerts, x = f
  now = NOW + offset
  sm.logMonoTime = dict(pandaStates=now, carControl=now, onroadEvents=now)
  sm['onroadEvents'] = [NS(name=e) for e in events]
  alerts['selfdriveState'].alertType = alert
  alerts.logMonoTime = dict(selfdriveState=now)
  params[MENU_TIME] = now
  address,data,bus=CANPacker('landrover_defender_2023').make_can_msg('GearPRND',0,{'PRND':0})
  x.observe([(now,[(address,data,bus)])],now)
  return x.update(cp, cs, sm, now, identity=identity, identity_stamp=now, controller_ready=controller_ready)


def initialize(f):
  assert step(f) is None
  assert step(f, 200_000_000) is None
  assert f[3][STATUS]['eligible']


def request(f, offset, kind=0x21, action='start', **kw):
  f[3][REQUEST] = dict(action=action, issuedNs=NOW + offset, controllerStartNs=NOW,
                       firmwareIdentity=list(BUILD11), kind=kind, **kw)


def test_manual_two_seconds_no_auto_repeat_cancel_rearm_and_common_tokens(ready):
  f = ready;initialize(f)
  request(f, 300_000_000)
  first = step(f, 300_000_000)
  assert first == RuntimeCommand(0x21, 0)
  assert step(f, 400_000_000) == first
  assert step(f, 300_000_000 + BOUND_NS) is None
  assert step(f, 300_000_001 + BOUND_NS) is None
  request(f, 2_500_000_000, kind=0x22)
  second = step(f, 2_500_000_000)
  assert second == RuntimeCommand(0x22, 1)
  request(f, 2_600_000_000, action='cancel')
  assert step(f, 2_600_000_000) is None
  assert f[3][TOKEN] == 1
  request(f, 2_700_000_000)
  assert step(f, 2_700_000_000) == RuntimeCommand(0x21, 2)


@pytest.mark.parametrize('change', ['moving','drive','gas','brake','acc','engaged','lat','long','can','passive','fault','rx','heartbeat','mode','param','stale_alert','unready'])
def test_invalid_context_withdraws_manual_without_delayed_replay(ready, change):
  f=ready;initialize(f);request(f, 300_000_000);assert step(f, 300_000_000)
  cp,cs,sm,params,alerts,x=f
  if change=='moving': cs.standstill=False
  elif change=='drive': cs.gearShifter=car.CarState.GearShifter.drive
  elif change in ('gas','brake'): setattr(cs, change+'Pressed', True)
  elif change=='acc': cs.cruiseState.enabled=True
  elif change in ('engaged','lat','long'): setattr(sm['carControl'], dict(engaged='enabled',lat='latActive',long='longActive')[change],True)
  elif change=='can': cs.canValid=False
  elif change=='passive': cp.passive=True
  elif change=='fault': sm['pandaStates'][0].faults=['interruptRateCan2']
  elif change=='rx': sm['pandaStates'][0].safetyRxChecksInvalid=True
  elif change=='heartbeat': sm['pandaStates'][0].heartbeatLost=True
  elif change=='mode': sm['pandaStates'][0].safetyModel=car.CarParams.SafetyModel.noOutput
  elif change=='param': sm['pandaStates'][0].safetyParam+=1
  elif change=='stale_alert': alerts.valid=False
  assert step(f, 400_000_000,controller_ready=change!='unready') is None
  assert x.manual is None


def test_warning_preempts_manual_has_one_audio_attempt_per_real_episode(ready):
  f=ready;initialize(f);request(f,300_000_000);assert step(f,300_000_000)
  first=step(f,400_000_000,events=('belowSteerSpeed',),alert='belowSteerSpeed/warning')
  assert first.kind==0x30 and first.audio==1 and first.show and not first.level and first.token==1
  for offset in (500_000_000, 600_000_000, 1_000_000_000):
    assert step(f,offset,events=('belowSteerSpeed',),alert='belowSteerSpeed/warning')==first
  assert step(f,2_400_000_000,events=('belowSteerSpeed',),alert='belowSteerSpeed/warning') is None
  assert f[-1].manual is None
  step(f,2_500_000_000)
  second=step(f,2_600_000_000,events=('belowSteerSpeed',),alert='belowSteerSpeed/warning')
  assert second.token==2 and second.audio==1


def test_dm_level_outlasts_bounded_sound_and_source_failure_never_replays_audio(ready):
  f=ready;initialize(f)
  first=step(f,300_000_000,events=('driverUnresponsive2',),alert='driverUnresponsive2/permanent')
  assert first.level and first.audio==2
  assert step(f,2_400_000_000,events=('driverUnresponsive2',),alert='driverUnresponsive2/permanent')==first
  f[4].valid=False
  assert step(f,2_500_000_000,events=('driverUnresponsive2',),alert='driverUnresponsive2/permanent') is None
  f[4].valid=True
  assert step(f,2_600_000_000,events=('driverUnresponsive2',),alert='driverUnresponsive2/permanent') is None


@pytest.mark.parametrize('kind', [0x40,0x11,0x1c,0xff])
def test_adas_and_legacy_types_never_become_a_different_trial(ready,kind):
  initialize(ready);request(ready,300_000_000,kind=kind)
  assert step(ready,300_000_000) is None
  assert ready[3].get(TOKEN) is None
  assert ready[3][STATUS]['adasSupported'] is False


def test_old_start_controller_identity_and_io_error_do_not_emit(ready):
  f=ready;initialize(f);request(f,300_000_000);f[3][REQUEST]['controllerStartNs']-=1
  assert step(f,300_000_000) is None
  request(f,400_000_000);f[3][REQUEST]['firmwareIdentity'][-1]=10
  assert step(f,400_000_000) is None
  request(f,500_000_000)
  original=f[3].put
  f[3].put=lambda key,value,**kw: -1 if key==TOKEN else original(key,value,**kw)
  assert step(f,500_000_000) is None
  assert f[-1].manual is None


def test_real_hud_packer_preserves_normal_fields_and_has_exact_type_flags_crc():
  packer=CANPacker('landrover_defender_2023')
  for kind,flags in ((0x21,8),(0x22,8),(0x30,0x1f)):
    cmd=RuntimeCommand(kind,33,show=kind==0x30,audio=3 if kind==0x30 else 0,level=kind==0x30)
    base=create_hud_command_defender(packer,True,True,42,1,2)
    frame=create_hud_command_defender(packer,True,True,42,1,2,warning_test=cmd,warning_test_supported=True)
    assert frame[0]==base[0] and frame[2]==base[2] and frame[1][5:]==base[1][5:]
    assert frame[1][1:5]==bytes([42,kind,flags|128,33])
    assert frame[1][0]==defender_crc(frame[1][1:5])


def test_menu_lifecycle_new_params_only_and_disabled_adas_reason(ready):
  f=ready;initialize(f);now=NOW+300_000_000
  menu=WarningTestMenu(f[3],clock=lambda:now);menu.show();step(f,300_000_000)
  now+=200_000_000;menu.tick()
  assert menu.enabled();menu.click()
  assert f[3][REQUEST]['kind']==0x21
  menu.hide();assert f[3][MENU_TIME]==0
  assert 'DefenderWarningTestRequest' not in f[3]
  menu.show();menu.pending=None;assert menu.select(menu.ADAS)
  assert not menu.enabled() and 'build11' in menu.description()


def test_token_wrap_and_restart_preserve_history(ready):
  f=ready;initialize(f);f[3][TOKEN]=255;request(f,300_000_000)
  assert step(f,300_000_000).token==0
  request(f,400_000_000,action='cancel');assert step(f,400_000_000) is None
  request(f,500_000_000);assert step(f,500_000_000).token==1


def test_manual_closing_menu_cancels_on_same_update(ready):
  f=ready;initialize(f);request(f,300_000_000);assert step(f,300_000_000)
  # Bypass step's open-menu convenience.
  cp,cs,sm,params,alerts,x=f;params[MENU_TIME]=0
  assert x.update(cp,cs,sm,NOW+300_000_001,identity=BUILD11,identity_stamp=NOW,controller_ready=True) is None
  assert x.manual is None


def test_native_params_successor_keys_preserve_types_and_have_no_executable_default():
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  with OpenpilotPrefix():
    params=Params()
    assert params.get(REQUEST) is None and params.get(TOKEN) is None
    params.put(TOKEN,255,block=True);assert params.get(TOKEN)==255
    params.put(MENU_TIME,NOW,block=True);assert params.get(MENU_TIME)==NOW
    params.put(STATUS,dict(updatedNs=NOW,kind=0x21,token=255),block=True)
    assert params.get(STATUS)==dict(updatedNs=NOW,kind=0x21,token=255)


def test_expired_or_conflicting_gear_withdraws_manual(ready):
  f=ready;initialize(f);request(f,300_000_000);assert step(f,300_000_000)
  cp,cs,sm,params,alerts,x=f
  assert x.update(cp,cs,sm,NOW+500_000_000,identity=BUILD11,identity_stamp=NOW,controller_ready=True) is None
  assert x.manual is None
  assert not x._park_fresh(NOW+500_000_000)


def test_adas_contract_is_unregistered_and_controller_cannot_transmit_its_command(ready):
  from opendbc.car.landrover.adas_restart_trial import restart_supported
  from opendbc.car.landrover.interface import CarInterface
  cp,cs,sm,*_=ready
  assert restart_supported(BUILD11) is False
  ci=CarInterface(cp,CarInterface.get_non_essential_params_sp(cp,cp.carFingerprint))
  with pytest.raises(ValueError):
    RuntimeCommand(0x40,9)
  ci.CC.set_warning_test(NS(token=9),NOW)
  assert ci.CC.warning_test is None


def test_panda_mads_permission_alone_blocks_manual_even_when_carcontrol_is_idle(ready):
  f=ready;initialize(f);f[2]['pandaStates'][0].controlsAllowedLateral=True
  request(f,300_000_000)
  assert step(f,300_000_000) is None and f[-1].manual is None
