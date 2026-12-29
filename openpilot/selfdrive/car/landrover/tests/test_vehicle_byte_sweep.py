"""Actual bridge, typed controller boundary and DBC packets; no USB/CAN output."""
import pytest

from opendbc.car.landrover.warning_runtime_can import BUILD13, BUILD14
from opendbc.car.landrover.warning_byte_can import VehicleTrialCommands
from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as _ready
from openpilot.selfdrive.car.landrover.tests.test_vehicle_adas_hold import inputs
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
from openpilot.selfdrive.car.landrover.vehicle_warning import MENU_TIME, STATUS
from openpilot.selfdrive.car.landrover.byte_sweep import REQUEST

ready = _ready


def tick(f, ms, *, identity=BUILD14, menu=True, frames=None, warning=False):
  cp, cs, sm, params, alerts, bridge = f
  now = NOW + ms * 1_000_000
  sm.logMonoTime = dict(pandaStates=now, carControl=now, onroadEvents=now)
  sm['onroadEvents'] = [type('Event', (), {'name': 'belowSteerSpeed'})()] if warning else []
  alerts['selfdriveState'].alertType = 'belowSteerSpeed/warning' if warning else ''
  alerts.logMonoTime = dict(selfdriveState=now)
  params[MENU_TIME] = now if menu else 0
  bridge.observe([(now, inputs(gear=0) if frames is None else frames)], now)
  return bridge.update(cp, cs, sm, now, identity=identity, identity_stamp=now, controller_ready=True)


def request(f, ms=300, action='start', **kw):
  f[3][REQUEST] = dict(action=action, issuedNs=NOW+ms*1_000_000, controllerStartNs=NOW,
    firmwareIdentity=list(BUILD14), plan=dict(selector=1,payloadIndex=0,first=0,last=2,step=1), **kw)


def begin(f):
  tick(f, 0);tick(f, 200)
  assert f[3][STATUS]['byteSweep']['eligible']
  request(f)
  tick(f, 300)
  assert f[-1].byte_sweep.run.running


def test_all_cases_hold_two_seconds_then_one_second_neutral_and_never_auto_restart(ready):
  begin(ready)
  active = {}
  for ms in range(310, 10_501, 10):
    output = tick(ready, ms)
    assert isinstance(output, VehicleTrialCommands) and output.hud is None
    if output.byte.trial is not None:
      active.setdefault(output.byte.trial.value, []).append((ms, output.byte.token))
      assert 0 < output.byte.valid_until_ns - output.byte.created_ns <= 100_000_000
  assert list(active) == [0, 1, 2]
  for i, rows in active.items():
    assert rows[0][0] == 1300 + 3000*i
    assert rows[-1][0] == 3290 + 3000*i and len(rows) == 200
    assert len(set(t for _,t in rows)) == 1
  assert len({rows[0][1] for rows in active.values()}) == 3
  assert ready[-1].byte_sweep.run.state == 'COMPLETE'
  assert tick(ready, 10_600).byte.trial is None


@pytest.mark.parametrize('case', ['menu','warning','gas','brake','wheel','gear','missing','permission','identity','gap'])
def test_context_loss_stops_entire_sweep_without_resuming(ready, case):
  begin(ready)
  for ms in range(310, 1401, 10):tick(ready,ms)
  assert ready[-1].byte_sweep.run.state == 'ACTIVE'
  kw={}
  if case=='menu':kw['menu']=False
  elif case=='warning':kw['warning']=True
  elif case=='gas':kw['frames']=inputs(gear=0,gas=1)
  elif case=='brake':kw['frames']=inputs(gear=0,brake=1)
  elif case=='wheel':kw['frames']=inputs(gear=0,wheel=1)
  elif case=='gear':kw['frames']=inputs(gear=3)
  elif case=='missing':kw['frames']=[]
  elif case=='permission':ready[2]['pandaStates'][0].controlsAllowedLateral=True
  elif case=='identity':kw['identity']=BUILD13
  tick(ready, 1650 if case in ('missing','gap') else 1410, **kw)
  assert not ready[-1].byte_sweep.run.running
  ready[2]['pandaStates'][0].controlsAllowedLateral=False
  for ms in range(1700,2100,10):
    output=tick(ready,ms)
    assert not isinstance(output,VehicleTrialCommands) or output.byte.trial is None
  # Menu close emits only a bounded cancellation tail.
  if case=='menu':assert tick(ready,2200,menu=False) is None


def test_old_identity_cannot_execute_and_restart_does_not_reuse_request(ready):
  request(ready)
  assert tick(ready,300,identity=BUILD13) is None
  assert not ready[-1].byte_sweep.run.running
  tick(ready,400);tick(ready,650)
  assert not ready[-1].byte_sweep.run.running


def test_controller_single_sendcan_path_keeps_existing_packets_identical(ready):
  from opendbc.car.landrover.interface import CarInterface
  from opendbc.car import structs
  from opendbc.can.dbc import DBC
  from opendbc.car.landrover.warning_byte_wire import ByteWireFixture
  begin(ready)
  for ms in range(310,1301,10): output=tick(ready,ms)
  cp,cs,sm,*_=ready
  cp_sp=CarInterface.get_non_essential_params_sp(cp,cp.carFingerprint)
  old,new=CarInterface(cp,cp_sp),CarInterface(cp,cp_sp)
  old.CS.out=new.CS.out=cs.as_reader()
  now=NOW+1_300_000_000
  new.CC.set_warning_test(output,now)
  a,base=old.apply(sm['carControl'].as_reader(),structs.CarControlSP(),now)
  b,actual=new.apply(sm['carControl'].as_reader(),structs.CarControlSP(),now)
  assert a.to_dict()==b.to_dict()
  addr=DBC('landrover_defender_2023').name_to_msg['WARNING_BYTE_COMMAND'].address
  assert [m for m in actual if m[0]!=addr]==base
  added=[m for m in actual if m[0]==addr]
  assert len(added)==1
  message=added[0];decoded=ByteWireFixture().decode(message[0],message[2],message[1])
  assert decoded.trial==output.byte.trial and decoded.token==output.byte.token
  new.CC.set_warning_test(output,output.byte.valid_until_ns)
  assert new.CC.byte_test is None


def test_real_menu_start_progress_cancel_and_stale_status(ready):
  from openpilot.selfdrive.ui.landrover.warning_test import WarningTestMenu
  tick(ready,0);tick(ready,200)
  menu=WarningTestMenu(ready[3],clock=lambda:NOW+300_000_000)
  menu.show();assert menu.select(menu.SWEEP) and menu.configure_sweep('1 0 0 2 1')
  menu.tick();assert menu.enabled()
  menu.click();assert menu.pending and ready[3][REQUEST]['action']=='start'
  tick(ready,310)
  menu.clock=lambda:NOW+520_000_000;menu.tick()
  assert menu.pending is None and menu.active() and not menu.selection_enabled()
  menu.hide();assert ready[3][REQUEST]['action']=='cancel'
  tick(ready,620,menu=False)
  assert not ready[-1].byte_sweep.run.running
