"""Synthetic/live-API host checks; no hardware or CAN publisher is opened."""
from types import SimpleNamespace as NS

import pytest
from opendbc.car import structs
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.values import CAR
from opendbc.car.landrover.oem_warning_test import START, CANCEL
from opendbc.car.landrover.warning_test_modes import Mode
from openpilot.common.params import Params
from openpilot.selfdrive.car.landrover.warning_test import (
  LegacyWarningTestBridge as WarningTestBridge, eligibility, enqueue, STATUS, REQUEST, SEQUENCE, MENU_TIME,
)
from openpilot.selfdrive.ui.landrover.warning_test import LegacyWarningTestMenu as WarningTestMenu

NOW = 10_000_000_000


class Store(dict):
  def get(self, key, *args):
    return super().get(key)

  def put(self, key, value, **kwargs):
    self[key] = value


class SM(dict):
  def all_checks(self, keys):
    return self.valid

  def all_alive(self, keys):
    return self.valid

  def all_valid(self, keys):
    return self.valid


def setup():
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp.passive = False
  cs = structs.CarState(canValid=True, standstill=True, gearShifter=structs.CarState.GearShifter.park)
  cc = structs.CarControl()
  p = NS(safetyModel=cp.safetyConfigs[0].safetyModel, safetyParam=cp.safetyConfigs[0].safetyParam,
         alternativeExperience=cp.alternativeExperience, safetyRxChecksInvalid=False, heartbeatLost=False,
         controlsAllowed=False, controlsAllowedLateral=False, faults=[])
  sm = SM(carControl=cc, pandaStates=[p]);sm.valid = True
  sm.logMonoTime = dict(pandaStates=NOW, carControl=NOW)
  params = Store(IsOffroad=False)
  bridge = WarningTestBridge(params, now_ns=NOW)
  bridge.observe([(NOW, [(0x1fa, bytes.fromhex('2f02000006000000'), 1)])], NOW)
  params[MENU_TIME] = NOW
  return cp, cs, sm, params, bridge


def step(cp, cs, sm, params, bridge, now):
  params[MENU_TIME] = now
  sm.logMonoTime = dict(pandaStates=now, carControl=now)
  return bridge.update(cp, cs, sm, now)


@pytest.mark.parametrize('bad', ['offroad','rr','passive','can','moving','gear','nan','engaged','oem_acc','lateral','longitudinal',
                               'panda_mode','param','alternative','rx','heartbeat','controls','mads','fault','stale','absent'])
def test_transport_availability_is_separate_from_removed_test_conditions(bad):
  cp, cs, sm, _, _ = setup();p = sm['pandaStates'][0];onroad = True
  if bad == 'offroad':onroad = False
  elif bad == 'rr':cp.carFingerprint = CAR.RANGEROVER_VOGUE_2017
  elif bad == 'passive':cp.passive = True
  elif bad == 'can':cs.canValid = False
  elif bad == 'moving':cs.standstill = False
  elif bad == 'gear':cs.gearShifter = structs.CarState.GearShifter.drive
  elif bad == 'nan':cs.vEgo = float('nan')
  elif bad == 'engaged':sm['carControl'].enabled = True
  elif bad == 'oem_acc':cs.cruiseState.enabled = True
  elif bad == 'lateral':sm['carControl'].latActive = True
  elif bad == 'longitudinal':sm['carControl'].longActive = True
  elif bad == 'panda_mode':p.safetyModel = structs.CarParams.SafetyModel.noOutput
  elif bad == 'param':p.safetyParam += 1
  elif bad == 'alternative':p.alternativeExperience += 1
  elif bad == 'rx':p.safetyRxChecksInvalid = True
  elif bad == 'heartbeat':p.heartbeatLost = True
  elif bad == 'controls':p.controlsAllowed = True
  elif bad == 'mads':p.controlsAllowedLateral = True
  elif bad == 'fault':p.faults = [1]
  elif bad == 'stale':sm.logMonoTime['pandaStates'] -= 250_000_000
  elif bad == 'absent':sm['pandaStates'] = []
  reason = eligibility(cp, cs, sm['carControl'], sm['pandaStates'], sm.logMonoTime['pandaStates'], NOW, NOW,
                       onroad=onroad, supported=True)
  unavailable = {'offroad','rr','passive','can','panda_mode','stale','absent'}
  assert (reason != 'READY') == (bad in unavailable)


@pytest.mark.parametrize('reason,text', [
  ('STALE_STATE', 'status expired'), ('PARK_REQUIRED', 'Stop in P'),
  ('DISENGAGE_REQUIRED', 'Turn off steering'), ('MENU_CLOSED', 'Close and reopen'),
  ('REQUEST_ERROR', 'Close and reopen'), ('BUILD6_REQUIRED', 'build6'),
  ('CONTROLLER_NOT_READY', 'Dashcam/NO_OUTPUT'), ('PANDA_NOT_READY', 'safety configuration'),
])
def test_menu_explains_current_eligibility_separately_from_prior_request(reason, text):
  params = Store()
  menu = WarningTestMenu(params, clock=lambda: NOW)
  menu.show()
  menu.status = {'updatedNs': NOW, 'controllerStartNs': NOW, 'supported': True,
                 'eligible': False, 'reason': 'NOT_ALLOWED', 'eligibilityReason': reason}
  assert text in menu.description()
  assert not menu.enabled()


def test_latched_panda_fault_is_recorded_without_blocking_the_requested_test(tmp_path):
  cp, cs, sm, params, bridge = setup()
  sm['pandaStates'][0].faults = ['interruptRateCan2']
  bridge.update(cp, cs, sm, NOW)
  assert params[STATUS]['pandaFaults'] == ['interruptRateCan2']
  assert params[STATUS]['eligibilityReason'] == 'READY'
  assert params[STATUS]['eligible']
  menu = WarningTestMenu(params, clock=lambda: NOW, directory=tmp_path)
  menu.show()
  assert menu.enabled()
  assert 'NO_OUTPUT' not in menu.description()
  assert REQUEST not in params
  menu.click()
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == START
  assert sm['pandaStates'][0].faults == ['interruptRateCan2']


def test_panda_fault_text_is_bounded_and_invalid_diagnostics_do_not_enable_test():
  menu = WarningTestMenu(Store(), clock=lambda: NOW)
  menu.show()
  menu.status = {'updatedNs': NOW, 'controllerStartNs': NOW, 'supported': True, 'eligible': False,
                 'eligibilityReason': 'PANDA_NOT_READY', 'pandaFaults': ['x' * 10000] * 1000}
  assert len(menu.description()) < 300 and not menu.enabled()
  menu.status['pandaFaults'] = [None]
  assert 'safety configuration' in menu.description() and not menu.enabled()


def test_menu_distinguishes_closed_missing_and_expired_status():
  params = Store()
  menu = WarningTestMenu(params, clock=lambda: NOW)
  assert 'onroad' in menu.description()
  menu.show()
  assert 'Waiting for current' in menu.description() and not menu.enabled()
  menu.status = {'updatedNs': NOW - 1_000_000_000, 'controllerStartNs': NOW,
                 'supported': True, 'eligible': True}
  assert 'Waiting for current' in menu.description() and not menu.enabled()
  menu.hide()
  assert menu.status is None


def test_delayed_param_writer_cannot_restore_a_closed_menu_heartbeat():
  class DelayedStore(Store):
    def __init__(self):
      super().__init__()
      self.queued = []

    def put(self, key, value, *, block=False):
      if block:
        super().put(key, value)
      else:
        self.queued.append((key, value))

  params = DelayedStore()
  menu = WarningTestMenu(params, clock=lambda: NOW)
  menu.show()
  menu.hide()
  for key, value in params.queued:
    params[key] = value
  assert params[MENU_TIME] == 0
  assert REQUEST not in params


@pytest.mark.parametrize('body,bus,address', [('2f02000005000000',1,0x1fa), ('2f01010006000000',1,0x1fa),
 ('2f02000008000000',1,0x1fa), ('2f02000006000000',0,0x1fa), ('2f02000006000000',1,0x800001fa),
 ('2002000006000000',1,0x1fa), ('2f020000060000',1,0x1fa)])
def test_only_exact_fresh_physical_bus_identity_supports(body,bus,address):
  cp,cs,sm,params,b = setup();b.identity = None
  b.observe([(NOW,[(address,bytes.fromhex(body),bus)])],NOW)
  assert b.update(cp,cs,sm,NOW) is None
  assert not params[STATUS]['eligible']


def test_start_cancel_expiry_and_menu_loss_do_not_resume(tmp_path):
  cp,cs,sm,params,b = setup()
  assert step(cp,cs,sm,params,b,NOW).operation == CANCEL
  enqueue(params,'start',NOW+1,controller_start=b.started,directory=tmp_path)
  now=NOW+110_000_000
  assert step(cp,cs,sm,params,b,now).operation == START
  assert b.request.deadline == NOW+1+3_000_000_000
  # Refreshing input and UI cannot extend a consumed request.
  assert step(cp,cs,sm,params,b,now+110_000_000).request == 1
  params[MENU_TIME]=0
  sm.logMonoTime=dict(pandaStates=now+220_000_000,carControl=now+220_000_000)
  assert b.update(cp,cs,sm,now+220_000_000).operation == CANCEL
  assert step(cp,cs,sm,params,b,now+330_000_000).operation == CANCEL
  enqueue(params,'start',now+330_000_001,controller_start=b.started,directory=tmp_path)
  assert step(cp,cs,sm,params,b,now+440_000_000).operation == START
  end=b.request.deadline
  b.observe([(end,[(0x1fa,bytes.fromhex('2f02000006000000'),1)])],end)
  assert step(cp,cs,sm,params,b,end).operation == CANCEL
  assert step(cp,cs,sm,params,b,end+110_000_000).operation == CANCEL


@pytest.mark.parametrize('bad', ['old','future','wrong_controller','oversized_fields','invalid_sequence','control_stale','firmware_stale'])
def test_stale_or_invalid_request_cannot_start(tmp_path,bad):
  cp,cs,sm,params,b=setup()
  v=enqueue(params,'start',NOW+1,controller_start=b.started,directory=tmp_path)
  now=NOW+600_000_000 if bad=='old' else NOW+110_000_000
  if bad=='future':v['issuedNs']=now+1
  elif bad=='wrong_controller':v['controllerStartNs']-=1
  elif bad=='oversized_fields':v['extra']='bad'
  elif bad=='invalid_sequence':v['request']=True
  elif bad=='control_stale':sm.valid=False
  elif bad=='firmware_stale':now=NOW+3_000_000_000
  cmd=step(cp,cs,sm,params,b,now)
  assert cmd is None or cmd.operation != START


def test_native_params_sequence_persists_without_restoring_an_action(tmp_path):
  params=Params(str(tmp_path/'params'))
  first=enqueue(params,'start',NOW,controller_start=NOW,directory=tmp_path)
  assert first['request']==1
  again=Params(str(tmp_path/'params'))
  second=enqueue(again,'start',NOW+1,controller_start=NOW+1,directory=tmp_path)
  assert second['request']==2 and again.get(SEQUENCE)==2
  cp,cs,sm,_,b=setup()
  b.params=again;b.started=NOW+2
  again.put('IsOffroad',False,block=True);again.put(MENU_TIME,NOW+2,block=True)
  assert b.update(cp,cs,sm,NOW+2).operation==CANCEL
  params.put(SEQUENCE,255,block=True)
  assert enqueue(params,'start',NOW+3,controller_start=NOW+2,directory=tmp_path)['request']==0


def test_sequence_write_failure_cannot_submit_request(tmp_path):
  class Broken(Store):
    def put(self,key,value,**kwargs):
      if key==SEQUENCE:raise OSError('injected')
      super().put(key,value,**kwargs)
  params=Broken()
  with pytest.raises(OSError):enqueue(params,'start',NOW,controller_start=NOW,directory=tmp_path)
  assert REQUEST not in params


def test_menu_to_bridge_and_close_cancels_without_any_can_publisher(tmp_path):
  cp,cs,sm,params,b=setup();now=[NOW]
  menu=WarningTestMenu(params,clock=lambda:now[0],directory=tmp_path)
  menu.show();step(cp,cs,sm,params,b,NOW)
  now[0]+=210_000_000;menu.tick()
  assert menu.enabled()
  menu.click()
  now[0]+=110_000_000
  assert step(cp,cs,sm,params,b,now[0]).operation==START
  now[0]+=210_000_000;menu.tick()
  assert menu.active() and menu.label()=='Cancel test'
  menu.hide();now[0]+=110_000_000
  sm.logMonoTime=dict(pandaStates=now[0],carControl=now[0])
  assert b.update(cp,cs,sm,now[0]).operation==CANCEL
  assert params[MENU_TIME]==0


@pytest.mark.parametrize('driving', [False, True])
def test_controller_only_modifies_hud_test_fields_and_steering_is_preserved(driving):
  def make():
    cp=CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
    ci=CarInterface(cp,CarInterface.get_non_essential_params_sp(cp,cp.carFingerprint))
    ci.CS.out=structs.CarState(canValid=True,standstill=not driving,vEgo=20. if driving else 0.,
      gearShifter=structs.CarState.GearShifter.drive if driving else structs.CarState.GearShifter.park).as_reader()
    return ci
  from opendbc.car.landrover.oem_warning_test import WarningTestCommand
  a,b=make(),make();cc=structs.CarControl();sp=structs.CarControlSP()
  cc.enabled=driving;cc.latActive=driving
  b.CC.set_warning_test(WarningTestCommand(START,23),NOW)
  aa,old=a.apply(cc.as_reader(),sp,NOW);bb,new=b.apply(cc.as_reader(),sp,NOW)
  assert aa.to_dict()==bb.to_dict()
  for x,y in zip(old,new,strict=True):
    if x[0]==0x1f9:
      assert y[1][2]==START and y[1][4]==23
      assert all(x[1][i]==y[1][i] for i in (1,3,5,6,7))
    else:assert x==y
  # A command never survives a missed/removed bridge update.
  for tick in range(1,5):
    _,frames=b.apply(cc.as_reader(),sp,NOW+tick*40_000_000)
  hud=next(f for f in frames if f[0]==0x1f9)
  assert hud[1][2]==hud[1][4]==0


def test_driving_acc_and_mads_with_fault_history_can_request_a_bounded_warning(tmp_path):
  cp, cs, sm, params, bridge = setup()
  cs.standstill = False
  cs.vEgo = 25.
  cs.gearShifter = structs.CarState.GearShifter.drive
  cs.cruiseState.enabled = True
  sm['carControl'].enabled = True
  sm['carControl'].latActive = True
  panda = sm['pandaStates'][0]
  panda.controlsAllowed = panda.controlsAllowedLateral = True
  panda.faults = ['interruptRateCan2']
  before = cs.to_dict(), sm['carControl'].to_dict()
  assert bridge.update(cp, cs, sm, NOW).operation == CANCEL
  assert params[STATUS]['eligible']
  enqueue(params, 'start', NOW + 1, controller_start=bridge.started, directory=tmp_path)
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == START
  assert (cs.to_dict(), sm['carControl'].to_dict()) == before
  end = bridge.request.deadline
  bridge.observe([(end, [(0x1fa, bytes.fromhex('2f02000006000000'), 1)])], end)
  assert step(cp, cs, sm, params, bridge, end).operation == CANCEL
  assert step(cp, cs, sm, params, bridge, end + 110_000_000).operation == CANCEL
  assert panda.faults == ['interruptRateCan2']


def test_actual_panda_hooks_accept_hud_but_no_output_and_wrong_routes_block():
  from opendbc.can.packer import CANPacker
  from opendbc.car.landrover.landrovercan import create_hud_command_defender
  from opendbc.car.landrover.oem_warning_test import WarningTestCommand
  from opendbc.car.landrover.values import LandroverFlags
  from opendbc.safety.tests.libsafety import libsafety_py
  safety=libsafety_py.libsafety
  for mode,param,allowed in ((structs.CarParams.SafetyModel.landrover,int(LandroverFlags.FLEXRAY_HARNESS),True),
                              (structs.CarParams.SafetyModel.noOutput,0,False)):
    assert safety.set_safety_hooks(mode,param)==0
    safety.init_tests();safety.set_controls_allowed(False)
    for operation in (0,CANCEL,START):
      for number in (0,255):
        address,data,bus=create_hud_command_defender(CANPacker('landrover_defender_2023'),False,False,1,0,0,
                              warning_test=WarningTestCommand(operation,number),warning_test_supported=True)
        assert bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(address,bus,data)))==allowed
        assert not safety.get_controls_allowed()
        for wrong_bus,wrong_data in ((0,data),(2,data),(bus,data[:7])):
          assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(address,wrong_bus,wrong_data))


def test_actual_card_controls_update_uses_the_existing_single_publisher(monkeypatch,tmp_path):
  from openpilot.selfdrive.car import card
  from openpilot.selfdrive.pandad import can_capnp_to_list
  cp,cs,sm,params,bridge=setup()
  ci=CarInterface(cp,CarInterface.get_non_essential_params_sp(cp,cp.carFingerprint));ci.CS.out=cs.as_reader()
  sm['carControlSP']=structs.CarControlSP();sm.all_alive=lambda keys:True
  enqueue(params,'start',NOW+1,controller_start=bridge.started,directory=tmp_path)
  now=NOW+110_000_000;sm.logMonoTime=dict(carControl=now,pandaStates=now);params[MENU_TIME]=now
  car=object.__new__(card.Car);car.CP=cp;car.CI=ci;car.sm=sm;car.initialized_prev=True
  car._defender_warning_test=bridge
  outputs=[];car.pm=NS(send=lambda service,data:outputs.append((service,data)))
  monkeypatch.setattr(card,'time',NS(monotonic=lambda:now/1e9,monotonic_ns=lambda:now))
  car.controls_update(cs.as_reader(),sm['carControl'].as_reader(),sm['carControlSP'])
  assert len(outputs)==1 and outputs[0][0]=='sendcan'
  frames=can_capnp_to_list([outputs[0][1]],msgtype='sendcan')[0][1]
  hud=[f for f in frames if f[0]==0x1f9]
  assert len(hud)==1 and hud[0][1][2]==START and hud[0][1][4]==1
  steering=next(f for f in frames if f[0]==0x1f0)
  assert not steering[1][3]&0x80


def test_new_action_params_are_not_exposed_as_sunnylink_settings():
  from openpilot.sunnypilot.sunnylink.settings_policy import definitions
  assert not {REQUEST,STATUS,SEQUENCE,MENU_TIME}.intersection(definitions())


@pytest.mark.parametrize('fault',['request_io','status_io','guard'])
def test_error_or_guard_recovery_cannot_replay_a_queued_start(tmp_path,fault):
  cp,cs,sm,params,b=setup()
  step(cp,cs,sm,params,b,NOW)
  enqueue(params,'start',NOW+1,controller_start=b.started,directory=tmp_path)
  old_get,old_put=params.get,params.put
  if fault=='request_io':
    params.get=lambda key,*a: (_ for _ in ()).throw(OSError('injected')) if key==REQUEST else old_get(key)
  elif fault=='status_io':
    params.put=lambda key,*a,**k: (_ for _ in ()).throw(OSError('injected')) if key==STATUS else old_put(key,*a,**k)
  else:
    cs.canValid=False
  step(cp,cs,sm,params,b,NOW+110_000_000)
  params.get,params.put=old_get,old_put;cs.canValid=True
  assert step(cp,cs,sm,params,b,NOW+220_000_000).operation!=START
  enqueue(params,'start',NOW+220_000_001,controller_start=b.started,directory=tmp_path)
  assert step(cp,cs,sm,params,b,NOW+330_000_000).operation==START


@pytest.mark.parametrize('bad',['drive','moving','invalid_can','engaged','lateral','oem_acc'])
def test_controller_warning_command_does_not_require_park_standstill_or_disengagement(bad):
  from opendbc.car.landrover.oem_warning_test import WarningTestCommand
  cp=CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  ci=CarInterface(cp,CarInterface.get_non_essential_params_sp(cp,cp.carFingerprint))
  cs=structs.CarState(canValid=True,standstill=True,gearShifter=structs.CarState.GearShifter.park)
  cc=structs.CarControl();sp=structs.CarControlSP()
  if bad=='drive':cs.gearShifter=structs.CarState.GearShifter.drive
  elif bad=='moving':cs.standstill=False
  elif bad=='invalid_can':cs.canValid=False
  elif bad=='engaged':cc.enabled=True
  elif bad=='oem_acc':cs.cruiseState.enabled=True
  elif bad=='lateral':cc.latActive=True
  ci.CS.out=cs.as_reader();ci.CC.set_warning_test(WarningTestCommand(START,1),NOW)
  _,frames=ci.apply(cc.as_reader(),sp,NOW)
  hud=next(f for f in frames if f[0]==0x1f9)
  assert hud[1][2]==START and hud[1][4]==1


def test_menu_rechecks_status_age_even_between_refresh_ticks(tmp_path):
  params=Store();now=[NOW]
  menu=WarningTestMenu(params,clock=lambda:now[0],directory=tmp_path);menu.visible=True
  menu.status={'updatedNs':NOW,'eligible':True,'controllerStartNs':NOW}
  assert menu.enabled()
  now[0]+=1_000_000_000
  assert not menu.enabled()
  menu.click()
  assert REQUEST not in params


def test_controller_not_running_ends_active_request_and_never_rearms_it(tmp_path):
  cp,cs,sm,params,b=setup()
  enqueue(params,'start',NOW+1,controller_start=b.started,directory=tmp_path)
  assert step(cp,cs,sm,params,b,NOW+110_000_000).operation==START
  now=NOW+220_000_000;params[MENU_TIME]=now;sm.logMonoTime=dict(carControl=now,pandaStates=now)
  assert b.update(cp,cs,sm,now,controller_ready=False).operation==CANCEL
  assert params[STATUS]['reason']=='CONTROLLER_NOT_READY'
  assert step(cp,cs,sm,params,b,NOW+330_000_000).operation==CANCEL


@pytest.mark.parametrize('failure', ['heartbeat_exception', 'heartbeat_return', 'status_read'])
def test_menu_status_io_recovery_does_not_latch_a_request_error(tmp_path, failure):
  params = Store()
  now = [NOW]
  menu = WarningTestMenu(params, clock=lambda: now[0], directory=tmp_path)
  events = []
  menu.status_diagnostics.logger = lambda name, **fields: events.append(fields)
  old_get, old_put = params.get, params.put
  if failure == 'status_read':
    def get(key, *args):
      if key == STATUS:
        raise OSError(5, 'sensitive error details')
      return old_get(key, *args)
    params.get = get
  else:
    def put(key, value, **kwargs):
      if key == MENU_TIME:
        if failure == 'heartbeat_return':
          return -1
        raise OSError(5, 'sensitive error details')
      return old_put(key, value, **kwargs)
    params.put = put
  menu.show()
  assert menu.status_error and not menu.error
  assert not menu.enabled() and 'Waiting for current' in menu.description()
  assert len(events) == 1 and 'sensitive' not in str(events)
  assert events[0]['lastError']['stage'] == ('status_read' if failure == 'status_read' else 'menu_heartbeat_write')
  params.get, params.put = old_get, old_put
  now[0] += 250_000_000
  params[STATUS] = {'updatedNs': now[0], 'controllerStartNs': NOW, 'supported': True, 'eligible': True}
  menu.tick()
  assert not menu.status_error and not menu.error and menu.enabled()
  assert 'failed' not in menu.description()
  assert REQUEST not in params  # Recovery is not an action request.
  now[0] += 5_000_000_000
  params[STATUS]['updatedNs'] = now[0]
  menu.tick()
  assert len(events) == 2 and events[-1]['recovered']


def test_request_io_error_survives_healthy_status_until_explicit_retry(tmp_path):
  params = Store()
  now = [NOW]
  menu = WarningTestMenu(params, clock=lambda: now[0], directory=tmp_path)
  menu.request_diagnostics.logger = lambda *args, **kwargs: None
  params[STATUS] = {'updatedNs': NOW, 'controllerStartNs': NOW, 'supported': True, 'eligible': True}
  menu.show()
  old_put = params.put

  def broken_put(key, value, **kwargs):
    if key == REQUEST:
      raise OSError(28, 'sensitive error details')
    return old_put(key, value, **kwargs)

  params.put = broken_put
  menu.click()
  assert menu.error and menu.pending is None and REQUEST not in params
  params.put = old_put
  now[0] += 250_000_000
  params[STATUS]['updatedNs'] = now[0]
  menu.tick()
  assert menu.error and not menu.status_error and 'Test request failed' in menu.description()
  assert REQUEST not in params
  menu.click()
  assert not menu.error and menu.pending is not None and params[REQUEST]['action'] == 'start'


def test_controller_and_panda_fault_are_both_shown_without_enabling_test():
  cp, cs, sm, params, bridge = setup()
  cp.passive = True
  sm['pandaStates'][0].safetyModel = structs.CarParams.SafetyModel.noOutput
  sm['pandaStates'][0].faults = ['interruptRateCan2']
  cmd = bridge.update(cp, cs, sm, NOW, controller_ready=False)
  menu = WarningTestMenu(params, clock=lambda: NOW)
  menu.show()
  assert 'NO_OUTPUT' in menu.description() and 'interruptRateCan2' in menu.description()
  assert params[STATUS]['eligibilityReason'] == 'CONTROLLER_NOT_READY'
  assert not menu.enabled() and cmd.operation == CANCEL and REQUEST not in params


@pytest.mark.parametrize('key,stage', [('IsOffroad', 'offroad_read'), (MENU_TIME, 'menu_heartbeat_read'),
                                    (REQUEST, 'request_read')])
def test_bridge_reports_the_failed_read_stage_without_exception_contents(key, stage):
  cp, cs, sm, params, bridge = setup()
  old_get = params.get
  events = []
  bridge.diagnostics.logger = lambda name, **fields: events.append(fields)

  def broken_get(name, *args):
    if name == key:
      raise OSError(5, 'sensitive error details')
    return old_get(name, *args)

  params.get = broken_get
  assert bridge.update(cp, cs, sm, NOW) is None
  assert not params[STATUS]['eligible'] and params[STATUS]['reason'] == 'REQUEST_ERROR'
  assert len(events) == 1 and events[0]['lastError']['stage'] == stage
  assert events[0]['lastError']['errno'] == 5 and 'sensitive' not in str(events)
  params.get = old_get
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == CANCEL


@pytest.mark.parametrize('failure', ['exception', 'return'])
def test_status_write_failure_is_reported_and_cancels_without_replaying(tmp_path, failure):
  cp, cs, sm, params, bridge = setup()
  enqueue(params, 'start', NOW + 1, controller_start=bridge.started, directory=tmp_path)
  old_put = params.put
  events = []
  bridge.diagnostics.logger = lambda name, **fields: events.append(fields)

  def broken_put(key, value, **kwargs):
    if key == STATUS:
      if failure == 'return':
        return -1
      raise OSError(28, 'sensitive error details')
    return old_put(key, value, **kwargs)

  params.put = broken_put
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000) is None
  assert bridge.request.deadline is None
  assert events[0]['lastError']['stage'] == 'status_write'
  params.put = old_put
  assert step(cp, cs, sm, params, bridge, NOW + 220_000_000).operation == CANCEL


def test_warning_test_diagnostics_bound_failure_flood_and_keep_first_and_last():
  from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics
  events = []
  diag = WarningTestDiagnostics('test', logger=lambda name, **fields: events.append(fields))
  for index in range(1000):
    diag.failed('status_write' if index else 'request_read', OSError(5, 'sensitive'), NOW + index * 1_000_000)
  assert len(events) == 1 and diag.count == 1000 and diag.suppressed == 999
  assert diag.first['stage'] == 'request_read' and diag.last['stage'] == 'status_write'
  diag.recovered(NOW + 1_000_000_000)
  assert len(events) == 1
  diag.recovered(NOW + diag.INTERVAL_NS)
  assert len(events) == 2 and events[-1]['recovered']
  assert events[-1]['failures'] == 1000 and events[-1]['suppressed'] == 999
  assert events[0]['error'] is True and 'error' not in events[-1]
  assert 'sensitive' not in str(events)
  diag.recovered(NOW + 2 * diag.INTERVAL_NS)
  assert len(events) == 2


def test_diagnostic_transport_failure_cannot_interrupt_the_optional_test():
  from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics

  def broken_logger(*args, **kwargs):
    raise RuntimeError('logging unavailable')

  cp, cs, sm, params, bridge = setup()
  bridge.diagnostics = WarningTestDiagnostics('test', logger=broken_logger)
  params[REQUEST] = {'invalid': True}
  assert bridge.update(cp, cs, sm, NOW) is None
  assert bridge.request.deadline is None and not params[STATUS]['eligible']
  params.pop(REQUEST)
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == CANCEL


@pytest.mark.parametrize('mode', list(Mode))
def test_menu_selects_each_mode_without_request_or_wrong_test_fallback(tmp_path, mode):
  cp, cs, sm, params, bridge = setup()
  step(cp, cs, sm, params, bridge, NOW)
  before = dict(params)
  menu = WarningTestMenu(params, clock=lambda: NOW + 1, directory=tmp_path)
  menu.show()
  assert len(menu.choices()) == 14 and len(dict(menu.choices())) == 14
  assert menu.select(mode) and menu.mode == mode
  assert REQUEST not in params and SEQUENCE not in params
  assert {k: v for k, v in params.items() if k != MENU_TIME} == {k: v for k, v in before.items() if k != MENU_TIME}
  assert menu.enabled() == (mode == Mode.HANDS_DISPLAY)
  menu.click()
  if mode == Mode.HANDS_DISPLAY:
    assert params[REQUEST]['mode'] == mode.value
    assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == START
    assert params[STATUS]['activeMode'] == mode.value
  else:
    assert 'new FPGA firmware' in menu.description()
    assert REQUEST not in params and SEQUENCE not in params
    with pytest.raises(ValueError):
      enqueue(params, 'start', NOW + 2, controller_start=bridge.started, directory=tmp_path, mode=mode)
    assert REQUEST not in params and SEQUENCE not in params


@pytest.mark.parametrize('mode', [mode for mode in Mode if mode != Mode.HANDS_DISPLAY])
def test_bypassing_ui_with_unsupported_mode_cancels_and_cannot_replay(mode):
  cp, cs, sm, params, bridge = setup()
  # A request injected through Params must not be sent as legacy M70.
  params[REQUEST] = {'action': 'start', 'issuedNs': NOW + 1, 'request': 7,
                     'controllerStartNs': NOW, 'mode': mode.value}
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == CANCEL
  assert params[STATUS]['reason'] == 'MODE_UNSUPPORTED' and not params[STATUS]['eligible']
  assert bridge.request.deadline is None
  assert step(cp, cs, sm, params, bridge, NOW + 220_000_000).operation == CANCEL


def test_active_or_pending_trial_blocks_selection_and_cancel_remains_available(tmp_path):
  cp, cs, sm, params, bridge = setup()
  step(cp, cs, sm, params, bridge, NOW)
  now = [NOW + 1]
  menu = WarningTestMenu(params, clock=lambda: now[0], directory=tmp_path)
  menu.show()
  menu.click()
  assert not menu.selection_enabled() and not menu.select(Mode.CLEAR_ONLY)
  step(cp, cs, sm, params, bridge, NOW + 110_000_000)
  now[0] = NOW + 220_000_000
  menu.tick()
  assert menu.active() and not menu.select(Mode.COMMON_ONLY)
  assert menu.label() == 'Cancel test'
  menu.click()
  assert params[REQUEST]['action'] == 'cancel'
  assert step(cp, cs, sm, params, bridge, NOW + 330_000_000).operation == CANCEL
  now[0] = NOW + 440_000_000
  menu.tick()
  assert menu.select(Mode.CLEAR_ONLY)
  assert WarningTestMenu(params).mode == Mode.HANDS_DISPLAY


@pytest.mark.parametrize('bad', ['unknown', None, 12, True])
def test_invalid_mode_is_rejected_at_request_reader_without_legacy_start(bad):
  cp, cs, sm, params, bridge = setup()
  params[REQUEST] = {'action': 'start', 'issuedNs': NOW + 1, 'request': 7,
                     'controllerStartNs': NOW, 'mode': bad}
  result = step(cp, cs, sm, params, bridge, NOW + 110_000_000)
  assert result is None and params[STATUS]['reason'] == 'REQUEST_ERROR'
  assert bridge.request.deadline is None


def test_legacy_m70_request_without_mode_and_cancel_are_backward_compatible():
  cp, cs, sm, params, bridge = setup()
  params[REQUEST] = {'action': 'start', 'issuedNs': NOW + 1, 'request': 7, 'controllerStartNs': NOW}
  assert step(cp, cs, sm, params, bridge, NOW + 110_000_000).operation == START
  params[REQUEST] = {'action': 'cancel', 'issuedNs': NOW + 110_000_001, 'request': 7,
                     'controllerStartNs': NOW, 'mode': 'unknown'}
  assert step(cp, cs, sm, params, bridge, NOW + 220_000_000).operation == CANCEL
