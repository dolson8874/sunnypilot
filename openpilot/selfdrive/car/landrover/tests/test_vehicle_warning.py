"""Real HUD/controller API, local Params fixtures; never opens CAN or USB."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.structs import car
from opendbc.car.landrover.landrovercan import create_hud_command_defender, defender_crc
from opendbc.car.landrover.warning_runtime_can import RuntimeCommand, BUILD13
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
  # Legacy dictionary-envelope vectors remain usable. Production uses the
  # bridge's default in-process store and publishes it over carStateSP.
  x = VehicleWarningBridge(params, started_ns=NOW, alert_source=alerts, clock=lambda: sm.logMonoTime['carControl'], audio_store=params)
  return cp, cs, sm, params, alerts, x


def step(f, offset=0, *, identity=BUILD13, events=(), alert='', controller_ready=True):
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
                       firmwareIdentity=list(BUILD13), kind=kind, **kw)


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


@pytest.mark.parametrize('change', ['moving','drive','gas','brake','acc','engaged','lat','long','can','passive','rx','heartbeat','mode','param','stale_alert','unready'])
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
  assert ready[3][STATUS]['adasSupported'] is True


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


def test_menu_lifecycle_new_params_only_and_no_adas_choice(ready):
  f=ready;initialize(f);now=NOW+300_000_000
  menu=WarningTestMenu(f[3],clock=lambda:now);menu.show();step(f,300_000_000)
  now+=200_000_000;menu.tick()
  assert menu.enabled();menu.click()
  assert f[3][REQUEST]['kind']==0x21
  menu.hide();assert f[3][MENU_TIME]==0
  assert 'DefenderWarningTestRequest' not in f[3]
  menu.show()
  menu.pending = None
  assert not menu.select('adas_m63')
  assert 'adas_m63' not in dict(menu.choices())


def test_token_wrap_and_restart_preserve_history(ready):
  f=ready;initialize(f);f[3][TOKEN]=255;request(f,300_000_000)
  assert step(f,300_000_000).token==0
  request(f,400_000_000,action='cancel');assert step(f,400_000_000) is None
  request(f,500_000_000);assert step(f,500_000_000).token==1


def test_manual_closing_menu_cancels_on_same_update(ready):
  f=ready;initialize(f);request(f,300_000_000);assert step(f,300_000_000)
  # Bypass step's open-menu convenience.
  cp,cs,sm,params,alerts,x=f;params[MENU_TIME]=0
  assert x.update(cp,cs,sm,NOW+300_000_001,identity=BUILD13,identity_stamp=NOW,controller_ready=True) is None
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
  x.clock = lambda: NOW + 500_000_000
  assert x.update(cp,cs,sm,NOW+500_000_000,identity=BUILD13,identity_stamp=NOW,controller_ready=True) is None
  assert x.manual is None
  assert not x._park_fresh(NOW+500_000_000)
  assert params[STATUS]['eligibilityReason'] == 'GEAR_NOT_FRESH'


def test_adas_contract_is_unregistered_and_controller_cannot_transmit_its_command(ready):
  from opendbc.car.landrover.adas_restart_trial import restart_supported
  from opendbc.car.landrover.interface import CarInterface
  cp,cs,sm,*_=ready
  assert restart_supported(BUILD13) is False
  ci=CarInterface(cp,CarInterface.get_non_essential_params_sp(cp,cp.carFingerprint))
  with pytest.raises(ValueError):
    RuntimeCommand(0x40,9)
  ci.CC.set_warning_test(NS(token=9),NOW)
  assert ci.CC.warning_test is None


def test_panda_mads_permission_alone_blocks_manual_even_when_carcontrol_is_idle(ready):
  f=ready;initialize(f);f[2]['pandaStates'][0].controlsAllowedLateral=True
  request(f,300_000_000)
  assert step(f,300_000_000) is None and f[-1].manual is None


@pytest.mark.parametrize('faults', [('mpu',), ('interruptRateCan2', 'mpu'), ('relayMalfunction',)])
def test_other_panda_faults_reach_diagnostics_without_disabling_the_menu(ready, faults):
  from openpilot.cereal import log
  f = ready
  cp = f[0]
  f[2]['pandaStates'] = [log.PandaState.new_message(safetyModel=cp.safetyConfigs[0].safetyModel,
    safetyParam=cp.safetyConfigs[0].safetyParam, alternativeExperience=cp.alternativeExperience,
    faults=list(faults)).as_reader()]
  assert step(f) is None and step(f, 300_000_000) is None
  status = f[3][STATUS]
  assert status['eligible'] and status['eligibilityReason'] == 'READY' and status['pandaFaults'] == list(faults)
  menu = WarningTestMenu(f[3], clock=lambda: NOW + 300_000_000)
  menu.show()
  assert menu.enabled()
  assert 'NO_OUTPUT' not in menu.description()


@pytest.mark.parametrize('faults', [
  ('outputReadback',), ('mpu',), ('relayMalfunction',), ('registerDivergent',),
  ('interruptRateCan2', 'outputReadback'), ('clock',),
  ('interruptRateCan1',), ('interruptRateCan2',), ('interruptRateCan3',),
  ('interruptRateCan1', 'interruptRateCan2', 'interruptRateCan3'),
])
@pytest.mark.parametrize('kind', [0x21, 0x22, 0x30])
def test_fault_history_is_diagnostic_and_does_not_block_warning_requests(ready, faults, kind):
  from openpilot.cereal import log
  f = ready
  cp = f[0]
  p = log.PandaState.new_message(safetyModel=cp.safetyConfigs[0].safetyModel,
    safetyParam=cp.safetyConfigs[0].safetyParam, alternativeExperience=cp.alternativeExperience,
    faults=list(faults))
  # Error counters/rates are not replacement gates, even if they keep changing.
  p.canState1.receiveErrorCnt = 255
  p.canState1.totalErrorCnt = 72340
  p.canState1.irq2CallRate = 12001
  p.canState1.errorPassive = True
  f[2]['pandaStates'] = [p.as_reader()]
  initialize(f)
  status = f[3][STATUS]
  assert status['eligible'] and status['pandaFaults'] == list(faults)
  menu = WarningTestMenu(f[3], clock=lambda: NOW + 210_000_000)
  menu.show()
  assert menu.enabled() and 'Panda fault:' not in menu.description()
  if kind == 0x30:
    args = dict(events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
  else:
    args = {}
    request(f, 300_000_000, kind=kind)
  command = step(f, 300_000_000, **args)
  assert command.kind == kind
  p.canState1.totalErrorCnt += 100
  assert step(f, 400_000_000, **args) == command
  assert step(f, 300_000_001 + BOUND_NS, **args) is None
  assert f[3][TOKEN] == command.token
  assert [str(fault) for fault in f[2]['pandaStates'][0].faults] == list(faults)


@pytest.mark.parametrize('blocking', ['mpu', 'relayMalfunction', 'clock', 'registerDivergent', 'unknownFutureFault'])
def test_other_or_unknown_fault_changes_do_not_cancel_an_existing_optional_request(ready, blocking):
  f = ready
  initialize(f)
  request(f, 300_000_000)
  assert step(f, 300_000_000)
  f[2]['pandaStates'][0].faults = ['interruptRateCan2', blocking]
  command = step(f, 400_000_000)
  assert command is not None and f[-1].manual == command
  assert f[3][STATUS]['pandaFaults'] == ['interruptRateCan2', blocking]


@pytest.mark.parametrize('guard', ['can', 'rx', 'heartbeat', 'stale', 'config'])
def test_can_irq_exemption_preserves_current_transport_checks(ready, guard):
  f = ready
  initialize(f)
  p = f[2]['pandaStates'][0]
  p.faults = ['interruptRateCan2']
  request(f, 300_000_000)
  assert step(f, 300_000_000)
  if guard == 'can': f[1].canValid = False
  elif guard == 'rx': p.safetyRxChecksInvalid = True
  elif guard == 'heartbeat': p.heartbeatLost = True
  elif guard == 'config': p.safetyParam += 1
  if guard == 'stale':
    f[2].logMonoTime['pandaStates'] = NOW
    command = f[-1].update(f[0], f[1], f[2], NOW + 400_000_000, identity=BUILD13,
                           identity_stamp=NOW + 400_000_000, controller_ready=True)
  else:
    command = step(f, 400_000_000)
  assert command is None and f[-1].manual is None
  assert f[3][STATUS]['eligible'] is False


def test_expired_panda_state_is_not_described_as_a_current_retained_fault(ready):
  f = ready
  step(f)
  now = NOW + 300_000_000
  f[3][STATUS] = {'updatedNs': now, 'controllerStartNs': NOW, 'supported': True,
                  'eligible': False, 'eligibilityReason': 'STALE_STATE', 'pandaFaults': ['mpu']}
  menu = WarningTestMenu(f[3], clock=lambda: now)
  menu.show()
  assert not menu.enabled() and 'expired' in menu.description()
  assert 'mpu' not in menu.description()


@pytest.mark.parametrize('case,expected', [
  ('offroad', 'ONROAD_DEFENDER_REQUIRED'), ('passive', 'CONTROLLER_NOT_READY'),
  ('can', 'CAN_NOT_READY'), ('count', 'PANDA_COUNT_INVALID'), ('stale', 'STALE_STATE'),
  ('invalid', 'STATE_CHECKS_INVALID'), ('config', 'PANDA_CONFIG_INVALID'),
  ('rx', 'PANDA_RX_INVALID'), ('heartbeat', 'PANDA_HEARTBEAT_LOST'),
  ('drive', 'PARK_REQUIRED'), ('pedal', 'PEDAL_PRESSED'),
  ('acc', 'DISENGAGE_REQUIRED'), ('mads', 'DISENGAGE_REQUIRED'),
])
def test_current_eligibility_is_specific_and_does_not_relax_any_guard(ready, case, expected):
  f = ready
  initialize(f)
  cp, cs, sm, params, _, _ = f
  p = sm['pandaStates'][0]
  if case == 'offroad': params['IsOffroad'] = True
  elif case == 'passive': cp.passive = True
  elif case == 'can': cs.canValid = False
  elif case == 'count': sm['pandaStates'] = []
  elif case == 'invalid': sm.valid = False
  elif case == 'config': p.safetyParam += 1
  elif case == 'rx': p.safetyRxChecksInvalid = True
  elif case == 'heartbeat': p.heartbeatLost = True
  elif case == 'drive': cs.gearShifter = car.CarState.GearShifter.drive
  elif case == 'pedal': cs.brakePressed = True
  elif case == 'acc': cs.cruiseState.enabled = True
  elif case == 'mads': p.controlsAllowedLateral = True
  if case == 'stale':
    sm.logMonoTime['pandaStates'] = NOW - 1
    assert f[-1].update(cp, cs, sm, NOW + 300_000_000, identity=BUILD13,
                         identity_stamp=NOW, controller_ready=True) is None
  else:
    assert step(f, 300_000_000) is None
  assert params[STATUS]['eligibilityReason'] == expected
  assert params[STATUS]['eligible'] is False


@pytest.mark.parametrize('event,audio', [
  ('belowSteerSpeed', 1), ('driverDistracted1', 1), ('driverDistracted2', 2), ('driverDistracted3', 3),
  ('driverUnresponsive1', 0), ('driverUnresponsive2', 2), ('driverUnresponsive3', 3),
])
def test_warning_mapping_matches_real_selfdrived_types_and_never_repeats_tokens(ready, event, audio):
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived.events import EVENTS, ET
  initialize(ready)
  event_type = ET.WARNING if event == 'belowSteerSpeed' else ET.PERMANENT
  assert event_type in EVENTS[getattr(log.OnroadEvent.EventName, event)]
  selected = event + '/' + event_type
  command = step(ready, 300_000_000, events=(event,), alert=selected)
  assert command.kind == 0x30 and command.show and command.audio == audio
  assert command.level == (event != 'belowSteerSpeed')
  for offset in range(310_000_000, 900_000_000, 10_000_000):
    assert step(ready, offset, events=(event,), alert=selected) == command
  assert ready[3][STATUS]['eligibilityReason'] == 'WARNING_PRIORITY'
  assert ready[3][TOKEN] == command.token


def test_state_log_is_bounded_coalesces_changes_and_logging_failure_is_isolated():
  from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningStateDiagnostics
  reports = []
  d = WarningStateDiagnostics(logger=lambda name, **fields: reports.append((name, fields)))
  status = dict(reason='READY', eligibilityReason='READY', pandaFaults=[], warningReason='NOT_SELECTED_ALLOWLIST',
                kind=None, token=None, eligible=True)
  d.observe(status, NOW)
  for i in range(1000):
    changed = dict(status, eligibilityReason='PANDA_FAULT' if i % 2 == 0 else 'READY')
    d.observe(changed, NOW + i + 1)
  assert len(reports) == 1
  d.observe(changed, NOW + d.INTERVAL_NS)
  assert len(reports) == 2 and reports[1][1]['coalesced'] == 999
  assert reports[1][1]['first']['eligibilityReason'] == 'PANDA_FAULT'
  assert reports[1][1]['latest']['eligibilityReason'] == 'READY'
  def broken(*args, **kwargs):
    raise OSError('Do not block the sender')
  d.logger = broken
  d.observe(dict(status, reason='different'), NOW + 2 * d.INTERVAL_NS)
  assert d.pending is None


@pytest.mark.parametrize('kind,audio,level', [(0x21, 0, False), (0x22, 0, False), (0x30, 1, False), (0x30, 3, True)])
@pytest.mark.parametrize('safety_param', [7, 15])
@pytest.mark.parametrize('can_fault', [False, True])
def test_real_controller_hud_and_native_safety_accept_the_same_command(ready, kind, audio, level, safety_param, can_fault):
  from opendbc.can.dbc import DBC
  from opendbc.car import structs
  from opendbc.car.landrover.interface import CarInterface
  from opendbc.safety.tests.libsafety import libsafety_py
  cp, cs, sm, _, _, _ = ready
  initialize(ready)
  if can_fault:
    sm['pandaStates'][0].faults = ['interruptRateCan2']
  if kind == 0x30:
    event = 'driverDistracted3' if level else 'belowSteerSpeed'
    selected = event + ('/permanent' if level else '/warning')
    cmd = step(ready, 300_000_000, events=(event,), alert=selected)
  else:
    request(ready, 300_000_000, kind=kind)
    cmd = step(ready, 300_000_000)
  assert (cmd.kind, cmd.audio, cmd.level) == (kind, audio, level)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, cp.carFingerprint)
  before, after = CarInterface(cp, cp_sp), CarInterface(cp, cp_sp)
  before.CS.out = after.CS.out = cs.as_reader()
  cc, sp = structs.CarControl(), structs.CarControlSP()
  now = NOW + 300_000_000
  after.CC.set_warning_test(cmd, now)
  actuators_a, old = before.apply(cc.as_reader(), sp, now)
  actuators_b, new = after.apply(cc.as_reader(), sp, now)
  assert actuators_a.to_dict() == actuators_b.to_dict()
  hud = DBC('landrover_defender_2023').name_to_msg['HUD_OP_TO_FLEXRAY']
  native = libsafety_py.libsafety
  assert native.set_safety_hooks(car.CarParams.SafetyModel.landrover, safety_param) == 0
  native.init_tests()
  native.mads_apply_alternative_experience(1024)
  native.set_timer(100)
  packer = CANPacker('landrover_defender_2023')
  values = {'CRUISE_OFF': 1, 'GRAY': 1, 'ROLLING_COUNTER': 1, 'H_RAW': 50}
  _, data, _ = packer.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP', 1, values)
  values['CRC'] = defender_crc(data[1:5])
  for message, bus, signals in [('CRUISE_HUD_FLEXRAY_TO_OP', 1, values), ('GearPRND', 0, {'PRND': 0}),
                                 ('Info02', 0, {'WheelSpeed': 0})]:
    address, data, actual_bus = packer.make_can_msg(message, bus, signals)
    native.safety_rx_hook(libsafety_py.make_CANPacket(address, actual_bus, data))
  for a, b in zip(old, new, strict=True):
    if a[0] != hud.address:
      assert a == b
    else:
      assert a[1][5:] == b[1][5:]
      assert hud.sigs['WARNING_TEST_COMMAND'].get_raw_value(b[1]) == kind
      assert hud.sigs['WARNING_RUNTIME_AUDIO'].get_raw_value(b[1]) == audio
      assert b[1][0] == defender_crc(b[1][1:5])
      assert native.safety_tx_hook(libsafety_py.make_CANPacket(b[0], b[2], b[1]))
  # A stopped bridge cannot leave a command latched in the controller.
  for tick in range(1, 5):
    _, frames = after.apply(cc.as_reader(), sp, now + tick * 40_000_000)
  frame = next(f for f in frames if f[0] == hud.address)
  assert hud.sigs['WARNING_TEST_COMMAND'].get_raw_value(frame[1]) == 0


def test_event_driven_burst_does_not_fail_warning_source_frequency_check(ready):
  f=ready;initialize(f)
  sm=f[2]
  # Nominal 1Hz upper-frequency check fails during a legitimate on-change burst.
  sm.all_checks=lambda keys: False if keys==['onroadEvents'] else sm.valid
  assert step(f,300_000_000,events=('belowSteerSpeed',),alert='belowSteerSpeed/warning').kind==0x30
  assert step(f,400_000_000,events=('belowSteerSpeed',),alert='belowSteerSpeed/warning').kind==0x30
  sm.valid=False
  assert step(f,500_000_000,events=('belowSteerSpeed',),alert='belowSteerSpeed/warning') is None
  sm.valid=True
  assert step(f,600_000_000,events=('belowSteerSpeed',),alert='belowSteerSpeed/warning') is None
