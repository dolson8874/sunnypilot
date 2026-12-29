"""Build13 UI/host trial lifecycle using production DBC; no hardware output."""
import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.structs import car
from opendbc.car.landrover.landrovercan import defender_adas_crc8
from opendbc.car.landrover.warning_runtime_can import BUILD13
from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as _ready, request
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
from openpilot.selfdrive.car.landrover.vehicle_warning import STATUS, MENU_TIME
from openpilot.selfdrive.ui.landrover.warning_test import WarningTestMenu

ready = _ready

PACKER = CANPacker('landrover_defender_2023')


def inputs(down=False, *, gear=3, wheel=0, gas=0, brake=0):
  frames = [PACKER.make_can_msg(name, 0, values) for name, values in (
    ('GearPRND', {'PRND': gear}), ('WheelSpeedFront', {'SpeedLeft': wheel, 'SpeedRight': wheel}),
    ('WheelSpeedRear', {'SpeedLeft': wheel, 'SpeedRight': wheel}),
    ('GasPedal_ON', {'GasPedalDriver': gas}), ('StopAndGo', {'BrakeDriver': brake}))]
  _, data, _ = PACKER.make_can_msg('ADAS', 0, {'ADAS_BTN': int(down), 'COUNTER': 0})
  frames.append(PACKER.make_can_msg('ADAS', 0, {'ADAS_BTN': int(down), 'COUNTER': 0, 'NEW_SIGNAL_1': defender_adas_crc8(data[1])}))
  return frames


def tick(f, ms, *, down=False, frames=None, warning=False, menu=True, identity=BUILD13):
  cp, cs, sm, params, alerts, bridge = f
  now = NOW + ms * 1_000_000
  cs.gearShifter = car.CarState.GearShifter.drive
  cs.cruiseState.enabled = True
  cs.standstill = True
  sm.logMonoTime = dict(pandaStates=now, carControl=now, onroadEvents=now)
  sm['onroadEvents'] = [type('Event', (), {'name': 'belowSteerSpeed'})()] if warning else []
  alerts['selfdriveState'].alertType = 'belowSteerSpeed/warning' if warning else ''
  alerts.logMonoTime = dict(selfdriveState=now)
  params[MENU_TIME] = now if menu else 0
  bridge.observe([(now, inputs(down) if frames is None else frames)], now)
  return bridge.update(cp, cs, sm, now, identity=identity, identity_stamp=now, controller_ready=True)


def arm(f):
  assert tick(f, 0) is None and tick(f, 200) is None
  request(f, 300_000_000, kind=0x40)
  assert tick(f, 300) is None and f[3][STATUS]['adasArmed']


def start(f):
  arm(f)
  assert tick(f, 510) is None
  command = tick(f, 550, down=True)
  assert command.kind == 0x40 and command.hold and command.dbc_values()['WARNING_RUNTIME_SHOW'] == 1
  return command


def test_prepare_requires_a_new_release_press_and_keeps_one_token_beyond_two_seconds(ready):
  arm(ready)
  assert tick(ready, 510, down=True) is None  # Initial/held is not a new press.
  assert tick(ready, 550) is None
  cmd = tick(ready, 590, down=True)
  assert cmd.kind == 0x40
  for ms in range(630, 4000, 40):
    assert tick(ready, ms, down=True) == cmd
  assert ready[3][STATUS]['token'] == cmd.token


@pytest.mark.parametrize('change', ['moving', 'reverse', 'gas', 'brake', 'missing', 'bad_button', 'menu', 'warning', 'identity'])
def test_context_change_withdraws_without_automatic_replay(ready, change):
  start(ready)
  kw = {}
  if change == 'moving': kw['frames'] = inputs(True, wheel=1)
  elif change == 'reverse': kw['frames'] = inputs(True, gear=1)
  elif change == 'gas': kw['frames'] = inputs(True, gas=1)
  elif change == 'brake': kw['frames'] = inputs(True, brake=1)
  elif change == 'missing': kw['frames'] = []
  elif change == 'bad_button':
    frames = inputs(True)
    a, d, b = frames[-1]
    frames[-1] = a, bytes([d[0] ^ 1]) + d[1:], b
    kw['frames'] = frames
  elif change == 'menu': kw['menu'] = False
  elif change == 'warning': kw['warning'] = True
  elif change == 'identity': kw['identity'] = (2, 0, 0, 11)
  cmd = tick(ready, 800, **kw)
  assert cmd is None or cmd.kind == 0x30
  assert not ready[3][STATUS]['adasArmed']
  ready[2]['pandaStates'][0].faults = []
  assert tick(ready, 1100, down=True) is None
  assert tick(ready, 1400) is None


def test_manual_cancel_does_not_disable_stock_acc_or_change_steering(ready):
  start(ready)
  request(ready, 800_000_000, kind=0x40, action='cancel')
  assert tick(ready, 800, down=True) is None
  assert not ready[3][STATUS]['adasArmed']
  assert ready[1].cruiseState.enabled and not ready[2]['carControl'].latActive
  assert tick(ready, 900, down=True) is None


def test_stock_acc_permission_is_not_mistaken_for_active_openpilot_actuation(ready):
  ready[2]['pandaStates'][0].controlsAllowed = True
  ready[2]['carControl'].enabled = True
  assert not ready[2]['carControl'].latActive and not ready[2]['carControl'].longActive
  assert not ready[0].openpilotLongitudinalControl
  assert start(ready).kind == 0x40


def test_adas_menu_can_prepare_and_cancel_separately_from_c1_park_conditions(ready):
  tick(ready, 0)
  tick(ready, 200)
  params = ready[3]
  assert params[STATUS]['adasEligible'] and not params[STATUS]['eligible']
  menu = WarningTestMenu(params, clock=lambda: NOW + 210_000_000)
  menu.show()
  assert menu.select(menu.ADAS)
  assert menu.enabled() and menu.mode_available()
  menu.click()
  assert tick(ready, 300) is None and params[STATUS]['adasArmed']
  menu.mode = menu.ADAS
  menu.clock = lambda: NOW + 410_000_000
  menu.tick()
  assert menu.active() and menu.enabled()
  menu.hide()
  assert tick(ready, 510, menu=False) is None and not params[STATUS]['adasArmed']


def test_host_hold_reaches_existing_controller_packer_and_native_safety(ready):
  from opendbc.can.dbc import DBC
  from opendbc.car import structs
  from opendbc.car.landrover.interface import CarInterface
  from opendbc.safety.tests.test_landrover_warning_runtime import safety as native_fixture
  from opendbc.safety.tests.test_landrover_adas_hold import prepared
  from opendbc.safety.tests.libsafety import libsafety_py

  command = start(ready)
  cp, cs, sm, _, _, _ = ready
  cp_sp = CarInterface.get_non_essential_params_sp(cp, cp.carFingerprint)
  old, new = CarInterface(cp, cp_sp), CarInterface(cp, cp_sp)
  old.CS.out = new.CS.out = cs.as_reader()
  new.CC.set_warning_test(command, NOW + 550_000_000)
  a, base = old.apply(sm['carControl'].as_reader(), structs.CarControlSP(), NOW + 550_000_000)
  b, actual = new.apply(sm['carControl'].as_reader(), structs.CarControlSP(), NOW + 550_000_000)
  assert a.to_dict() == b.to_dict()
  msg = DBC('landrover_defender_2023').name_to_msg['HUD_OP_TO_FLEXRAY']
  native = native_fixture.__wrapped__()
  prepared(native)
  count = 0
  for before, after in zip(base, actual, strict=True):
    if after[0] == msg.address:
      count += 1
      assert after[1][5:] == before[1][5:]
      assert msg.sigs['WARNING_TEST_COMMAND'].get_raw_value(after[1]) == 0x40
      assert native.safety_tx_hook(libsafety_py.make_CANPacket(after[0], after[2], after[1]))
    else:
      assert before == after
  assert count == 1


def test_adas_blocked_lateral_permission_has_acc_on_specific_guidance(ready):
  tick(ready,0);tick(ready,200)
  ready[2]['pandaStates'][0].controlsAllowedLateral=True
  tick(ready,210)
  menu=WarningTestMenu(ready[3],clock=lambda:NOW+220_000_000)
  menu.show();assert menu.select(menu.ADAS)
  assert not menu.enabled()
  description=menu.description()
  assert 'ACC' in description and 'LKAS/MADS' in description
  assert 'cruise control before testing' not in description
  assert not ready[3][STATUS]['adasEligible']


def test_hud_choices_and_description_do_not_claim_instrument_cluster_target(ready):
  tick(ready,0);tick(ready,200)
  menu=WarningTestMenu(ready[3],clock=lambda:NOW+220_000_000)
  assert all('HUD' in label for mode,label in menu.choices() if mode in (menu.choices()[0][0],menu.choices()[1][0]))
  assert 'HUD' in menu.mode_description() and 'unconfirmed' in menu.mode_description()


@pytest.mark.parametrize('index', [2,3,4])
def test_coordinate_trials_can_be_selected_but_never_mapped_to_existing_wire(ready,index):
  tick(ready,0);tick(ready,200)
  menu=WarningTestMenu(ready[3],clock=lambda:NOW+220_000_000)
  menu.show();mode=menu.choices()[index][0];assert menu.select(mode)
  assert menu.coordinate_pending() and menu._kind() is None
  assert not menu.enabled() and not menu.mode_available()
  before=dict(ready[3]);menu.click();menu.send('start');menu.send('cancel')
  from openpilot.selfdrive.car.landrover.vehicle_warning import REQUEST
  assert ready[3].get(REQUEST)==before.get(REQUEST)
  assert 'No request is sent' in menu.description()


@pytest.mark.parametrize('text,accepted', [('1 69 1 M 1',True),('1 70 1 M 1',True),('2 96 8 I 0x5b SET',True),('2 100 8 I 0x5a',False),('1 69 8 I 0x5a',False),('2 92 4 I 0xf OR',True),('1 69 1 M 1 OR',True),('1 69 1 M 0 SET',False),('1 64 1 I 0 SET',True),
 ('2 80 1 I 1',False),('2 91 1 M 1',False),('3 69 1 M 1',False),('1 69 1 M 2',False),
 ('1 69 1 X 1',False),('1 69 1 M 1 extra',False),('1 69 1 M -1',False),('x'*97,False)])
def test_coordinate_editor_draft_is_validated_memory_only_and_never_executable(ready,text,accepted):
  tick(ready,0);tick(ready,200)
  menu=WarningTestMenu(ready[3],clock=lambda:NOW+220_000_000)
  menu.show();assert menu.select(menu.COORDINATE)
  assert menu.configure_coordinates('1 69 1 M 1')
  old=menu.coordinate_trial;before=dict(ready[3])
  assert menu.configure_coordinates(text)==accepted
  if not accepted:assert menu.coordinate_trial is old
  assert dict(ready[3])==before and not menu.enabled() and menu._kind() is None


@pytest.mark.parametrize('action', ['accept','cancel','invalid','mode_changed'])
def test_existing_keyboard_edits_only_a_local_coordinate_draft(ready,monkeypatch,action):
  monkeypatch.setenv('SCALE','1')  # Headless import must not probe a real monitor.
  from types import SimpleNamespace
  from openpilot.selfdrive.ui.landrover import warning_coordinate_editor as editor
  from openpilot.system.ui.widgets import DialogResult
  class Keyboard:
    def __init__(self,**kw):self.text='';assert kw['max_text_size']==96
    def set_title(self,*a):pass
    def set_text(self,value):self.text=value
    def set_callback(self,callback):self.callback=callback
  shown=[]
  monkeypatch.setattr(editor,'Keyboard',Keyboard)
  monkeypatch.setattr(editor.gui_app,'push_widget',shown.append)
  monkeypatch.setattr(editor,'ConfirmDialog',lambda *args:SimpleNamespace(error=args))
  menu=WarningTestMenu(ready[3],clock=lambda:NOW);menu.select(menu.COORDINATE)
  before=dict(ready[3]);editor.open_coordinate_editor(menu);keyboard=shown[0]
  keyboard.text='2 96 8 I 0x5b SET' if action!='invalid'else '2 80 1 I 1'
  if action=='mode_changed':menu.select(menu.C1_BOTH)
  keyboard.callback(DialogResult.CANCEL if action=='cancel'else DialogResult.CONFIRM)
  assert (menu.coordinate_trial is not None)==(action=='accept')
  assert len(shown)==(2 if action=='invalid'else 1)
  assert ready[3]==before and not menu.enabled()


@pytest.mark.parametrize('faults', [['outputReadback'], ['interruptRateCan2', 'outputReadback'], ['mpu'], ['registerDivergent']])
def test_fault_history_does_not_block_preparation_new_button_or_extend_the_hold(ready, faults):
  ready[2]['pandaStates'][0].faults = faults
  cmd = start(ready)
  assert cmd.kind == 0x40
  assert ready[3][STATUS]['pandaFaults'] == faults
  assert tick(ready, 700, down=True) == cmd
  # Current input expiration still withdraws; fault history is not cleared.
  assert tick(ready, 1000, frames=[]) is None
  assert ready[2]['pandaStates'][0].faults == faults
