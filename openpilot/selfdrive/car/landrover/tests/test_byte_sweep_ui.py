"""Menu configuration and owned timeout; GUI mocks never issue a vehicle command."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.ui.landrover.warning_test import WarningTestMenu


@pytest.mark.parametrize('text,count', [('1 0 0 255 1',256),('1 6 0x00 0xff 1',64),('2 9 0 255 1',4),
 ('1 1 0x10 0x20 2',9)])
def test_sweep_configuration_is_bounded_memory_only_and_current_firmware_never_executes(text,count):
  params={};menu=WarningTestMenu(params,clock=lambda:10**9)
  assert menu.select(menu.SWEEP) and menu.configure_sweep(text)
  assert len(menu.sweep_plan.cases)==count
  menu.visible=True;menu.status=dict(updatedNs=10**9,controllerStartNs=0,supported=True,supportedKinds=[0x21,0x22,0x40],eligible=True)
  assert menu._kind() is None and not menu.enabled()
  menu.click();menu.send('start');menu.send('cancel')
  assert params=={}
  assert '2 seconds' in menu.mode_description()


@pytest.mark.parametrize('text',['2 8 0 255 1','1 26 0 255 1','1 0 255 0 1','1 0 0 255 0','1 0 0 256 1','1 0 0 1 1 extra','x'*97])
def test_bad_range_preserves_old_plan(text):
  menu=WarningTestMenu({});menu.select(menu.SWEEP);assert menu.configure_sweep('1 0 0 255 1')
  old=menu.sweep_plan
  assert not menu.configure_sweep(text) and menu.sweep_plan is old


@pytest.mark.parametrize('action',['accept','cancel','invalid','changed'])
def test_real_keyboard_callback_only_edits_draft(monkeypatch,action):
  from openpilot.selfdrive.ui.landrover import warning_coordinate_editor as editor
  from openpilot.system.ui.widgets import DialogResult
  class Keyboard:
    def __init__(self,**kw):self.text=''
    def set_title(self,*a):pass
    def set_text(self,text):self.text=text
    def set_callback(self,fn):self.callback=fn
  shown=[]
  monkeypatch.setattr(editor,'Keyboard',Keyboard);monkeypatch.setattr(editor.gui_app,'push_widget',shown.append)
  monkeypatch.setattr(editor,'ConfirmDialog',lambda *args:NS(args=args))
  params={};menu=WarningTestMenu(params);menu.select(menu.SWEEP)
  editor.open_sweep_editor(menu);keyboard=shown[0]
  keyboard.text='2 8 0 255 1'if action=='invalid'else'1 0 0 3 1'
  if action=='changed':menu.select(menu.C1_BOTH)
  keyboard.callback(DialogResult.CANCEL if action=='cancel'else DialogResult.CONFIRM)
  assert (menu.sweep_plan is not None)==(action=='accept') and params=={}
  assert len(shown)==(2 if action=='invalid'else 1)


class FakeDevice:
  def __init__(self):self.interactive_timeout_override=(None,None);self.refreshed=0
  def set_override_interactive_timeout(self,value,*,owner):
    self.interactive_timeout_override=value,owner;self.refreshed+=1


def test_test_screen_never_times_out_but_explicit_hide_restores_owner_and_cancels(monkeypatch):
  from openpilot.selfdrive.ui.landrover import settings
  from openpilot.system.ui.widgets import Widget
  monkeypatch.setattr(settings.LanePreferenceItem,'__init__',lambda self,*a,**kw:Widget.__init__(self))
  monkeypatch.setattr(settings.LanePreferenceItem,'show_event',lambda self:None)
  monkeypatch.setattr(settings.LanePreferenceItem,'hide_event',lambda self:None)
  device=FakeDevice();callbacks=[]
  monkeypatch.setattr(settings,'device',device)
  monkeypatch.setattr(settings.gui_app,'add_nav_stack_tick',lambda fn:callbacks.append(fn) if fn not in callbacks else None)
  monkeypatch.setattr(settings.gui_app,'remove_nav_stack_tick',lambda fn:callbacks.remove(fn) if fn in callbacks else None)
  state=NS(offroad=False);monkeypatch.setattr(settings,'ui_state',NS(is_offroad=lambda:state.offroad))
  menu=WarningTestMenu({});menu.show=lambda:setattr(menu,'visible',True);menu.tick=lambda:None
  menu.hide=lambda:setattr(menu,'visible',False)
  item=settings.WarningTestItem(menu=menu)
  item.show_event();item.show_event();assert len(callbacks)==1
  for _ in range(1000):callbacks[0]()
  assert device.interactive_timeout_override==(30,item._screen_hold) and device.refreshed>=1000
  state.offroad=True;callbacks[0]()
  assert device.interactive_timeout_override==(None,None) and not menu.visible
  state.offroad=False;callbacks[0]();assert menu.visible
  item.hide_event();assert callbacks==[] and not menu.visible and device.interactive_timeout_override==(None,None)


def test_other_timeout_owner_is_never_cleared_or_stolen():
  from openpilot.selfdrive.ui.landrover.fpga_screen import UpdateScreenHold
  device=FakeDevice();hold=UpdateScreenHold(device);hold.update(True)
  other=object();device.set_override_interactive_timeout(99,owner=other)
  hold.update(True);hold.update(False)
  assert device.interactive_timeout_override==(99,other)
