"""Non-marker Land Rover features must work without SPI capture or a board."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import pyray as rl
from openpilot.common.params import Params
from openpilot.selfdrive.car.landrover.fpga.identity import FirmwareIdentity, decode_firmware
from openpilot.selfdrive.car.landrover.fpga import vehicle, worker
from openpilot.selfdrive.ui.landrover import fpga, fpga_mici, mici
from openpilot.selfdrive.ui.landrover.features import FEATURES
from openpilot.selfdrive.ui.onroad.defender_gear import readout_rect, readout_text
from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode
from openpilot.system.ui.widgets import DialogResult
from opendbc.car.landrover.gear_candidate import GearObservation
from opendbc.car.landrover.values import CAR


def test_no_marker_features_or_modes_are_enabled():
  assert not FEATURES.radar
  assert FEATURES.gear and FEATURES.recording and FEATURES.fpga_info
  assert set(RecordingMode) == {RecordingMode.OFF, RecordingMode.ON}
  assert RecordingMode.parse('markers') == RecordingMode.OFF


@pytest.mark.parametrize('address,bus,data', [
  (0x1FA,1,bytes.fromhex('2F 01 02 03 78 56 34 12')),
  (0x1FA,0,bytes.fromhex('2F 01 02 03 78 56 34 12')),
  (0x1FB,1,bytes.fromhex('2F 01 02 03 78 56 34 12')),
  (0x1FA,1,bytes.fromhex('2F 01 02 03 78 56 34')),
  (0x1FA,1,bytes.fromhex('20 01 02 03 78 56 34 12')),
])
def test_firmware_identity_keeps_the_existing_bus_and_fixed_record_contract(address,bus,data):
  actual=decode_firmware(address,bus,data,1)
  assert actual == (FirmwareIdentity(1,2,3,0x12345678) if address==0x1FA and bus==1 and len(data)==8 and data[0]==0x2F else None)


@pytest.mark.parametrize('missing', ['card','controlsd','selfdrived','flexray_logd'])
def test_update_guard_matches_the_registered_branch_processes(missing):
  processes=dict.fromkeys(('card','controlsd','selfdrived','flexray_logd'),False)
  del processes[missing]
  evidence=vehicle.Evidence(now=10.,offroad=True,manager_time=9.9,processes=processes)
  should_block=missing!='flexray_logd' or FEATURES.flexray
  if should_block:
    with pytest.raises(RuntimeError):evidence.require()
  else:evidence.require()


@pytest.fixture
def compact(tmp_path,monkeypatch):
  params=Params(str(tmp_path/'params'))
  params.put('CarPlatformBundle',{'platform':CAR.LANDROVER_DEFENDER_2023},block=True)
  monkeypatch.setattr(fpga.gui_app,'font',lambda *args:rl.Font())
  monkeypatch.setattr(fpga.gui_app,'big_ui',lambda:False)
  monkeypatch.setattr(fpga,'read_status',lambda:{'phase':'idle'})
  monkeypatch.setattr(fpga,'devices',lambda:[])
  monkeypatch.setattr(fpga,'usb_present',lambda:False)
  monkeypatch.setattr(fpga,'STATE_DIR',tmp_path/'state')
  monkeypatch.setattr(fpga,'ui_state',SimpleNamespace(is_offroad=lambda:True))
  monkeypatch.setattr(fpga,'programming_configured',lambda:True)
  monkeypatch.setattr(fpga.gui_app,'push_widget',Mock())
  popen=Mock();monkeypatch.setattr(fpga.subprocess,'Popen',popen)
  return params,popen


def test_compact_menu_uses_one_existing_worker_controller_and_opens_without_writing(compact):
  params,popen=compact
  page=fpga_mici.FpgaPageMici(params)
  page.show_event()
  assert page.controller._shown
  assert params.get('CarPlatformBundle')['platform']==CAR.LANDROVER_DEFENDER_2023
  assert not params.get_bool('OffroadMode')
  popen.assert_not_called()
  page.hide_event()
  assert not page.controller._shown


def test_compact_confirmation_requires_explicit_acceptance(compact,monkeypatch):
  callback=Mock()
  dialog=fpga.confirmation_dialog('003:002 - Flexray Gateway Board',callback)
  assert isinstance(dialog,fpga_mici.ConfirmUpdateMici)
  callback.assert_not_called()
  monkeypatch.setattr(dialog,'dismiss',lambda action:action())
  dialog.accept()
  callback.assert_called_once_with(DialogResult.CONFIRM)
  compact[1].assert_not_called()


def test_compact_device_choice_keeps_the_explicit_selected_address(compact,monkeypatch):
  callback=Mock()
  options=['003:002 - FPGA','003:003 - FPGA']
  dialog=fpga.device_dialog('Select FPGA device',options,options[0],callback)
  assert isinstance(dialog,fpga_mici.DeviceChoiceMici)
  monkeypatch.setattr(dialog,'dismiss',lambda action:action())
  dialog.choose(options[1])
  assert dialog.selection==options[1]
  callback.assert_called_once_with(DialogResult.CONFIRM)


def test_compact_rejects_update_onroad_without_starting_process(compact,monkeypatch):
  page=fpga_mici.FpgaPageMici(compact[0]);page.show_event()
  monkeypatch.setattr(fpga,'ui_state',SimpleNamespace(is_offroad=lambda:False))
  page.controller.confirm('program')
  assert page.controller.scan is None
  compact[1].assert_not_called()
  assert fpga.gui_app.push_widget.called


@pytest.mark.parametrize('width,height',[(2160.,1080.),(536.,240.)])
def test_gear_geometry_stays_inside_the_available_camera_view(width,height):
  rect=rl.Rectangle(0,0,width,height)
  bounds=readout_rect(rect,120. if height<700 else 280.)
  assert bounds is not None
  assert 0<=bounds.x<bounds.x+bounds.width<=width
  assert 0<=bounds.y<bounds.y+bounds.height<=height
  assert readout_text(GearObservation(4,100,'S4',100),100)=='S4 / 4'


def test_compact_controls_do_not_reintroduce_brand_specific_mads_toggles(compact,monkeypatch):
  state=SimpleNamespace(params=compact[0],CP=None,CP_SP=None,screen_recording_supported=True,
                        ui_recording_mode=RecordingMode.OFF,set_ui_recording_mode=Mock())
  monkeypatch.setattr(mici,'ui_state',state)
  monkeypatch.setattr(mici,'lane_preference_available',lambda:False)
  panel=mici.LandRoverSettingsMici(lane_preference_page=Mock())
  assert not hasattr(panel._steering_page,'_independent')
  assert not hasattr(panel._steering_page,'_rr2017_mads')
  panel._record_screen(True)
  state.set_ui_recording_mode.assert_called_once_with('on')
  assert panel._fpga_page.controller is not None


def test_compact_notice_is_read_only_alert_aware_and_bounded(compact,monkeypatch):
  now=[10.]
  notice=fpga_mici.FirmwareNoticeMici(clock=lambda:now[0])
  view=SimpleNamespace(enabled=True,onroad=True,state='recommended',update_phase='',bus=1,
                       current=FirmwareIdentity(1,0,0,1),target=FirmwareIdentity(2,0,0,2),cycle=1,
                       onroad_due=True,offroad_due=False)
  monitor=SimpleNamespace(view=view,acknowledge=Mock())
  monkeypatch.setattr(fpga_mici,'text_lines',Mock())
  monkeypatch.setattr(rl,'draw_rectangle_rounded',Mock())
  rect=rl.Rectangle(0,0,400,240)
  assert not notice.render(rect,monitor,onroad=True,allowed=False)
  monitor.acknowledge.assert_not_called()
  assert notice.render(rect,monitor,onroad=True)
  monitor.acknowledge.assert_called_once_with('onroad')
  now[0]=18.
  assert not notice.render(rect,monitor,onroad=True)
  compact[1].assert_not_called()


def test_compact_offroad_notice_does_not_hide_the_settings_footer(compact,monkeypatch):
  notice=fpga_mici.FirmwareNoticeMici()
  view=SimpleNamespace(enabled=True,onroad=False,offroad_due=True,update_phase='')
  monitor=SimpleNamespace(view=view)
  draws=Mock();monkeypatch.setattr(rl,'draw_rectangle_rounded',draws)
  monkeypatch.setattr(fpga_mici,'text_lines',Mock())
  assert notice.render(rl.Rectangle(0,0,536,240),monitor,onroad=False)
  bounds=draws.call_args.args[0]
  assert bounds.y+bounds.height < 240-48
  compact[1].assert_not_called()
