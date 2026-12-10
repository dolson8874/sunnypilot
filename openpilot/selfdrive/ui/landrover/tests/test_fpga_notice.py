from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pyray as rl

from openpilot.selfdrive.car.landrover.fpga.monitor import NoticeView, TARGET
from openpilot.selfdrive.ui.landrover import fpga_notice as module
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity

OLD = FirmwareIdentity(1, 1, 0, 6)


def monitor(onroad):
  view = NoticeView(enabled=True, state='recommended', bus=1, current=OLD, pending=OLD,
                    onroad=onroad, onroad_due=onroad, offroad_due=not onroad, historical=not onroad, cycle=1, age=1.)
  return SimpleNamespace(view=view, acknowledge=Mock(), params=object())


def test_onroad_notice_contains_menu_guidance_and_defers_to_driving_alerts(monkeypatch):
  labels = Mock()
  monkeypatch.setattr(module, 'gui_label', labels)
  monkeypatch.setattr(module.rl, 'draw_rectangle_rounded', Mock())
  m = monitor(True)
  now = [10.]
  notice = module.OnroadFpgaNotice(clock=lambda: now[0])
  rect = rl.Rectangle(0., 0., 2160., 1080.)
  notice.render(rect, m, allowed=False)
  m.acknowledge.assert_not_called()
  labels.assert_not_called()
  now[0] = 100.
  notice.render(rect, m)
  m.acknowledge.assert_called_once_with('onroad')
  assert module.UPDATE_GUIDANCE in [call.args[1] for call in labels.call_args_list]
  assert all(0 <= call.args[0].x < call.args[0].x + call.args[0].width <= 2160 for call in labels.call_args_list)
  labels.reset_mock()
  m.view = replace(m.view, onroad_due=False)
  now[0] = 109.
  notice.render(rect, m)
  labels.assert_not_called()
  assert m.acknowledge.call_count == 1


def test_matching_disabled_or_other_vehicle_never_show_a_notice(monkeypatch):
  draw = Mock()
  monkeypatch.setattr(module, 'gui_label', draw)
  notice = module.OnroadFpgaNotice(clock=lambda: 10.)
  m = monitor(True)
  for view in (NoticeView(), replace(m.view, state='matching', current=TARGET, pending=None),
               replace(m.view, state='stale'), replace(m.view, onroad=False)):
    m.view = view
    notice.render(rl.Rectangle(0, 0, 2160, 1080), m)
  draw.assert_not_called()
  m.acknowledge.assert_not_called()


def test_offroad_card_is_independent_and_view_opens_existing_manual_panel(monkeypatch):
  monkeypatch.setattr(module.gui_app, 'font', lambda *args: rl.Font())
  m = monitor(False)
  notice = module.OffroadFpgaNotice()
  monkeypatch.setattr(notice, 'render', Mock())
  rect = rl.Rectangle(40, 145, 1305, 855)
  assert notice.render_if_needed(rect, m)
  notice._dismiss()
  m.acknowledge.assert_called_once_with('offroad')
  m.acknowledge.reset_mock()
  from openpilot.selfdrive.ui.landrover import fpga
  panel = Mock(return_value='manual-panel')
  monkeypatch.setattr(fpga, 'FpgaUpdatePanel', panel)
  push = Mock()
  monkeypatch.setattr(module.gui_app, 'push_widget', push)
  notice._open()
  m.acknowledge.assert_called_once_with('offroad')
  panel.assert_called_once_with(m.params)
  push.assert_called_once_with('manual-panel')
  m.view = replace(m.view, offroad_due=False)
  assert not notice.render_if_needed(rect, m)


def test_details_distinguish_current_historical_and_unknown_reception():
  view = monitor(False).view
  assert 'Last drive observation' in module.firmware_details(view)
  assert '1.1.0 / build 6' in module.firmware_details(view)
  assert '2.0.0 / build 1' in module.firmware_details(view)
  assert 'Received firmware' in module.firmware_details(replace(view, onroad=True, historical=False))
  previous = replace(view, age=None, state='waiting')
  assert 'Previous session' in module.firmware_details(previous)
  assert 'Waiting' in module.firmware_details(None)
