"""Presentation-only distinctions must not certify a saved or different board."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.landrover import fpga
from openpilot.selfdrive.ui.landrover.tests.test_fpga import panel as _panel, current_job as _current_job, finished_progress
from openpilot.selfdrive.car.landrover.fpga.monitor import NoticeView, TARGET
from openpilot.selfdrive.car.landrover.fpga.update_policy import Observation
from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress


panel, current_job = _panel, _current_job

def install_report(state, identity=TARGET):
  now = fpga.time.monotonic()
  state.defender_fpga = NS(
    view=NoticeView(enabled=True, state='matching' if identity == TARGET else 'different', bus=1,
                    current=identity, age=0., onroad=True, check_state='complete'),
    policy=NS(record=Observation(identity, now, 'test-boot')),
    boot='test-boot', check_started=now-1,
    receiver=NS(manifest_hash='a'*64),
  )
  return state.defender_fpga


def test_idle_usb_actions_are_explicit_without_starting_a_job(panel):
  view, _, popen, params = panel
  assert view.progress_text() == 'Update ready'
  assert view.footer_text() == 'Select Start update to begin.'
  view.observe_usb([])
  assert view.progress_text() == 'FPGA USB not connected'
  assert 'Connect the data cable' in view.footer_text()
  assert not params.get_bool('OffroadMode')
  popen.assert_not_called()


@pytest.mark.parametrize('phase', ['awaiting_onroad','boot_unconfirmed','complete','boot_mismatch'])
def test_history_is_not_a_current_job_or_a_request_to_drive(panel,phase):
  view, _, popen, params = panel
  view.status = {'phase':phase,'image_verified':True,'boot_verified':True}
  before = dict(view.status)
  assert view.progress_text() == 'Previous update record; running firmware check pending'
  assert view.progress_value() is None and not view.current_completion()
  assert 'USB connection and running firmware verification are separate.' in view.footer_text()
  assert 'onroad' not in view.summary().lower()
  assert view.status == before and not params.get_bool('OffroadMode')
  popen.assert_not_called()


@pytest.mark.parametrize('identity,expected', [(TARGET,'Received firmware matches the file'),
                                              (replace(TARGET,build_id=TARGET.build_id+1),'Received firmware differs from the file')])
def test_fresh_can_reception_reports_version_without_certifying_usb_or_reprogramming(panel,identity,expected):
  view, state, popen, params = panel
  install_report(state,identity)
  view.status = {'phase':'complete','image_verified':True,'boot_verified':True}
  assert view.progress_text() == expected
  assert not view.current_receipt() and not view.current_completion() and view.progress_value() is None
  assert 'Update and running firmware confirmed' not in view.progress_text()
  assert not params.get_bool('OffroadMode')
  popen.assert_not_called()


@pytest.mark.parametrize('bad', ['old_record','future_record','old_view','bad_bus','old_boot','before_check','interrupted',
                               'not_onroad','missing_policy','nan_age','no_identity'])
def test_cached_or_wrong_can_report_does_not_become_a_current_runtime_match(panel,bad):
  view, state, popen, _ = panel
  monitor = install_report(state)
  if bad == 'old_record': monitor.policy.record = replace(monitor.policy.record,stamp=fpga.time.monotonic()-4)
  elif bad == 'future_record': monitor.policy.record = replace(monitor.policy.record,stamp=fpga.time.monotonic()+100)
  elif bad == 'old_view': monitor.view = replace(monitor.view,age=3.)
  elif bad == 'bad_bus': monitor.view = replace(monitor.view,bus=0)
  elif bad == 'old_boot': monitor.policy.record = replace(monitor.policy.record,boot='old-boot')
  elif bad == 'before_check': monitor.check_started = monitor.policy.record.stamp+.001
  elif bad == 'interrupted': monitor.view = replace(monitor.view,check_state='interrupted')
  elif bad == 'not_onroad': monitor.view = replace(monitor.view,onroad=False)
  elif bad == 'missing_policy': del monitor.policy
  elif bad == 'nan_age': monitor.view = replace(monitor.view,age=float('nan'))
  elif bad == 'no_identity':
    monitor.view = replace(monitor.view,current=None)
    monitor.policy.record = replace(monitor.policy.record,identity=None)
  view.status = {'phase':'complete','image_verified':True}
  assert view.received_firmware_state() is None
  assert view.progress_text() == 'Previous update record; running firmware check pending'
  assert not view.current_completion()
  popen.assert_not_called()


def test_local_program_success_explains_the_existing_offroad_exit_without_changing_mode(current_job):
  view, state, _ = current_job
  view.status.update(progress=finished_progress(),local_update_complete=True)
  before = dict(view.status)
  assert view.progress_value() == 100 and view.progress_text() == 'Written and verified'
  assert 'Settings > Device > Exit Always Offroad' in view.footer_text()
  assert 'automatically while parked' in view.footer_text()
  assert view.status == before and not view.current_completion()
  state.is_offroad = lambda: False
  assert view.footer_text() == ''  # Already onroad: never demand another transition.


def test_same_job_requires_fresh_post_reboot_identity_for_full_completion(current_job):
  view, state, _ = current_job
  monitor = install_report(state)
  now = monitor.policy.record.stamp
  view.status.update(phase='complete',boot_verified=True,verified_identity_at=now,
                     observed_identity=[TARGET.major,TARGET.minor,TARGET.patch,TARGET.build_id])
  assert view.current_completion() and view.progress_text() == 'Update and running firmware confirmed'
  assert not view.footer_text()
  monitor.view = replace(monitor.view,age=3.)
  assert not view.current_completion() and view.progress_text() == 'Written and verified'


def test_missing_and_mismatched_runtime_have_different_actions(current_job):
  view, _, _ = current_job
  view.status.update(phase='boot_unconfirmed')
  assert view.progress_text() == 'FPGA firmware not received'
  assert view.footer_text() == fpga.CAN_GUIDANCE
  view.status.update(phase='boot_mismatch')
  assert view.progress_text() == 'Received firmware differs from the file'
  assert 'received and file versions' in view.footer_text()
  assert not view.current_completion()


def test_timeout_without_a_local_job_is_receive_failure_not_write_failure(panel):
  view, state, popen, _ = panel
  monitor = install_report(state)
  monitor.view = replace(monitor.view,check_state='expired')
  assert view.progress_text() == 'FPGA firmware not received'
  assert view.footer_text() == fpga.CAN_GUIDANCE
  popen.assert_not_called()


def test_whole_progress_runs_once_with_stage_in_same_line_and_no_duplicate_caption(panel,monkeypatch):
  view, _, _, _ = panel
  monkeypatch.setattr(fpga,'measure_text_cached',lambda *args:rl.Vector2(600,44))
  monkeypatch.setattr(fpga,'wrap_text',lambda font,text,*args:[text])
  model = JobProgress('program')
  view.status = {'phase':'preflight','operation':'program','progress':model.snapshot()}
  texts = [view.progress_text()];values = [view.progress_value()]
  model.prepare_done()
  for scope,stages in [('probe',['loading_helper']),('program',['erasing','writing','tool_verify']),
                       ('readback',['readback']),('reboot',[])]:
    token = model.begin(scope)
    phase = {'probe':'probing','program':'programming','readback':'verifying','reboot':'rebooting'}[scope]
    for stage in stages:
      model.feed(token,stage,50.)
      view.status.update(phase=phase,substage=stage,progress=model.snapshot())
      text = view.progress_text();layout = view.content_layout(rl.Rectangle(550,25,1560,1030))
      assert layout['progress_lines'] == [text] and layout['stage_text'] == '' and not layout['caption_lines']
      assert text.count('%') == 1 and '/7' not in text
      texts.append(text);values.append(view.progress_value())
    model.end(token)
  view.status.update(phase='rebooting',progress=model.snapshot())
  assert view.progress_text() == 'Overall 99% | Saving update result'
  assert values == sorted(values) and all(v < 100 for v in values)
  assert any('Comparing all recorded data' in t for t in texts)


def test_result_finalization_never_reports_hundred_before_child_exit(current_job):
  view, _, _ = current_job
  view.status.update(progress=finished_progress(),local_update_complete=True)
  view.child = NS(poll=lambda:None)
  assert view.progress_text() == 'Overall 99% | Saving update result'
  assert view.progress_value() == 99.9 and not view.footer_text()
  view.child = NS(poll=lambda:0)
  assert view.progress_value() == 100 and view.progress_text() == 'Written and verified'


def test_action_text_is_never_silently_truncated_to_two_rows(current_job,monkeypatch):
  view, _, _ = current_job
  monkeypatch.setattr(fpga,'measure_text_cached',lambda *args:rl.Vector2(600,44))
  def wrap(font,text,*args):
    return [text[:30],text[30:70],text[70:]] if text else []
  monkeypatch.setattr(fpga,'wrap_text',wrap)
  layout = view.content_layout(rl.Rectangle(550,25,1560,1030))
  assert ''.join(layout['caption_lines']) == fpga.RUNTIME_GUIDANCE
  assert len(layout['caption_lines']) == 3
  assert layout['caption_rect'].height == 156


def test_missing_usb_does_not_repeat_the_same_state_in_descriptor_and_main(panel,monkeypatch):
  view, _, _, _ = panel
  view.observe_usb([])
  monkeypatch.setattr(fpga,'measure_text_cached',lambda *args:rl.Vector2(600,44))
  monkeypatch.setattr(fpga,'wrap_text',lambda font,text,*args:[text] if text else [])
  layout = view.content_layout(rl.Rectangle(550,25,1560,1030))
  assert not layout['usb_lines'] and layout['progress_lines'] == ['FPGA USB not connected']
