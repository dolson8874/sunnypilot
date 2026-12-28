"""C3 Defender maintenance UI. Hardware work runs in a separate process."""
import subprocess
import sys
import threading
import time
import json
import math
from html import escape
from concurrent.futures import Future

import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.landrover.fpga.maintenance import ACTIVE_PHASES, STATE_DIR, blocked, boot_id, lease, read_status
from openpilot.selfdrive.car.landrover.fpga.programmer import devices, usb_present, wait_for_devices
from openpilot.selfdrive.car.landrover.fpga.worker import EXPECTED_RELEASE as EXPECTED_RELEASE, defender_selected, readiness, programming_configured
from openpilot.selfdrive.car.landrover.fpga.releases import DEFAULT_RELEASE_ID, RELEASE_PARAM, selected_release
from openpilot.selfdrive.car.landrover.fpga.update_policy import FRESH_SECONDS, parse_identity
from openpilot.selfdrive.car.landrover.fpga.progress import read_progress, STEP_LABELS, TOOL_STEPS
from opendbc.car.landrover.values import CanBus
from openpilot.selfdrive.ui.ui_state import ui_state, device
from openpilot.selfdrive.ui.landrover.fpga_screen import UpdateScreenHold
from openpilot.selfdrive.ui.landrover.fpga_notice import version_text, RUNTIME_GUIDANCE, CAN_GUIDANCE
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog, alert_dialog
from openpilot.system.ui.widgets.button import Button, ButtonStyle
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog


def connection_help():
  return tr('Connect the FPGA board with a Micro USB (5-pin) data cable to the comma USB2 port using a USB-C to USB-A adapter. '
            + 'A charge-only cable cannot program the FPGA.')


def device_label(device):
  # USB address matches lsusb; topology remains an internal worker argument.
  return f'{device.bus:03d}:{device.address:03d} - {device.description or "FTDI USB (0403:6011)"}'


class MaintenanceConfirmDialog(ConfirmDialog):
  """One confirmation for every manually requested Offroad update."""
  def __init__(self, device_name, callback, release_label=None):
    super().__init__('', tr('Continue'), rich=True, callback=callback)
    text = tr('Selected USB device: {}').format(device_name) + '\n\n' + tr(
      'The comma will remain Offroad during the update. Keep stable power until verification and FPGA reboot finish. '
      'An interrupted write may require recovery. Continue?')
    if release_label is not None:
      text = tr('File: {}').format(release_label) + '\n\n' + text
    self.set_text(escape(text).replace('\n', '<br>'))

  def _render(self, rect):
    box = rl.Rectangle(rect.x + 70, rect.y + 50, rect.width - 140, rect.height - 100)
    rl.draw_rectangle_rounded(box, .03, 10, rl.Color(27, 27, 27, 255))
    gui_label(rl.Rectangle(box.x + 30, box.y + 20, box.width - 60, 70), tr('FPGA Firmware Update'), font_size=52)
    width = (box.width - 90) / 2
    body = rl.Rectangle(box.x + 30, box.y + 120, box.width - 60, box.height - 306)
    self._html_renderer.set_rect(rl.Rectangle(body.x, body.y, body.width,
                                            self._html_renderer.get_total_height(int(body.width))))
    self._scroller.render(body)
    y = box.y + box.height - 150
    self._cancel_button.render(rl.Rectangle(box.x + 30, y, width, 120))
    self._confirm_button.render(rl.Rectangle(box.x + 60 + width, y, width, 120))
    if rl.is_key_pressed(rl.KeyboardKey.KEY_ENTER):
      self._confirm_button_callback()
    elif rl.is_key_pressed(rl.KeyboardKey.KEY_ESCAPE):
      self._cancel_button_callback()


STAGES = {'loading_helper': 'Loading flash helper', 'erasing': 'Erasing flash', 'writing': 'Writing flash',
          'tool_verify': 'Programmer verify', 'readback': 'Reading flash',
          'files': 'Checking bundled files', 'maintenance': 'Checking maintenance conditions'}
DISPLAY_STAGES = {'loading_helper': 'Helper transfer (Upload)', 'erasing': 'Erase', 'writing': 'Write',
                  'tool_verify': 'Verify', 'readback': 'Full readback verification'}
PROGRESS_LABELS = {'prepare': 'Checking files and USB', 'helper': 'Preparing FPGA programming',
                   'erase': 'Erasing existing data', 'write': 'Writing firmware',
                   'tool_verify': 'Verifying written data', 'readback': 'Comparing all recorded data',
                   'reboot': 'Restarting FPGA'}


PHASES = {
  'idle': 'Idle', 'preflight': 'Preflight', 'ready': 'Ready', 'waiting_for_usb': 'Waiting for USB',
  'probing': 'Checking FPGA', 'programming': 'Programming', 'verifying': 'Verifying',
  'verified_reboot_required': 'Ready to reboot', 'rebooting': 'Rebooting FPGA',
  'checking_boot': 'Checking boot response', 'complete': 'Update successful', 'failed': 'Failed', 'recovery_required': 'Update failed',
  'awaiting_onroad': 'Update complete',
  'boot_unconfirmed': 'Firmware reception not confirmed', 'boot_mismatch': 'Firmware identity mismatch',
}


def selected(params):
  try:
    return defender_selected(params)
  except Exception:
    return False


class FpgaUpdateCard(Widget):
  """Inline Land Rover updater; the parent owns the only page scroller."""
  def __init__(self, params, on_focus=lambda: None):
    super().__init__()
    self.params = params
    self.on_focus = on_focus
    self._shown = False
    self._attempted = False
    self._info_open = False
    self._connected_devices = ()
    self._usb_inventory_reliable = False
    self._job_context = None
    self._boot_id = boot_id()
    self._screen_hold = UpdateScreenHold(device)
    self._hold_requested = False
    self.port = None
    self.device = None
    self.last_device = None
    self.scan = None
    self.scan_operation = None
    self.usb_message = 'USB not checked'
    self._usb_checked = False
    self.child = None
    self.refresh_at = 0.
    self.job_started = 0.
    self.status = read_status()
    self.dialog = None
    self._release = None
    self.refresh_release()
    self._file = self._child(Button(self.file_label, self.choose_firmware, font_size=44,
                                    font_weight=FontWeight.BOLD, button_style=ButtonStyle.ACTION))
    self._file.set_enabled(lambda: self.available() and ui_state.is_offroad())
    self._start = self._child(Button(self.action_text, lambda: self.confirm('program'),
                                     font_size=48, button_style=ButtonStyle.PRIMARY))
    self._start.set_enabled(self.can_program)
    self._rect.height = 210

  def busy(self):
    return self.status.get('phase') in ACTIVE_PHASES or (self.child is not None and self.child.poll() is None)

  def action_text(self):
    if self.scan is not None:
      return tr('Searching...')
    if self.busy():
      return tr('Updating...')
    if self.status.get('phase') in ('failed', 'recovery_required', 'boot_mismatch'):
      return tr('Retry')
    return tr('Start update')

  def expanded(self):
    return self._info_open or self._attempted or self.scan is not None or self.busy() or self.status.get('phase', 'idle') != 'idle'

  def firmware_values(self):
    view = getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)
    current = version_text(view.current) if view is not None and view.enabled else tr('Unknown')
    target = self._release.label if self._release is not None else tr('Unknown')
    return current, target

  def refresh_release(self):
    try:
      release = selected_release(self.params)
    except ValueError:
      release = None
    if release != self._release:
      self._job_context = None
    self._release = release

  def file_label(self):
    return tr('Select firmware: {}').format(self._release.label) if self._release is not None else tr('Select firmware')

  def choose_firmware(self):
    if not self._shown or not self.available() or not self.offroad_ready():
      return
    options = {tr('Build 6 (default / restore)'): 'build6',
               tr('Build 10 (counter trial, FlexRay logging)'): 'build10-warning-counter-logging',
               tr('Build 11 (warning runtime, ADAS disabled)'): 'build11-warning-runtime-prototype'}
    def choose(result):
      if result != DialogResult.CONFIRM or dialog.selection not in options:
        return
      if not self._shown or not self.available() or not self.offroad_ready():
        return
      try:
        # Also refuse a writer outside this UI before changing the target.
        with lease(STATE_DIR / 'job.lock'):
          choice = options[dialog.selection]
          self.params.put(RELEASE_PARAM, choice, block=True)
      except (OSError, BlockingIOError) as error:
        gui_app.push_widget(alert_dialog(str(error)))
        return
      self.refresh_release()
      monitor = getattr(ui_state, 'defender_fpga', None)
      if monitor is not None:
        monitor.update(False, force=True)
      self.on_focus()
    dialog = MultiOptionDialog(tr('Select firmware'), list(options), '', callback=choose)
    dialog.selection = next((label for label, key in options.items() if self._release is not None and key == self._release.id), '')
    gui_app.push_widget(dialog)

  def release_notice(self):
    if self._release is not None and self._release.id == 'build11-warning-runtime-prototype':
      return tr('Build11 trial: new warning runtime and C1 icon tests; ADAS disabled. Cluster output and sound require observation.')
    if self._release is not None and self._release.build_id == 10:
      return tr('Build10 trial: predicts the current C2 counter with the prior body. A phase change can mispredict; ECU acceptance is unverified.')
    return ''

  def firmware_summary(self):
    current, target = self.firmware_values()
    return tr('Last received: {}').format(current) + '  ->  ' + tr('File: {}').format(target)

  def stage_label(self):
    phase = self.status.get('phase', 'idle')
    titles = {'awaiting_onroad': 'Written and verified', 'boot_unconfirmed': 'FPGA firmware not received',
              'boot_mismatch': 'Received firmware differs from the file', 'complete': 'Running firmware version confirmed'}
    label = tr(titles.get(phase, PHASES.get(phase, 'Idle')))
    stage = self.status.get('substage')
    if phase in ('failed', 'recovery_required'):
      stage = self.status.get('failed_substage') or self.status.get('failed_phase')
      stage = STAGES.get(stage, PHASES.get(stage))
    else:
      stage = STAGES.get(stage)
    if stage:
      label = label + ' - ' + tr(stage) if phase in ('failed', 'recovery_required') else tr(stage)
    if phase not in ACTIVE_PHASES and phase != 'idle':
      label = tr('Last operation') + ': ' + label
    return label

  def progress_value(self):
    progress = read_progress(self.status)
    if progress is None:
      return None
    if progress['finished'] and not self.current_receipt():
      return None  # A completed saved job is not the currently connected board.
    value = progress['overall_percent']
    if progress['finished'] and self.child is not None and self.child.poll() != 0:
      return min(value, 99.9)  # Wait for successful worker exit, not just a final JSON write.
    return value

  def current_receipt(self):
    """An in-memory job and uninterrupted, unique USB binding; old receipts are history."""
    context = self._job_context
    monitor = getattr(ui_state, 'defender_fpga', None)
    manifest = getattr(getattr(monitor, 'receiver', None), 'manifest_hash', '')
    started = self.status.get('started_at')
    expected = self._release.expected_manifest if self._release is not None else {}
    return bool(self._release is not None and context
                and context.get('release_id', DEFAULT_RELEASE_ID) == self._release.id
                and self._usb_checked and self._usb_inventory_reliable and len(self._connected_devices) == 1
                and self._connected_devices[0].token == context['token']
                and context['boot'] == self._boot_id == self.status.get('boot_id')
                and type(context['pid']) is int and context['pid'] > 0 and context['pid'] == self.status.get('pid')
                and type(started) in (int, float) and math.isfinite(started) and context['after'] <= started <= time.monotonic()
                and manifest and manifest == self.status.get('manifest_sha256')
                and self.status.get('device_identity') == context['identity']
                and self.status.get('firmware_version') == expected['firmware_version']
                and self.status.get('build_id') == expected['build_id'])

  def current_completion(self):
    # CAN reports a release, not USB serial. It cannot validate a different USB
    # board: require this UI's verified job and unbroken USB binding as well.
    if (self.status.get('phase') != 'complete' or self.status.get('recovery_required')
        or not self.current_receipt() or self.status.get('image_verified') is not True or self.status.get('boot_verified') is not True):
      return False
    monitor = getattr(ui_state, 'defender_fpga', None)
    view = getattr(monitor, 'view', None)
    stamp, after = self.status.get('verified_identity_at'), self.status.get('rebooted_at')
    now = time.monotonic()
    return bool(view is not None and view.enabled and view.state == 'matching' and view.check_state == 'complete'
                and self.status.get('diagnostic_bus') == view.bus
                and type(view.age) in (int, float) and math.isfinite(view.age) and 0 <= view.age < FRESH_SECONDS
                and type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= now - stamp < FRESH_SECONDS
                and type(after) in (int, float) and math.isfinite(after) and after <= stamp
                and parse_identity(self.status.get('observed_identity')) == view.current
                and self._release is not None and version_text(view.current) == self._release.label)

  def received_firmware_state(self):
    """A fresh CAN report is not proof of the current USB board's flash job."""
    monitor = getattr(ui_state, 'defender_fpga', None)
    view = getattr(monitor, 'view', None)
    record = getattr(getattr(monitor, 'policy', None), 'record', None)
    boot = getattr(monitor, 'boot', None)
    menu = bool(view is not None and getattr(view, 'observation_mode', '') == 'menu'
                and getattr(view, 'menu_visible', False) and self._shown and self.is_visible
                and getattr(monitor, 'menu_owner', None) is self
                and getattr(record, 'source', None) == 'menu'
                and ui_state.is_offroad() and selected(self.params) and not self.busy())
    if (view is None or record is None or not isinstance(boot, str) or not boot
        or not getattr(view, 'enabled', False) or not (getattr(view, 'onroad', False) or menu)
        or getattr(view, 'check_state', None) != 'complete' or getattr(view, 'bus', None) != CanBus.CAN2FLEXRAY
        or getattr(view, 'current', None) is None
        or getattr(record, 'identity', None) != getattr(view, 'current', None) or getattr(record, 'boot', None) != boot):
      return None
    age = getattr(view, 'age', None)
    stamp = getattr(record, 'stamp', None)
    since = getattr(view, 'check_started', None) if menu else getattr(monitor, 'check_started', None)
    now = time.monotonic()
    if (not all(type(v) in (int, float) and math.isfinite(v) for v in (age, stamp, since))
        or not 0 <= age < FRESH_SECONDS or not since <= stamp <= now or now-stamp >= FRESH_SECONDS):
      return None
    return ('matching' if self._release is not None and version_text(view.current) == self._release.label else 'different')

  def runtime_timed_out(self):
    view = getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)
    return bool(view is not None and getattr(view, 'enabled', False) and getattr(view, 'onroad', False)
                and getattr(view, 'check_state', None) == 'expired')

  def progress_state(self):
    phase = self.status.get('phase', 'idle')
    progress = read_progress(self.status)
    if (phase in ('failed', 'recovery_required') or (progress is not None and progress['failed'])
        or (self.status.get('recovery_required') and phase not in ACTIVE_PHASES)):
      return 'failed'
    # read_status checks the worker's boot and job lock before publishing an
    # active phase. Its recovery latch protects normal work too; it is not a
    # failed write. A dead/interrupted worker is returned as a terminal failure.
    if phase in ACTIVE_PHASES:
      return 'running'
    if (phase == 'boot_mismatch' and self.current_receipt()) or self.received_firmware_state() == 'different':
      return 'mismatch'
    if phase == 'complete' and self.current_completion():
      return 'complete'
    if self.status.get('local_update_complete') is True and self.current_receipt():
      return 'verified'
    return 'unknown'

  def progress_text(self):
    phase = self.status.get('phase', 'idle')
    if self.progress_state() == 'failed':
      if (self.status.get('reboot_result') == 'passed' and self.status.get('readback_result') == 'passed'
          and self.status.get('local_update_complete') is False):
        return tr('Write verified; finalization failed')
      if self.status.get('reboot_result') == 'failed' and self.status.get('readback_result') == 'passed':
        return tr('Write verified; reboot failed')
      if self.status.get('readback_result') == 'failed' or self.status.get('tool_verify_result') == 'failed':
        return tr('Verification failed')
      if self.status.get('write_result') == 'failed':
        return tr('Firmware write failed')
      if self.status.get('image_verified') is True and self.status.get('failed_phase') == 'rebooting':
        return tr('Write verified; reboot failed')
      evidence = self.status.get('usb_evidence')
      if isinstance(evidence, dict) and evidence.get('reason') in ('missing', 'address_changed', 'identity_changed'):
        return tr('Update connection interrupted')
      return tr('Update failed')
    progress = read_progress(self.status)
    if phase in ACTIVE_PHASES:
      if progress is not None:
        stage = ('Saving update result' if progress['completed_steps'] == progress['total'] else
                 PROGRESS_LABELS[progress['stage']])
        return tr('Overall {percent:.0f}% | {stage}').format(
          percent=math.floor(progress['overall_percent']), stage=tr(stage))
      return tr(STAGES.get(self.status.get('substage'), PHASES.get(phase, 'Checking...')))
    if phase == 'complete' and self.current_completion():
      return tr('Update and running firmware confirmed')
    if self.status.get('image_verified') is True and self.current_receipt():
      if self.child is not None and self.child.poll() != 0:
        return tr('Overall {percent:.0f}% | {stage}').format(percent=99, stage=tr('Saving update result'))
      if phase == 'boot_mismatch':
        return tr('Received firmware differs from the file')
      if phase == 'boot_unconfirmed':
        return tr('FPGA firmware not received')
      return tr({'program': 'Written and verified', 'verify': 'Verification complete',
                 'reboot': 'Restart command sent'}.get(self.status.get('operation'), 'Flash verification passed'))
    reception = self.received_firmware_state()
    if reception is not None:
      return tr('Received firmware matches the file' if reception == 'matching' else 'Received firmware differs from the file')
    if self.runtime_timed_out():
      return tr('FPGA firmware not received')
    if phase != 'idle':
      return tr('Previous update record; running firmware check pending')
    if self.scan is not None:
      return tr('Searching for FPGA USB')
    if self._usb_checked:
      if not self._usb_inventory_reliable:
        return tr('Check USB connection')
      if not self._connected_devices:
        return tr('FPGA USB not connected')
      check = getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)
      if check is not None and getattr(check, 'observation_mode', '') == 'menu':
        if check.check_state == 'checking':
          return tr('Checking running firmware on CAN1')
        if check.check_state == 'expired':
          return tr('USB connected; running firmware check pending')
    return tr('Update ready')

  def progress_stage_text(self):
    if self.status.get('phase') not in ACTIVE_PHASES:
      return ''
    progress = read_progress(self.status)
    stage = self.status.get('substage')
    label = DISPLAY_STAGES.get(stage) if progress is None or TOOL_STEPS.get(stage) == progress['stage'] else None
    if label is None and progress is not None:
      label = STEP_LABELS[progress['stage']]
    if label is None:
      return ''
    prefix = f"{progress['step']}/{progress['total']} | " if progress is not None else ''
    return prefix + tr(label)

  def connection_text(self):
    if self.scan is not None:
      return tr('Searching...')
    if not self._usb_checked:
      return tr('USB not checked')
    if self.usb_message == 'FPGA USB connected.':
      return tr('USB connected')
    if 'not connected' in self.usb_message:
      return tr('USB not connected')
    return tr('Check USB connection')

  def footer_text(self):
    phase = self.status.get('phase')
    if self.progress_state() == 'failed':
      return self.failure_summary() or tr('Retry the update while offroad.')
    if phase in ACTIVE_PHASES:
      return ''  # Normal progress is a single line, without repeating fixed instructions.
    if phase == 'complete' and self.current_completion():
      return ''
    if self.status.get('image_verified') is True and self.current_receipt():
      if self.child is not None and self.child.poll() != 0:
        return ''
      if phase == 'boot_mismatch':
        return tr('Check the received and file versions; retry the update while offroad.')
      if phase == 'boot_unconfirmed':
        return tr(CAN_GUIDANCE)
      if self.received_firmware_state() == 'matching':
        return tr('Running firmware received on CAN1. USB connection and flash verification are separate.')
      return tr(RUNTIME_GUIDANCE) if ui_state.is_offroad() else ''
    reception = self.received_firmware_state()
    if reception is not None:
      return '' if reception == 'matching' else tr('Check the received and file versions.')
    if self.runtime_timed_out():
      return tr(CAN_GUIDANCE)
    if phase != 'idle':
      return tr('USB connection and running firmware verification are separate.')
    if self.scan is not None:
      return ''
    if self._usb_checked and not self._connected_devices:
      return tr('Connect the data cable shown above, then select Start update.')
    check = getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)
    if check is not None and getattr(check, 'observation_mode', '') == 'menu' and check.check_state == 'expired':
      return tr('Offroad power saving can stop CAN1. The running version is checked again at Onroad start.')
    return tr('Select Start update to begin.')

  def failure_summary(self):
    evidence = self.status.get('usb_evidence') or {}
    reason = evidence.get('reason') if isinstance(evidence, dict) else None
    labels = {
      'missing': 'FPGA USB disappeared. Check the cable and power; reconnect and retry.',
      'inventory_error': 'FPGA USB identity could not be read. Check the connection and retry.',
      'address_changed': 'FPGA USB reconnected with a different address. Search and confirm again.',
      'identity_changed': 'The selected FPGA USB device changed. Search and confirm again.',
      'ambiguous': 'More than one FPGA USB device matched. Search and select again.',
    }
    if isinstance(reason, str) and reason in labels:
      return tr(labels[reason])
    error = str(self.status.get('error', ''))
    for obsolete in ('Open help for the recorded result.', 'Open help for the recorded cause.'):
      error = error.replace(obsolete, '')
    for hint in (
      'Switch to Offroad before updating the FPGA.',
      'FPGA helper protocol changed. Restart the update from the beginning.',
      'FPGA helper is not reusable. Restart the update from the beginning.',
      'FPGA helper session failed. Restart the update from the beginning.',
      'Vehicle control and FlexRay capture processes must be stopped',
      'Panda controls must be disabled',
      'Fresh manager evidence is required for FPGA maintenance',
    ):
      if error.startswith(hint):
        return tr(hint)
    if 'Selected FPGA USB disconnected or changed' in error:
      return tr('FPGA USB disappeared or changed. Check the connection and retry.')
    if error:
      # Keep untranslated tool output in the bounded inline summary and original logs.
      return tr('Update failed: {}').format(' '.join(error.split())[:180])
    return ''

  def summary(self):
    return '\n'.join((self.connection_text(), self.progress_text(), self.footer_text()))

  def detail_rows(self):
    view = getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)
    current, target = self.firmware_values()
    origin = 'Last drive observation' if view is not None and getattr(view, 'historical', False) else 'Received firmware'
    age = getattr(view, 'age', None)
    if view is not None and getattr(view, 'current', None) is not None:
      current += ' (' + (tr('{} s ago').format(int(age)) if type(age) in (int, float) and math.isfinite(age) and age >= 0
                        else tr('Previous session')) + ')'
    firmware = tr(origin) + ': ' + current + '\n' + tr('Bundled firmware: {}').format(target)
    usb = self.connection_text()
    if self.device is not None and self._usb_checked and self.usb_message == 'FPGA USB connected.':
      usb += '\n' + device_label(self.device)
    phase = self.status.get('phase', 'idle')
    record = self.stage_label() if phase != 'idle' else tr('No recorded operation')
    reported_at = self.status.get('reported_at')
    if type(reported_at) in (int, float) and math.isfinite(reported_at) and reported_at > 0:
      try:
        record += '\n' + time.strftime('%Y-%m-%d %H:%M:%S %Z', time.localtime(reported_at))
      except (OverflowError, OSError, ValueError):
        pass
    error = str(self.status.get('error') or '')
    if error:
      # Bound work before wrapping; receipts retain the unmodified first/final errors.
      if len(error) > 6144:
        error = error[:3072] + ' ... ' + error[-3072:]
      error = ' '.join(error.split())
      result = error if len(error) <= 240 else error[:115] + ' ... ' + error[-115:]
      reason = self.failure_summary()
      raw_reason = tr('Update failed: {}').format(' '.join(str(self.status.get('error', '')).split())[:180])
      if reason and reason != raw_reason:
        result = reason + '\n' + result
    elif phase == 'idle':
      result = self.footer_text() or self.progress_text()
    else:
      result = self.status_guidance()
    return [(tr('Firmware'), firmware), (tr('USB connection'), usb), (tr('Operation record'), record),
            (tr('Result / cause'), result), (tr('Connection'), tr(
              'USB2 -> USB-C to USB-A adapter -> Micro USB (5-pin) data cable. Keep power and USB connected.'))]

  def usb_details(self):
    if not self._usb_checked:
      return tr('USB not checked')
    if len(self._connected_devices) == 1:
      return device_label(self._connected_devices[0])
    if len(self._connected_devices) > 1:
      return tr('Multiple FPGA USB devices. Select a device when starting the update.')
    return tr(self.usb_message)

  def inline_info_rows(self):
    rows = [(tr('USB connection'), self.usb_details()), (tr('Connection'), tr(
      'USB2 -> USB-C/A adapter -> Micro USB (5-pin) data cable.'))]
    phase = self.status.get('phase', 'idle')
    progress = read_progress(self.status)
    if (phase in ACTIVE_PHASES and progress is not None
        and TOOL_STEPS.get(self.status.get('substage')) == progress['stage']
        and type(self.status.get('percent')) in (int, float) and math.isfinite(self.status['percent'])):
      rows.append((tr('Stage progress'), f"{progress['step_percent']:.1f}%"))
    if phase != 'idle' and phase not in ACTIVE_PHASES and not self.current_receipt():
      # This is explicitly a saved record, never evidence for the current board.
      record = tr(PHASES.get(phase, 'Idle'))
      operation = self.status.get('operation')
      if operation in ('program', 'verify', 'reboot'):
        record = tr({'program': 'Write', 'verify': 'Verify', 'reboot': 'Reboot'}[operation]) + ' - ' + record
      version, build = self.status.get('firmware_version'), self.status.get('build_id')
      if isinstance(version, str) and type(build) is int:
        record += f' - {version[:24]} / build {build}'
      reported = self.status.get('reported_at')
      if type(reported) in (int, float) and math.isfinite(reported) and reported > 0:
        try:
          record = time.strftime('%m-%d %H:%M', time.localtime(reported)) + ' - ' + record
        except (OverflowError, OSError, ValueError):
          pass
      rows.append((tr('Last operation'), record))
    read, expected = self.status.get('readback_bytes'), self.status.get('expected_readback_bytes')
    if (self.status.get('readback_result') == 'passed' and type(read) is int and type(expected) is int
        and read == expected and expected > 0 and not self.status.get('error')):
      rows.append((tr('Full readback' if self.current_receipt() else 'Last readback'), tr('{read:,}/{expected:,} bytes match').format(read=read, expected=expected)))
      counts = [self.status.get(key) for key in ('program_successes', 'readback_successes', 'fpga_boots')]
      if self.current_receipt() and all(type(n) is int and n >= 0 for n in counts):
        rows.append((tr('Operation counts'), tr('Write {write} | Readback {readback} | Reboot {reboot}').format(
          write=counts[0], readback=counts[1], reboot=counts[2])))
    error = dict(self.detail_rows())[tr('Result / cause')] if self.status.get('error') else ''
    if error:
      rows.append((tr('Recorded cause'), error))
    return rows

  def show_details(self):
    # One parent scroller; information no longer opens a modal/page or starts USB work.
    if not self._shown or not self.is_visible:
      return
    self._info_open = not self._info_open
    if self._info_open:
      self.refresh_at = 0.
      self.on_focus()

  def observe_usb(self, present):
    previous = self._connected_devices
    self._connected_devices = tuple(present)
    self._usb_inventory_reliable = not getattr(present, 'errors', ())
    self._usb_checked = True
    # Once continuity is lost, reconnecting the same address/serial is insufficient.
    if self._job_context and (not self._usb_inventory_reliable or len(present) != 1 or present[0].token != self._job_context['token']):
      self._job_context = None
    monitor = getattr(ui_state, 'defender_fpga', None)
    if previous != self._connected_devices and monitor is not None and hasattr(monitor, 'restart_menu_check'):
      monitor.restart_menu_check(self)

  def available(self):
    return selected(self.params) and self.scan is None and not self.busy()

  def can_program(self):
    # The worker validates files on every attempt. A disconnected or unselected
    # device must not disable the button that searches again and explains why.
    return self._release is not None and programming_configured(self._release.id) and self.available()

  def details(self):
    phase = tr(PHASES.get(self.status.get('phase'), 'Idle'))
    stage = self.status.get('substage')
    labels = STAGES
    if stage in labels:
      phase += ': ' + tr(labels[stage])
    percent = self.status.get('percent')
    if isinstance(percent, int | float) and 0 <= percent <= 100:
      phase += f' {percent:.1f}%'
    error = str(self.status.get('error', ''))[:6144]
    for hint in (
      'FPGA USB access denied. Check device permissions, then retry.',
      'FPGA USB interface could not be claimed. Close the process using it, then retry.',
      'FPGA JTAG chain does not match the configured single-device profile',
    ):
      error = error.replace(hint, tr(hint))
    failed = self.status.get('failed_phase')
    if failed in PHASES:
      error = f'{tr("Failed stage")}: {tr(PHASES[failed])}\n{error}'
      failed_stage = self.status.get('failed_substage')
      if failed_stage in labels:
        error = f'{tr(labels[failed_stage])}\n{error}'
    reported_at = self.status.get('reported_at')
    if isinstance(reported_at, int | float) and reported_at > 0:
      error = tr('Recorded at') + ': ' + time.strftime('%Y-%m-%d %H:%M:%S %Z', time.localtime(reported_at)) + '\n' + error
    evidence = self.status.get('usb_evidence')
    if isinstance(evidence, dict):
      error += '\n' + json.dumps(evidence, ensure_ascii=False, sort_keys=True)
    kernel = self.status.get('usb_kernel')
    if isinstance(kernel, dict):
      error += '\n' + json.dumps(kernel, ensure_ascii=False, sort_keys=True)
    previous = tr('Last operation') if self.child is None or self.child.poll() is not None else tr('Current operation')
    guidance = self.status_guidance()
    evidence = self.status.get('maintenance_evidence', {})
    power = ('\n' + tr('Reported voltage: {} mV (informational)').format(evidence['voltage_mV'])
             if isinstance(evidence, dict) and 'voltage_mV' in evidence else '')
    return f'{tr(self.usb_message)}\n{previous}: {phase}\n{guidance}{power}\n{error}'

  def status_guidance(self):
    phase = self.status.get('phase')
    if phase in ('awaiting_onroad', 'complete', 'boot_unconfirmed', 'boot_mismatch'):
      return self.footer_text() or self.progress_text()
    if phase == 'ready':
      return tr('Files and current maintenance conditions passed. Start update rechecks both before writing.')
    if phase in ('preflight', 'waiting_for_usb', 'probing', 'programming', 'verifying', 'rebooting'):
      return tr('Keep the comma Offroad and maintain stable power until verification and reboot finish.')
    if self.status.get('files_verified') and not self.status.get('maintenance_verified'):
      return tr('Bundled files passed verification. Maintenance conditions did not pass; review the actual error before retrying.')
    return tr(readiness(self.params))

  def choose_device(self):
    self.begin_scan()

  def begin_scan(self, operation=None):
    if not self.available():
      return
    self._attempted = True
    self.on_focus()
    self.usb_message = 'Searching for FPGA USB (up to 3 seconds)...'
    self.scan_operation = operation
    if operation == 'program':
      self._hold_requested = True
      self._sync_screen_hold()
    future = self.scan = Future()
    inventory, presence = devices, usb_present

    def search():
      try:
        found = wait_for_devices(inventory)
        future.set_result((found, presence()))
      except Exception as error:
        future.set_exception(error)
    # Enumeration never blocks the UI, and a closing panel never waits for USB.
    threading.Thread(target=search, name='fpga-usb-scan', daemon=True).start()

  def finish_scan(self):
    future, operation = self.scan, self.scan_operation
    self.scan, self.scan_operation = None, None
    if not self.available() or not self.is_visible or not self._shown:
      return
    if operation is not None and not self.offroad_ready():
      return
    try:
      found, present = future.result()
      self.observe_usb(found)
    except Exception:
      cloudlog.exception('Defender FPGA USB search failed')
      self.observe_usb(())
      self.usb_message = 'FPGA USB search failed. Check device access and retry.'
      gui_app.push_widget(alert_dialog(tr(self.usb_message)))
      return
    cloudlog.info('Defender FPGA USB search: operation=%s usb_present=%s readable_devices=%d', operation, present, len(found))
    if not found:
      self.device, self.port = None, None
      self.usb_message = ('FPGA USB detected, but its identity cannot be read. Check permissions and the data cable, then retry.'
                          if present else 'FPGA USB is not connected. Connect the data cable to USB2 and retry.')
      gui_app.push_widget(alert_dialog(tr(self.usb_message)))
      return
    self.usb_message = 'FPGA USB connected.'
    if operation is not None and len(found) == 1:
      self.device = self.last_device = found[0]
      self.port = self.device.port
      self.confirm_selected(operation)
      return
    options = [device_label(d) for d in found]
    def choose(result):
      if result == DialogResult.CONFIRM and self.dialog.selection in options:
        self.device = self.last_device = found[options.index(self.dialog.selection)]
        self.port = self.device.port
        if operation is not None:
          self.confirm_selected(operation)
      elif result == DialogResult.CANCEL:
        self._hold_requested = False
        self._sync_screen_hold()
    # A single board is shown in the following confirmation. Ambiguous
    # inventories always require an explicit selection before confirmation.
    self.dialog = MultiOptionDialog(tr('Select FPGA device'), options, '', callback=choose)
    self.dialog.selection = next((label for device, label in zip(found, options, strict=True) if device.port == self.port), options[0])
    gui_app.push_widget(self.dialog)

  def offroad_ready(self):
    if ui_state.is_offroad():
      return True
    gui_app.push_widget(alert_dialog(tr('Switch to Offroad before updating the FPGA.')))
    return False

  def confirm(self, operation):
    if operation != 'program' or not self._shown or not self.offroad_ready() or not self.can_program():
      return
    self.begin_scan(operation)

  def confirm_selected(self, operation):
    if operation != 'program' or not self._shown or not self.offroad_ready() or not self.can_program() or self.device is None:
      return
    self.refresh_release()
    release = self._release
    if release is None:
      self._hold_requested = False
      self._sync_screen_hold()
      gui_app.push_widget(alert_dialog(tr('Select a supported FPGA firmware file.')))
      return
    def confirmed(result):
      if result == DialogResult.CONFIRM:
        self.start(operation, expected_release_id=release.id)
      else:
        self._hold_requested = False
        self._sync_screen_hold()
    label = release.label
    if self.release_notice():
      label += '\n\n' + self.release_notice()
    dialog = MaintenanceConfirmDialog(device_label(self.device), confirmed, label)
    gui_app.push_widget(dialog)

  def start(self, operation, *, expected_release_id=None):
    self.refresh_release()
    if expected_release_id is not None and (self._release is None or self._release.id != expected_release_id):
      self._hold_requested = False
      self._sync_screen_hold()
      gui_app.push_widget(alert_dialog(tr('Firmware selection changed. Start the update again.')))
      return
    if operation != 'program' or not self._shown or not self.offroad_ready() or not self.available() or not self.can_program():
      return
    if operation != 'preflight' and (self.device is None or self.device not in devices()):
      self.device, self.port = None, None
      self.usb_message = 'FPGA USB changed after confirmation. Retry to search and confirm the device again.'
      gui_app.push_widget(alert_dialog(tr(self.usb_message)))
      return
    try:
      # Refuse an external job too; the worker holds the same inode for its lifetime.
      with lease(STATE_DIR / 'job.lock'):
        pass
      argv = [sys.executable, '-m', 'openpilot.selfdrive.car.landrover.fpga.worker', operation, '--release', self._release.id]
      if self.device is not None:
        argv += ['--port', self.device.port, '--device-token', self.device.token]
      self.job_started = time.monotonic()
      self.child = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
      self._job_context = {'boot': self._boot_id, 'after': self.job_started, 'pid': getattr(self.child, 'pid', None),
                           'token': self.device.token, 'identity': self.device.identity, 'release_id': self._release.id}
      self.status = {'phase': 'preflight'}
      self.on_focus()
    except OSError as error:
      gui_app.push_widget(alert_dialog(str(error)))

  def show_event(self):
    super().show_event()
    self._shown = True
    self.refresh_release()
    gui_app.add_nav_stack_tick(self._sync_screen_hold)
    self._usb_checked = False
    self._connected_devices = ()
    self._usb_inventory_reliable = False
    self._job_context = None
    self.usb_message = 'USB not checked'
    self.refresh_at = 0.
    self._sync_screen_hold()

  def hide_event(self):
    super().hide_event()
    self._shown = False
    monitor = getattr(ui_state, 'defender_fpga', None)
    if monitor is not None and hasattr(monitor, 'set_menu_visible'):
      monitor.set_menu_visible(self, False)
    gui_app.remove_nav_stack_tick(self._sync_screen_hold)
    self._hold_requested = False
    self._screen_hold.update(False)
    self._job_context = None  # USB continuity cannot be observed while this card is hidden.
    self._connected_devices = ()
    self._usb_inventory_reliable = False
    self._usb_checked = False
    # Only discard UI enumeration. The independent update job continues.
    self.scan, self.scan_operation = None, None

  def set_touch_valid_callback(self, callback):
    super().set_touch_valid_callback(callback)
    self._start.set_touch_valid_callback(callback)
    self._file.set_touch_valid_callback(callback)

  def _sync_screen_hold(self):
    live_child = self.child is not None and self.child.poll() is None
    self._screen_hold.update(self._shown and self.is_visible and ui_state.is_offroad()
                             and (self._hold_requested or live_child))
    monitor = getattr(ui_state, 'defender_fpga', None)
    if monitor is not None and hasattr(monitor, 'set_menu_visible'):
      on_screen = self._parent_rect is None or rl.check_collision_recs(self._rect, self._parent_rect)
      monitor.set_menu_visible(self, self._shown and self.is_visible and ui_state.is_offroad()
                               and on_screen and selected(self.params) and not self.busy())

  def _update_state(self):
    super()._update_state()
    self._sync_screen_hold()
    if not self._shown or not self.is_visible:
      return
    if self.scan is not None and self.scan.done():
      self.finish_scan()
    if time.monotonic() < self.refresh_at:
      return
    self.refresh_at = time.monotonic() + .5
    self.refresh_release()
    status = read_status()
    if self.child is not None and status.get('updated_at', 0.) < self.job_started:
      if self.child.poll() is None:
        status = {'phase': 'preflight'}
      elif self.child.poll() != 0:
        status = {'phase': 'recovery_required' if blocked() else 'failed',
                  'error': tr('FPGA worker could not start. Check the installed dependencies and device support.')}
    if (self.child is not None and self.child.poll() not in (None, 0)
        and status.get('phase') not in ('failed', 'recovery_required')):
      status = status | {'phase': 'recovery_required' if blocked() else 'failed', 'local_update_complete': False,
                         'error': tr('FPGA update worker exited unsuccessfully. Retry while offroad.')}
    self.status = status
    # No USB polling at settings construction, while hidden or offscreen.
    on_screen = self._parent_rect is None or rl.check_collision_recs(self._rect, self._parent_rect)
    if not on_screen:
      return
    present = devices()
    self.observe_usb(present)
    if self.scan is not None:
      self.usb_message = 'Searching for FPGA USB (up to 3 seconds)...'
    elif present:
      self.usb_message = 'FPGA USB connected.'
    elif usb_present():
      self.usb_message = 'FPGA USB detected, but its identity cannot be read. Check permissions and the data cable, then retry.'
    else:
      self.usb_message = 'FPGA USB is not connected. Connect the data cable to USB2 and retry.'
    if self.device is not None and self.device not in present:
      self.last_device, self.device, self.port = self.device, None, None

  def version_lines(self, width):
    font = gui_app.font(FontWeight.NORMAL)
    current, _ = self.firmware_values()
    return wrap_text(font, tr('Last received: {}').format(current), 44, max(1, int(width)))

  def progress_color(self):
    state = self.progress_state()
    if state in ('failed', 'mismatch'):
      return rl.Color(170, 45, 35, 255)
    if state == 'complete':
      return rl.Color(25, 125, 65, 255)
    if state == 'verified':
      return rl.Color(155, 100, 15, 255)  # Local verification is not onroad runtime confirmation.
    return rl.Color(25, 105, 180, 255)

  def progress_background(self):
    return rl.Color(70, 30, 30, 255) if self.progress_state() in ('failed', 'mismatch') else rl.Color(50, 55, 65, 255)

  def content_layout(self, rect):
    x, y, width = rect.x + 24, rect.y + 24, rect.width - 48
    font = gui_app.font(FontWeight.NORMAL)
    lines = self.version_lines(max(1, width))
    versions = rl.Rectangle(x, y + 88, width, 56 * len(lines))
    result = {'versions': versions, 'version_lines': lines}
    result['file'] = rl.Rectangle(x, versions.y + versions.height + 8, width, 68)
    bottom = result['file'].y + result['file'].height + 20
    connection = tr('USB2 -> USB-C/A adapter -> Micro USB (5-pin) data cable -> FPGA board.')
    help_lines = list(wrap_text(font, connection, 44, max(1, int(width))))
    help_lines += wrap_text(font, tr('Use a data cable; keep power and USB connected.'), 44, max(1, int(width)))
    if self.release_notice():
      help_lines += wrap_text(font, self.release_notice(), 44, max(1, int(width)))
    result['connection_lines'] = help_lines
    result['connection'] = rl.Rectangle(x, bottom, width, 52 * len(help_lines))
    bottom += result['connection'].height + 16
    usb = wrap_text(font, self.usb_details(), 40, max(1, int(width - 40)))
    if self.scan is not None or (self._usb_checked and self._usb_inventory_reliable and not self._connected_devices):
      usb = []  # The main state already explains searching or a missing USB connection.
    result['usb_lines'] = usb[:2]
    if len(usb) > 2:
      last = result['usb_lines'][-1]
      while last and measure_text_cached(font, last + ' ...', 40).x > width - 40:
        last = last[:-1]
      result['usb_lines'][-1] = last + ' ...'
    main = self.progress_text()
    main_size = 64
    while main_size > 44 and measure_text_cached(font, main, main_size).x > width - 40:
      main_size -= 2
    result['progress_lines'] = wrap_text(font, main, main_size, max(1, int(width - 40)))
    result['progress_size'] = main_size
    result['stage_text'] = ''  # Stage and overall percentage share the single main message.
    caption = self.footer_text()
    result['caption'] = caption
    result['caption_lines'] = wrap_text(font, caption, 42, max(1, int(width - 40))) if caption else []
    bar_y = bottom
    result['usb'] = rl.Rectangle(x + 20, bottom + 12, width - 40, 48 * len(result['usb_lines']))
    bottom = result['usb'].y + result['usb'].height + 8
    result['progress'] = rl.Rectangle(x + 20, bottom, width - 40, 76 * len(result['progress_lines']))
    bottom += result['progress'].height
    result['stage'] = rl.Rectangle(x + 20, bottom, width - 40, 60 if result['stage_text'] else 0)
    bottom += result['stage'].height
    result['caption_rect'] = rl.Rectangle(x + 20, bottom, width - 40, 52 * len(result['caption_lines']))
    bottom += result['caption_rect'].height + 16
    result['bar'] = rl.Rectangle(x, bar_y, width, bottom - bar_y)
    result['height'] = bottom + 20 - rect.y
    return result

  def set_parent_rect(self, rect):
    super().set_parent_rect(rect)
    self._rect.width = rect.width
    self._rect.height = self.content_layout(self._rect)['height']
    self._start.set_parent_rect(rect)

  def _render(self, rect):
    if self._parent_rect is not None and not rl.check_collision_recs(rect, self._parent_rect):
      return
    layout = self.content_layout(rect)
    self._rect.height = layout['height']
    x, width = rect.x + 24, rect.width - 48
    gui_label(rl.Rectangle(x, rect.y + 24, width - 400, 72), tr('FPGA Update'), 52, font_weight=FontWeight.BOLD)
    self._start.render(rl.Rectangle(x + width - 376, rect.y + 24, 376, 72))
    versions = layout['versions']
    for i, line in enumerate(layout['version_lines']):
      gui_label(rl.Rectangle(versions.x, versions.y + i * 56, versions.width, 56), line, 44)
    self._file.render(layout['file'])
    for i, line in enumerate(layout['connection_lines']):
      gui_label(rl.Rectangle(x, layout['connection'].y + i * 52, width, 52), line, 44)
    bar = layout['bar']
    rl.draw_rectangle_rounded(bar, .12, 8, self.progress_background())
    value = self.progress_value()
    if value is not None and value > 0:
      rl.draw_rectangle_rec(rl.Rectangle(bar.x + 3, bar.y + 3, (bar.width - 6) * value / 100, bar.height - 6),
                            self.progress_color())
    for i, line in enumerate(layout['usb_lines']):
      gui_label(rl.Rectangle(layout['usb'].x, layout['usb'].y + i * 48, layout['usb'].width, 48), line, 40)
    for i, line in enumerate(layout['progress_lines']):
      title = rl.Rectangle(layout['progress'].x, layout['progress'].y + i * 76, layout['progress'].width, 76)
      gui_label(rl.Rectangle(title.x + 2, title.y + 2, title.width, title.height), line, layout['progress_size'],
                color=rl.BLACK, font_weight=FontWeight.BOLD, alignment=TextAlignment.CENTER)
      gui_label(title, line, layout['progress_size'], font_weight=FontWeight.BOLD, alignment=TextAlignment.CENTER)
    if layout['stage_text']:
      gui_label(layout['stage'], layout['stage_text'], 48, alignment=TextAlignment.CENTER)
    for i, line in enumerate(layout['caption_lines']):
      gui_label(rl.Rectangle(layout['caption_rect'].x, layout['caption_rect'].y + i * 52, layout['caption_rect'].width, 52),
                line, 42, alignment=TextAlignment.CENTER)
