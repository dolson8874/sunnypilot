"""C3 Defender maintenance UI. Hardware work runs in a separate process."""
import subprocess
import sys
import threading
import time
import json
from html import escape
from concurrent.futures import Future

import pyray as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.landrover.fpga.maintenance import ACTIVE_PHASES, STATE_DIR, blocked, lease, read_status
from openpilot.selfdrive.car.landrover.fpga.programmer import devices, usb_present, wait_for_devices
from openpilot.selfdrive.car.landrover.fpga.worker import EXPECTED_RELEASE, defender_selected, readiness, programming_configured
from openpilot.selfdrive.car.landrover.fpga.vehicle import MAINTENANCE_MODES
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.landrover.fpga_notice import firmware_details, version_text
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog, alert_dialog
from openpilot.system.ui.widgets.button import Button, ButtonStyle
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP, dual_button_item_sp
from openpilot.system.ui.widgets.html_render import HtmlRenderer, ElementType


class InstructionItem(ListItemSP):
  def __init__(self, title, description):
    super().__init__(title=title, description=description, description_visible=True)
    # Keep individual status lines readable without changing shared widgets.
    self._html_renderer = HtmlRenderer(text=self.description.replace('\n', '<br>'), text_size={ElementType.P: 48},
                                       text_color=rl.Color(210, 210, 210, 255))
    self.set_enabled(False)

  def _parse_description(self, new_desc):
    super()._parse_description(new_desc.replace('\n', '<br>'))
    self._prev_description = new_desc


class StateCard(Widget):
  """Brand-local compact status; no shared list row/title overhead."""
  def __init__(self, text):
    super().__init__()
    self.text = text
    self.previous = None
    self._html_renderer = HtmlRenderer(text='', text_size={ElementType.P: 52},
                                       text_color=rl.Color(235, 235, 235, 255))

  @property
  def description(self):
    return self.text()

  def _update_state(self):
    super()._update_state()
    text = self.description
    if text != self.previous:
      self._html_renderer.parse_html_content(escape(text).replace('\n', '<br>'))
      self.previous = text
      self._resize()

  def _resize(self):
    self._rect.height = self._html_renderer.get_total_height(max(1, int(self._rect.width - 32))) + 16

  def set_parent_rect(self, rect):
    super().set_parent_rect(rect)
    self._rect.width = rect.width
    self._update_state()
    self._resize()

  def _render(self, rect):
    self._html_renderer.render(rl.Rectangle(rect.x + 16, rect.y + 8, rect.width - 32, rect.height - 16))


class MaintenanceConfirmDialog(ConfirmDialog):
  """Connection choice stays inside the existing start confirmation."""
  def __init__(self, port, callback):
    super().__init__('', tr('Continue'), rich=True, callback=callback)
    self.port, self.mode = port, 'vehicle'
    self.mode_buttons = [Button(lambda: tr('Vehicle connected'), lambda: self.choose('vehicle'), font_size=48),
                         Button(lambda: tr('USB only'), lambda: self.choose('usb'), font_size=48)]
    self.choose('vehicle')

  def choose(self, mode):
    if mode not in MAINTENANCE_MODES:
      return
    self.mode = mode
    text = tr('Selected USB device: {}').format(self.port) + '\n\n'
    if mode == 'usb':
      text += tr('USB only: confirm that all vehicle-side CAN and FlexRay cables are disconnected from the FPGA board. '
                 'The comma must already be Offroad. Starting keeps Offroad selected and checks that control and logging are stopped. '
                 'Park and wheel CAN are not required. Keep stable power through verification and reboot.')
    else:
      text += tr('FPGA maintenance interrupts normal operation. Keep the vehicle in Park and manual Offroad with stable power. '
                 'The FPGA will reboot after verification. An interrupted write may require JTAG reprogramming from the beginning. Continue?')
    self.set_text(escape(text).replace('\n', '<br>'))
    self._scroller.show_event()

  def _render(self, rect):
    box = rl.Rectangle(rect.x + 70, rect.y + 50, rect.width - 140, rect.height - 100)
    rl.draw_rectangle_rounded(box, .03, 10, rl.Color(27, 27, 27, 255))
    gui_label(rl.Rectangle(box.x + 30, box.y + 20, box.width - 60, 70), tr('FPGA Firmware Update'), font_size=52)
    width = (box.width - 90) / 2
    for i, (mode, button) in enumerate(zip(MAINTENANCE_MODES, self.mode_buttons, strict=True)):
      button.set_button_style(ButtonStyle.PRIMARY if mode == self.mode else ButtonStyle.NORMAL)
      button.render(rl.Rectangle(box.x + 30 + i * (width + 30), box.y + 110, width, 110))
    body = rl.Rectangle(box.x + 30, box.y + 244, box.width - 60, box.height - 430)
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


PHASES = {
  'idle': 'Idle', 'preflight': 'Preflight', 'ready': 'Ready', 'waiting_for_usb': 'Waiting for USB',
  'probing': 'Checking FPGA', 'programming': 'Programming', 'verifying': 'Verifying',
  'verified_reboot_required': 'Verified; reboot required', 'rebooting': 'Rebooting FPGA',
  'checking_boot': 'Checking boot response', 'complete': 'Complete', 'failed': 'Failed', 'recovery_required': 'Recovery required',
  'awaiting_onroad': 'Verified; switch to onroad for confirmation',
  'boot_unconfirmed': 'Firmware reception not confirmed', 'boot_mismatch': 'Firmware identity mismatch',
}


def selected(params):
  try:
    return defender_selected(params)
  except Exception:
    return False


class FpgaUpdatePanel(Widget):
  def __init__(self, params):
    super().__init__()
    self.params = params
    self.port = None
    self.device = None
    self.last_device = None
    self.scan = None
    self.scan_operation = None
    self.usb_message = 'FPGA USB is not connected. Connect the data cable to USB2 and retry.'
    self.child = None
    self.refresh_at = 0.
    self.job_started = 0.
    self.status = read_status()
    self.dialog = None
    self._firmware = StateCard(self.firmware_summary)
    self._status = StateCard(self.summary)
    self._connection = InstructionItem(
      lambda: tr('Cable connection'), lambda: tr(
        'Connect the FPGA board with a Micro USB (5-pin) data cable to the comma USB2 port using a USB-C to USB-A adapter. '
        + 'A charge-only cable cannot program the FPGA.'),
    )
    self._start = Button(lambda: tr('Start FPGA update'), lambda: self.confirm('program'),
                         font_size=52, button_style=ButtonStyle.PRIMARY)
    self._start.set_rect(rl.Rectangle(0, 0, 0, 132))
    self._start.set_enabled(self.can_program)
    self._back = Button(lambda: tr('Back'), gui_app.pop_widget, font_size=44)
    self.items = [self._firmware, self._status,
      dual_button_item_sp(lambda: tr('Details and connection help'), lambda: tr('FPGA recovery tools'),
                          self.show_details, self.recovery_tools),
    ]
    self.scroller = Scroller(self.items, line_separator=False, spacing=16)

  def firmware_summary(self):
    view = getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)
    current = version_text(view.current) if view is not None and view.enabled else tr('Unknown')
    target = (version_text(view.target) if view is not None and view.enabled else
              f'{EXPECTED_RELEASE["firmware_version"]} / build {EXPECTED_RELEASE["build_id"]}')
    return tr('Last observed: {}').format(current) + '\n' + tr('Bundled firmware: {}').format(target)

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
    for hint in (
      'Select manual Offroad mode before FPGA maintenance',
      'The comma device must be Offroad before FPGA maintenance',
      'Vehicle CAN traffic detected. Use vehicle-connected maintenance.',
      'Fresh Park and stationary wheel signals are required',
      'Vehicle control and FlexRay capture processes must be stopped',
      'Panda controls must be disabled',
      'Fresh manager evidence is required for FPGA maintenance',
      'Fresh Panda evidence is required for FPGA maintenance',
      'Fresh gear evidence is required for FPGA maintenance',
      'Fresh wheels evidence is required for FPGA maintenance',
    ):
      if error.startswith(hint):
        return tr(hint)
    if 'Selected FPGA USB disconnected or changed' in error:
      return tr('FPGA USB disappeared or changed. Check the connection and retry.')
    if error:
      # Keep untranslated tool output and progress bars in the detail dialog.
      return tr('The update failed. Open details for the recorded cause.')
    return ''

  def summary(self):
    phase = tr(PHASES.get(self.status.get('phase'), 'Idle'))
    if self.status.get('phase') == 'recovery_required':
      verified = self.status.get('image_verified') is True
      phase += ' - ' + tr('Verified; reboot required' if verified else 'Flash unverified')
    stage = self.status.get('substage')
    if stage in STAGES:
      phase += ': ' + tr(STAGES[stage])
    percent = self.status.get('percent')
    if isinstance(percent, int | float) and 0 <= percent <= 100:
      phase += f' {percent:.1f}%'
    if self.status.get('phase') != 'idle':
      label = 'Current operation' if self.status.get('phase') in ACTIVE_PHASES else 'Last operation'
      phase = tr(label) + ': ' + phase
    elapsed = self.status.get('elapsed', 0.)
    if self.child is not None and self.child.poll() is None and self.status.get('started_at') is not None:
      elapsed = max(0., time.monotonic() - self.status['started_at'])
    lines = [tr(self.usb_message), f'{phase} | {tr("Elapsed")}: {elapsed:.0f} s']
    failed = self.status.get('failed_substage') or self.status.get('failed_phase')
    if failed in STAGES or failed in PHASES:
      lines.append(tr('Failed stage') + ': ' + tr(STAGES.get(failed, PHASES.get(failed))))
    reason = self.failure_summary()
    if reason:
      lines.append(reason)
    if self.status.get('phase') in ('awaiting_onroad', 'boot_unconfirmed', 'boot_mismatch', 'complete'):
      lines.append(self.status_guidance())
    elif self.status.get('phase') != 'recovery_required':
      mode = self.status.get('maintenance_mode')
      lines.append(tr('Keep vehicle cables disconnected / Maintain power') if mode == 'usb' else
                   tr('Park / Manual Offroad / Maintain power') if mode == 'vehicle' else tr('Offroad / Maintain power'))
    return '\n'.join(lines)

  def show_details(self):
    view = getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)
    text = firmware_details(view) + '\n\n' + self.details() + '\n\n' + self._connection.description
    gui_app.push_widget(ConfirmDialog(escape(text).replace('\n', '<br>'), tr('OK'), cancel_text='', rich=True))

  def available(self):
    return selected(self.params) and ui_state.is_offroad() and self.scan is None and (self.child is None or self.child.poll() is not None)

  def can_program(self):
    # The worker validates files on every attempt. A disconnected or unselected
    # device must not disable the button that searches again and explains why.
    return programming_configured() and self.available()

  def details(self):
    phase = tr(PHASES.get(self.status.get('phase'), 'Idle'))
    stage = self.status.get('substage')
    labels = STAGES
    if stage in labels:
      phase += ': ' + tr(labels[stage])
    percent = self.status.get('percent')
    if isinstance(percent, int | float) and 0 <= percent <= 100:
      phase += f' {percent:.1f}%'
    elapsed = self.status.get('elapsed', 0.)
    if self.child is not None and self.child.poll() is None and self.status.get('started_at') is not None:
      elapsed = max(0., time.monotonic() - self.status['started_at'])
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
    return f'{tr(self.usb_message)}\n{previous}: {phase}\n{tr("Elapsed")}: {elapsed:.0f} s\n{guidance}{power}\n{error}'

  def status_guidance(self):
    phase = self.status.get('phase')
    if phase == 'awaiting_onroad':
      if self.status.get('maintenance_mode') == 'usb':
        return tr('USB write, verification and reboot finished. Reconnect to the vehicle, then exit Offroad to confirm firmware reception.')
      return tr('Firmware write/verification and reboot finished. Switch to onroad to confirm firmware reception.')
    if phase == 'complete':
      return tr('FPGA firmware identity confirmed onroad.')
    if phase == 'boot_unconfirmed':
      return tr('No fresh FPGA identity received. Check the board/CAN connection; retry confirmation on the next onroad transition.')
    if phase == 'boot_mismatch':
      return tr('FPGA firmware identity does not match the verified release. Check the board and retry from the Land Rover menu while offroad.')
    if phase == 'ready':
      return tr('Files and current maintenance conditions passed. Start update rechecks both before writing.')
    if phase in ('preflight', 'waiting_for_usb', 'probing', 'programming', 'verifying', 'rebooting'):
      if self.status.get('maintenance_mode') == 'usb':
        return tr('Keep vehicle cables disconnected and maintain stable power until verification and reboot finish.')
      return tr('Keep the vehicle in Park and maintain stable power until verification and reboot finish.')
    if self.status.get('files_verified') and not self.status.get('maintenance_verified'):
      return tr('Bundled files passed verification. Maintenance conditions did not pass; review the actual error before retrying.')
    return tr(readiness(self.params))

  def recovery_tools(self):
    if not self.can_program():
      return
    options = {tr('Verify and boot (no writing)'): 'verify'}
    if self.status.get('image_verified') is True and blocked():
      options[tr('Reboot FPGA')] = 'reboot'
    def choose(result):
      if result == DialogResult.CONFIRM and self.dialog.selection in options:
        self.confirm(options[self.dialog.selection])
    self.dialog = MultiOptionDialog(tr('FPGA recovery tools'), list(options), '', callback=choose)
    self.dialog.selection = next(iter(options))
    gui_app.push_widget(self.dialog)

  def choose_device(self):
    self.begin_scan()

  def begin_scan(self, operation=None):
    if not self.available():
      return
    self.usb_message = 'Searching for FPGA USB (up to 3 seconds)...'
    self.scan_operation = operation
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
    if not self.available() or not self.is_visible:
      return
    try:
      found, present = future.result()
    except Exception:
      cloudlog.exception('Defender FPGA USB search failed')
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
    options = [d.port for d in found]
    def choose(result):
      if result == DialogResult.CONFIRM and self.dialog.selection in options:
        self.port = self.dialog.selection
        self.device = self.last_device = found[options.index(self.port)]
        if operation is not None:
          self.confirm_selected(operation)
    # A single board is shown in the following confirmation. Ambiguous
    # inventories always require an explicit selection before confirmation.
    self.dialog = MultiOptionDialog(tr('Select FPGA device'), options, '', callback=choose)
    self.dialog.selection = self.port if self.port in options else options[0]
    gui_app.push_widget(self.dialog)

  def confirm(self, operation):
    if not self.can_program():
      return
    self.begin_scan(operation)

  def confirm_selected(self, operation):
    if not self.can_program() or self.device is None:
      return
    def confirmed(result):
      if result == DialogResult.CONFIRM:
        self.start(operation, dialog.mode)
    dialog = MaintenanceConfirmDialog(self.device.port, confirmed)
    gui_app.push_widget(dialog)

  def start(self, operation, mode='vehicle'):
    if mode not in MAINTENANCE_MODES:
      return
    if not self.available() or (operation != 'preflight' and not self.can_program()):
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
      argv = [sys.executable, '-m', 'openpilot.selfdrive.car.landrover.fpga.worker', operation]
      if self.device is not None:
        argv += ['--port', self.device.port, '--device-token', self.device.token]
      if mode == 'usb':
        argv += ['--maintenance-mode', 'usb', '--vehicle-disconnected']
      self.job_started = time.monotonic()
      self.child = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
      self.status = {'phase': 'preflight', 'maintenance_mode': mode}
    except OSError as error:
      gui_app.push_widget(alert_dialog(str(error)))

  def show_event(self):
    super().show_event()
    self.scroller.show_event()

  def hide_event(self):
    super().hide_event()
    # A late enumeration result must not open a dialog after leaving the panel.
    self.scan, self.scan_operation = None, None

  def _update_state(self):
    super()._update_state()
    if self.scan is not None and self.scan.done():
      self.finish_scan()
    if time.monotonic() >= self.refresh_at:
      self.refresh_at = time.monotonic() + .5
      present = devices()
      if self.scan is not None:
        self.usb_message = 'Searching for FPGA USB (up to 3 seconds)...'
      elif present:
        self.usb_message = 'FPGA USB connected.'
      elif usb_present():
        self.usb_message = 'FPGA USB detected, but its identity cannot be read. Check permissions and the data cable, then retry.'
      else:
        self.usb_message = 'FPGA USB is not connected. Connect the data cable to USB2 and retry.'
      if self.device is None or self.device not in present:
        if self.device is not None:
          self.last_device = self.device
        self.port = None
        self.device = None
      self.status = read_status()
      if self.child is not None and self.child.poll() not in (None, 0) and self.status.get('updated_at', 0.) < self.job_started:
        self.status = {
          'phase': 'recovery_required' if blocked() else 'failed',
          'error': tr('FPGA worker could not start. Check the installed dependencies and device support.'),
        }

  def _render(self, rect):
    self._back.render(rl.Rectangle(rect.x, rect.y, 190, 80))
    gui_label(rl.Rectangle(rect.x + 218, rect.y, rect.width - 218, 80), tr('FPGA Firmware Update'), font_size=52)
    self.scroller.render(rl.Rectangle(rect.x, rect.y + 96, rect.width, max(1, rect.height - 244)))
    # Keep the single primary action reachable even when failure details wrap.
    self._start.render(rl.Rectangle(rect.x, rect.y + rect.height - 132, rect.width, 132))
