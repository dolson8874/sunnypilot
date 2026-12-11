"""C3 Defender maintenance UI. Hardware work runs in a separate process."""
import subprocess
import sys
import threading
import time
from concurrent.futures import Future

import pyray as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR, blocked, lease, read_status
from openpilot.selfdrive.car.landrover.fpga.programmer import devices, usb_present, wait_for_devices
from openpilot.selfdrive.car.landrover.fpga.worker import defender_selected, readiness, programming_configured
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.landrover.fpga_notice import firmware_details
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog, alert_dialog
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP, button_item_sp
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
    self._firmware = InstructionItem(lambda: tr('FPGA firmware identity'),
                                     lambda: firmware_details(getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)))
    self._status = InstructionItem(lambda: tr('FPGA Firmware Update'), self.details)
    self._connection = InstructionItem(
      lambda: tr('Cable connection'), lambda: tr(
        'Connect the FPGA board with a Micro USB (5-pin) data cable to the comma USB2 port using a USB-C to USB-A adapter. '
        + 'A charge-only cable cannot program the FPGA.'),
    )
    self.items = [self._firmware,
      self._connection, self._status,
      button_item_sp(lambda: tr('Start FPGA update'), lambda: tr('Start'), callback=lambda: self.confirm('program'), enabled=self.can_program),
      button_item_sp(lambda: tr('FPGA recovery tools'), lambda: tr('Open'), callback=self.recovery_tools, enabled=self.can_program),
      button_item_sp(lambda: tr('Back'), lambda: tr('Back'), callback=gui_app.pop_widget),
    ]
    self.scroller = Scroller(self.items, line_separator=True, spacing=0)

  def available(self):
    return selected(self.params) and ui_state.is_offroad() and self.scan is None and (self.child is None or self.child.poll() is not None)

  def can_program(self):
    # The worker validates files on every attempt. A disconnected or unselected
    # device must not disable the button that searches again and explains why.
    return programming_configured() and self.available()

  def details(self):
    phase = tr(PHASES.get(self.status.get('phase'), 'Idle'))
    stage = self.status.get('substage')
    labels = {'erasing': 'Erasing flash', 'writing': 'Writing flash', 'tool_verify': 'Programmer verify', 'readback': 'Reading flash',
              'files': 'Checking bundled files', 'maintenance': 'Checking maintenance conditions'}
    if stage in labels:
      phase += ': ' + tr(labels[stage])
    percent = self.status.get('percent')
    if isinstance(percent, int | float) and 0 <= percent <= 100:
      phase += f' {percent:.1f}%'
    elapsed = self.status.get('elapsed', 0.)
    if self.child is not None and self.child.poll() is None and self.status.get('started_at') is not None:
      elapsed = max(0., time.monotonic() - self.status['started_at'])
    error = str(self.status.get('error', ''))[:1000]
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
    previous = tr('Last operation') if self.child is None or self.child.poll() is not None else tr('Current operation')
    guidance = self.status_guidance()
    evidence = self.status.get('maintenance_evidence', {})
    power = ('\n' + tr('Reported voltage: {} mV (informational)').format(evidence['voltage_mV'])
             if isinstance(evidence, dict) and 'voltage_mV' in evidence else '')
    return f'{tr(self.usb_message)}\n{previous}: {phase}\n{tr("Elapsed")}: {elapsed:.0f} s\n{guidance}{power}\n{error}'

  def status_guidance(self):
    phase = self.status.get('phase')
    if phase == 'awaiting_onroad':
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
    text = tr('Selected USB device: {}').format(self.device.port) + '\n\n' + tr(
              'FPGA maintenance interrupts normal operation. Keep the vehicle in Park and manual Offroad with stable power. ' +
              'The FPGA will reboot after verification. An interrupted write may require JTAG reprogramming from the beginning. Continue?')
    def confirmed(result):
      if result == DialogResult.CONFIRM:
        self.start(operation)
    gui_app.push_widget(ConfirmDialog(text, tr('Continue'), rich=True, callback=confirmed))

  def start(self, operation):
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
      self.job_started = time.monotonic()
      self.child = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
      self.status = {'phase': 'preflight'}
    except OSError as error:
      gui_app.push_widget(alert_dialog(str(error)))

  def show_event(self):
    super().show_event()
    self.scroller.show_event()
    self._firmware.show_description(True)
    self._connection.show_description(True)
    self._status.show_description(True)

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
    self.scroller.render(rect)
