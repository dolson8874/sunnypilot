"""C3 Defender maintenance UI. Hardware work runs in a separate process."""
import subprocess
import sys
import time

from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR, blocked, lease, read_status
from openpilot.selfdrive.car.landrover.fpga.programmer import devices, usb_present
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


PHASES = {
  'idle': 'Idle', 'preflight': 'Preflight', 'ready': 'Ready', 'waiting_for_usb': 'Waiting for USB',
  'probing': 'Checking FPGA', 'programming': 'Programming', 'verifying': 'Verifying',
  'verified_reboot_required': 'Verified; reboot required', 'rebooting': 'Rebooting FPGA',
  'checking_boot': 'Checking boot response', 'complete': 'Complete', 'failed': 'Failed', 'recovery_required': 'Recovery required',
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
    self.usb_message = 'FPGA USB is not connected. Connect the data cable to USB2 and retry.'
    self.child = None
    self.refresh_at = 0.
    self.job_started = 0.
    self.status = read_status()
    self.dialog = None
    self._firmware = ListItemSP(title=lambda: tr('FPGA firmware identity'),
                                description=lambda: firmware_details(getattr(getattr(ui_state, 'defender_fpga', None), 'view', None)),
                                description_visible=True)
    self._firmware.set_enabled(False)
    self._status = ListItemSP(title=lambda: tr('FPGA Firmware Update'), description=self.details, description_visible=True)
    self._status.set_enabled(False)
    self._connection = ListItemSP(
      title=lambda: tr('Cable connection'), description=lambda: tr(
        'Connect the FPGA board with a Micro USB (5-pin) data cable to the comma USB2 port using a USB-C to USB-A adapter. '
        + 'A charge-only cable cannot program the FPGA.'), description_visible=True,
    )
    self._connection.set_enabled(False)
    self.items = [self._firmware,
      button_item_sp(lambda: tr('FPGA identity CAN bus'), self._bus_label, callback=self.choose_bus, enabled=self.available,
                     description=lambda: tr('Select the physical CAN bus. The Defender board was observed on CAN1. Disabled stops version notices.')),
      self._connection, self._status,
      button_item_sp(lambda: tr('Select FPGA device'), lambda: self.port or tr('Select'), callback=self.choose_device),
      button_item_sp(lambda: tr('Local preflight'), lambda: tr('Check'), callback=lambda: self.start('preflight'), enabled=self.available),
      button_item_sp(lambda: tr('Program, verify and boot'), lambda: tr('Start'), callback=lambda: self.confirm('program'), enabled=self.can_program),
      button_item_sp(lambda: tr('Verify and boot (no writing)'), lambda: tr('Start'), callback=lambda: self.confirm('verify'), enabled=self.can_program),
      button_item_sp(lambda: tr('Reboot FPGA'), lambda: tr('Reboot'), callback=lambda: self.confirm('reboot'),
                     enabled=lambda: self.can_program() and self.status.get('phase') in ('verified_reboot_required', 'recovery_required', 'failed')
                                    and self.status.get('image_verified') is True),
      button_item_sp(lambda: tr('Back'), lambda: tr('Back'), callback=gui_app.pop_widget),
    ]
    self.scroller = Scroller(self.items, line_separator=True, spacing=0)

  def available(self):
    return selected(self.params) and ui_state.is_offroad() and (self.child is None or self.child.poll() is not None)

  def can_program(self):
    phases = ('ready', 'verified_reboot_required', 'recovery_required', 'failed', 'complete')
    return programming_configured() and self.available() and self.device is not None and self.port == self.device.port and self.status.get('phase') in phases

  def details(self):
    phase = tr(PHASES.get(self.status.get('phase'), 'Idle'))
    stage = self.status.get('substage')
    labels = {'erasing': 'Erasing flash', 'writing': 'Writing flash', 'tool_verify': 'Programmer verify', 'readback': 'Reading flash'}
    if stage in labels:
      phase += ': ' + tr(labels[stage])
    percent = self.status.get('percent')
    if isinstance(percent, int | float) and 0 <= percent <= 100:
      phase += f' {percent:.1f}%'
    elapsed = self.status.get('elapsed', 0.)
    if self.child is not None and self.child.poll() is None and self.status.get('started_at') is not None:
      elapsed = max(0., time.monotonic() - self.status['started_at'])
    error = str(self.status.get('error', ''))[:1000]
    failed = self.status.get('failed_phase')
    if failed in PHASES:
      error = f'{tr("Failed stage")}: {tr(PHASES[failed])}\n{error}'
    return f'{tr(self.usb_message)}\n{phase}\n{tr("Elapsed")}: {elapsed:.0f} s\n{tr(readiness(self.params))}\n{error}'

  def _bus_label(self):
    bus = self.params.get('FlexrayDiagnosticBus', return_default=True)
    return f'CAN{bus}' if type(bus) is int and bus in range(4) else tr('Disabled')

  def choose_bus(self):
    if not self.available():
      return
    choices = [tr('Disabled')] + [f'CAN{bus}' for bus in range(4)]
    bus = self.params.get('FlexrayDiagnosticBus', return_default=True)
    current = choices[bus+1] if type(bus) is int and bus in range(4) else choices[0]
    def choose(result):
      if result == DialogResult.CONFIRM and self.available() and self.dialog.selection in choices:
        self.params.put('FlexrayDiagnosticBus', choices.index(self.dialog.selection)-1, block=True)
        monitor = getattr(ui_state, 'defender_fpga', None)
        if monitor is not None:
          monitor.update(not ui_state.is_offroad(), force=True)
    self.dialog = MultiOptionDialog(tr('FPGA identity CAN bus'), choices, current, callback=choose)
    gui_app.push_widget(self.dialog)

  def choose_device(self):
    found = devices()
    if not found:
      message = ('FPGA USB detected, but its identity cannot be read. Check permissions and the data cable, then retry.'
                 if usb_present() else 'No FPGA USB device found.')
      gui_app.push_widget(alert_dialog(tr(message)))
      return
    options = [d.port for d in found]
    def choose(result):
      if result == DialogResult.CONFIRM and self.dialog.selection in options:
        self.port = self.dialog.selection
        self.device = found[options.index(self.port)]
    self.dialog = MultiOptionDialog(tr('Select FPGA device'), options, self.port or options[0], callback=choose)
    gui_app.push_widget(self.dialog)

  def confirm(self, operation):
    if not self.can_program():
      return
    text = tr('FPGA maintenance interrupts normal operation. Keep the vehicle in Park and manual Offroad with stable power. ' +
              'The FPGA will reboot after verification. An interrupted write may require JTAG reprogramming from the beginning. Continue?')
    def confirmed(result):
      if result == DialogResult.CONFIRM:
        self.start(operation)
    gui_app.push_widget(ConfirmDialog(text, tr('Continue'), callback=confirmed))

  def start(self, operation):
    if not self.available() or (operation != 'preflight' and not self.can_program()):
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

  def _update_state(self):
    super()._update_state()
    if time.monotonic() >= self.refresh_at:
      self.refresh_at = time.monotonic() + .5
      present = devices()
      if present:
        self.usb_message = 'FPGA USB connected.'
      elif usb_present():
        self.usb_message = 'FPGA USB detected, but its identity cannot be read. Check permissions and the data cable, then retry.'
      else:
        self.usb_message = 'FPGA USB is not connected. Connect the data cable to USB2 and retry.'
      if self.device is None or self.device not in present:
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
