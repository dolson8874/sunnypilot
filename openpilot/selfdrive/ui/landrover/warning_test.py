"""Device-only menu action; the card bridge independently checks every guard."""
import time

from opendbc.car.landrover.warning_test_modes import Mode, BUILD6, mode_supported
from openpilot.selfdrive.car.landrover.warning_test import REQUEST_NS, STATUS, MENU_TIME, enqueue
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR
from openpilot.system.ui.lib.multilang import tr


class WarningTestMenu:
  def __init__(self, params, *, clock=time.monotonic_ns, directory=STATE_DIR):
    self.params, self.clock, self.directory = params, clock, directory
    self.visible = False
    self.status = None
    self.last_poll = 0
    self.pending = None
    self.mode = Mode.HANDS_DISPLAY
    self.error = False
    self.status_error = False
    self.status_diagnostics = WarningTestDiagnostics('menu_status')
    self.request_diagnostics = WarningTestDiagnostics('menu_request')

  def show(self):
    self.visible = True
    self.last_poll = 0
    self.tick()

  def hide(self):
    if not self.visible:
      return
    try:
      if self.pending is not None or self.active():
        self.send('cancel')
      if self.params.put(MENU_TIME, 0, block=True) not in (None, 0):
        raise OSError('Cannot close warning test menu')
    except (OSError, RuntimeError, ValueError) as error:
      self.status_error = True
      self.status_diagnostics.failed('menu_close', error, self.clock())
    self.visible = False
    self.status = None

  def tick(self):
    if not self.visible:
      return
    now = self.clock()
    if now - self.last_poll < 200_000_000:
      return
    self.last_poll = now
    stage = 'menu_heartbeat_write'
    try:
      # Do not leave a queued heartbeat that can overwrite hide()'s zero later.
      # This runs only while the device menu is open, at the existing poll rate.
      if self.params.put(MENU_TIME, now, block=True) not in (None, 0):
        raise OSError('Cannot refresh warning test menu')
      stage = 'status_read'
      value = self.params.get(STATUS)
      self.status = value if (isinstance(value, dict) and type(value.get('updatedNs')) is int
                              and 0 <= now - value['updatedNs'] < 1_000_000_000
                              and type(value.get('controllerStartNs')) is int) else None
      if self.pending is not None:
        if (self.status and self.status.get('issuedNs') == self.pending['issuedNs']) or now - self.pending['issuedNs'] >= REQUEST_NS:
          self.pending = None
      self.status_error = False
      self.status_diagnostics.recovered(now)
    except (OSError, RuntimeError, ValueError, TypeError) as error:
      self.status, self.status_error = None, True
      self.status_diagnostics.failed(stage, error, now)

  def fresh(self):
    return bool(self.status and type(self.status.get('updatedNs')) is int and
                0 <= self.clock() - self.status['updatedNs'] < 1_000_000_000)

  def active(self):
    return bool(self.fresh() and self.status.get('active') and type(self.status.get('deadlineNs')) is int
                and 0 < self.status['deadlineNs'] - self.clock() <= 3_000_000_000)

  def enabled(self):
    return bool(self.visible and self.fresh() and self.pending is None and
                (self.active() or (self.status.get('eligible') is True and self.mode_available())))

  def mode_available(self):
    return bool(self.fresh() and mode_supported(self.mode, self.status.get('firmwareIdentity', BUILD6)))

  def selection_enabled(self):
    return self.pending is None and not self.active()

  def select(self, mode):
    selected = Mode(mode)
    if not self.selection_enabled():
      return False
    # Selection is not an executable request and is never stored in Params.
    self.mode = selected
    return True

  def choices(self):
    return (
      (Mode.HANDS_DISPLAY, '01 M70'),
      (Mode.COMMON_ONLY, '02 M95'),
      (Mode.HANDS_KIND, '03 M97'),
      (Mode.COMMON_HANDS, '04 M95+M97'),
      (Mode.HANDS_FULL, '05 M70+M95+M97'),
      (Mode.FRONT_DISPLAY, '06 M120'),
      (Mode.FRONT_KIND, '07 M96'),
      (Mode.COMMON_FRONT, '08 M95+M96'),
      (Mode.FRONT_FULL, '09 M120+M95+M96'),
      (Mode.HANDS_END_WITH_M94, '10 ' + tr('Hands warning, then end with M94')),
      (Mode.HANDS_END_WITHOUT_M94, '11 ' + tr('Hands warning, then end without M94')),
      (Mode.CLEAR_ONLY, '12 M94'),
    )

  def selection_label(self):
    return dict(self.choices())[self.mode]

  def mode_description(self):
    if self.mode == Mode.HANDS_END_WITH_M94:
      return tr('M70 + M95 + M97, then M94 + M95 + M97. One manual test; no automatic sequence of other tests.')
    if self.mode == Mode.HANDS_END_WITHOUT_M94:
      return tr('M70 + M95 + M97, then M95 + M97 without M94. One manual test; no automatic sequence of other tests.')
    return tr('Select one item, then press Start test. Selection alone sends nothing. Field meanings remain under validation.')

  def send(self, action):
    if self.status is None or (action == 'start' and not self.enabled()):
      return
    try:
      self.pending = enqueue(self.params, action, self.clock(), controller_start=self.status['controllerStartNs'],
                             directory=self.directory, mode=self.mode, firmware=self.status.get('firmwareIdentity'))
      # The reader independently compares this observed identity with fresh CAN.
      self.error = False
      self.request_diagnostics.recovered(self.clock())
    except (OSError, RuntimeError, ValueError, BlockingIOError) as error:
      self.error = True
      self.request_diagnostics.failed('request_' + action, error, self.clock())

  def click(self):
    self.send('cancel' if self.active() else 'start')

  def label(self):
    return tr('Cancel test') if self.active() else tr('Start test')

  def description(self):
    if self.error:
      return tr('Test request failed. Try again.')
    if not self.visible:
      return tr('Open this menu onroad to check test readiness.')
    if self.pending is not None or self.active():
      return tr('Warning test requested (maximum 3 seconds). Cluster text and sound require observation.')
    if not self.fresh():
      return tr('Waiting for current vehicle/Panda status. If this continues, close and reopen Vehicle settings.')
    reason = self.status.get('eligibilityReason', self.status.get('reason'))
    if reason == 'BUILD6_REQUIRED' or self.status.get('supported') is not True:
      return tr('FPGA 2.0.0/build6, build7 or build9 must be received before testing.')
    if not self.mode_available():
      return tr('This item requires new FPGA firmware. Build6 supports M70 only; no other test will be sent instead.')
    if reason == 'CONTROLLER_NOT_READY':
      message = tr('Vehicle/Panda not ready. Dashcam/NO_OUTPUT cannot send tests.')
      faults = self.fault_description()
      return message + ('\n' + faults if faults else '')
    if reason == 'PANDA_NOT_READY':
      faults = self.fault_description()
      if faults:
        return faults
      return tr('Panda safety configuration or CAN reception is not ready.')
    if reason == 'STALE_STATE':
      return tr('Vehicle/Panda status expired. Wait for current data before testing.')
    if reason == 'CAN_NOT_READY':
      return tr('Vehicle CAN reception is not ready.')
    if reason == 'PARK_REQUIRED':
      return tr('Stop in P with valid vehicle CAN reception.')
    if reason == 'DISENGAGE_REQUIRED':
      return tr('Turn off steering assistance and cruise control before testing.')
    if reason in ('MENU_CLOSED', 'REQUEST_ERROR'):
      return tr('Test status unavailable. Close and reopen Vehicle settings.')
    if self.status.get('eligible') is not True:
      return tr('Test status unavailable. Close and reopen Vehicle settings.')
    return tr('Request the selected warning test for up to 3 seconds. Cluster text and sound require observation.')

  def fault_description(self):
    faults = self.status.get('pandaFaults')
    if isinstance(faults, list) and faults and all(isinstance(fault, str) for fault in faults[:3]):
      names = ', '.join(fault[:64] for fault in faults[:3])
      return tr('Panda fault: {}. Check Panda before testing.').format(names)
    return ''
