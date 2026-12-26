"""Device-only menu action; the card bridge independently checks every guard."""
import time

from openpilot.selfdrive.car.landrover.warning_test import REQUEST_NS, STATUS, MENU_TIME, enqueue
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR
from openpilot.system.ui.lib.multilang import tr


class WarningTestMenu:
  def __init__(self, params, *, clock=time.monotonic_ns, directory=STATE_DIR):
    self.params, self.clock, self.directory = params, clock, directory
    self.visible = False
    self.status = None
    self.last_poll = 0
    self.pending = None
    self.error = False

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
      self.params.put(MENU_TIME, 0, block=True)
    except (OSError, RuntimeError, ValueError):
      self.error = True
    self.visible = False
    self.status = None

  def tick(self):
    if not self.visible:
      return
    now = self.clock()
    if now - self.last_poll < 200_000_000:
      return
    self.last_poll = now
    try:
      # Do not leave a queued heartbeat that can overwrite hide()'s zero later.
      # This runs only while the device menu is open, at the existing poll rate.
      self.params.put(MENU_TIME, now, block=True)
      value = self.params.get(STATUS)
      self.status = value if (isinstance(value, dict) and type(value.get('updatedNs')) is int
                              and 0 <= now - value['updatedNs'] < 1_000_000_000
                              and type(value.get('controllerStartNs')) is int) else None
      if self.pending is not None:
        if (self.status and self.status.get('issuedNs') == self.pending['issuedNs']) or now - self.pending['issuedNs'] >= REQUEST_NS:
          self.pending = None
    except (OSError, RuntimeError, ValueError, TypeError):
      self.status, self.error = None, True

  def fresh(self):
    return bool(self.status and type(self.status.get('updatedNs')) is int and
                0 <= self.clock() - self.status['updatedNs'] < 1_000_000_000)

  def active(self):
    return bool(self.fresh() and self.status.get('active') and type(self.status.get('deadlineNs')) is int
                and 0 < self.status['deadlineNs'] - self.clock() <= 3_000_000_000)

  def enabled(self):
    return bool(self.visible and self.fresh() and self.pending is None and
                (self.active() or self.status.get('eligible') is True))

  def send(self, action):
    if self.status is None or (action == 'start' and not self.enabled()):
      return
    try:
      self.pending = enqueue(self.params, action, self.clock(), controller_start=self.status['controllerStartNs'], directory=self.directory)
      self.error = False
    except (OSError, RuntimeError, ValueError, BlockingIOError):
      self.error = True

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
      return tr('FPGA 2.0.0/build6 must be received before testing.')
    if reason == 'CONTROLLER_NOT_READY':
      return tr('Vehicle/Panda not ready. Dashcam/NO_OUTPUT cannot send tests.')
    if reason == 'PANDA_NOT_READY':
      faults = self.status.get('pandaFaults')
      if isinstance(faults, list) and faults and all(isinstance(fault, str) for fault in faults[:3]):
        names = ', '.join(fault[:64] for fault in faults[:3])
        return tr('Panda fault: {}. Check Panda before testing.').format(names)
      return tr('Panda safety configuration or CAN reception is not ready.')
    if reason == 'STALE_STATE':
      return tr('Vehicle/Panda status expired. Wait for current data before testing.')
    if reason == 'PARK_REQUIRED':
      return tr('Stop in P with valid vehicle CAN reception.')
    if reason == 'DISENGAGE_REQUIRED':
      return tr('Turn off steering assistance and cruise control before testing.')
    if reason in ('MENU_CLOSED', 'REQUEST_ERROR'):
      return tr('Test status unavailable. Close and reopen Vehicle settings.')
    if self.status.get('eligible') is not True:
      return tr('Onroad only: park in P, stop the vehicle, and disengage steering and cruise control.')
    return tr('Request the vehicle hands-on warning for up to 3 seconds. No steering or cruise activation.')
