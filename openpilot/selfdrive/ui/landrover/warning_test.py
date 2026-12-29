"""Pending C1 menu and historical offline menu regression."""
import time

from opendbc.car.landrover.warning_test_modes import Mode, BUILD6, mode_supported
from openpilot.selfdrive.car.landrover.warning_test import REQUEST_NS, STATUS, MENU_TIME, enqueue
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR
from openpilot.system.ui.lib.multilang import tr


class LegacyWarningTestMenu:
  """Historical menu behavior retained for PC regression only."""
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
      (Mode.HUD_WARN_ICON2, '13 C1 Hud_Warn_Icon2'),
      (Mode.HUD_WARN_ICON, '14 C1 Hud_Warn_Icon'),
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
      return tr('FPGA 2.0.0/build6 or build10 must be received before testing.')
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


class WarningTestMenu(LegacyWarningTestMenu):
  """Device-local build13 C1 probes and explicit ADAS hold preparation."""
  ADAS = 'adas_m63'
  C1_BOTH = 'fr31_m69'
  C1_HANDS = 'fr31_m70'
  COORDINATE = 'fr31_coordinate'
  SWEEP = 'fr31_byte_sweep'

  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self.mode = Mode.HUD_WARN_ICON2
    self.issued = 0
    self.coordinate_trial = None
    self.coordinate_operation = 'MASKED_SET'
    self.sweep_plan = None

  def choices(self):
    return ((Mode.HUD_WARN_ICON2, tr('HUD warning icon A')), (Mode.HUD_WARN_ICON, tr('HUD warning icon B')),
            (self.C1_BOTH, 'WarnDriverHandleBoth (M69)'), (self.C1_HANDS, 'WarnningDriverHandle (M70)'),
            (self.COORDINATE, tr('0x31 mod1/2 coordinate trial')), (self.SWEEP, tr('Automatic one-byte value trial')),
            (self.ADAS, tr('ADAS restart trial')))

  def select(self, mode):
    if not self.selection_enabled() or mode not in dict(self.choices()):
      return False
    self.mode = mode
    return True

  def tick(self):
    from openpilot.selfdrive.car.landrover.vehicle_warning import STATUS as NEW_STATUS, MENU_TIME as NEW_MENU
    if not self.visible:
      return
    now = self.clock()
    if now - self.last_poll < 200_000_000:
      return
    self.last_poll = now
    try:
      if self.params.put(NEW_MENU, now, block=True) not in (None, 0):
        raise OSError('Cannot refresh successor menu')
      value = self.params.get(NEW_STATUS)
      self.status = value if (isinstance(value, dict) and type(value.get('updatedNs')) is int
                              and 0 <= now - value['updatedNs'] < 1_000_000_000
                              and type(value.get('controllerStartNs')) is int) else None
      if self.pending is not None and ((self.status and (self.status.get('issuedNs') == self.pending['issuedNs']
                                        or self.status.get('byteSweep', {}).get('issuedNs') == self.pending['issuedNs']))
                                        or now - self.pending['issuedNs'] >= REQUEST_NS):
        self.pending = None
      self.status_error = False
    except (OSError, RuntimeError, ValueError, TypeError) as error:
      self.status, self.status_error = None, True
      self.status_diagnostics.failed('successor_menu', error, now)

  def hide(self):
    from openpilot.selfdrive.car.landrover.vehicle_warning import MENU_TIME as NEW_MENU
    if self.visible:
      self.send('cancel')
      try:
        self.params.put(NEW_MENU, 0, block=True)
      except (OSError, RuntimeError, ValueError) as error:
        self.status_diagnostics.failed('successor_hide', error, self.clock())
    self.visible, self.pending, self.status = False, None, None

  def active(self):
    return bool(self.fresh() and (self.status.get('byteSweep', {}).get('running') or self.status.get('adasArmed') or
                (self.status.get('active') and self.status.get('kind') in (0x21, 0x22, 0x40))))

  def mode_available(self):
    if self.mode == self.SWEEP:
      return bool(self.fresh() and self.status.get('byteSweep', {}).get('supported'))
    kind = self._kind()
    return bool(kind is not None and self.fresh() and kind in self.status.get('supportedKinds', []))

  def _kind(self):
    return {Mode.HUD_WARN_ICON2: 0x21, Mode.HUD_WARN_ICON: 0x22, self.ADAS: 0x40}.get(self.mode)

  def label(self):
    if self.active():
      return tr('Cancel test')
    return tr('Prepare ADAS trial') if self.mode == self.ADAS else (tr('Start automatic trial') if self.mode == self.SWEEP else tr('Start test'))

  def enabled(self):
    if self.mode == self.SWEEP:
      return bool(self.visible and self.fresh() and self.pending is None and
                  (self.active() or (self.sweep_plan is not None and self.mode_available() and self.status.get('byteSweep', {}).get('eligible') is True)))
    eligible = self.status.get('adasEligible') if self.status and self.mode == self.ADAS else (self.status or {}).get('eligible')
    return bool(self.visible and self.fresh() and self.pending is None
                and (self.active() or (eligible is True and self.mode_available())))

  def selection_enabled(self):
    return self.pending is None and not self.active()

  def send(self, action):
    if self.mode == self.SWEEP or (self.fresh() and self.status.get('byteSweep', {}).get('running')):
      if (not self.fresh() or action not in ('start', 'cancel') or (action == 'start' and not self.enabled())
          or not (self.status.get('byteSweep', {}).get('supported') or self.status.get('byteSweep', {}).get('running'))):
        return
      from openpilot.selfdrive.car.landrover.byte_sweep import REQUEST as BYTE_REQUEST
      now = self.clock()
      value = dict(action=action, issuedNs=now, controllerStartNs=self.status['controllerStartNs'],
                   firmwareIdentity=self.status.get('firmwareIdentity'), plan=self.sweep_plan.fields() if action == 'start' else None)
      try:
        if self.params.put(BYTE_REQUEST, value, block=True) not in (None, 0):
          raise OSError('Cannot submit byte sweep')
        self.pending, self.error = value, False
      except (OSError, RuntimeError, ValueError) as error:
        self.error = True
        self.request_diagnostics.failed('byte_sweep_request', error, now)
      return
    from openpilot.selfdrive.car.landrover.vehicle_warning import REQUEST as NEW_REQUEST
    if self._kind() is None or not self.fresh() or (action == 'start' and not self.enabled()):
      return
    now = self.clock()
    try:
      if action not in ('start', 'cancel'):
        raise ValueError('Invalid successor action')
      value = dict(action=action, issuedNs=now, controllerStartNs=self.status['controllerStartNs'],
                   firmwareIdentity=self.status.get('firmwareIdentity'), kind=self._kind())
      if self.params.put(NEW_REQUEST, value, block=True) not in (None, 0):
        raise OSError('Cannot submit successor request')
      self.pending, self.error = value, False
    except (OSError, RuntimeError, ValueError) as error:
      self.error = True
      self.request_diagnostics.failed('successor_request', error, now)

  def configure_coordinates(self, text):
    if self.mode != self.COORDINATE or not self.selection_enabled() or not isinstance(text, str) or len(text) > 96:
      return False
    from opendbc.car.landrover.warning_coordinate_trial import CoordinateTrial
    from opendbc.car.landrover.warning_byte_trial import ByteTrial
    try:
      parts = text.split()
      selector, start, size, order, raw = parts[:5]
      if len(parts) not in (5, 6):
        return False
      operation = {'OR': 'OR', 'SET': 'MASKED_SET'}[parts[5].upper()] if len(parts) == 6 else 'MASKED_SET'
      byte_order = {'M': 'motorola', 'I': 'intel'}[order.upper()]
      value = int(raw, 16 if raw.lower().startswith('0x') else 10)
      candidate = CoordinateTrial(int(selector), int(start), int(size), byte_order, value)
      ByteTrial.from_coordinate(candidate, operation)  # Initial device draft must fit one byte.
    except (KeyError, TypeError, ValueError):
      return False
    self.coordinate_trial = candidate  # Memory only; selecting/configuring never sends or arms.
    self.coordinate_operation = operation
    return True

  def coordinate_pending(self):
    return self.mode in (self.C1_BOTH, self.C1_HANDS, self.COORDINATE, self.SWEEP)

  def configure_sweep(self, text):
    if self.mode != self.SWEEP or not self.selection_enabled() or not isinstance(text, str) or len(text) > 96:
      return False
    from opendbc.car.landrover.warning_byte_sweep import ByteSweepPlan
    try:
      selector, index, first, last, step = text.split()
      parse = lambda value: int(value, 16 if value.lower().startswith('0x') else 10)
      plan = ByteSweepPlan(int(selector), int(index), parse(first), parse(last), parse(step))
    except (TypeError, ValueError):
      return False
    self.sweep_plan = plan  # Configuration only. No saved or automatic executable request.
    return True

  def mode_description(self):
    if self.mode == self.SWEEP:
      plan = self.sweep_plan
      chosen = '' if plan is None else (f'C{plan.selector} / P{plan.payload_index:02} / '
                                       f'mask=0x{plan.mask:02X} / 0x{plan.first:02X}..0x{plan.last:02X} / +{plan.step} / '
                                       f'{len(plan.cases)} / {len(plan.enumerate()[1])}. ')
      return chosen + tr('One byte only. Each permitted value is held for 2 seconds, followed by 1 second of OEM pass-through. Protected values are excluded. Requires current FPGA build14, P and disengaged steering/cruise.')
    if self.mode in (self.C1_BOTH, self.C1_HANDS):
      from opendbc.car.landrover.warning_coordinate_trial import preset
      name = 'WarnDriverHandleBoth' if self.mode == self.C1_BOTH else 'WarnningDriverHandle'
      plan = preset(name).plan()
      return f"0x{plan['address']:02X} / cycle % 8 = 1 / M{plan['startBit']}:{plan['length']} / OR raw=1. " + tr('New FPGA coordinate-test support is required. No request is sent.')
    if self.mode == self.COORDINATE:
      draft = self.coordinate_trial
      chosen = f'0x31 / mod8={draft.selector} / {"I" if draft.byte_order == "intel" else "M"}{draft.start_bit}:{draft.size} / {self.coordinate_operation} raw={hex(draft.value)}. ' if draft else ''
      return chosen + tr('One payload byte only: choose OR or SET for the selected bits. CRC, counters and framing are protected. No vehicle request is sent.')
    if self.mode == self.ADAS:
      return tr('Keep stock ACC on and LKAS/MADS steering off. Stop in D with both pedals released, prepare, then release and press ADAS. Closing this menu cancels preparation.')
    return tr('White HUD warning triangle candidate (up to 2 seconds). No chime. The instrument cluster icon is unconfirmed.')

  def description(self):
    if self.error or self.status_error:
      return tr('Test request failed. Try again.')
    if not self.fresh():
      return tr('Waiting for current vehicle/Panda status. If this continues, close and reopen Vehicle settings.')
    if self.mode == self.SWEEP:
      sweep = self.status.get('byteSweep', {})
      if not sweep.get('supported'):
        return tr('FPGA build14 byte-trial support must be received before automatic testing.')
      value = sweep.get('value')
      state = sweep.get('state', 'IDLE')
      detail = '' if type(value) is not int else f"{sweep.get('index', -1) + 1}/{sweep.get('permitted', 0)} / 0x{value:02X} / {value:08b}. "
      return detail + state + ' / ' + str(sweep.get('reason', 'NOT_READY')) + '. ' + tr('Each value: 2 seconds. Between values: 1 second OEM pass-through. Stop or close this menu to cancel. Vehicle response is unconfirmed.')
    reason = self.status.get('eligibilityReason', self.status.get('reason'))
    if not self.status.get('supported'):
      return tr('FPGA build13 or build14 must be received. Build6 cannot run the new tests.')
    if self.coordinate_pending():
      return tr('New FPGA coordinate-test support is required. No request is sent.')
    if self.mode == self.ADAS:
      if self.status.get('adasArmed'):
        if self.status.get('active') and self.status.get('kind') == 0x40:
          return tr('ADAS request is being sent. Vehicle response is unconfirmed. Cancel or close this menu to stop.')
        return tr('Prepared: release and press ADAS. Keep this menu open. Vehicle response is unconfirmed.')
      reason = self.status.get('adasReason', reason)
      if reason in ('ADAS_INPUT_EXPIRED', 'ADAS_INPUT_INVALID'):
        return tr('ADAS vehicle inputs are missing or expired. Wait for current data.')
      if reason in ('DRIVE_REQUIRED', 'ACC_REQUIRED', 'ADAS_STOP_REQUIRED'):
        return tr('ADAS trial requires D, active stock ACC and all four wheels stopped. Release both pedals and steering assistance.')
      if self.status.get('adasEligible'):
        return self.mode_description()
    if self.pending is not None or self.active():
      return tr('HUD icon request sent; vehicle output is unconfirmed. Cancel or wait for the 2-second limit.')
    if reason in ('STALE_STATE', 'STATE_CHECKS_INVALID'):
      # A retained fault name is not evidence of current Panda communication.
      return tr('Vehicle/Panda status expired. Wait for current data before testing.')
    if reason == 'PANDA_FAULT':
      faults = self.fault_description()
      if faults:
        return faults
    if reason in ('VEHICLE_NOT_READY', 'CONTROLLER_NOT_READY'):
      return tr('Vehicle/Panda not ready. Dashcam/NO_OUTPUT cannot send tests.')
    if reason in ('PANDA_CONFIG_INVALID', 'PANDA_COUNT_INVALID'):
      return tr('Panda safety configuration or CAN reception is not ready.')
    if reason == 'PANDA_RX_INVALID':
      return tr('Panda CAN safety reception is invalid. Check CAN reception.')
    if reason == 'PANDA_HEARTBEAT_LOST':
      return tr('Panda heartbeat was lost. Wait for normal communication.')
    if reason == 'CAN_NOT_READY':
      return tr('Vehicle CAN reception is not ready.')
    if reason == 'ONROAD_DEFENDER_REQUIRED':
      return tr('Open this menu onroad to check test readiness.')
    if reason == 'PARK_REQUIRED':
      return tr('Stop in P with valid vehicle CAN reception.')
    if reason == 'GEAR_NOT_FRESH':
      return tr('Current P-gear CAN data is missing or expired.')
    if reason == 'PEDAL_PRESSED':
      return tr('Icon testing requires P, no pedal input, and disengaged assistance.')
    if reason == 'DISENGAGE_REQUIRED':
      if self.mode == self.ADAS:
        return tr('Keep stock ACC on and turn off LKAS/MADS steering assistance. Low-speed steering inactivity does not mean steering permission is off.')
      return tr('Turn off steering assistance and cruise control before testing.')
    if reason == 'WARNING_SOURCE_INVALID':
      return tr('Warning input is missing or expired. Wait for current data.')
    if reason == 'NEUTRAL_REARM':
      return tr('Checking the current FPGA session. Please wait.')
    if reason in ('WARNING_OR_SOURCE_PREEMPTED', 'WARNING_PRIORITY') or self.status.get('kind') == 0x30:
      return tr('A current warning takes priority. This trial will not run later automatically.')
    if not self.status.get('eligible'):
      return tr('Test status unavailable. Close and reopen Vehicle settings.')
    return tr('Ready for a HUD icon request. Automatic steering warnings and chimes are separate.')
