"""Defender legacy-request retirement and historical offline regression."""
import time
from itertools import islice

from opendbc.car.structs import car
from opendbc.car.landrover.values import CAR, CanBus
from opendbc.car.landrover.oem_warning_test import WarningTestCommand, WarningTestRequest, MAX_DURATION_NS
from opendbc.car.landrover.warning_test_modes import Mode, BUILD6, TRIAL_FIRMWARE, firmware_key, mode_supported, supported_modes
from openpilot.system.flexray_logd.diagnostics import decode_firmware, FirmwareIdentity
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR, lease
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics

REQUEST = 'DefenderWarningTestRequest'
STATUS = 'DefenderWarningTestStatus'
SEQUENCE = 'DefenderWarningTestSequence'
MENU_TIME = 'DefenderWarningTestMenuTime'
SUPPORTED = FirmwareIdentity(2, 0, 0, 6)
FRESH_NS = 250_000_000
IDENTITY_NS = 3_000_000_000
REQUEST_NS = 500_000_000


def eligibility(cp, cs, cc, pandas, panda_stamp, control_stamp, now, *, onroad, supported):
  """Check a live supported sender, without test-only driving-state policy."""
  if cp is None or cp.carFingerprint != CAR.LANDROVER_DEFENDER_2023 or not onroad:
    return 'ONROAD_DEFENDER_REQUIRED'
  if cp.passive:
    return 'CONTROLLER_NOT_READY'
  if not supported:
    return 'BUILD6_REQUIRED'
  if not all(type(t) is int and 0 <= now - t < FRESH_NS for t in (panda_stamp, control_stamp)):
    return 'STALE_STATE'
  if not cs.canValid:
    return 'CAN_NOT_READY'
  if len(pandas) != 1:
    return 'PANDA_NOT_READY'
  # NO_OUTPUT cannot deliver the existing HUD packet. Do not change Panda modes
  # to make this optional action available. Faults remain diagnostic state.
  if pandas[0].safetyModel != car.CarParams.SafetyModel.landrover:
    return 'PANDA_NOT_READY'
  return 'READY'


def enqueue(params, action, now, *, controller_start, directory=STATE_DIR, mode=Mode.HANDS_DISPLAY, firmware=None):
  """UI only: persist just the next sequence, never an executable START state."""
  if action not in ('start', 'cancel') or type(now) is not int or now < controller_start:
    raise ValueError('Invalid warning test request')
  selected = Mode(mode)
  key = firmware_key(firmware) if firmware is not None else BUILD6
  if action == 'start' and not mode_supported(selected, key):
    raise ValueError('Selected warning test requires FPGA support')
  with lease(directory / 'warning-test.lock'):
    last = params.get(SEQUENCE)
    if last is None:
      last = 0
    if type(last) is not int or not 0 <= last <= 255:
      raise ValueError('Invalid saved warning test sequence')
    sequence = (last + 1) & 255 if action == 'start' else last
    if action == 'start':
      if params.put(SEQUENCE, sequence, block=True) not in (None, 0):
        raise OSError('Cannot save warning test sequence')
    value = {'action': action, 'issuedNs': now, 'request': sequence, 'controllerStartNs': controller_start}
    if action == 'start':
      value['mode'] = selected.value
      if firmware is not None:
        value['firmwareIdentity'] = list(key)
    if params.put(REQUEST, value, block=True) not in (None, 0):
      raise OSError('Cannot send warning test request')
  return value


class LegacyWarningTestBridge:
  """Historical build6/10 behavior for offline regression, not card's bridge."""
  def __init__(self, params, *, now_ns=None):
    self.params = params
    self.started = time.monotonic_ns() if now_ns is None else now_ns
    self.identity = None
    self.identity_stamp = 0
    self.request = WarningTestRequest()
    self.last_issued = self.started - 1
    self.invalid_before = self.started - 1
    self.poll_at = 0
    self.onroad = False
    self.menu_stamp = 0
    self.last_status = None
    self.published = 0
    self.reason = 'STARTING'
    self.diagnostics = WarningTestDiagnostics('card_bridge')

  def observe(self, packets, now):
    # Small read-only observation, with no additional subscriber or CAN copy.
    count = 0
    for stamp, frames in reversed(packets[-64:]):
      if not self.started <= stamp <= now or now - stamp >= FRESH_NS:
        continue
      for address, data, bus in reversed(frames):
        count += 1
        if count > 2048:
          return
        identity = decode_firmware(address, bus, data, CanBus.CAN2FLEXRAY)
        if identity is not None:
          if stamp > self.identity_stamp:
            if self.identity is not None and identity != self.identity:
              self.request.cancel('FIRMWARE_CHANGED')
              self.invalid_before = max(self.invalid_before, stamp)
            self.identity, self.identity_stamp = identity, stamp
          return

  def update(self, cp, cs, sm, now, *, controller_ready=True):
    key = ((self.identity.major, self.identity.minor, self.identity.patch, self.identity.build_id)
           if self.identity is not None else None)
    modes = supported_modes(key) if 0 <= now - self.identity_stamp < IDENTITY_NS else ()
    supported = bool(modes)
    reason = 'STALE_STATE'
    io_error = False
    menu_visible = False
    panda_faults = []
    stage = 'offroad_read'
    try:
      if now >= self.poll_at:
        self.poll_at = now + 100_000_000
        self.onroad = self.params.get('IsOffroad') is False
        stage = 'menu_heartbeat_read'
        self.menu_stamp = self.params.get(MENU_TIME) or 0
        stage = 'request_read'
        pending = self.params.get(REQUEST)
      else:
        pending = None
      stage = 'eligibility_check'
      if sm.all_checks(['pandaStates', 'carControl']):
        if len(sm['pandaStates']) == 1:
          panda_faults = [str(fault) for fault in islice(sm['pandaStates'][0].faults, 3)]
        reason = eligibility(cp, cs, sm['carControl'], sm['pandaStates'], sm.logMonoTime['pandaStates'],
                             sm.logMonoTime['carControl'], now, onroad=self.onroad, supported=supported)
      menu_visible = type(self.menu_stamp) is int and 0 < self.menu_stamp <= now and now - self.menu_stamp < 1_000_000_000
      if not controller_ready:
        reason = 'CONTROLLER_NOT_READY'
      if not menu_visible:
        reason = 'MENU_CLOSED'
      if reason != 'READY':
        self.request.cancel(reason)
        self.invalid_before = max(self.invalid_before, now)
      if pending is not None:
        stage = 'request_validate'
        required = {'action', 'issuedNs', 'request', 'controllerStartNs'}
        if (not isinstance(pending, dict) or not required <= set(pending) <= required | {'mode', 'firmwareIdentity'} or
            type(pending['issuedNs']) is not int or type(pending['request']) is not int or
            not 0 <= pending['request'] <= 255 or type(pending['controllerStartNs']) is not int or
            pending['action'] not in ('start', 'cancel')):
          raise ValueError('Invalid warning test request')
        issued = pending['issuedNs']
        stage = 'request_apply'
        if self.last_issued < issued and self.invalid_before < issued <= now and pending['controllerStartNs'] == self.started:
          self.last_issued = issued
          if self.started <= issued <= now and now - issued < REQUEST_NS:
            if pending['action'] == 'cancel':
              self.request.cancel()
            elif (Mode(pending.get('mode', Mode.HANDS_DISPLAY)) not in modes or
                  ('firmwareIdentity' in pending and firmware_key(pending['firmwareIdentity']) != key) or
                  (key in TRIAL_FIRMWARE and not {'mode', 'firmwareIdentity'} <= set(pending))):
              self.request.cancel('MODE_UNSUPPORTED')
              reason = 'MODE_UNSUPPORTED'
            elif reason == 'READY':
              self.request.start(now, supported=True, allowed=True, request_number=pending['request'],
                                 deadline_ns=issued + MAX_DURATION_NS, mode=Mode(pending.get('mode', Mode.HANDS_DISPLAY)))
      stage = 'command_build'
      command = self.request.command(now, supported=supported, allowed=reason == 'READY')
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError) as error:
      self.diagnostics.failed(stage, error, now)
      self.request.cancel('REQUEST_ERROR')
      self.invalid_before = max(self.invalid_before, now)
      reason, io_error = 'REQUEST_ERROR', True
      command = WarningTestCommand()
    self.reason = reason
    status = {'controllerStartNs': self.started, 'supported': supported, 'eligible': reason == 'READY' and not io_error,
              'supportedModes': [mode.value for mode in modes],
              'activeMode': self.request.mode.value if self.request.deadline is not None else None,
              'firmwareIdentity': list(key) if key is not None else None, 'firmwareObservedNs': self.identity_stamp,
              'onroadDefender': self.onroad and cp is not None and cp.carFingerprint == CAR.LANDROVER_DEFENDER_2023,
              'eligibilityReason': reason,
              'pandaFaults': panda_faults,
              'reason': reason if reason != 'READY' else self.request.reason, 'active': self.request.deadline is not None,
              'deadlineNs': self.request.deadline or 0, 'request': self.request.request, 'issuedNs': self.last_issued}
    if status != self.last_status or (menu_visible and now - self.published >= 500_000_000):
      try:
        if self.params.put(STATUS, dict(status, updatedNs=now)) not in (None, 0):
          raise OSError('Cannot publish warning test status')
        self.last_status, self.published = status, now
      except (OSError, RuntimeError, ValueError) as error:
        self.diagnostics.failed('status_write', error, now)
        # Optional test failure must not interrupt card or alter vehicle controls.
        self.request.cancel('STATUS_ERROR')
        self.invalid_before = max(self.invalid_before, now)
        return None
      if not io_error:
        self.diagnostics.recovered(now)
    return command if supported and not io_error else None


class WarningTestBridge(LegacyWarningTestBridge):
  """Retire manual twelve-mode requests without changing the normal HUD path.

  card continues its existing identity observation. No legacy request, menu
  heartbeat or saved sequence can start a test or arm a successor feature.
  None clears the controller's optional command; ordinary HUD zero fields
  cancel legacy trials, with their existing lease as the loss-of-input bound.
  """
  def __init__(self, params, *, now_ns=None):
    super().__init__(params, now_ns=now_ns)
    from openpilot.selfdrive.car.landrover.vehicle_warning import VehicleWarningBridge
    self.vehicle_warning = VehicleWarningBridge(params, started_ns=self.started)

  def report_output(self, command, frames, now):
    self.vehicle_warning.report_output(command, frames, now)

  def publish_state(self, cs_sp, now):
    from openpilot.selfdrive.car.landrover.warning_audio import ROUTE
    from openpilot.selfdrive.car.landrover.warning_audio_transport import publish_audio_state
    try:
      publish_audio_state(cs_sp, self.vehicle_warning.audio_store.get(ROUTE), now)
    except Exception as error:
      cs_sp.init('defenderWarningAudio')  # Defaults grant no audio authority.
      self.vehicle_warning.diagnostics.failed('warning_audio_message', error, now)

  def observe(self, packets, now):
    super().observe(packets, now)
    self.vehicle_warning.observe(packets, now)

  def update(self, cp, cs, sm, now, *, controller_ready=True):
    if now >= self.poll_at:
      self.poll_at = now + 100_000_000
      try:
        self.onroad = self.params.get('IsOffroad') is False
      except (OSError, RuntimeError, ValueError):
        self.onroad = False
    self.request.cancel('LEGACY_TESTS_RETIRED')
    self.reason = 'LEGACY_TESTS_RETIRED'
    key = ((self.identity.major, self.identity.minor, self.identity.patch, self.identity.build_id)
           if self.identity is not None else None)
    status = {'controllerStartNs': self.started, 'retired': True, 'supported': False,
              'eligible': False, 'supportedModes': [], 'activeMode': None, 'active': False,
              'deadlineNs': 0, 'firmwareIdentity': list(key) if key is not None else None,
              'firmwareObservedNs': self.identity_stamp, 'reason': self.reason,
              'eligibilityReason': self.reason,
              'onroadDefender': self.onroad and cp is not None and cp.carFingerprint == CAR.LANDROVER_DEFENDER_2023}
    if status != self.last_status or now - self.published >= 1_000_000_000:
      try:
        if self.params.put(STATUS, dict(status, updatedNs=now)) not in (None, 0):
          raise OSError('Cannot publish retired warning-test status')
        self.last_status, self.published = status, now
        self.diagnostics.recovered(now)
      except (OSError, RuntimeError, ValueError) as error:
        self.diagnostics.failed('retired_status_write', error, now)
    return self.vehicle_warning.update(cp, cs, sm, now, identity=key, identity_stamp=self.identity_stamp,
                                       controller_ready=controller_ready)
