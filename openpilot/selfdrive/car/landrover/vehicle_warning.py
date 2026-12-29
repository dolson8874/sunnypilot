"""Defender build13 bridge into card's existing single HUD sender.

No executable request is restored after restart. Old test Params are never read.
Token consumption means a host output attempt, not FPGA/cluster acknowledgement.
"""
import time
from itertools import islice

from opendbc.car.structs import car
from opendbc.can.dbc import DBC
from opendbc.car.landrover.values import CAR
from opendbc.car.landrover.warning_runtime import WarningProposal, Sound
from opendbc.car.landrover.warning_runtime_can import RuntimeCommand, supported, BOUND_NS
from opendbc.car.landrover.adas_hold import HoldInputs
from openpilot.selfdrive.car.landrover.warning_runtime import WarningInputPreparation
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics, WarningStateDiagnostics

REQUEST = 'DefenderVehicleTrialRequest'
STATUS = 'DefenderVehicleTrialStatus'
MENU_TIME = 'DefenderVehicleTrialMenuTime'
TOKEN = 'DefenderWarningRuntimeToken'
FRESH_NS = 250_000_000
IDENTITY_NS = 3_000_000_000
REQUEST_NS = 500_000_000
NEUTRAL_NS = 200_000_000  # Existing receiver lease; not a stale-queue flush ACK.
# These retained CAN IRQ flags are diagnostic history, not warning-test gates.
# Current receive validity/freshness and every other Panda fault still apply.
CAN_IRQ_FAULTS = frozenset(('interruptRateCan1', 'interruptRateCan2', 'interruptRateCan3'))


class VehicleWarningBridge:
  def __init__(self, params, *, started_ns=None, alert_source=None):
    self.gear_message = DBC('landrover_defender_2023').name_to_msg['GearPRND']
    self.gear_stamp, self.gear_park = None, False
    self.params = params
    self.started = time.monotonic_ns() if started_ns is None else started_ns
    self.alert_source = alert_source
    self.profile = None
    self.adas_inputs = HoldInputs(self.started)
    self.adas_armed = False
    self.adas_command = None
    self.adas_reason = 'NOT_ARMED'
    self.neutral_until = self.started + NEUTRAL_NS
    self.proposal = WarningProposal(low_pulse_ns=BOUND_NS, repeat_bound_ns=BOUND_NS)
    self.preparation = WarningInputPreparation(self.proposal, started_ns=self.started,
                                              event_max_age_ns=1_500_000_000, alert_max_age_ns=FRESH_NS)
    self.manual = None
    self.manual_until = 0
    self.runtime_key = None
    self.runtime_command = None
    self.last_token = None
    self.last_issued = self.started - 1
    self.invalid_before = self.started - 1
    self.poll_at = self.published = 0
    self.reason = 'NEW_FIRMWARE_REQUIRED'
    self.last_status = None
    self.diagnostics = WarningTestDiagnostics('vehicle_warning')
    self.state_diagnostics = WarningStateDiagnostics()
    from openpilot.selfdrive.car.landrover.byte_sweep import VehicleByteSweep
    self.byte_sweep = VehicleByteSweep(params, self.started)

  def observe(self, packets, now):
    count = 0
    for stamp, frames in packets[-64:]:
      for address, data, bus in frames:
        count += 1
        if count > 2048:
          self.gear_park = False
          self.adas_inputs.samples.clear()
          self.adas_inputs.cancel()
          return
        self.adas_inputs.observe(address, bus, data, stamp, now)
        if address != self.gear_message.address or bus != 0:
          continue
        if (type(stamp) is not int or not self.started <= stamp <= now or now - stamp >= 200_000_000
            or len(data) != self.gear_message.size or (self.gear_stamp is not None and stamp < self.gear_stamp)):
          self.gear_park = False
          continue
        park = self.gear_message.sigs['PRND'].get_raw_value(data) == 0
        if self.gear_stamp == stamp and park != self.gear_park:
          self.gear_park = False
        else:
          self.gear_stamp, self.gear_park = stamp, park

  def _park_fresh(self, now):
    return self.gear_park and self.gear_stamp is not None and 0 <= now - self.gear_stamp < 200_000_000

  def cancel(self, now, reason):
    self._cancel_adas(reason)
    self.manual, self.runtime_key, self.runtime_command = None, None, None
    self.invalid_before = max(self.invalid_before, now)
    self.reason = reason
    self.byte_sweep.run.stop(reason)

  def _cancel_adas(self, reason):
    self.adas_armed, self.adas_command = False, None
    self.adas_inputs.cancel()
    self.adas_reason = reason

  def _adas_reason(self, cs, cc, p, now):
    reason = self.adas_inputs.reason(now)
    if reason != 'READY':
      return reason
    if cs.gearShifter != car.CarState.GearShifter.drive:
      return 'DRIVE_REQUIRED'
    if not cs.standstill:
      return 'ADAS_STOP_REQUIRED'
    if cs.gasPressed or cs.brakePressed:
      return 'PEDAL_PRESSED'
    if not cs.cruiseState.enabled:
      return 'ACC_REQUIRED'
    if cc.latActive or cc.longActive or p.controlsAllowedLateral:
      return 'DISENGAGE_REQUIRED'
    return 'READY'

  def _manual_ready(self, cs, cc, p, now):
    return self._manual_reason(cs, cc, p, now) == 'READY'

  def _manual_reason(self, cs, cc, p, now):
    if cs.gearShifter != car.CarState.GearShifter.park or not cs.standstill:
      return 'PARK_REQUIRED'
    if not self._park_fresh(now):
      return 'GEAR_NOT_FRESH'
    if cs.gasPressed or cs.brakePressed:
      return 'PEDAL_PRESSED'
    if cs.cruiseState.enabled or cc.enabled or cc.latActive or cc.longActive or p.controlsAllowed or p.controlsAllowedLateral:
      return 'DISENGAGE_REQUIRED'
    return 'READY'

  def _vehicle_reason(self, cp, cs, sm, now, onroad, controller_ready):
    if not onroad or cp.carFingerprint != CAR.LANDROVER_DEFENDER_2023:
      return 'ONROAD_DEFENDER_REQUIRED'
    if cp.passive or not controller_ready:
      return 'CONTROLLER_NOT_READY'
    if not cs.canValid:
      return 'CAN_NOT_READY'
    if len(sm['pandaStates']) != 1:
      return 'PANDA_COUNT_INVALID'
    if not all(type(t) is int and self.started <= t <= now and now - t < FRESH_NS
               for t in (sm.logMonoTime['carControl'], sm.logMonoTime['pandaStates'])):
      return 'STALE_STATE'
    if not sm.all_checks(['carControl', 'pandaStates']):
      return 'STATE_CHECKS_INVALID'
    p = sm['pandaStates'][0]
    if (not cp.safetyConfigs or p.safetyModel != car.CarParams.SafetyModel.landrover or p.safetyParam != cp.safetyConfigs[0].safetyParam
        or p.alternativeExperience != cp.alternativeExperience):
      return 'PANDA_CONFIG_INVALID'
    if p.safetyRxChecksInvalid:
      return 'PANDA_RX_INVALID'
    if p.heartbeatLost:
      return 'PANDA_HEARTBEAT_LOST'
    if any(str(fault) not in CAN_IRQ_FAULTS for fault in p.faults):
      return 'PANDA_FAULT'
    return 'READY'

  def _token(self):
    # This is the sole successor allocator across manual and automatic kinds.
    # Keep history across cancel and process restart; do not reuse per-feature 0.
    if self.last_token is None:
      old = self.params.get(TOKEN)
      if old is not None and (type(old) is not int or not 0 <= old <= 255):
        raise ValueError('invalid_saved_successor_token')
      self.last_token = 255 if old is None else old
    value = (self.last_token + 1) & 255
    # Consume before creating an executable command; a failed send is not retried.
    if self.params.put(TOKEN, value, block=True) not in (None, 0):
      raise OSError('Cannot reserve successor event token')
    self.last_token = value
    return value

  def _sources(self, sm):
    if self.alert_source is None:
      from openpilot.cereal import messaging
      self.alert_source = messaging.SubMaster(['selfdriveState'])
    self.alert_source.update(0)
    outer = self.alert_source

    class Sources:
      logMonoTime = dict(onroadEvents=sm.logMonoTime['onroadEvents'], selfdriveState=outer.logMonoTime['selfdriveState'])

      def all_checks(self, keys):
        # onroadEvents publishes on change as well as at 1Hz; a burst is valid.
        # Preparation still enforces its explicit age, timestamp and content checks.
        return sm.all_alive(['onroadEvents']) and sm.all_valid(['onroadEvents']) and outer.all_checks(['selfdriveState'])

      def __getitem__(self, key):
        return sm[key] if key == 'onroadEvents' else outer[key]

    return Sources()

  def update(self, cp, cs, sm, now, *, identity, identity_stamp, controller_ready):
    command = None
    available = supported(identity) and 0 <= now - identity_stamp < IDENTITY_NS
    ready = False
    menu_visible = False
    p = None
    eligibility_reason, warning_reason = 'NEW_FIRMWARE_REQUIRED', 'NOT_EVALUATED'
    panda_faults = []
    try:
      if self.profile != (identity if available else None):
        self.profile = identity if available else None
        self.cancel(now, 'IDENTITY_CHANGED')
        self.neutral_until = now + NEUTRAL_NS
        # An alert already present at startup/recovery is not a fresh sound event.
        self.proposal.blocked = True
      if not available:
        self.cancel(now, 'NEW_FIRMWARE_REQUIRED')
      else:
        onroad = self.params.get('IsOffroad') is False
        if len(sm['pandaStates']) == 1:
          p = sm['pandaStates'][0]
          panda_faults = [str(fault)[:64] for fault in islice(p.faults, 8)]
        eligibility_reason = self._vehicle_reason(cp, cs, sm, now, onroad, controller_ready)
        ready = eligibility_reason == 'READY'
        sources = self._sources(sm)
        prepared = self.preparation.prepare(sources, now, source_epoch=self.started, onroad=bool(ready))
        warning_reason = prepared.reason
        alert = sources['selfdriveState'].alertType
        current = self.params.get(MENU_TIME)
        menu_visible = type(current) is int and self.started <= current <= now and now - current < 1_000_000_000
        if not ready or now < self.neutral_until:
          self.cancel(now, 'VEHICLE_NOT_READY' if not ready else 'NEUTRAL_REARM')
          if ready:
            eligibility_reason = 'NEUTRAL_REARM'
        else:
          warning = prepared.warning
          if not menu_visible:
            self.manual = None
            self._cancel_adas('MENU_CLOSED')
          if warning is not None:
            self.manual = None  # Never queue a manual trial behind a warning.
            self._cancel_adas('WARNING_PRIORITY')
            key = (warning.episode, warning.sound_event)
            if key != self.runtime_key:
              audio = {Sound.NONE: 0, Sound.A_ONCE: 1, Sound.A_THREE: 2, Sound.A_REPEAT_BOUNDED: 3}[warning.sound]
              if audio and not self.proposal.begin_sound(warning.sound_event, now):
                audio = 0
              self.runtime_command = RuntimeCommand(0x30, self._token(), show=True, audio=audio,
                                                    level=warning.event != 'belowSteerSpeed')
              self.runtime_key = key
            command, self.reason = self.runtime_command, 'WARNING_REQUESTED_NOT_ACKNOWLEDGED'
          else:
            self.runtime_key = self.runtime_command = None
            if alert or prepared.reason in ('INVALID_OR_STALE', 'INVALID_SOURCE_STAMPS', 'OLD_OBSERVATION', 'CONFLICTING_OBSERVATION'):
              self.cancel(now, 'WARNING_OR_SOURCE_PREEMPTED')
            elif self.adas_armed:
              reason = self._adas_reason(cs, sm['carControl'], p, now)
              if reason != 'READY' or (self.adas_command is None and self.adas_inputs.arm_after is None):
                self._cancel_adas(reason if reason != 'READY' else 'ADAS_INPUT_INVALID')
                self.reason = 'ADAS_CANCELLED'
              else:
                if self.adas_command is None and self.adas_inputs.take_edge(now) is not None:
                  self.adas_command = RuntimeCommand(0x40, self._token(), hold=True)
                command = self.adas_command
                self.reason = 'ADAS_HOLD_NOT_ACKNOWLEDGED' if command else 'ADAS_WAIT_RELEASE_PRESS'
                self.adas_reason = self.reason
            elif self.manual is not None and now < self.manual_until:
              command, self.reason = self.manual, 'MANUAL_REQUESTED_NOT_ACKNOWLEDGED'
            else:
              self.manual = None
              self.reason = 'READY'
          # Requests are fresh per-controller/identity, and never interpreted as
          # the retired legacy schema. Even a busy request is consumed/dropped.
          if now >= self.poll_at:
            self.poll_at = now + 100_000_000
            pending = self.params.get(REQUEST)
            if pending is not None:
              required = {'action', 'issuedNs', 'controllerStartNs', 'firmwareIdentity', 'kind'}
              if (not isinstance(pending, dict) or set(pending) != required
                  or pending['action'] not in ('start', 'cancel') or type(pending['kind']) is not int
                  or type(pending['issuedNs']) is not int or type(pending['controllerStartNs']) is not int):
                raise ValueError('invalid_vehicle_trial_request')
              issued = pending['issuedNs']
              if issued > self.last_issued:
                self.last_issued = issued
                fresh = (self.invalid_before < issued <= now and now - issued < REQUEST_NS
                         and pending['controllerStartNs'] == self.started and pending['firmwareIdentity'] == list(identity))
                if fresh and pending['action'] == 'cancel':
                  self.manual = None
                  self._cancel_adas('CANCELLED')
                  if command is not None and command.kind != 0x30:
                    command = None
                  self.reason = 'CANCELLED' if command is None else self.reason
                elif fresh and menu_visible:
                  if pending['kind'] == 0x40:
                    reason = self._adas_reason(cs, sm['carControl'], p, now)
                    if command is not None or self.adas_armed or alert:
                      self.reason = 'BUSY_REQUEST_DROPPED'
                    elif reason != 'READY':
                      self.adas_reason, self.reason = reason, 'ADAS_NOT_READY'
                    else:
                      self.adas_inputs.arm(now + NEUTRAL_NS)
                      self.adas_armed = True
                      self.adas_reason = self.reason = 'ADAS_WAIT_RELEASE_PRESS'
                  elif pending['kind'] not in (0x21, 0x22):
                    self.reason = 'UNSUPPORTED_KIND'
                  elif command is not None or alert:
                    self.reason = 'BUSY_REQUEST_DROPPED'
                  elif not self._manual_ready(cs, sm['carControl'], p, now):
                    self.reason = 'PARK_DISENGAGED_REQUIRED'
                  else:
                    self.manual_until = issued + BOUND_NS
                    self.manual = RuntimeCommand(pending['kind'], self._token())
                    command, self.reason = self.manual, 'MANUAL_REQUESTED_NOT_ACKNOWLEDGED'
          if self.manual is not None and not self._manual_ready(cs, sm['carControl'], p, now):
            self.manual = None
            if command is not None and command.kind != 0x30:
              command = None
              self.reason = 'PARK_DISENGAGED_REQUIRED'
          if command is not None:
            eligibility_reason = 'WARNING_PRIORITY' if command.kind == 0x30 else ('ADAS_HOLD_NOT_ACKNOWLEDGED' if command.kind == 0x40 else 'MANUAL_ACTIVE')
          elif self.reason == 'WARNING_OR_SOURCE_PREEMPTED':
            eligibility_reason = 'WARNING_PRIORITY' if alert else 'WARNING_SOURCE_INVALID'
          elif not menu_visible:
            eligibility_reason = 'MENU_CLOSED'
          else:
            eligibility_reason = self._manual_reason(cs, sm['carControl'], p, now)
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError) as error:
      self.cancel(now, 'REQUEST_OR_STATE_ERROR')
      ready = False
      eligibility_reason = 'REQUEST_OR_STATE_ERROR'
      self.diagnostics.failed('successor_update', error, now)
      command = None
    manual_eligible = (available and ready and self.reason == 'READY' and menu_visible
                       and self._manual_ready(cs, sm['carControl'], p, now))
    adas_eligible = (available and ready and self.reason == 'READY' and menu_visible
                     and self._adas_reason(cs, sm['carControl'], p, now) == 'READY')
    byte_command, byte_status = self.byte_sweep.update(
      self, cp, cs, sm, now, identity=identity, identity_stamp=identity_stamp,
      ready=ready and now >= self.neutral_until, menu_visible=menu_visible,
      hud_command=command, warning_reason=warning_reason)
    status = dict(controllerStartNs=self.started, firmwareIdentity=list(identity) if identity else None,
                  supported=available, eligible=bool(manual_eligible), supportedKinds=[0x21, 0x22, 0x40] if available else [],
                  adasSupported=available, adasEligible=bool(adas_eligible), adasArmed=self.adas_armed,
                  adasState=self.adas_reason,
                  adasReason=self.adas_reason if self.adas_armed else (self._adas_reason(cs, sm['carControl'], p, now) if ready else eligibility_reason),
                  active=command is not None, kind=command.kind if command else None,
                  token=command.token if command else None, reason=self.reason,
                  eligibilityReason=eligibility_reason, pandaFaults=panda_faults, warningReason=warning_reason,
                  deadlineNs=self.manual_until if self.manual is not None else 0,
                  issuedNs=self.last_issued, completion='HOST_REQUEST_ONLY_NO_ECU_ACK')
    status['byteSweep'] = byte_status
    if byte_status['running']:
      status['eligible'] = status['adasEligible'] = False
    if status != self.last_status or now - self.published >= 500_000_000:
      try:
        if self.params.put(STATUS, dict(status, updatedNs=now)) not in (None, 0):
          raise OSError('Cannot publish successor trial status')
        self.last_status, self.published = status, now
      except (OSError, RuntimeError, ValueError) as error:
        self.cancel(now, 'STATUS_ERROR')
        self.diagnostics.failed('successor_status', error, now)
        return None
    self.state_diagnostics.observe(status, now)
    if byte_command is not None:
      from opendbc.car.landrover.warning_byte_can import VehicleTrialCommands
      return VehicleTrialCommands(command, byte_command)
    return command
