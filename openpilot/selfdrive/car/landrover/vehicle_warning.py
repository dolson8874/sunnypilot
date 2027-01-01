"""Defender build13 bridge into card's existing single HUD sender.

No executable request is restored after restart. Old test Params are never read.
Token consumption means a host output attempt, not FPGA/cluster acknowledgement.
"""
import time
from collections import deque
from itertools import islice

from opendbc.car.structs import car
from opendbc.can.dbc import DBC
from opendbc.car.landrover.values import CAR
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.warning_runtime import WarningProposal, Sound, SHORT_A_RULES, AUTOMATIC_RULES, LOW_SPEED, desired_rule
from opendbc.car.landrover.warning_runtime_can import RuntimeCommand, supported, extended_supported, warning_command, BOUND_NS
from opendbc.car.landrover.adas_hold import HoldInputs
from openpilot.selfdrive.car.landrover.warning_runtime import WarningInputPreparation
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics, WarningStateDiagnostics
from openpilot.selfdrive.car.landrover.warning_audio import automatic_enabled, replacement_supported, LEASE_NS, AudioRoutePublisher, routing_profiles

REQUEST = 'DefenderVehicleTrialRequest'
STATUS = 'DefenderVehicleTrialStatus'
MENU_TIME = 'DefenderVehicleTrialMenuTime'
TOKEN = 'DefenderWarningRuntimeToken'
FRESH_NS = 250_000_000
IDENTITY_NS = 3_000_000_000
REQUEST_NS = 500_000_000
NEUTRAL_NS = 200_000_000  # Existing receiver lease; not a stale-queue flush ACK.
# Fault history remains diagnostic. Current transport, configuration and
# per-trial context checks independently decide whether an output is possible.


class _WarningSources:
  """Per-call timestamps without creating cyclic types in GC-disabled card."""
  __slots__ = ('_alerts', '_events', 'logMonoTime')

  def __init__(self, events, alerts):
    self._events = events
    self._alerts = alerts
    self.logMonoTime = {'onroadEvents': events.logMonoTime['onroadEvents'], 'selfdriveState': alerts.logMonoTime['selfdriveState']}

  def all_checks(self, keys):
    # onroadEvents publishes on change as well as at 1Hz; a burst is valid.
    # Preparation still enforces its explicit age, timestamp and content checks.
    return (self._events.all_alive(['onroadEvents']) and self._events.all_valid(['onroadEvents'])
            and self._alerts.all_checks(['selfdriveState']))

  def __getitem__(self, key):
    return self._events[key] if key == 'onroadEvents' else self._alerts[key]


class VehicleWarningBridge:
  def __init__(self, params, *, started_ns=None, alert_source=None, clock=time.monotonic_ns, audio_store=None):
    self.gear_message = DBC('landrover_defender_2023').name_to_msg['GearPRND']
    self.hud_message = DBC('landrover_defender_2023').name_to_msg['HUD_OP_TO_FLEXRAY']
    self.gear_stamp, self.gear_park = None, False
    self.params = params
    self.started = time.monotonic_ns() if started_ns is None else started_ns
    self.alert_source = alert_source
    self.clock = clock
    self.notified_low = None
    self.profile = None
    self.adas_inputs = HoldInputs(self.started)
    self.adas_armed = False
    self.adas_command = None
    self.adas_reason = 'NOT_ARMED'
    self.adas_accepted_press_ns = None
    self.neutral_until = self.started + NEUTRAL_NS
    self.proposal = WarningProposal(low_pulse_ns=BOUND_NS, repeat_bound_ns=BOUND_NS, rules=SHORT_A_RULES)
    self.auto_enabled = None
    self.auto_poll_at = 0
    self.audio_context = None
    self.audio_event_stamp = 0
    self.audio_published = 0
    self.audio_active = False
    self.audio_receipt = None
    self.audio_routing_policy = None
    from openpilot.selfdrive.car.landrover.warning_audio_transport import AudioRouteMemory
    self.audio_store = AudioRouteMemory() if audio_store is None else audio_store
    self.audio_route = AudioRoutePublisher(self.audio_store, self.started)
    self.hud_sent = deque(maxlen=8)
    self.hud_transport = None
    self.hud_rejected_after = -1
    self.audio_failed_alerts = set()
    self.audio_sent = deque(maxlen=8)
    self.audio_echo = None
    self.preparation = WarningInputPreparation(self.proposal, started_ns=self.started,
                                              event_max_age_ns=1_500_000_000, alert_max_age_ns=FRESH_NS)
    self.manual = None
    self.manual_until = 0
    self.runtime_key = None
    self.runtime_command = None
    self.runtime_priority = 0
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
        if address == self.hud_message.address and bus in (129, 193):
          for sent, published in reversed(self.hud_sent):
            if data == sent and type(stamp) is int and published <= stamp <= now and 0 <= now - published < LEASE_NS:
              if bus == 193:
                self.hud_rejected_after = max(self.hud_rejected_after, published)
                self.hud_transport = None
              elif published > self.hud_rejected_after:
                self.hud_transport = published, stamp
              break
          for sent, published, alert in reversed(self.audio_sent):
            if (data == sent and type(stamp) is int and published <= stamp <= now
                and 0 <= now - published < LEASE_NS):
              if bus == 129:
                self.audio_echo = sent, published, stamp
              else:
                self.audio_echo = None
                self.notified_low = None
                self.audio_failed_alerts.add(alert)
                self.diagnostics.failed('warning_audio_tx_rejected', RuntimeError(), now)
              break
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
    self.runtime_priority = 0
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
    # Stock-ACC trial admission is independent of an existing LKAS session.
    # Do not enable/disable lateral controls here; openpilot longitudinal
    # actuation is still incompatible with this stock-ACC-only request.
    if cc.longActive:
      return 'DISENGAGE_REQUIRED'
    return 'READY'

  def _expired_low_notice(self, sources, prepared, now):
    """Only a completed, currently valid low-speed pulse can be background.

    A suppressed startup/recovery event has no intent and is not completion.
    Other warning/disable events retain priority even if not selected on screen.
    This permits fresh button preparation, never replay of a cancelled press.
    """
    if (prepared.warning is not None or prepared.reason != 'CONSUMED_UNTIL_CLEAR' or self.proposal.blocked
        or sources['selfdriveState'].alertType != f'{LOW_SPEED}/warning'):
      return False
    low = self.proposal.consumed.get(LOW_SPEED)
    if low is None or now < low.deadline_ns:
      return False
    return not any(any(getattr(event, flag, False) for flag in ('noEntry', 'userDisable', 'softDisable', 'immediateDisable')) or
                   (str(event.name) != LOW_SPEED and (str(event.name) in AUTOMATIC_RULES or getattr(event, 'warning', False)))
                   for event in sources['onroadEvents'])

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
    return _WarningSources(sm, self.alert_source)

  def _prepare_audio_routing(self, sources, sm, now, identity, identity_stamp, enabled, ready, byte_running):
    if (not enabled or not ready or sources is None or self.proposal.blocked
        or byte_running or self.manual is not None):
      return
    event_stamp, alert_stamp = (sources.logMonoTime[k] for k in ('onroadEvents', 'selfdriveState'))
    if (not sources.all_checks(['onroadEvents', 'selfdriveState'])
        or not self.started <= event_stamp <= now < event_stamp + 1_500_000_000
        or not self.started <= alert_stamp <= now < alert_stamp + FRESH_NS):
      return
    # Grant only profiles that the current runtime could accept. Recovery's
    # suppressed events, lower-priority guarded profiles and neutral are not
    # an authorization to silence a warning that the vehicle will not request.
    allowed = []
    priorities = {Sound.NONE: 0, Sound.A_ONCE: 1, Sound.A_LONG: 2, Sound.B_SHORT: 3, Sound.B_LONG: 4}
    for alert in routing_profiles(identity):
      name = alert.split('/')[0]
      if alert in self.audio_failed_alerts or (name in self.proposal.consumed and self.proposal.consumed[name] is None):
        continue
      if now < self.neutral_until:
        continue
      if extended_supported(identity) and self.runtime_command is not None and priorities[desired_rule(alert).sound] < self.runtime_priority:
        continue
      allowed.append(alert)
    low = self.proposal.consumed.get(LOW_SPEED)
    low_type = f'{LOW_SPEED}/warning'
    # A normal end-of-pulse neutral prohibits a NEW request, not continuation
    # of silence for a one-shot already delegated by this publisher. Current
    # context/transport leases remain required; a rejected/suppressed episode
    # cannot use this continuation, nor can a new client silently adopt it.
    sustain = [low_type] if (low_type not in self.audio_failed_alerts and replacement_supported(identity, low_type)
                            and ((low is not None and now >= low.deadline_ns)
                                 or (LOW_SPEED not in self.proposal.present and sources['selfdriveState'].alertType == low_type))) else []
    self.audio_routing_policy = {'observedNs': now, 'firmwareIdentity': list(identity), 'allowed': allowed,
                                 'sustain': sustain,
                                 'validUntilNs': min(now + LEASE_NS, event_stamp + 1_500_000_000,
                                                     alert_stamp + FRESH_NS, identity_stamp + IDENTITY_NS,
                                                     *(sm.logMonoTime[k] + FRESH_NS for k in ('carControl', 'pandaStates')))}

  def _publish_audio_route(self, now):
    grant = None
    if self.audio_routing_policy is not None and self.hud_transport is not None:
      sent, echoed = self.hud_transport
      until = min(self.audio_routing_policy['validUntilNs'], sent + LEASE_NS)
      if self.started <= sent <= echoed <= now < until:
        grant = dict(self.audio_routing_policy, validUntilNs=until)
    try:
      receipt = self.audio_receipt if self.audio_receipt is not None and now < self.audio_receipt['validUntilNs'] else None
      self.audio_route.publish(grant, receipt, now)
    except (OSError, RuntimeError, ValueError, TypeError) as error:
      self.diagnostics.failed('warning_audio_routing', error, now)

  def report_output(self, command, frames, now):
    """Match published HUDs with the existing Panda CAN TX echo.

    This is transport evidence only; no ECU/FPGA/speaker ACK exists.
    Keep the existing sender and use named DBC fields rather than raw offsets.
    """
    context = self.audio_context
    try:
      for address, data, bus in frames[:128]:
        if (bus == 1 and address == self.hud_message.address and len(data) == self.hud_message.size
            and defender_crc(data[1:5]) == self.hud_message.sigs['Lkas_checksum'].get_raw_value(data)):
          self.hud_sent.append((bytes(data), now))
      from opendbc.car.landrover.warning_byte_can import VehicleTrialCommands
      if isinstance(command, VehicleTrialCommands):
        command = command.hud
      notified = context is not None and context[0] is None
      if context is None or (not notified and command != context[0]) or now >= context[3]:
        self.audio_active = False  # The old receipt expires; do not queue a clear behind it.
        self.audio_sent.clear()
        self.audio_echo = None
        return
      expected = command.dbc_values() if not notified else {}
      for address, data, bus in (() if notified else frames[:128]):
        if (bus == 1 and address == self.hud_message.address and len(data) == self.hud_message.size
            and all(self.hud_message.sigs[name].get_raw_value(data) == value for name, value in expected.items())):
          self.audio_sent.append((bytes(data), now, context[1]))
      evidence = self.notified_low if notified else self.audio_echo
      if evidence is None:
        return
      sent, published, echoed = evidence[:3]
      if ((not notified and not 0 <= now - published < LEASE_NS) or not published <= echoed <= now
          or not all(self.hud_message.sigs[name].get_raw_value(sent) == value for name, value in expected.items())):
        return
      if now - self.audio_published < 100_000_000:
        return
      _, alert, stamp, deadline, identity = context
      token = self.notified_low[3] if notified else command.token
      if not notified and alert == 'belowSteerSpeed/warning':
        intent = self.proposal.consumed.get('belowSteerSpeed')
        if intent is not None:
          self.notified_low = (sent, published, echoed, token, intent.sound_event, intent.episode)
      episode, sound_event = (self.notified_low[5], self.notified_low[4]) if notified else self.runtime_key
      receipt = {'controllerStartNs': self.started, 'episode': episode, 'soundEvent': sound_event,
                 'eventNs': self.audio_event_stamp, 'firmwareIdentity': list(identity), 'alertType': alert,
                 'alertNs': stamp, 'outputNs': now, 'validUntilNs': min(now + LEASE_NS if notified else published + LEASE_NS, deadline), 'token': token,
                 'txPublishedNs': published, 'txEchoNs': echoed,
                 'basis': 'NOTIFIED_EVENT_ACTIVE_NO_ECU_ACK' if notified else 'PANDA_TX_ECHO_NO_ECU_ACK'}
      self.audio_receipt = receipt  # Evidence, not the audio routing authority.
      self.audio_published, self.audio_active = now, True
    except (OSError, RuntimeError, ValueError, TypeError, KeyError) as error:
      # No receipt renewal: soundd restores comma audio at the fixed deadline.
      self.diagnostics.failed('warning_audio_receipt', error, now)
      self.audio_routing_policy = None
      if context is not None:
        self.audio_failed_alerts.add(context[1])
    finally:
      self._publish_audio_route(now)

  def update(self, cp, cs, sm, now, *, identity, identity_stamp, controller_ready):
    command = None
    self.audio_routing_policy = None
    self.audio_context = None
    selected_alert = ''
    enabled = False
    available = supported(identity) and 0 <= now - identity_stamp < IDENTITY_NS
    ready = False
    menu_visible = False
    p = None
    eligibility_reason, warning_reason = 'NEW_FIRMWARE_REQUIRED', 'NOT_EVALUATED'
    panda_faults = []
    sources = None
    try:
      # Poll first. A message produced during this poll must be checked against
      # a clock sampled afterwards, not the caller's earlier card tick. Never
      # advance the clock to a source stamp or relax genuine future/age checks.
      if supported(identity):
        sources = self._sources(sm)
      now = self.clock()
      available = supported(identity) and 0 <= now - identity_stamp < IDENTITY_NS
      enabled = self.auto_enabled
      if enabled is None or now >= self.auto_poll_at:
        enabled = automatic_enabled(self.params)
        self.auto_poll_at = now + 100_000_000
      if enabled != self.auto_enabled:
        if self.auto_enabled is not None:
          self.proposal.blocked = True
          if self.runtime_command is not None and extended_supported(self.profile):
            self.neutral_until = now + NEUTRAL_NS
          self.runtime_key = self.runtime_command = None
          self.runtime_priority = 0
        self.auto_enabled = enabled
      if self.profile != (identity if available else None):
        self.hud_sent.clear()
        self.hud_transport = None
        self.audio_failed_alerts.clear()
        self.profile = identity if available else None
        self.cancel(now, 'IDENTITY_CHANGED')
        self.neutral_until = now + NEUTRAL_NS
        extended = extended_supported(self.profile)
        self.proposal = WarningProposal(low_pulse_ns=BOUND_NS, repeat_bound_ns=BOUND_NS,
                                        rules=AUTOMATIC_RULES if extended else SHORT_A_RULES,
                                        repeat_interval_ns=BOUND_NS if extended else None)
        self.preparation.proposal = self.proposal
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
        prepared = self.preparation.prepare(sources, now, source_epoch=self.started, onroad=bool(ready))
        if not self.proposal.blocked:
          self.audio_failed_alerts.intersection_update(f'{name}/{rule.alert_type}' for name, rule in AUTOMATIC_RULES.items()
                                                     if name in self.proposal.present)
        warning_reason = prepared.reason
        alert = sources['selfdriveState'].alertType
        selected_alert = alert
        self.audio_event_stamp = sources.logMonoTime['onroadEvents']
        low = self.proposal.consumed.get('belowSteerSpeed')
        if (not enabled or not ready or self.proposal.blocked or low is None
            or (self.notified_low is not None and self.notified_low[4] != low.sound_event)):
          self.notified_low = None
        current = self.params.get(MENU_TIME)
        menu_visible = type(current) is int and self.started <= current <= now and now - current < 1_000_000_000
        if not ready or now < self.neutral_until:
          self.cancel(now, 'VEHICLE_NOT_READY' if not ready else 'NEUTRAL_REARM')
          if ready:
            eligibility_reason = 'NEUTRAL_REARM'
        else:
          warning = prepared.warning if enabled else None
          if not enabled:
            self.proposal.blocked = True  # OFF/ON does not replay a held warning.
            warning_reason = 'AUTOMATIC_DISABLED'
          if not menu_visible:
            self.manual = None
          if warning is not None:
            self.manual = None  # Never queue a manual trial behind a warning.
            self._cancel_adas('WARNING_PRIORITY')
            key = (warning.episode, warning.sound_event)
            priority = {Sound.NONE: 0, Sound.A_ONCE: 1, Sound.A_LONG: 2, Sound.B_SHORT: 3,
                        Sound.B_LONG: 4}.get(warning.sound, 0)
            if (extended_supported(identity) and self.runtime_command is not None and key != self.runtime_key
                and priority < self.runtime_priority):
              # A lower profile cannot replace a guarded B profile in build15.
              # Let the existing HUD send canonical cancel before the new one;
              # comma audio remains available until its matching output receipt.
              self.runtime_key = self.runtime_command = None
              self.runtime_priority = 0
              self.neutral_until = now + NEUTRAL_NS
              self.reason = 'WARNING_DOWNGRADE_NEUTRAL'
            elif key != self.runtime_key:
              start_sound = warning.sound != Sound.NONE and self.proposal.begin_sound(warning.sound_event, now)
              self.runtime_command = warning_command(warning, self._token(), identity, start_sound=bool(start_sound))
              self.runtime_key = key
              self.runtime_priority = priority
            command = self.runtime_command
            if command is not None:
              self.reason = 'WARNING_REQUESTED_NOT_ACKNOWLEDGED'
            if command is not None and command.audio and warning.sound != Sound.NONE and replacement_supported(identity, alert):
              self.audio_context = (command, alert, sources.logMonoTime['selfdriveState'],
                                    min(warning.sound_deadline_ns, sources.logMonoTime['selfdriveState'] + FRESH_NS), identity)
          else:
            if extended_supported(identity) and self.runtime_command is not None:
              self.neutral_until = now + NEUTRAL_NS
            self.runtime_key = self.runtime_command = None
            self.runtime_priority = 0
            low_notice = self._expired_low_notice(sources, prepared, now)
            if low_notice:
              self.manual = None  # The exception is for physical ADAS, not a manual trial.
            if (alert and not low_notice) or prepared.reason in ('INVALID_OR_STALE', 'INVALID_SOURCE_STAMPS', 'OLD_OBSERVATION', 'CONFLICTING_OBSERVATION'):
              self.cancel(now, 'WARNING_OR_SOURCE_PREEMPTED')
            elif self.manual is not None and now < self.manual_until:
              command, self.reason = self.manual, 'MANUAL_REQUESTED_NOT_ACKNOWLEDGED'
            else:
              self.manual = None
              reason = self._adas_reason(cs, sm['carControl'], p, now)
              if reason != 'READY':
                self._cancel_adas(reason)
                self.reason = 'READY'
              elif self.adas_armed and self.adas_command is None and self.adas_inputs.arm_after is None:
                self._cancel_adas('ADAS_INPUT_INVALID')
                self.reason = 'ADAS_CANCELLED'
              else:
                # The physical button is the request. A menu or persisted
                # request cannot arm it. Every new eligible context requires
                # a fresh release followed by a press after the neutral bound.
                if not self.adas_armed:
                  self.adas_inputs.arm(now + NEUTRAL_NS)
                  self.adas_armed = True
                if self.adas_command is None:
                  edge = self.adas_inputs.take_edge(now)
                  if edge is not None:
                    self.adas_command = RuntimeCommand(0x40, self._token(), hold=True)
                    self.adas_accepted_press_ns = edge
                command = self.adas_command
                self.reason = 'ADAS_HOLD_NOT_ACKNOWLEDGED' if command else 'ADAS_WAIT_RELEASE_PRESS'
                self.adas_reason = self.reason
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
                if fresh and pending['kind'] not in (0x21, 0x22):
                  # Retired ADAS menu requests never create/cancel the
                  # independent physical-button lifecycle.
                  self.reason = 'UNSUPPORTED_KIND'
                elif fresh and pending['action'] == 'cancel':
                  self.manual = None
                  if command is not None and command.kind in (0x21, 0x22):
                    command = None
                  self.reason = 'CANCELLED' if command is None else self.reason
                elif fresh and menu_visible and now >= self.neutral_until:
                  if command is not None or alert:
                    self.reason = 'BUSY_REQUEST_DROPPED'
                  elif not self._manual_ready(cs, sm['carControl'], p, now):
                    self.reason = 'PARK_DISENGAGED_REQUIRED'
                  else:
                    self.manual_until = issued + BOUND_NS
                    self.manual = RuntimeCommand(pending['kind'], self._token())
                    command, self.reason = self.manual, 'MANUAL_REQUESTED_NOT_ACKNOWLEDGED'
          if self.manual is not None and not self._manual_ready(cs, sm['carControl'], p, now):
            self.manual = None
            if command is not None and command.kind not in (0x30, 0x31):
              command = None
              self.reason = 'PARK_DISENGAGED_REQUIRED'
          if command is not None:
            eligibility_reason = ('WARNING_PRIORITY' if command.kind in (0x30, 0x31)
                                  else 'ADAS_HOLD_NOT_ACKNOWLEDGED' if command.kind == 0x40 else 'MANUAL_ACTIVE')
          elif self.reason == 'WARNING_OR_SOURCE_PREEMPTED':
            eligibility_reason = 'WARNING_PRIORITY' if alert else 'WARNING_SOURCE_INVALID'
          elif not menu_visible:
            eligibility_reason = 'MENU_CLOSED'
          else:
            eligibility_reason = self._manual_reason(cs, sm['carControl'], p, now)
        # A confirmed one-shot is not a currently playing vehicle sound.
        # While the same fresh event remains present, avoid restarting the
        # device prompt when another selected alert temporarily hid it.
        if (ready and enabled and command is None and self.notified_low is not None and alert == 'belowSteerSpeed/warning'
            and warning_reason == 'CONSUMED_UNTIL_CLEAR'):
          self.audio_context = (None, alert, sources.logMonoTime['selfdriveState'],
                                min(sources.logMonoTime['onroadEvents'] + 1_500_000_000,
                                    sources.logMonoTime['selfdriveState'] + FRESH_NS), identity)
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError) as error:
      self.notified_low = None
      self.cancel(now, 'REQUEST_OR_STATE_ERROR')
      ready = False
      eligibility_reason = 'REQUEST_OR_STATE_ERROR'
      self.diagnostics.failed('successor_update', error, now)
      if desired_rule(selected_alert) is not None:
        self.audio_failed_alerts.add(selected_alert)
      command = None
    manual_eligible = (available and ready and now >= self.neutral_until and self.reason == 'READY' and menu_visible
                       and self._manual_ready(cs, sm['carControl'], p, now))
    adas_eligible = (available and ready and now >= self.neutral_until and self.adas_armed
                     and self.adas_reason in ('ADAS_WAIT_RELEASE_PRESS', 'ADAS_HOLD_NOT_ACKNOWLEDGED')
                     and self._adas_reason(cs, sm['carControl'], p, now) == 'READY')
    byte_command, byte_status = self.byte_sweep.update(
      self, cp, cs, sm, now, identity=identity, identity_stamp=identity_stamp,
      ready=ready and now >= self.neutral_until, menu_visible=menu_visible,
      hud_command=command, warning_reason=warning_reason)
    status = dict(controllerStartNs=self.started, firmwareIdentity=list(identity) if identity else None,
                  supported=available, eligible=bool(manual_eligible), supportedKinds=[0x21, 0x22] if available else [],
                  adasSupported=available, adasEligible=bool(adas_eligible), adasArmed=self.adas_armed,
                  adasState=self.adas_reason,
                  adasReason=self.adas_reason if ready else eligibility_reason,
                  adasInputReason=self._adas_reason(cs, sm['carControl'], p, now) if ready else eligibility_reason,
                  adasButtonPressNs=self.adas_inputs.button_press_ns, adasButtonPressCount=self.adas_inputs.button_press_count,
                  adasAcceptedPressNs=self.adas_accepted_press_ns,
                  active=command is not None, kind=command.kind if command else None,
                  token=command.token if command else None, reason=self.reason,
                  eligibilityReason=eligibility_reason, pandaFaults=panda_faults, warningReason=warning_reason,
                  deadlineNs=self.manual_until if self.manual is not None else 0,
                  issuedNs=self.last_issued, completion='HOST_REQUEST_ONLY_NO_ECU_ACK')
    status['byteSweep'] = byte_status
    rule = desired_rule(selected_alert)
    status['automaticEnabled'] = enabled
    status['requestedWarningProfile'] = rule.sound.value if rule is not None else None
    status['requestedProfileSupported'] = (available and rule is not None
                                           and (rule.sound == Sound.NONE or replacement_supported(identity, selected_alert)))
    status['audioReplacementBasis'] = 'PRESELECTED_ROUTING_LEASE_NO_SPEAKER_ACK'
    status['profileReason'] = ('FPGA_PROFILE_PENDING_KEEP_COMMA_AUDIO' if rule is not None and not status['requestedProfileSupported']
                               else 'BUILD15_A_B_PROFILES' if extended_supported(identity) and rule is not None
                               else 'CURRENT_SHORT_A_OR_SILENT' if rule is not None else 'NOT_MAPPED')
    if byte_status['running']:
      status['eligible'] = status['adasEligible'] = False
    if status != self.last_status or now - self.published >= 500_000_000:
      try:
        if self.params.put(STATUS, dict(status, updatedNs=now)) not in (None, 0):
          raise OSError('Cannot publish successor trial status')
        self.last_status, self.published = status, now
      except (OSError, RuntimeError, ValueError) as error:
        self.audio_routing_policy = None
        if desired_rule(selected_alert) is not None:
          self.audio_failed_alerts.add(selected_alert)
        self.cancel(now, 'STATUS_ERROR')
        self.diagnostics.failed('successor_status', error, now)
        return None
    try:
      self._prepare_audio_routing(sources, sm, now, identity, identity_stamp, enabled, ready, byte_status['running'])
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError) as error:
      self.audio_routing_policy = None
      self.diagnostics.failed('warning_audio_prepare', error, now)
    if not available:
      self.notified_low = None
    self.state_diagnostics.observe(status, now, source_stamps=sources.logMonoTime if sources is not None else None)
    if byte_command is not None:
      from opendbc.car.landrover.warning_byte_can import VehicleTrialCommands
      return VehicleTrialCommands(command, byte_command)
    return command
