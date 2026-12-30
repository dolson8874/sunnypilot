"""Local explicit byte sweep; no independent publisher, transport or auto-arm."""
from opendbc.car.landrover.warning_byte_sweep import ByteSweepPlan, ByteSweepRun
from opendbc.car.landrover.warning_byte_can import ByteRequest
from opendbc.car.landrover.warning_runtime_can import BUILD14, BUILD15
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics

REQUEST = 'DefenderByteSweepRequest'
TOKEN = 'DefenderByteSweepToken'


class VehicleByteSweep:
  def __init__(self, params, started_ns):
    self.params, self.started = params, started_ns
    self.run = ByteSweepRun()
    self.last_issued = self.invalid_before = started_ns - 1
    self.last_token = None
    self.last_identity = None
    self.poll_at = 0
    self.was_running = False
    self.cancel_until = 0
    self.last_record = None
    self.reason = 'BUILD14_REQUIRED'
    self.diagnostics = WarningTestDiagnostics('byte_sweep')

  def _token(self):
    if self.last_token is None:
      value = self.params.get(TOKEN)
      if value is not None and (type(value) is not int or not 0 <= value <= 255):
        raise ValueError('invalid_saved_byte_token')
      self.last_token = value or 255
    value = self.last_token % 255 + 1
    if self.params.put(TOKEN, value, block=True) not in (None, 0):
      raise OSError('Cannot reserve byte trial token')
    self.last_token = value
    return value

  def _reason(self, parent, cs, cc, p, now):
    reason = parent._manual_reason(cs, cc, p, now)
    if reason != 'READY':
      return reason
    # Reuse the existing named DBC observations. A filtered standstill alone
    # cannot prove that all four raw wheel inputs are current and zero.
    source = parent.adas_inputs
    for name, signals in (('WheelSpeedFront', ('SpeedLeft', 'SpeedRight')), ('WheelSpeedRear', ('SpeedLeft', 'SpeedRight')),
                          ('GasPedal_ON', ('GasPedalDriver',)), ('StopAndGo', ('BrakeDriver',))):
      sample = source.samples.get(name)
      if sample is None or not 0 <= now - sample[0] < 200_000_000:
        return 'BYTE_INPUT_EXPIRED'
      if any(source.by_name[name].sigs[s].get_raw_value(sample[1]) for s in signals):
        return 'BYTE_INPUT_NOT_STOPPED_OR_PEDAL'
    return 'READY'

  def update(self, parent, cp, cs, sm, now, *, identity, identity_stamp, ready, menu_visible, hud_command, warning_reason):
    supported = type(identity) is tuple and identity in (BUILD14, BUILD15) and 0 <= now - identity_stamp < 3_000_000_000
    command = None
    eligible = False
    try:
      reason = 'BUILD14_REQUIRED'
      if self.last_identity != (identity if supported else None):
        self.run.stop('IDENTITY_CHANGED')
        self.invalid_before = max(self.invalid_before, now)
        self.last_identity = identity if supported else None
      if supported:
        reason = 'BYTE_CONTEXT_NOT_READY'
        if ready and len(sm['pandaStates']) == 1:
          reason = self._reason(parent, cs, sm['carControl'], sm['pandaStates'][0], now)
        if not menu_visible:
          reason = 'MENU_CLOSED'
        if hud_command is not None or parent.adas_armed:
          reason = 'WARNING_OR_TRIAL_PRIORITY'
        if parent.reason == 'WARNING_OR_SOURCE_PREEMPTED' or warning_reason in (
            'INVALID_OR_STALE', 'INVALID_SOURCE_STAMPS', 'OLD_OBSERVATION', 'CONFLICTING_OBSERVATION'):
          reason = 'WARNING_OR_SOURCE_PREEMPTED'
      eligible = supported and ready and reason == 'READY'
      if self.run.running and not eligible:
        self.run.stop(reason)
        self.invalid_before = max(self.invalid_before, now)
      if now >= self.poll_at:
        self.poll_at = now + 100_000_000
        pending = self.params.get(REQUEST)
        if pending is not None:
          required = {'action', 'issuedNs', 'controllerStartNs', 'firmwareIdentity', 'plan'}
          if (not isinstance(pending, dict) or set(pending) != required or type(pending['issuedNs']) is not int
              or pending['action'] not in ('start', 'cancel') or type(pending['controllerStartNs']) is not int):
            raise ValueError('invalid_byte_sweep_request')
          issued = pending['issuedNs']
          if issued > self.last_issued:
            self.last_issued = issued
            fresh = (self.invalid_before < issued <= now and now - issued < 500_000_000
                     and pending['controllerStartNs'] == self.started and pending['firmwareIdentity'] == list(identity or ()))
            if fresh and pending['action'] == 'cancel':
              self.run.stop('CANCELLED')
            elif fresh and eligible and not self.run.running:
              fields = pending['plan']
              if not isinstance(fields, dict) or set(fields) != {'selector', 'payloadIndex', 'first', 'last', 'step'}:
                raise ValueError('invalid_byte_sweep_plan_fields')
              plan = ByteSweepPlan(fields['selector'], fields['payloadIndex'], fields['first'], fields['last'], fields['step'])
              self.run.start(plan, now, eligible=True, source_epoch=self.started)
      output = self.run.tick(now, eligible=eligible, source_epoch=self.started, allocate_token=self._token)
      if self.was_running and not self.run.running:
        self.cancel_until = now + 200_000_000
      if supported and (menu_visible or now < self.cancel_until):
        # A new, bounded neutral ends a prior case. Source failure/closed menu
        # never creates or resumes an active trial.
        until = min(now + 100_000_000, output.deadline_ns) if output.trial is not None else now + 100_000_000
        command = ByteRequest(output.trial, output.token, now, until)
      self.reason = self.run.reason if self.run.running or self.run.state in ('STOPPED', 'COMPLETE') else reason
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError) as error:
      self.run.stop('BYTE_REQUEST_OR_STATE_ERROR')
      self.invalid_before = max(self.invalid_before, now)
      eligible = False
      self.reason = 'BYTE_REQUEST_OR_STATE_ERROR'
      self.diagnostics.failed('byte_sweep_update', error, now)
      command = ByteRequest(None, 0, now, now + 100_000_000) if supported else None
    self.was_running = self.run.running
    plan = self.run.plan
    current = self.run.cases[self.run.index] if plan is not None and self.run.index >= 0 else None
    status = dict(supported=supported, eligible=bool(eligible and not self.run.running), running=self.run.running,
                  state=self.run.state, reason=self.reason, issuedNs=self.last_issued,
                  plan=plan.fields() if plan else None, permitted=len(self.run.cases),
                  excluded=len(plan.enumerate()[1]) if plan else 0, index=self.run.index,
                  value=current.value if current else None, mask=current.mask if current else None,
                  token=self.run.token, phaseStartedNs=self.run.phase_started, deadlineNs=self.run.deadline,
                  holdNs=2_000_000_000, completion='HOST_REQUEST_NOT_ECU_ACK')
    record_key = (self.last_issued, self.run.state, self.run.index, self.run.token)
    if record_key != self.last_record and (plan is not None or self.was_running):
      self.last_record = record_key
      try:
        self.diagnostics.logger('defender_byte_sweep_state', controllerStartNs=self.started, issuedNs=self.last_issued,
                                observedNs=now, plan=status['plan'], state=self.run.state, reason=self.reason,
                                index=self.run.index, value=status['value'], mask=status['mask'], token=self.run.token,
                                phaseStartedNs=self.run.phase_started, deadlineNs=self.run.deadline,
                                completion='HOST_REQUEST_NOT_ECU_ACK')
      except Exception:
        pass  # Optional state logging cannot affect card or CAN request lifetime.
    return command, status
