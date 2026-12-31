"""Bounded diagnostics for the optional device-only warning test."""
from openpilot.common.swaglog import cloudlog


class WarningTestDiagnostics:
  INTERVAL_NS = 5_000_000_000

  def __init__(self, component, *, logger=None):
    self.component = component
    self.logger = cloudlog.event if logger is None else logger
    self.first = self.last = None
    self.count = self.suppressed = 0
    self.next_report = None
    self.active = self.pending_recovery = False

  def failed(self, stage, error, now):
    # Do not copy exception messages, parameter values, or device identifiers.
    record = {'stage': stage[:64], 'exception': type(error).__name__[:64],
              'errno': error.errno if isinstance(error, OSError) and type(error.errno) is int else None,
              'observedNs': now}
    if self.first is None:
      self.first = record
    self.last = record
    self.count += 1
    self.active, self.pending_recovery = True, False
    self._report(now, recovered=False)

  def recovered(self, now):
    if self.active or self.pending_recovery:
      self.active, self.pending_recovery = False, True
      if self._report(now, recovered=True):
        self.pending_recovery = False

  def _report(self, now, *, recovered):
    if self.next_report is not None and now < self.next_report:
      if not recovered:
        self.suppressed += 1
      return False
    self.next_report = now + self.INTERVAL_NS
    try:
      self.logger('defender_warning_test_io', component=self.component,
                  recovered=recovered, firstError=self.first, lastError=self.last,
                  failures=self.count, suppressed=self.suppressed, **({} if recovered else {'error': True}))
    except Exception:
      # Diagnostic transport failure cannot interrupt card or the settings UI.
      pass
    return True


class WarningStateDiagnostics:
  """Coalesce optional warning readiness changes; never log every card tick."""
  INTERVAL_NS = 5_000_000_000

  def __init__(self, *, logger=None):
    self.logger = cloudlog.event if logger is None else logger
    self.last = self.pending = self.first_pending = None
    self.next_report = 0
    self.transitions = self.coalesced = 0

  def observe(self, status, now, *, source_stamps=None):
    # Fixed state labels, fault enums and command provenance only. No Params,
    # exception messages, raw CAN or device identifiers enter this record.
    state = (status['reason'], status['eligibilityReason'], tuple(status['pandaFaults']),
             status['warningReason'], status['kind'], status['token'], status['eligible'], status.get('adasState'),
             status.get('automaticEnabled'), status.get('requestedWarningProfile'), status.get('requestedProfileSupported'),
             status.get('profileReason'), status.get('adasReason'), status.get('adasInputReason'),
             status.get('adasButtonPressNs'), status.get('adasButtonPressCount'), status.get('adasAcceptedPressNs'))
    if state != self.last:
      record = dict(reason=state[0], eligibilityReason=state[1], pandaFaults=list(state[2]),
                    warningReason=state[3], kind=state[4], token=state[5], eligible=state[6], adasState=state[7], observedNs=now,
                    automaticEnabled=state[8], requestedWarningProfile=state[9], requestedProfileSupported=state[10],
                    profileReason=state[11], adasReason=state[12], adasInputReason=state[13],
                    adasButtonPressNs=state[14], adasButtonPressCount=state[15], adasAcceptedPressNs=state[16],
                    sourceStamps=source_stamps)
      if self.pending is not None:
        self.coalesced += 1
      else:
        self.first_pending = record
      self.transitions += 1
      self.last, self.pending = state, record
    if self.pending is not None and now >= self.next_report:
      self.next_report = now + self.INTERVAL_NS
      try:
        self.logger('defender_vehicle_warning_state', first=self.first_pending, latest=self.pending,
                    transitions=self.transitions, coalesced=self.coalesced,
                    completion='HOST_STATE_NOT_ECU_ACK')
      except Exception:
        pass  # Logging cannot affect vehicle control or optional warning output.
      self.pending = self.first_pending = None


class WarningAudioDiagnostics:
  """Bounded published sound decisions, not acoustic output measurements."""
  def __init__(self, *, logger=None):
    self.logger = cloudlog.event if logger is None else logger
    self.last = self.first = self.latest = None
    self.next_report = 0
    self.changes = 0

  def observe(self, reason, selected, now):
    state = (reason, selected)
    if state != self.last:
      self.last = state
      record = {'reason': reason, 'selected': selected, 'observedNs': now}
      if self.first is None:
        self.first = record
      self.latest = record
      self.changes += 1
    if self.latest is not None and now >= self.next_report:
      self.next_report = now + 5_000_000_000
      try:
        self.logger('defender_vehicle_warning_audio', first=self.first, latest=self.latest,
                    changes=self.changes, basis='PUBLISHED_SOUND_FIELD_NOT_SPEAKER_ACK')
      except Exception:
        pass
      self.first = self.latest = None
