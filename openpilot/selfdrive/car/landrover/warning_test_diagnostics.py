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
