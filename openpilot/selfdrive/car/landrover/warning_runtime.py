"""Existing message -> semantic PC preparation; no subscriber or CAN sender.

Caller-supplied age budgets are PC inputs until the operational contract is
agreed. The 1Hz event stream and fast selected-alert stream keep separate ages.
The runtime bridge reuses this preparation; it does not grant firmware support.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class PreparedWarning:
  warning: object | None
  adas: object | None
  reason: str


class WarningInputPreparation:
  def __init__(self, proposal, *, started_ns, event_max_age_ns, alert_max_age_ns):
    if any(type(n) is not int or n <= 0 for n in (event_max_age_ns, alert_max_age_ns)):
      raise ValueError('explicit_source_age_budgets_required')
    if type(started_ns) is not int or started_ns < 0:
      raise ValueError('explicit_monotonic_start_required')
    self.proposal = proposal
    self.started_ns = started_ns
    self.event_max_age_ns, self.alert_max_age_ns = event_max_age_ns, alert_max_age_ns

  def prepare(self, sm, now_ns, *, source_epoch, onroad, adas=None, context=None):
    valid, names, selected = False, frozenset(), ''
    stamp = until = 0
    stamps = None
    try:
      event_stamp, alert_stamp = (sm.logMonoTime[key] for key in ('onroadEvents', 'selfdriveState'))
      valid = (type(now_ns) is int and type(source_epoch) is int
               and all(type(t) is int and self.started_ns <= t <= now_ns for t in (event_stamp, alert_stamp))
               and sm.all_checks(['onroadEvents', 'selfdriveState']))
      stamp = max(event_stamp, alert_stamp)
      stamps = (event_stamp, alert_stamp)
      until = min(event_stamp + self.event_max_age_ns, alert_stamp + self.alert_max_age_ns)
      events = sm['onroadEvents']
      if len(events) > 64:
        valid = False
      else:
        names = frozenset(str(event.name) for event in events)
      selected = sm['selfdriveState'].alertType
    except (KeyError, TypeError, ValueError, AttributeError):
      valid = False
    warning = self.proposal.evaluate(now_ns, source_epoch=source_epoch, observed_ns=stamp,
                                    valid_until_ns=until, present=names, selected_type=selected,
                                    valid=bool(valid), onroad=onroad, source_stamps=stamps)
    valid = valid and onroad is True and type(now_ns) is int and now_ns < until
    if adas is None:
      return PreparedWarning(warning, None, self.proposal.reason)
    # Any selected warning (including an unmapped, more urgent one) discards
    # a lower pending trial, rather than saving it to run after the warning.
    if not valid or warning is not None or selected:
      adas.cancel('WARNING_OR_SOURCE_PREEMPTED')
      return PreparedWarning(warning, None, 'WARNING_OR_SOURCE_PREEMPTED')
    intent = adas.tick(now_ns, context) if context is not None else None
    if context is None:
      adas.cancel('MISSING_CONTEXT')
    return PreparedWarning(None, intent, 'ADAS_PROPOSAL_ONLY' if intent is not None else adas.reason)
