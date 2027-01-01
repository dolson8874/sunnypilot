"""Bounded, best-effort diagnostics; never an input to steering authorization."""

import math
from itertools import islice

from openpilot.selfdrive.selfdrived.events import ET


WINDOW_NS = 1_000_000_000
STATE_LIMIT = 2
LIFECYCLE_LIMIT = 8
MAX_EVENT_NAMES = 6
MAX_EVENTS_SCANNED = 32
MAX_COUNTER = (1 << 63) - 1


def age_ns(now, received):
  return now - received if received is not None and 0 < received <= now else None


class DefenderMadsDiagnostics:
  def __init__(self, logger):
    self.logger = logger
    self.context = None
    self.window = None
    self.state_count = self.lifecycle_count = 0
    self.record_seq = self.rate_limited = self.repeated = self.emit_failures = 0
    self.reported_counts = (0, 0, 0)
    self.first_rejection = True
    self.last_state = self.last_disable = None

  def observe(self, policy, cs, mads_enabled, events, events_sp, sm, now_ns, *, previous_acc, edge,
              button_request, braking, pause, blocked_reason, request_allowed):
    try:
      self.context = (policy, cs, mads_enabled, events, events_sp, sm, now_ns)
      rolled = self._roll_window(now_ns)
      counts = (self.rate_limited, self.repeated, self.emit_failures)
      if rolled and counts != self.reported_counts:
        self.emit('summary', reason='diagnostic_counts', low_priority=True)

      observed_rise = cs.cruiseState.enabled and previous_acc is not True
      source = 'button' if button_request else 'acc'
      attempt = edge or button_request
      if not mads_enabled and not policy.pending_until_ns:
        if attempt and (blocked_reason or not request_allowed):
          self.emit('reject', source=source, reason=blocked_reason or ('brake_pause' if pause else 'brake_at_request'),
                    request_basis='validated_edge' if edge and not button_request else 'lkas_event')
        elif observed_rise and not edge and not button_request:
          reason = ('uem_disabled' if not policy.uem else 'invalid_input' if not cs.canValid or not cs.cruiseState.available
                    else 'on_without_valid_off_edge')
          self.emit('reject', source='acc', reason=reason, request_basis='reported_rise_only')

      # Do not infer raw HUD OFF/UNKNOWN or actual controlsd latActive from these fields.
      below_speed = math.isfinite(cs.vEgo) and cs.vEgo <= policy.cp.minSteerSpeed
      event_key = ((tuple(islice(events.events, MAX_EVENTS_SCANNED)), tuple(islice(events_sp.events, MAX_EVENTS_SCANNED)))
                   if blocked_reason else ((), ()))
      state = (bool(cs.canValid), bool(cs.cruiseState.available), bool(cs.cruiseState.enabled), bool(cs.blockPcmEnable),
               bool(mads_enabled), bool(policy.pending_until_ns), bool(braking), bool(below_speed), blocked_reason,
               event_key)
      if state != self.last_state:
        self.last_state, self.last_disable = state, None
        phase = ('blocked' if blocked_reason else 'brake_pause' if pause and braking else 'mads_enabled'
                 if mads_enabled else 'waiting_for_panda' if policy.pending_until_ns else 'acc_reported_no_new_request'
                 if cs.cruiseState.enabled and cs.blockPcmEnable else 'acc_reported'
                 if cs.cruiseState.enabled else 'inactive_or_unknown')
        self.emit('state', phase=phase, reason=blocked_reason, low_priority=True)
    except Exception:
      # A broken diagnostic must not prevent the original policy from running.
      self.emit_failures = min(MAX_COUNTER, self.emit_failures + 1)

  @staticmethod
  def hud_state(sm, now_ns):
    try:
      stamp = sm.logMonoTime.get('carStateSP', 0)
      if not 0 < stamp <= now_ns < stamp + 200_000_000 or not sm.all_checks(['carStateSP']):
        return None
      hud = sm['carStateSP'].defenderHud
      if not hud.transportValid or not 0 < hud.receivedMonoTime <= stamp <= now_ns < hud.receivedMonoTime + 200_000_000:
        return None
      return str(hud.state), hud.receivedMonoTime
    except Exception:
      return None

  def timeout_reason(self, sm, now_ns):
    hud = self.hud_state(sm, now_ns)
    return 'hud_hold_new_request_blocked' if hud is not None and hud[0] == 'lateralHold' else 'timeout'

  def _roll_window(self, now_ns):
    window = now_ns // WINDOW_NS
    if self.window is None or window > self.window:
      self.window = window
      self.state_count = self.lifecycle_count = 0
      return True
    # Replay time going backwards must not replenish a logging budget.
    return False

  def _events(self, events, events_sp):
    names = []
    truncated = False
    relevant = (ET.NO_ENTRY, ET.IMMEDIATE_DISABLE, ET.USER_DISABLE)
    for prefix, group in (('', events), ('sp:', events_sp)):
      mapping = group.get_events_mapping()
      truncated |= len(group.events) > MAX_EVENTS_SCANNED
      for event in islice(group.events, MAX_EVENTS_SCANNED):
        if any(t in mapping.get(event, {}) for t in relevant):
          if len(names) < MAX_EVENT_NAMES:
            names.append((prefix + group.get_event_name(event))[:64])
          else:
            truncated = True
    return names, truncated

  def _snapshot(self):
    policy, cs, enabled, events, events_sp, sm, now_ns = self.context
    times = sm.logMonoTime
    car_ns, panda_ns = times.get('carState'), times.get('pandaStates')
    pandas = sm['pandaStates']
    panda = pandas[0] if len(pandas) == 1 else None
    config = policy.cp.safetyConfigs[0] if len(policy.cp.safetyConfigs) == 1 else None
    event_names, truncated = self._events(events, events_sp)
    hud = self.hud_state(sm, now_ns)
    return {'diagnostic_revision': 2, 'now_ns': now_ns, 'time_basis': 'host_monotonic_ns',
                'acc_reported_enabled': bool(cs.cruiseState.enabled), 'acc_available': bool(cs.cruiseState.available),
                'raw_hud_state': None, 'hud_received_ns': hud[1] if hud is not None else None,
                'hud_state': hud[0] if hud is not None else None, 'hud_state_source': 'carStateSP_classification',
                'can_valid': bool(cs.canValid), 'block_pcm_enable': bool(cs.blockPcmEnable),
                'mads_enabled_before_update': bool(enabled), 'uem': bool(policy.uem), 'brake_pressed': bool(cs.brakePressed),
                'regen_braking': bool(cs.regenBraking), 'v_ego_mps': cs.vEgo if math.isfinite(cs.vEgo) else None,
                'min_steer_speed_mps': policy.cp.minSteerSpeed, 'car_state_ns': car_ns, 'car_state_age_ns': age_ns(now_ns, car_ns),
                'panda_ns': panda_ns, 'panda_age_ns': age_ns(now_ns, panda_ns), 'panda_count': len(pandas),
                'panda_checks_ok': bool(sm.all_checks(['pandaStates'])),
                'panda_controls_allowed_lateral': bool(panda.controlsAllowedLateral) if panda is not None else None,
                'panda_safety_rx_invalid': bool(panda.safetyRxChecksInvalid) if panda is not None else None,
                'panda_heartbeat_lost': bool(panda.heartbeatLost) if panda is not None else None,
                'panda_safety_model': str(panda.safetyModel)[:32] if panda is not None else None,
                'panda_safety_param': int(panda.safetyParam) if panda is not None else None,
                'panda_alternative_experience': int(panda.alternativeExperience) if panda is not None else None,
                'expected_safety_param': int(config.safetyParam) if config is not None else None,
                'expected_alternative_experience': int(policy.cp.alternativeExperience),
                'pending_until_ns': policy.pending_until_ns or None, 'pending_from_acc': bool(policy.pending_from_acc),
                'blocking_events': event_names, 'events_truncated': truncated}

  def emit(self, action, *, low_priority=False, **fields):
    try:
      if self.context is None:
        return
      now_ns = self.context[-1]
      self._roll_window(now_ns)
      if action == 'disable':
        key = (fields.get('reason'), self.context[0].pending_started_ns)
        if key == self.last_disable:
          self.repeated = min(MAX_COUNTER, self.repeated + 1)
          return
        self.last_disable = key
      reserved = action == 'reject' and self.first_rejection
      if not reserved:
        if (self.state_count >= STATE_LIMIT if low_priority else self.lifecycle_count >= LIFECYCLE_LIMIT):
          self.rate_limited = min(MAX_COUNTER, self.rate_limited + 1)
          return
        if low_priority:
          self.state_count += 1
        else:
          self.lifecycle_count += 1
      if reserved:
        self.first_rejection = False
      self.record_seq = min(MAX_COUNTER, self.record_seq + 1)
      record = self._snapshot()
      record.update(action=action, record_seq=self.record_seq, rate_limited_total=self.rate_limited,
                    repeated_total=self.repeated, emit_failures_total=self.emit_failures)
      record.update(fields)
      self.logger.event('defender_mads_request', **record)
      # A successful logger call is not proof of IPC delivery or durable rlog storage.
      self.reported_counts = (self.rate_limited, self.repeated, self.emit_failures)
    except Exception:
      self.emit_failures = min(MAX_COUNTER, self.emit_failures + 1)
