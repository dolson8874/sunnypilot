"""Small host-output receipt, not an FPGA/cluster audio acknowledgement."""
from functools import lru_cache

from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningAudioDiagnostics
from opendbc.car.landrover.warning_runtime import Sound, desired_rule
from opendbc.car.landrover.warning_runtime_can import supported, extended_supported

ENABLED = 'DefenderVehicleHandsWarningEnabled'
ROUTE = 'DefenderVehicleWarningAudioRoute'
LEASE_NS = 200_000_000
POLL_NS = 100_000_000
PUBLISH_NS = 50_000_000  # Live carStateSP carries the existing cadence without filesystem handoff.
MIN_POLL_NS = 50_000_000  # Steady-state read spacing; expiry/new selection rechecks before publication.
ROUTING_VERSION = 2


@lru_cache(maxsize=8)
def routing_profiles(identity):
  from opendbc.car.landrover.warning_runtime import AUTOMATIC_RULES
  return tuple(f'{name}/{rule.alert_type}' for name, rule in AUTOMATIC_RULES.items()
               if replacement_supported(identity, f'{name}/{rule.alert_type}'))


class AudioRoutePublisher:
  """One bounded publisher for routing authority and separate TX evidence.

  Production uses an in-process store, then card's existing carStateSP stream.
  Routing precedes a new warning; a receipt remains transport evidence only.
  Never enqueue another write until the previous publication is observable.
  """
  def __init__(self, params, started):
    self.params, self.started = params, started
    self.pending = None
    self.next_write = 0
    self.empty = True

  def publish(self, grant, receipt, now):
    empty = grant is None and receipt is None
    if now < self.next_write or (empty and self.empty and self.pending is None):
      return
    self.next_write = now + PUBLISH_NS
    if self.pending is not None:
      stored = self.params.get(ROUTE)
      if not isinstance(stored, dict) or stored.get('publishedNs') != self.pending:
        if now - self.pending >= 1_000_000_000:
          raise OSError('Audio routing publication not persisted')
        return
      self.pending = None
    if empty and self.empty:
      return
    payload = {'version': ROUTING_VERSION, 'controllerStartNs': self.started, 'publishedNs': now,
               'routing': grant, 'receipt': receipt, 'basis': 'HOST_ROUTING_NOT_SPEAKER_ACK'}
    if self.params.put(ROUTE, payload) not in (None, 0):
      raise OSError('Cannot publish vehicle audio routing')
    self.pending = now
    self.empty = empty


def automatic_enabled(params):
  # Missing means the default ON; an explicit false remains false.
  value = params.get(ENABLED)
  return value is None or value is True


def replacement_supported(identity, selected_type):
  rule = desired_rule(selected_type)
  # Reuse the observed A/B patterns with the exact build15 selection contract.
  # Older three-pulse profiles are not the long A/M95+M97 contract.
  return (supported(identity) and all(type(n) is int for n in identity)
          and rule is not None and rule.sound != Sound.NONE
          and (extended_supported(identity) or rule.sound == Sound.A_ONCE))


class VehicleWarningRouting:
  """Choose the sound field on the event publisher's main thread.

  Loss, malformed state, another alert, OFF and expiry leave normal comma
  sound enabled. No global volume or QuietMode changes, CAN decoder or sender.
  """
  def __init__(self, params, *, clock=None):
    self.params = params
    self.clock = clock
    self.poll_at = self.mute_until = 0
    self.next_read = 0
    self.route = None
    self.enabled = False
    self.selected_type = None
    self.diagnostics = WarningAudioDiagnostics()
    self.reason = 'FALLBACK_NO_CURRENT_RECEIPT'
    self.controller_epoch = -1

  def update(self, selected_type, alert_stamp, now, *, valid=True, diagnose=True, continuing=False):
    # Do not expose an artificial unmute while Params I/O releases the GIL.
    # Changed/invalid selections immediately relinquish the old selection.
    if valid is not True or selected_type != self.selected_type:
      self.mute_until = 0
    try:
      deadline, reason = self._decision(selected_type, alert_stamp, now, valid, continuing)
    except (OSError, RuntimeError, ValueError, TypeError, KeyError):
      self.route = None
      deadline, reason = 0, 'FALLBACK_RECEIPT_IO_ERROR'
    self.mute_until = deadline  # Single sound-field decision; no callback mute.
    self.reason = reason
    if diagnose:
      self.diagnostics.observe(reason, selected_type if desired_rule(selected_type) is not None else 'OTHER', now)

  def _decision(self, selected_type, alert_stamp, now, valid, continuing):
    if valid is not True or type(alert_stamp) is not int or not 0 <= alert_stamp <= now < alert_stamp + 250_000_000:
      return 0, 'FALLBACK_CURRENT_SOURCE_INVALID'
    if desired_rule(selected_type) is None:
      return 0, 'FALLBACK_UNMAPPED_ALERT'
    # Renew before the cached deadline, not after a callback has unmuted.
    expiring = self.mute_until and self.mute_until - now <= POLL_NS
    expired = self.mute_until and now >= self.mute_until
    changed = selected_type != self.selected_type
    if (now >= self.next_read or expired or changed) and (now >= self.poll_at or changed or expiring):
      self.poll_at = now + POLL_NS
      self.next_read = now + MIN_POLL_NS
      self.selected_type = selected_type
      self.enabled = automatic_enabled(self.params) and self.params.get('IsOffroad') is False
      self.route = self.params.get(ROUTE)
    if self.clock is not None:
      now = self.clock()  # Params may publish/read while I/O releases the GIL.
      if not alert_stamp <= now < alert_stamp + 250_000_000:
        return 0, 'FALLBACK_CURRENT_SOURCE_INVALID'
    r = self.route
    if not self.enabled:
      return 0, 'FALLBACK_DISABLED_OR_OFFROAD'
    if not isinstance(r, dict):
      return 0, 'FALLBACK_NO_CURRENT_RECEIPT'
    if 'version' in r:
      return self._routing(r, selected_type, alert_stamp, now, continuing)
    if r.get('alertType') != selected_type:
      return 0, 'FALLBACK_NO_CURRENT_RECEIPT'
    return self._legacy(r, selected_type, alert_stamp, now)

  def _routing(self, r, selected_type, alert_stamp, now, continuing):
    if (type(r.get('version')) is not int or r['version'] != ROUTING_VERSION
        or r.get('basis') != 'HOST_ROUTING_NOT_SPEAKER_ACK'):
      return 0, 'FALLBACK_ROUTING_FORMAT'
    start, published = r.get('controllerStartNs'), r.get('publishedNs')
    if (type(start) is not int or type(published) is not int
        or not 0 <= start <= published <= now or start < self.controller_epoch):
      return 0, 'FALLBACK_ROUTING_EPOCH'
    self.controller_epoch = start
    grant = r.get('routing')
    if not isinstance(grant, dict):
      return 0, 'FALLBACK_ROUTING_UNAVAILABLE'
    observed, until = grant.get('observedNs'), grant.get('validUntilNs')
    if (type(observed) is not int or type(until) is not int
        or not start <= observed <= published <= now < until
        or not 0 < until - observed <= LEASE_NS or not start <= alert_stamp):
      return 0, 'FALLBACK_ROUTING_EXPIRED'
    identity, allowed, sustain = grant.get('firmwareIdentity'), grant.get('allowed'), grant.get('sustain', [])
    if (not isinstance(identity, list) or len(identity) != 4 or any(type(x) is not int for x in identity)
        or not isinstance(allowed, list) or len(allowed) > 16
        or any(not isinstance(x, str) for x in allowed) or len(set(allowed)) != len(allowed)
        or not isinstance(sustain, list) or len(sustain) > 1 or any(x != 'belowSteerSpeed/warning' for x in sustain)
        or any(x not in routing_profiles(tuple(identity)) for x in allowed + sustain)
        or (selected_type not in allowed and not (continuing and selected_type in sustain))
        or not replacement_supported(tuple(identity), selected_type)):
      return 0, 'FALLBACK_ROUTING_PROFILE'
    return min(until, alert_stamp + 250_000_000), ('VEHICLE_PRIMARY' if selected_type in allowed else 'VEHICLE_COMPLETED_SELECTED_ALERT')

  def _legacy(self, r, selected_type, alert_stamp, now):
    # Old producer compatibility only. Version2 never falls back to a receipt
    # when its routing authority is missing/revoked/expired.
    identity = r.get('firmwareIdentity')
    if not isinstance(identity, list) or not replacement_supported(tuple(identity), selected_type):
      return 0, 'FALLBACK_NO_CURRENT_RECEIPT'
    keys = ('controllerStartNs', 'outputNs', 'validUntilNs', 'alertNs', 'token', 'txPublishedNs', 'txEchoNs', 'episode', 'soundEvent', 'eventNs')
    if any(type(r.get(k)) is not int for k in keys) or type(alert_stamp) is not int:
      return 0, 'FALLBACK_NO_CURRENT_RECEIPT'
    if r['controllerStartNs'] < self.controller_epoch:
      return 0, 'FALLBACK_ROUTING_EPOCH'
    notified = r.get('basis') == 'NOTIFIED_EVENT_ACTIVE_NO_ECU_ACK' and selected_type == 'belowSteerSpeed/warning'
    if ((not notified and r.get('basis') != 'PANDA_TX_ECHO_NO_ECU_ACK') or not 0 <= r['token'] <= 255 or r['episode'] < 0 or r['soundEvent'] <= 0
        or not 0 <= r['controllerStartNs'] <= r['alertNs'] <= r['outputNs'] <= now < r['validUntilNs']
        or not r['controllerStartNs'] <= r['txPublishedNs'] <= r['txEchoNs'] <= r['outputNs']
        or (not notified and not now < r['txPublishedNs'] + LEASE_NS)
        or not r['controllerStartNs'] <= r['eventNs'] <= now < r['eventNs'] + 1_500_000_000
        or not r['alertNs'] <= alert_stamp <= now < alert_stamp + 250_000_000
        or r['validUntilNs'] - r['outputNs'] > LEASE_NS):
      return 0, 'FALLBACK_NO_CURRENT_RECEIPT'
    return min(r['validUntilNs'], alert_stamp + 250_000_000), ('SUPPRESS_ALREADY_NOTIFIED' if notified else 'MUTE_CURRENT_TX_RECEIPT')

  def muted(self, now):
    # Compatibility predicate only; soundd has no routing/callback mute hook.
    return self.vehicle_primary(now)

  def vehicle_primary(self, now):
    return now < self.mute_until
