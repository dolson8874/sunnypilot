"""Selective device audio replacement; no vehicle sender or UI framework."""
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningAudioDiagnostics
from opendbc.car.landrover.warning_runtime import desired_rule
from openpilot.selfdrive.car.landrover.warning_audio import automatic_enabled, replacement_supported, ROUTE, LEASE_NS


class VehicleWarningAudio:
  """Poll only on the soundd main thread; the audio callback reads a deadline.

  Loss, malformed state, another alert, OFF and expiry leave normal comma
  sound enabled. No global volume or QuietMode changes, CAN decoder or sender.
  """
  def __init__(self, params):
    self.params = params
    self.poll_at = self.mute_until = 0
    self.route = None
    self.enabled = False
    self.selected_type = None
    self.diagnostics = WarningAudioDiagnostics()
    self.reason = 'FALLBACK_NO_CURRENT_RECEIPT'

  def update(self, selected_type, alert_stamp, now, *, valid=True):
    self._update(selected_type, alert_stamp, now, valid=valid)
    self.diagnostics.observe(self.reason, selected_type if desired_rule(selected_type) is not None else 'OTHER', now)

  def _update(self, selected_type, alert_stamp, now, *, valid):
    self.reason = 'FALLBACK_NO_CURRENT_RECEIPT'
    self.mute_until = 0
    if valid is not True:
      self.reason = 'FALLBACK_CURRENT_SOURCE_INVALID'
      return
    try:
      if now >= self.poll_at or selected_type != self.selected_type:
        self.poll_at = now + 100_000_000
        self.selected_type = selected_type
        self.enabled = automatic_enabled(self.params) and self.params.get('IsOffroad') is False
        self.route = self.params.get(ROUTE)
      r = self.route
      if not self.enabled or not isinstance(r, dict) or r.get('alertType') != selected_type:
        return
      identity = r.get('firmwareIdentity')
      if not isinstance(identity, list) or not replacement_supported(tuple(identity), selected_type):
        return
      keys = ('controllerStartNs', 'outputNs', 'validUntilNs', 'alertNs', 'token', 'txPublishedNs', 'txEchoNs', 'episode', 'soundEvent', 'eventNs')
      if any(type(r.get(k)) is not int for k in keys) or type(alert_stamp) is not int:
        return
      notified = r.get('basis') == 'NOTIFIED_EVENT_ACTIVE_NO_ECU_ACK' and selected_type == 'belowSteerSpeed/warning'
      if ((not notified and r.get('basis') != 'PANDA_TX_ECHO_NO_ECU_ACK') or not 0 <= r['token'] <= 255 or r['episode'] < 0 or r['soundEvent'] <= 0
          or not 0 <= r['controllerStartNs'] <= r['alertNs'] <= r['outputNs'] <= now < r['validUntilNs']
          or not r['controllerStartNs'] <= r['txPublishedNs'] <= r['txEchoNs'] <= r['outputNs']
          or (not notified and not now < r['txPublishedNs'] + LEASE_NS)
          or not r['controllerStartNs'] <= r['eventNs'] <= now < r['eventNs'] + 1_500_000_000
          or not r['alertNs'] <= alert_stamp <= now < alert_stamp + 250_000_000
          or r['validUntilNs'] - r['outputNs'] > LEASE_NS):
        return
      self.mute_until = min(r['validUntilNs'], alert_stamp + 250_000_000)
      self.reason = 'SUPPRESS_ALREADY_NOTIFIED' if notified else 'MUTE_CURRENT_TX_RECEIPT'
    except (OSError, RuntimeError, ValueError, TypeError):
      self.route = None
      self.reason = 'FALLBACK_RECEIPT_IO_ERROR'

  def muted(self, now):
    return now < self.mute_until
