"""Selective device audio replacement; no vehicle sender or UI framework."""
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

  def update(self, selected_type, alert_stamp, now, *, valid=True):
    self.mute_until = 0
    if valid is not True:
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
      keys = ('controllerStartNs', 'outputNs', 'validUntilNs', 'alertNs', 'token', 'txPublishedNs', 'txEchoNs')
      if any(type(r.get(k)) is not int for k in keys) or type(alert_stamp) is not int:
        return
      if (r.get('basis') != 'PANDA_TX_ECHO_NO_ECU_ACK' or not 0 <= r['token'] <= 255
          or not 0 <= r['controllerStartNs'] <= r['alertNs'] <= r['outputNs'] <= now < r['validUntilNs']
          or not r['controllerStartNs'] <= r['txPublishedNs'] <= r['txEchoNs'] <= r['outputNs']
          or not now < r['txPublishedNs'] + LEASE_NS
          or not r['alertNs'] <= alert_stamp <= now < alert_stamp + 250_000_000
          or r['validUntilNs'] - r['outputNs'] > LEASE_NS):
        return
      self.mute_until = min(r['validUntilNs'], alert_stamp + 250_000_000)
    except (OSError, RuntimeError, ValueError, TypeError):
      self.route = None

  def muted(self, now):
    return now < self.mute_until
