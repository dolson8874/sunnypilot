"""Read-only Defender sound selection before selfdriveState publication."""
import time

from openpilot.cereal import log
from opendbc.car.landrover.values import CAR
from opendbc.car.landrover.warning_runtime import AUTOMATIC_RULES, desired_rule
from openpilot.selfdrive.car.landrover.warning_audio import VehicleWarningRouting, ENABLED, ROUTE
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningTestDiagnostics


class AudioParamsSnapshot:
  """One coherently swapped, read-only Params view for the 100Hz publisher."""
  def __init__(self, enabled=False, offroad=True, route=None):
    self.values = {ENABLED: enabled, 'IsOffroad': offroad, ROUTE: route}

  def get(self, key):
    return self.values.get(key)


class DefenderPublishedAudio:
  def __init__(self, cp, params, *, clock=time.monotonic_ns):
    self.enabled = cp.brand == 'landrover' and cp.carFingerprint == CAR.LANDROVER_DEFENDER_2023 and not cp.passive
    self.clock = clock
    self.params = params
    self.snapshot = AudioParamsSnapshot()
    self.routing = VehicleWarningRouting(self.snapshot, clock=clock) if self.enabled else None
    self.names = {name: getattr(log.OnroadEvent.EventName, name) for name in AUTOMATIC_RULES}
    self.comma_events = set()
    self.delegated_type = None
    self.reason = 'COMMA_NOT_SELECTED'
    self.diagnostics = WarningTestDiagnostics('published_warning_audio') if self.enabled else None
    if self.enabled:
      self.read_params()  # Constructed on the existing params thread, never on publish.

  def read_params(self):
    if self.enabled:
      try:
        snapshot = AudioParamsSnapshot(self.params.get(ENABLED), self.params.get('IsOffroad'))
      except (OSError, RuntimeError, ValueError, TypeError) as error:
        snapshot = AudioParamsSnapshot()
        self.diagnostics.failed('read_routing_params', error, self.clock())
      self.snapshot = snapshot  # The main thread never reads a half-updated view.

  def select(self, alert, events, sm=None):
    try:
      return self._select(alert, events, sm)
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError) as error:
      if self.routing is not None:
        self.routing.mute_until = 0
        if desired_rule(alert.alert_type) is not None:
          self.comma_events.add(alert.alert_type.split('/')[0])
        self.diagnostics.failed('select_sound', error, self.clock())
      self.reason = 'COMMA_SELECTION_ERROR'
      return alert.audible_alert

  def _select(self, alert, events, sm):
    original = alert.audible_alert
    if not self.enabled:
      return original
    now = self.clock()
    present = {name for name, enum in self.names.items() if enum in events.names}
    self.comma_events.intersection_update(present)
    selected = alert.alert_type
    from openpilot.selfdrive.car.landrover.warning_audio_transport import read_audio_state
    settings = self.snapshot
    snapshot = AudioParamsSnapshot(settings.get(ENABLED), settings.get('IsOffroad'), read_audio_state(sm, now))
    if self.routing.params is not snapshot:
      self.routing.params = snapshot
      self.routing.poll_at = self.routing.next_read = 0
    self.routing.update(selected, now, now, diagnose=False, continuing=self.delegated_type == selected)
    now = self.clock()
    name = selected.split('/')[0]
    held = name not in present and self.delegated_type == selected
    primary = self.routing.vehicle_primary(now) and (name in present or held) and name not in self.comma_events
    if name in self.comma_events:
      reason = 'COMMA_EVENT_FAILOVER'
    elif held and primary:
      reason = 'VEHICLE_HELD_SELECTED_ALERT'
    elif name not in present:
      reason = 'COMMA_NO_CURRENT_EVENT'
    else:
      reason = self.routing.reason
    if not primary and original != log.SelfdriveState.AudibleAlert.none and desired_rule(selected) is not None:
      # Once a real failure chose comma for this event, do not cut off a
      # one-shot mid-sound or switch back on a recovered lease. A fresh event
      # may delegate again. Hidden-by-priority is not an event clearance.
      self.comma_events.add(name)
    self.routing.diagnostics.observe(reason, selected if desired_rule(selected) is not None else 'OTHER', now)
    self.reason = reason
    self.delegated_type = selected if primary else None
    return log.SelfdriveState.AudibleAlert.none if primary else original
