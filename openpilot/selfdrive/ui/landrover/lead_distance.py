"""One read-only radarState.leadOne observation for numbers and projection."""
import math
from dataclasses import asdict, dataclass

from openpilot.selfdrive.ui.onroad.defender_radar import Target
from openpilot.selfdrive.ui.landrover.marker_diagnostics import LEAD_SOURCE_REVISION
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS


@dataclass(frozen=True)
class LeadObservation:
  distance_m: float | None = None
  relative_speed_mps: float | None = None
  lateral_m: float | None = None
  event_ns: int | None = None
  model_input_ns: int | None = None
  reason: str | None = 'NOT_OBSERVED'
  projection_reason: str | None = 'NOT_OBSERVED'
  radar_matched: bool | None = None

  @property
  def target(self):
    if self.reason is None and self.projection_reason is None:
      return Target(self.event_ns, self.distance_m, self.lateral_m, self.relative_speed_mps,
                    valid_until_ns=self.event_ns+SCAN_TIMEOUT_NS)
    return None

  def record(self):
    return {**asdict(self), 'source': 'radarState.leadOne', 'revision': LEAD_SOURCE_REVISION,
            'time_basis': 'Event.logMonoTime; model_input_ns is radarState.mdMonoTime; physical acquisition time unknown',
            'semantics': 'values used for UI; original radarState remains in rlog; not an independent CAN slot'}


def read_lead_one(sm, now_ns, started_frame=None):
  """Reuse the existing UI subscription, without changing radard or control."""
  stamp = model_stamp = None
  def rejected(reason):
    return LeadObservation(event_ns=stamp, model_input_ns=model_stamp, reason=reason, projection_reason=reason)
  try:
    if not sm.valid.get('radarState', False):
      return rejected('INVALID_RADAR_STATE')
    stamp = int(sm.logMonoTime['radarState']) or None
    if stamp is None or not 0 <= now_ns-stamp <= SCAN_TIMEOUT_NS:
      return rejected('STALE_RADAR_STATE')
    if started_frame is not None and getattr(sm, 'recv_frame', {}).get('radarState', -1) < started_frame:
      return rejected('OLD_ONROAD_RADAR_STATE')
    state = sm['radarState']
    model_stamp = int(getattr(state, 'mdMonoTime', 0)) or None
    if model_stamp is not None and (model_stamp > stamp or not 0 <= now_ns-model_stamp <= SCAN_TIMEOUT_NS):
      return rejected('STALE_RADAR_MODEL_INPUT')
    lead = state.leadOne
    if not lead.present:
      return rejected('NO_PROCESSED_LEAD')
    distance, speed, lateral = float(lead.dRel), float(lead.vRel), float(lead.yRel)
    if not math.isfinite(distance) or distance <= 0:
      return rejected('INVALID_PROCESSED_DISTANCE')
    speed = speed if math.isfinite(speed) else None
    lateral = lateral if math.isfinite(lateral) else None
    projection_reason = 'INVALID_PROCESSED_LATERAL' if lateral is None else 'INVALID_PROCESSED_SPEED' if speed is None else None
    return LeadObservation(distance, speed, lateral, stamp, model_stamp, None, projection_reason, getattr(lead, 'radar', None))
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return rejected('RADAR_STATE_UNAVAILABLE')
