"""The same live lane-preference edit guards for device UI and sunnylink."""
import math

BELOW_STEER_SPEED_WARNING = "belowSteerSpeed/warning"


def stationary_edit_allowed(sm, now: float) -> bool:
  if not all(sm.valid[s] and 0 <= now - sm.recv_time[s] <= .25 for s in ('carState', 'selfdriveState')):
    return False
  cs, ss = sm['carState'], sm['selfdriveState']
  return bool(cs.standstill and math.isfinite(cs.vEgo) and abs(cs.vEgo) <= .1 and cs.canValid and
              (str(ss.alertSize) == 'none' or ss.alertType == BELOW_STEER_SPEED_WARNING))


def driving_edit_allowed(sm, now: float) -> bool:
  services = ('carState', 'carControl', 'selfdriveState', 'selfdriveStateSP', 'modelV2')
  if not all(sm.valid[s] and 0 <= now - sm.recv_time[s] <= .25 for s in services):
    return False
  cs, cc, ss = sm['carState'], sm['carControl'], sm['selfdriveState']
  if (not cs.canValid or not math.isfinite(cs.vEgo) or cs.steerFaultTemporary or cs.steerFaultPermanent or
      cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or str(sm['modelV2'].meta.laneChangeState) != 'off'):
    return False
  mads = sm['selfdriveStateSP'].mads
  if str(ss.state) == 'overriding' or str(mads.state) in ('overriding', 'paused'):
    return False
  if ss.alertType == BELOW_STEER_SPEED_WARNING:
    return bool(ss.enabled or mads.enabled)
  return str(ss.alertSize) == 'none' and bool(cc.latActive)
