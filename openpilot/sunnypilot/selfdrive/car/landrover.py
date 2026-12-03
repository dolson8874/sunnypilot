"""Land Rover checks at the host-to-Panda control boundary."""

from opendbc.car import structs


def rr2017_steering_ready(cp, sm, now_ns):
  if not sm.all_checks(['pandaStates']) or not 0 <= now_ns - sm.logMonoTime['pandaStates'] <= 250_000_000:
    return False
  states = sm['pandaStates']
  if len(states) != 1 or len(cp.safetyConfigs) != 1:
    return False
  panda, config = states[0], cp.safetyConfigs[0]
  return (panda.safetyModel == config.safetyModel == structs.CarParams.SafetyModel.landrover and
          panda.safetyParam == config.safetyParam and
          panda.alternativeExperience == cp.alternativeExperience and not panda.safetyRxChecksInvalid and
          not panda.heartbeatLost and panda.controlsAllowedLateral)
