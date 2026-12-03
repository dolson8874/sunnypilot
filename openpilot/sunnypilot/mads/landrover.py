"""Land Rover MADS input and safety policies."""

from opendbc.car import structs
from opendbc.car.landrover.values import CAR as LANDROVER, LandroverFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.cereal import custom, log

ButtonType = structs.CarState.ButtonEvent.Type
SafetyModel = structs.CarParams.SafetyModel
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName


def configure_rr2017_mads(cp, params) -> bool:
  if cp.carFingerprint != LANDROVER.RANGEROVER_VOGUE_2017:
    return False

  cp.alternativeExperience &= ~ALTERNATIVE_EXPERIENCE.ENABLE_MADS
  for config in cp.safetyConfigs:
    if config.safetyModel != SafetyModel.landrover:
      continue
    config.safetyParam &= ~(LandroverFlags.RR2017_MADS | LandroverFlags.RR2017_STOCK_GAS_OVERRIDE |
                            LandroverFlags.RR2017_STOCK_DISENGAGE_ON_GAS).value
    if params.get_bool("Mads") and params.get("RR2017Mads", return_default=True):
      cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ENABLE_MADS
      config.safetyParam |= LandroverFlags.RR2017_MADS.value
    elif params.get_bool("DisengageOnAccelerator"):
      config.safetyParam |= LandroverFlags.RR2017_STOCK_DISENGAGE_ON_GAS.value
    else:
      config.safetyParam |= LandroverFlags.RR2017_STOCK_GAS_OVERRIDE.value
  return True


class LandroverMadsPolicy:
  def __init__(self, cp):
    self.rr2017 = cp.carFingerprint == LANDROVER.RANGEROVER_VOGUE_2017
    self.lkas_button_only = cp.brand == "landrover" and bool(cp.flags & LandroverFlags.CRUISE_HUD_BENCH)
    self.acc_off_seen = False

  def handle_lkas_button(self, button, mads_enabled, events_sp) -> bool:
    if not (self.rr2017 and button.type == ButtonType.lkas and button.pressed):
      return False
    if mads_enabled:
      events_sp.remove(EventNameSP.silentLkasDisable)
      events_sp.add(EventNameSP.manualSteeringRequired)
    return True

  def enforce_acc_startup(self, cs, mads_enabled, events, events_sp) -> None:
    if not self.rr2017:
      return
    if cs.canValid and not cs.cruiseState.enabled:
      self.acc_off_seen = True
    if not cs.canValid or not self.acc_off_seen:
      events.remove(EventName.pcmEnable)
      events.remove(EventName.buttonEnable)
      events_sp.remove(EventNameSP.lkasEnable)
      events_sp.remove(EventNameSP.silentLkasEnable)
      if mads_enabled:
        events_sp.remove(EventNameSP.silentLkasDisable)
        events_sp.add(EventNameSP.manualSteeringRequired)

  def panda_reports_permission(self, sm, *, lateral=False) -> bool:
    if not self.rr2017 or not sm.all_checks(['pandaStates']):
      return False
    return any(panda.safetyModel == SafetyModel.landrover and
               (panda.controlsAllowedLateral if lateral else panda.controlsAllowed) for panda in sm['pandaStates'])
