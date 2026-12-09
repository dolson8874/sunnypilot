"""Land Rover MADS input and safety policies."""

import os
import time

from opendbc.car import structs
from opendbc.car.landrover.values import CAR as LANDROVER, LandroverFlags, defender_acc_linked
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.cereal import custom, log
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.sunnypilot.selfdrive.car.landrover import defender_steering_ready

ButtonType = structs.CarState.ButtonEvent.Type
SafetyModel = structs.CarParams.SafetyModel
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName


def mads_time_ns(sm):
  return max(sm.logMonoTime.values()) if os.environ.get("REPLAY") else time.monotonic_ns()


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


def configure_defender_mads(cp, params) -> bool:
  if cp.brand != "landrover" or cp.carFingerprint != LANDROVER.LANDROVER_DEFENDER_2023:
    return False
  cp.flags &= ~LandroverFlags.DEFENDER_ACC_LINKED.value
  modes = (ALTERNATIVE_EXPERIENCE.ENABLE_MADS | ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE |
           ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE)
  cp.alternativeExperience &= ~modes
  enabled = params.get_bool("Mads")
  profile = LandroverFlags.FLEXRAY_HARNESS | LandroverFlags.CRUISE_HUD_BENCH
  linked = (enabled and cp.flags & profile == profile and not params.get_bool("DefenderLkasIndependent") and
            params.get_bool("MadsUnifiedEngagementMode"))
  if linked:
    cp.flags |= LandroverFlags.DEFENDER_ACC_LINKED.value
  for config in cp.safetyConfigs:
    if config.safetyModel == SafetyModel.landrover:
      config.safetyParam &= ~LandroverFlags.DEFENDER_ACC_LINKED.value
      if linked:
        config.safetyParam |= LandroverFlags.DEFENDER_ACC_LINKED.value
  if enabled:
    cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ENABLE_MADS
    steering_mode = 2 if linked else params.get("MadsSteeringMode", return_default=True)
    if steering_mode == 2:
      cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE
    elif steering_mode == 1:
      cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE
  return True


class LandroverMadsPolicy:
  def __init__(self, cp):
    self.cp = cp
    self.acc_linked = defender_acc_linked(cp)
    self.previous_acc = None
    self.previous_lkas = False
    self.pending_until_ns = 0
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
    if self.acc_linked:
      return lateral and defender_steering_ready(self.cp, sm, mads_time_ns(sm))
    if not self.rr2017 or not sm.all_checks(['pandaStates']):
      return False
    return any(panda.safetyModel == SafetyModel.landrover and
               (panda.controlsAllowedLateral if lateral else panda.controlsAllowed) for panda in sm['pandaStates'])

  def update_defender(self, cs, mads_enabled, events, events_sp, sm, now_ns):
    if not self.acc_linked:
      return
    button_request = events_sp.has(EventNameSP.lkasEnable) and not self.previous_lkas
    self.previous_lkas = bool(cs.canValid and cs.cruiseState.available)
    events_sp.remove(EventNameSP.lkasEnable)
    events_sp.remove(EventNameSP.silentLkasEnable)
    valid = cs.canValid and cs.cruiseState.available
    edge = valid and self.previous_acc is False and cs.cruiseState.enabled and not cs.blockPcmEnable
    self.previous_acc = bool(cs.cruiseState.enabled) if valid else None
    blocked = (not valid or not cs.cruiseState.enabled or cs.brakePressed or cs.regenBraking or
               events.contains(ET.NO_ENTRY) or events.contains(ET.IMMEDIATE_DISABLE) or
               events.contains(ET.USER_DISABLE) or events_sp.contains(ET.USER_DISABLE))
    if blocked:
      self.pending_until_ns = 0
      if mads_enabled:
        events_sp.add(EventNameSP.lkasDisable)
      return
    if edge or button_request:
      # One bounded wait per actual request; repeated ON reports cannot extend it.
      self.pending_until_ns = now_ns + 250_000_000
    ready = defender_steering_ready(self.cp, sm, now_ns)
    if self.pending_until_ns:
      if now_ns >= self.pending_until_ns:
        self.pending_until_ns = 0
      elif ready:
        self.pending_until_ns = 0
        events_sp.add(EventNameSP.lkasEnable)
    if mads_enabled and not ready:
      self.pending_until_ns = 0
      events_sp.add(EventNameSP.lkasDisable)
