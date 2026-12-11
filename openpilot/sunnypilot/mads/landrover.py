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

  legacy = params.get("RR2017Mads")
  if legacy is not None:
    # Standard MADS becomes the sole switch. Explicitly disabled installations
    # remain disabled; never overwrite the saved UEM or brake selection.
    if legacy is False:
      params.put_bool("Mads", False, block=True)
    params.remove("RR2017Mads")
  cp.flags &= ~(LandroverFlags.RR2017_MADS | LandroverFlags.RR2017_MADS_ACC_DISABLED).value
  modes = (ALTERNATIVE_EXPERIENCE.ENABLE_MADS | ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE |
           ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE)
  cp.alternativeExperience &= ~modes
  enabled = params.get_bool("Mads")
  if enabled:
    cp.flags |= LandroverFlags.RR2017_MADS.value
    if not params.get_bool("MadsUnifiedEngagementMode"):
      cp.flags |= LandroverFlags.RR2017_MADS_ACC_DISABLED.value
    cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ENABLE_MADS
    mode = params.get("MadsSteeringMode", return_default=True)
    if type(mode) is not int or mode not in (0, 1, 2):
      mode = 2
    if mode == 2:
      cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE
    elif mode == 1:
      cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE
  for config in cp.safetyConfigs:
    if config.safetyModel != SafetyModel.landrover:
      continue
    config.safetyParam &= ~(LandroverFlags.RR2017_MADS | LandroverFlags.RR2017_STOCK_GAS_OVERRIDE |
                            LandroverFlags.RR2017_STOCK_DISENGAGE_ON_GAS | LandroverFlags.RR2017_MADS_ACC_DISABLED).value
    if enabled:
      config.safetyParam |= cp.flags & (LandroverFlags.RR2017_MADS | LandroverFlags.RR2017_MADS_ACC_DISABLED).value
    elif params.get_bool("DisengageOnAccelerator"):
      config.safetyParam |= LandroverFlags.RR2017_STOCK_DISENGAGE_ON_GAS.value
    else:
      config.safetyParam |= LandroverFlags.RR2017_STOCK_GAS_OVERRIDE.value
  return True


def configure_defender_mads(cp, params) -> bool:
  if cp.brand != "landrover" or cp.carFingerprint != LANDROVER.LANDROVER_DEFENDER_2023:
    return False
  cp.flags &= ~(LandroverFlags.DEFENDER_ACC_LINKED | LandroverFlags.DEFENDER_MADS_BUTTON_ONLY).value
  modes = (ALTERNATIVE_EXPERIENCE.ENABLE_MADS | ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE |
           ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE)
  cp.alternativeExperience &= ~modes
  # One-way migration: keep existing independent installations button-only.
  if params.get_bool("DefenderLkasIndependent"):
    params.put_bool("MadsUnifiedEngagementMode", False, block=True)
    params.remove("DefenderLkasIndependent")
  enabled = params.get_bool("Mads")
  profile = LandroverFlags.FLEXRAY_HARNESS | LandroverFlags.CRUISE_HUD_BENCH
  linked = enabled and cp.flags & profile == profile
  if linked:
    cp.flags |= LandroverFlags.DEFENDER_ACC_LINKED.value
    if not params.get_bool("MadsUnifiedEngagementMode"):
      cp.flags |= LandroverFlags.DEFENDER_MADS_BUTTON_ONLY.value
  for config in cp.safetyConfigs:
    if config.safetyModel == SafetyModel.landrover:
      config.safetyParam &= ~(LandroverFlags.DEFENDER_ACC_LINKED | LandroverFlags.DEFENDER_MADS_BUTTON_ONLY).value
      if linked:
        config.safetyParam |= cp.flags & (LandroverFlags.DEFENDER_ACC_LINKED | LandroverFlags.DEFENDER_MADS_BUTTON_ONLY).value
  if enabled:
    cp.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ENABLE_MADS
    steering_mode = params.get("MadsSteeringMode", return_default=True)
    if type(steering_mode) is not int or steering_mode not in (0, 1, 2):
      steering_mode = 2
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
    self.uem = self.acc_linked and not bool(cp.flags & LandroverFlags.DEFENDER_MADS_BUTTON_ONLY)
    self.pending_until_ns = 0
    self.rr2017 = cp.carFingerprint == LANDROVER.RANGEROVER_VOGUE_2017
    if self.rr2017:
      self.uem = bool(cp.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS) and not bool(cp.flags & LandroverFlags.RR2017_MADS_ACC_DISABLED)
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
    edge = cs.canValid and self.previous_acc is False and cs.cruiseState.enabled and not cs.blockPcmEnable
    self.previous_acc = bool(cs.cruiseState.enabled) if cs.canValid else None
    if not cs.canValid:
      self.acc_off_seen = False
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
    elif cs.cruiseState.enabled and not edge:
      events.remove(EventName.pcmEnable)
      events.remove(EventName.buttonEnable)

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
    button_request = events_sp.has(EventNameSP.lkasEnable)
    resume_request = events_sp.has(EventNameSP.silentLkasEnable)
    events_sp.remove(EventNameSP.lkasEnable)
    events_sp.remove(EventNameSP.silentLkasEnable)
    valid = cs.canValid and cs.cruiseState.available
    edge = self.uem and valid and self.previous_acc is False and cs.cruiseState.enabled and not cs.blockPcmEnable
    self.previous_acc = bool(cs.cruiseState.enabled) if valid else None
    disengage = bool(self.cp.alternativeExperience & ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE)
    pause = bool(self.cp.alternativeExperience & ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE)
    braking = cs.brakePressed or cs.regenBraking
    blocked = (not valid or (not cs.cruiseState.enabled and not mads_enabled and not button_request) or (disengage and braking) or
               events.contains(ET.NO_ENTRY) or events.contains(ET.IMMEDIATE_DISABLE) or
               events.contains(ET.USER_DISABLE) or events_sp.contains(ET.USER_DISABLE))
    if blocked:
      self.pending_until_ns = 0
      if mads_enabled:
        events_sp.add(EventNameSP.lkasDisable)
      return
    if pause and braking:
      self.pending_until_ns = 0
      if mads_enabled:
        events_sp.add(EventNameSP.silentLkasDisable)
      return
    if (edge or button_request) and not braking and not self.pending_until_ns:
      # One bounded wait per actual request; repeated ON reports cannot extend it.
      self.pending_until_ns = now_ns + 250_000_000
    ready = defender_steering_ready(self.cp, sm, now_ns)
    if pause and mads_enabled and resume_request and ready:
      events_sp.add(EventNameSP.silentLkasEnable)
    if self.pending_until_ns:
      if now_ns >= self.pending_until_ns:
        self.pending_until_ns = 0
      elif ready:
        self.pending_until_ns = 0
        events_sp.add(EventNameSP.lkasEnable)
    if mads_enabled and not ready:
      self.pending_until_ns = 0
      events_sp.add(EventNameSP.lkasDisable)
