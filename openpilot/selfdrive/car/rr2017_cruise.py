"""Range Rover Vogue 2017 stock ACC display and MADS release input."""

import time

from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.landrover.values import CAR, CanBus, DBC

SET_SPEED_MSG = "CR00"
GAP_MSG = "CR01"
FRESH_NS = 400_000_000  # Ten periods at the 25 Hz specified by the RR source.
GAP_LEVELS = (3, 2, 4, 1)
# Match the RR2017 Panda safety hook. ACC OFF must predate the CANCEL press.
ACC_FRESH_NS = 100_000_000
ACC_OFF_CONFIRM_NS = 100_000_000


def rr2017_can_time_ns():
  # pandad timestamps both CAN echoes and pandaStates using nanos_since_boot().
  return time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))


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


class RR2017StockCruise:
  def __init__(self, *, mads_cancel_release: bool = False):
    self.parser = CANParser(DBC[CAR.RANGEROVER_VOGUE_2017][Bus.pt], [(SET_SPEED_MSG, 25), (GAP_MSG, 25)], CanBus.UNDERBODY)
    messages = self.parser.dbc.name_to_msg
    self._display_sizes = {messages[name].address: messages[name].size for name in (SET_SPEED_MSG, GAP_MSG)}

    self.mads_cancel_release = mads_cancel_release
    self.lkas_release_requested = False
    self._acc_message = messages["CRUISE_CONTROL"]
    self._cancel_message = messages["CRUISE_ACC"]
    self._acc_on = self._acc_message.sigs["CRUISE_ON"]
    self._cancel_pressed = self._cancel_message.sigs["CruiseCancelRequestCandidate"]
    self._last_acc_ns = None
    self._acc_off_since_ns = None
    self._last_button_ns = None
    self._cancel_armed = False

  def update(self, can_packets, now_ns: int, *, can_valid: bool = True) -> tuple[float, int]:
    self.lkas_release_requested = False
    if self.mads_cancel_release:
      if can_valid:
        self._update_cancel_release(can_packets, now_ns)
      else:
        self._last_acc_ns = self._acc_off_since_ns = self._last_button_ns = None
        self._cancel_armed = False
    packets = [(stamp, [frame for frame in frames if frame[2] == CanBus.UNDERBODY and
                        self._display_sizes.get(frame[0]) == len(frame[1])]) for stamp, frames in can_packets]
    self.parser.update(packets)
    speed = self._fresh_value(SET_SPEED_MSG, 'VSetDist', now_ns)
    gap = self._fresh_value(GAP_MSG, 'GAP', now_ns)
    return (speed if speed is not None else 0.0,
            GAP_LEVELS[int(gap)] if gap is not None else 0)

  def _update_cancel_release(self, packets, now_ns: int):
    for stamp, frames in packets:
      if not 0 <= now_ns - stamp < FRESH_NS:
        continue
      for address, data, bus in frames:
        if bus != CanBus.UNDERBODY:
          continue

        if address == self._acc_message.address and len(data) == self._acc_message.size:
          if now_ns - stamp > ACC_FRESH_NS:
            continue
          if self._acc_on.get_raw_value(data):
            self._acc_off_since_ns = None
          elif (self._acc_off_since_ns is None or self._last_acc_ns is None or
                not 0 <= stamp - self._last_acc_ns <= ACC_FRESH_NS):
            self._acc_off_since_ns = stamp
          self._last_acc_ns = stamp
        elif address == self._cancel_message.address and len(data) == self._cancel_message.size:
          if self._last_button_ns is None or not 0 <= stamp - self._last_button_ns < FRESH_NS:
            self._cancel_armed = False
          self._last_button_ns = stamp
          if not self._cancel_pressed.get_raw_value(data):
            self._cancel_armed = True
          elif self._cancel_armed:
            self._cancel_armed = False
            # A press that cancels an active ACC session cannot also cancel MADS.
            if (self._last_acc_ns is not None and 0 <= stamp - self._last_acc_ns <= ACC_FRESH_NS and
                self._acc_off_since_ns is not None and stamp - self._acc_off_since_ns >= ACC_OFF_CONFIRM_NS):
              self.lkas_release_requested = True

  def _fresh_value(self, message: str, signal: str, now_ns: int) -> float | None:
    received = self.parser.ts_nanos[message][signal]
    if received and 0 <= now_ns - received < FRESH_NS:
      return self.parser.vl[message][signal]
    return None
