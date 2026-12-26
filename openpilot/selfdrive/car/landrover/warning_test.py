"""Defender-only menu test bridge. Uses card's existing CAN input and sender."""
import math
import time
from itertools import islice

from opendbc.car.structs import car
from opendbc.car.landrover.values import CAR, CanBus
from opendbc.car.landrover.oem_warning_test import WarningTestCommand, WarningTestRequest, MAX_DURATION_NS
from openpilot.system.flexray_logd.diagnostics import decode_firmware, FirmwareIdentity
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR, lease

REQUEST = 'DefenderWarningTestRequest'
STATUS = 'DefenderWarningTestStatus'
SEQUENCE = 'DefenderWarningTestSequence'
MENU_TIME = 'DefenderWarningTestMenuTime'
SUPPORTED = FirmwareIdentity(2, 0, 0, 6)
FRESH_NS = 250_000_000
IDENTITY_NS = 3_000_000_000
REQUEST_NS = 500_000_000


def eligibility(cp, cs, cc, pandas, panda_stamp, control_stamp, now, *, onroad, supported):
  if cp is None or cp.carFingerprint != CAR.LANDROVER_DEFENDER_2023 or cp.passive or not onroad:
    return 'ONROAD_DEFENDER_REQUIRED'
  if not supported:
    return 'BUILD6_REQUIRED'
  if not all(type(t) is int and 0 <= now - t < FRESH_NS for t in (panda_stamp, control_stamp)):
    return 'STALE_STATE'
  if not cs.canValid or not cs.standstill or not math.isfinite(cs.vEgo) or abs(cs.vEgo) > .05 or cs.gearShifter != car.CarState.GearShifter.park:
    return 'PARK_REQUIRED'
  if cs.cruiseState.enabled or cc.enabled or cc.latActive or cc.longActive:
    return 'DISENGAGE_REQUIRED'
  if len(pandas) != 1 or len(cp.safetyConfigs) != 1:
    return 'PANDA_NOT_READY'
  p, config = pandas[0], cp.safetyConfigs[0]
  if (p.safetyModel != car.CarParams.SafetyModel.landrover or p.safetyModel != config.safetyModel or
      p.safetyParam != config.safetyParam or p.alternativeExperience != cp.alternativeExperience or
      p.safetyRxChecksInvalid or p.heartbeatLost or p.controlsAllowed or p.controlsAllowedLateral or len(p.faults)):
    return 'PANDA_NOT_READY'
  return 'READY'


def enqueue(params, action, now, *, controller_start, directory=STATE_DIR):
  """UI only: persist just the next sequence, never an executable START state."""
  if action not in ('start', 'cancel') or type(now) is not int or now < controller_start:
    raise ValueError('Invalid warning test request')
  with lease(directory / 'warning-test.lock'):
    last = params.get(SEQUENCE)
    if last is None:
      last = 0
    if type(last) is not int or not 0 <= last <= 255:
      raise ValueError('Invalid saved warning test sequence')
    sequence = (last + 1) & 255 if action == 'start' else last
    if action == 'start':
      if params.put(SEQUENCE, sequence, block=True) not in (None, 0):
        raise OSError('Cannot save warning test sequence')
    value = {'action': action, 'issuedNs': now, 'request': sequence, 'controllerStartNs': controller_start}
    if params.put(REQUEST, value, block=True) not in (None, 0):
      raise OSError('Cannot send warning test request')
  return value


class WarningTestBridge:
  def __init__(self, params, *, now_ns=None):
    self.params = params
    self.started = time.monotonic_ns() if now_ns is None else now_ns
    self.identity = None
    self.identity_stamp = 0
    self.request = WarningTestRequest()
    self.last_issued = self.started - 1
    self.invalid_before = self.started - 1
    self.poll_at = 0
    self.onroad = False
    self.menu_stamp = 0
    self.last_status = None
    self.published = 0
    self.reason = 'STARTING'

  def observe(self, packets, now):
    # Small read-only observation, with no additional subscriber or CAN copy.
    count = 0
    for stamp, frames in reversed(packets[-64:]):
      if not self.started <= stamp <= now or now - stamp >= FRESH_NS:
        continue
      for address, data, bus in reversed(frames):
        count += 1
        if count > 2048:
          return
        identity = decode_firmware(address, bus, data, CanBus.CAN2FLEXRAY)
        if identity is not None:
          if stamp > self.identity_stamp:
            if self.identity is not None and identity != self.identity:
              self.request.cancel('FIRMWARE_CHANGED')
            self.identity, self.identity_stamp = identity, stamp
          return

  def update(self, cp, cs, sm, now, *, controller_ready=True):
    supported = self.identity == SUPPORTED and 0 <= now - self.identity_stamp < IDENTITY_NS
    reason = 'STALE_STATE'
    io_error = False
    menu_visible = False
    panda_faults = []
    try:
      if now >= self.poll_at:
        self.poll_at = now + 100_000_000
        self.onroad = self.params.get('IsOffroad') is False
        self.menu_stamp = self.params.get(MENU_TIME) or 0
        pending = self.params.get(REQUEST)
      else:
        pending = None
      if sm.all_checks(['pandaStates', 'carControl']):
        if len(sm['pandaStates']) == 1:
          panda_faults = [str(fault) for fault in islice(sm['pandaStates'][0].faults, 3)]
        reason = eligibility(cp, cs, sm['carControl'], sm['pandaStates'], sm.logMonoTime['pandaStates'],
                             sm.logMonoTime['carControl'], now, onroad=self.onroad, supported=supported)
      menu_visible = type(self.menu_stamp) is int and 0 < self.menu_stamp <= now and now - self.menu_stamp < 1_000_000_000
      if not controller_ready:
        reason = 'CONTROLLER_NOT_READY'
      if not menu_visible:
        reason = 'MENU_CLOSED'
      if reason != 'READY':
        self.request.cancel(reason)
        self.invalid_before = max(self.invalid_before, now)
      if pending is not None:
        if (not isinstance(pending, dict) or set(pending) != {'action', 'issuedNs', 'request', 'controllerStartNs'} or
            type(pending['issuedNs']) is not int or type(pending['request']) is not int or
            not 0 <= pending['request'] <= 255 or type(pending['controllerStartNs']) is not int or
            pending['action'] not in ('start', 'cancel')):
          raise ValueError('Invalid warning test request')
        issued = pending['issuedNs']
        if self.last_issued < issued and self.invalid_before < issued <= now and pending['controllerStartNs'] == self.started:
          self.last_issued = issued
          if self.started <= issued <= now and now - issued < REQUEST_NS:
            if pending['action'] == 'cancel':
              self.request.cancel()
            elif reason == 'READY':
              self.request.start(now, supported=True, allowed=True, request_number=pending['request'],
                                 deadline_ns=issued + MAX_DURATION_NS)
      command = self.request.command(now, supported=supported, allowed=reason == 'READY')
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError):
      self.request.cancel('REQUEST_ERROR')
      self.invalid_before = max(self.invalid_before, now)
      reason, io_error = 'REQUEST_ERROR', True
      command = WarningTestCommand()
    self.reason = reason
    status = {'controllerStartNs': self.started, 'supported': supported, 'eligible': reason == 'READY' and not io_error,
              'eligibilityReason': reason,
              'pandaFaults': panda_faults,
              'reason': reason if reason != 'READY' else self.request.reason, 'active': self.request.deadline is not None,
              'deadlineNs': self.request.deadline or 0, 'request': self.request.request, 'issuedNs': self.last_issued}
    if status != self.last_status or (menu_visible and now - self.published >= 500_000_000):
      try:
        self.params.put(STATUS, dict(status, updatedNs=now))
        self.last_status, self.published = status, now
      except (OSError, RuntimeError, ValueError):
        # Optional test failure must not interrupt card or alter vehicle controls.
        self.request.cancel('STATUS_ERROR')
        self.invalid_before = max(self.invalid_before, now)
        return None
    return command if supported and not io_error else None
