"""Raw-capture suppression from card's existing live CAN identity observation.

No CAN publisher/subscriber, USB access or stored setting writes. A latched
pause prevents stale or missing identity from re-enabling clocks on a known
no-log image. It is not fresh firmware evidence or permission to run tests.
"""
from opendbc.car.landrover.warning_test_modes import BUILD6, BUILD7_TRIAL, firmware_key
from openpilot.selfdrive.car.landrover.warning_test import STATUS, IDENTITY_NS


class CaptureProfile:
  def __init__(self, params):
    self.params = params
    self.paused = False
    self.identity = None
    self.observed = 0
    self.epoch = 0
    self.poll_at = 0
    self.live_until = 0

  def poll(self, now_ns):
    if now_ns < self.poll_at:
      return
    self.poll_at = now_ns + 100_000_000
    try:
      value = self.params.get(STATUS)
    except (OSError, RuntimeError, ValueError):
      return
    if not isinstance(value, dict) or value.get('onroadDefender') is not True:
      return
    updated, observed, epoch = (value.get(n) for n in ('updatedNs', 'firmwareObservedNs', 'controllerStartNs'))
    if (any(type(n) is not int for n in (updated, observed, epoch)) or
        not 0 < epoch <= observed <= updated <= now_ns or
        now_ns - updated >= 1_500_000_000 or now_ns - observed >= IDENTITY_NS or
        epoch < self.epoch or (epoch == self.epoch and observed < self.observed)):
      return
    key = firmware_key(value.get('firmwareIdentity'))
    if key is None:
      return
    self.identity, self.observed, self.epoch = key, observed, epoch
    self.live_until = min(observed + IDENTITY_NS, updated + 1_500_000_000)
    if key == BUILD7_TRIAL:
      self.paused = True
    elif key in (BUILD6, (2, 0, 0, 5)):
      self.paused = False

  def reason(self, now_ns):
    return ('NO_RAW_WARNING_TRIAL' if self.identity == BUILD7_TRIAL and now_ns < self.live_until
            else 'FIRMWARE_CONFIRMATION_REQUIRED')
