"""Read-only identity and reminder policy; no vehicle/control or USB actions."""
from dataclasses import dataclass
import math

from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity

FRESH_SECONDS = 3.
# Explicitly identified predecessor releases, not an ordering of arbitrary build IDs.
UPGRADE_SOURCES_BY_TARGET = {
  (2, 0, 0, 15): frozenset(((2, 0, 0, 6), (2, 0, 0, 13), (2, 0, 0, 14))),
  (2, 0, 0, 14): frozenset(((2, 0, 0, 6), (2, 0, 0, 13))),
  (2, 0, 0, 13): frozenset(((2, 0, 0, 6), (2, 0, 0, 10), (2, 0, 0, 11))),
  (2, 0, 0, 0): frozenset(((1, 0, 0, 1), (1, 1, 0, 6))),
  (2, 0, 0, 1): frozenset(((1, 0, 0, 1), (1, 1, 0, 6), (2, 0, 0, 0))),
  (2, 0, 0, 2): frozenset(((1, 0, 0, 1), (1, 1, 0, 6), (2, 0, 0, 0), (2, 0, 0, 1))),
  (2, 0, 0, 3): frozenset(((1, 0, 0, 1), (1, 1, 0, 6), (2, 0, 0, 0), (2, 0, 0, 1), (2, 0, 0, 2))),
  (2, 0, 0, 4): frozenset(((1, 0, 0, 1), (1, 1, 0, 6), (2, 0, 0, 0), (2, 0, 0, 1), (2, 0, 0, 2), (2, 0, 0, 3))),
  (2, 0, 0, 5): frozenset(((1, 0, 0, 1), (1, 1, 0, 6), (2, 0, 0, 0), (2, 0, 0, 1), (2, 0, 0, 2), (2, 0, 0, 3), (2, 0, 0, 4))),
  (2, 0, 0, 6): frozenset(((1, 0, 0, 1), (1, 1, 0, 6), *((2, 0, 0, n) for n in range(6)))),
  # Only selected explicitly; build6 is also the manual restoration target.
  (2, 0, 0, 10): frozenset(((2, 0, 0, 5), (2, 0, 0, 6), (2, 0, 0, 7), (2, 0, 0, 9))),
}


def identity_key(identity):
  return (identity.major, identity.minor, identity.patch, identity.build_id)


def parse_identity(value):
  if (not isinstance(value, list) or len(value) != 4
      or any(type(v) is not int or not 0 <= v <= (255 if i < 3 else 0xffffffff) for i, v in enumerate(value))):
    return None
  return FirmwareIdentity(*value)


def classify(identity, target):
  key, expected = identity_key(identity), identity_key(target)
  if key == expected:
    return 'matching'
  if key in UPGRADE_SOURCES_BY_TARGET.get(expected, ()):
    return 'recommended'
  return 'newer' if key[:3] > expected[:3] else 'different'


@dataclass(frozen=True)
class Observation:
  identity: FirmwareIdentity
  stamp: float
  boot: str
  source: str = 'onroad'

  def as_dict(self):
    return {'identity': list(identity_key(self.identity)), 'stamp': self.stamp, 'boot': self.boot, 'source': self.source}


def restore_observation(value):
  if not isinstance(value, dict):
    return None
  identity = parse_identity(value.get('identity'))
  stamp, boot = value.get('stamp'), value.get('boot')
  if identity is None or type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp < 0 or not isinstance(boot, str):
    return None
  source = value.get('source', 'onroad')
  return Observation(identity, stamp, boot, source) if source in ('onroad', 'menu') else None


class UpdatePolicy:
  def __init__(self, target, bus, boot, saved=None):
    self.target, self.bus, self.boot = target, bus, boot
    self.record = self.pending = None
    self.onroad = False
    self.cycle = 0
    self.onroad_shown = self.offroad_dismissed = False
    self.candidate = None
    self.candidate_stamp = -1.
    self.candidate_count = 0
    self.conflict_until = 0.
    self.conflicting = False
    self.completed_at = -1.
    self.started_at = 0.
    self.menu_since = None
    self.revision = 0
    if (isinstance(saved, dict) and saved.get('schema') == 1 and type(saved.get('bus')) is int
        and saved['bus'] == bus and parse_identity(saved.get('target')) == target):
      self.record = restore_observation(saved.get('record'))
      pending = restore_observation(saved.get('pending'))
      self.pending = pending if pending is not None and classify(pending.identity, target) == 'recommended' else None
      if saved.get('boot') == boot:
        self.onroad = saved.get('onroad') is True
        self.cycle = saved.get('cycle', 0) if type(saved.get('cycle')) is int and saved['cycle'] >= 0 else 0
        self.onroad_shown = saved.get('onroad_shown') is True
        self.offroad_dismissed = saved.get('offroad_dismissed') is True

  def transition(self, onroad, now=0.):
    if onroad == self.onroad:
      return
    self.onroad = onroad
    self.menu_since = None
    if onroad:
      self.cycle += 1
      self.started_at = now
      self.onroad_shown = self.offroad_dismissed = False
      self.candidate = None
      self.candidate_count = 0
      self.candidate_stamp = -1.
      self.conflicting = False
      self.conflict_until = 0.
    self.revision += 1

  def accept(self, identity, stamp, now):
    return self.onroad and self._accept(identity, stamp, now, self.started_at, 'onroad')

  def begin_menu_check(self, since):
    self.menu_since = since
    self.candidate, self.candidate_count, self.candidate_stamp = None, 0, -1.
    self.conflicting, self.conflict_until = False, 0.

  def end_menu_check(self):
    if self.menu_since is not None:
      self.menu_since = None
      self.candidate, self.candidate_count, self.candidate_stamp = None, 0, -1.
      self.conflicting, self.conflict_until = False, 0.

  def accept_menu(self, identity, stamp, now):
    if self.onroad or self.menu_since is None:
      return False
    return self._accept(identity, stamp, now, self.menu_since, 'menu')

  def _accept(self, identity, stamp, now, since, source):
    if (not all(type(v) in (int, float) and math.isfinite(v) for v in (stamp, now, since))
        or not 0 <= since <= stamp <= now or now-stamp >= FRESH_SECONDS
        or stamp <= max(self.candidate_stamp, self.completed_at)):
      return False
    if identity != self.candidate:
      if self.candidate is not None and stamp-self.candidate_stamp < FRESH_SECONDS:
        self.conflict_until = stamp + FRESH_SECONDS
        self.conflicting = True
      self.candidate, self.candidate_count = identity, 1
    elif stamp-self.candidate_stamp >= FRESH_SECONDS:
      self.candidate_count = 1
    else:
      self.candidate_count += 1
    self.candidate_stamp = stamp
    if self.candidate_count < 2 or now < self.conflict_until:
      return False
    previous = self.record.identity if self.record else None
    previous_source = self.record.source if self.record else None
    previous_pending = self.pending
    self.record = Observation(identity, stamp, self.boot, source)
    self.conflicting = False
    if classify(identity, self.target) != 'recommended':
      self.pending = None
    elif source == 'onroad':
      self.pending = self.record
    if identity != previous:
      self.onroad_shown = self.offroad_dismissed = False
    if identity != previous or source != previous_source or self.pending != previous_pending:
      self.revision += 1
    return True

  def completed(self, stamp):
    if stamp <= self.completed_at:
      return
    self.completed_at = stamp
    self.pending = None
    self.candidate = None
    self.candidate_count = 0
    self.conflicting = False
    self.revision += 1

  def live_state(self, now):
    if self.bus not in range(4):
      return 'disabled'
    if self.conflicting:
      return 'conflicting'
    if self.record is None or self.record.boot != self.boot or self.record.stamp <= self.completed_at:
      return 'waiting'
    if not 0 <= now-self.record.stamp < FRESH_SECONDS:
      return 'stale'
    # A cached observation is never live evidence after restarting the observer.
    if self.candidate_count < 2 or self.candidate != self.record.identity:
      return 'waiting'
    return classify(self.record.identity, self.target)

  def onroad_due(self, now):
    return self.onroad and not self.onroad_shown and self.live_state(now) == 'recommended'

  def offroad_due(self):
    return not self.onroad and self.pending is not None and not self.conflicting and not self.offroad_dismissed

  def acknowledge(self, stage):
    if stage == 'onroad':
      self.onroad_shown = True
    elif stage == 'offroad':
      self.offroad_dismissed = True
    else:
      raise ValueError('Unknown notification stage')
    self.revision += 1

  def as_dict(self):
    return {'schema': 1, 'bus': self.bus, 'target': list(identity_key(self.target)), 'boot': self.boot,
            'onroad': self.onroad, 'cycle': self.cycle, 'onroad_shown': self.onroad_shown,
            'offroad_dismissed': self.offroad_dismissed,
            'record': self.record.as_dict() if self.record else None, 'pending': self.pending.as_dict() if self.pending else None}
