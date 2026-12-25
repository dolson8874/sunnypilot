"""Bounded drive-start/menu CAN observation and deferred reminder storage."""
from collections import deque
from dataclasses import dataclass, replace
import hashlib
import json
import math
from pathlib import Path
import threading
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.landrover.fpga.maintenance import ACTIVE_PHASES, STATE_DIR, boot_id, read_status, write_json
from openpilot.selfdrive.car.landrover.fpga.confirmation import PENDING_PHASES, confirm_pending
from openpilot.selfdrive.car.landrover.fpga.update_policy import UpdatePolicy, FRESH_SECONDS, classify
from openpilot.selfdrive.car.landrover.fpga.worker import EXPECTED_RELEASE, load_release, defender_selected
from openpilot.selfdrive.car.landrover.fpga.releases import DEFAULT_RELEASE_ID, get_release, selected_release
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity, decode_firmware
from opendbc.car.landrover.values import CAR, CanBus

TARGET = FirmwareIdentity(*(int(v) for v in EXPECTED_RELEASE['firmware_version'].split('.')), EXPECTED_RELEASE['build_id'])
CHECK_SECONDS = 10.
FIRMWARE_BUS = CanBus.CAN2FLEXRAY


@dataclass(frozen=True)
class NoticeView:
  enabled: bool = False
  state: str = 'disabled'
  bus: int = -1
  target: FirmwareIdentity = TARGET
  current: FirmwareIdentity | None = None
  pending: FirmwareIdentity | None = None
  age: float | None = None
  historical: bool = True
  onroad: bool = False
  onroad_due: bool = False
  offroad_due: bool = False
  cycle: int = 0
  error: str = ''
  check_state: str = 'idle'
  update_phase: str = ''
  observation_mode: str = 'onroad'
  identity_source: str = 'onroad'
  check_started: float = 0.
  menu_visible: bool = False


class IdentityReceiver:
  def __init__(self, bus, directory=STATE_DIR, *, release_id=DEFAULT_RELEASE_ID):
    self.bus, self.directory = bus, Path(directory)
    self.release = get_release(release_id)
    self.active = False
    self.until = None
    self.stop_event = threading.Event()
    self.lock = threading.Lock()
    self.events = deque(maxlen=16)
    self.dropped = 0
    self.pending_save = None
    self.pending_confirmation = None
    self.saved = None
    self.receipt = {}
    self.manifest_hash = ''
    self.error = ''
    self.ready = False
    self.thread = threading.Thread(target=self._run, name='defender_fpga_identity', daemon=True)
    self.thread.start()

  def save(self, value):
    with self.lock:
      self.pending_save = value  # One latest state, never an unbounded disk queue.

  def drain(self):
    with self.lock:
      events = tuple(self.events)
      self.events.clear()
    return events

  def confirm(self, onroad_since, observation=None):
    with self.lock:
      self.pending_confirmation = (onroad_since, observation)

  def stop(self):
    self.active = False
    self.stop_event.set()

  def _flush(self):
    with self.lock:
      value, self.pending_save = self.pending_save, None
      confirmation, self.pending_confirmation = self.pending_confirmation, None
    if value is not None:
      try:
        write_json(self.directory / 'identity-observation.json', value)
      except (OSError, ValueError):
        cloudlog.exception('Defender FPGA identity history could not be saved')
    if confirmation is not None:
      try:
        since, observation = confirmation
        confirm_pending(self.directory, self.manifest_hash, self.bus, boot_id(), time.monotonic(), since, observation)
      except BlockingIOError:
        pass  # A new explicit maintenance job owns the receipt.
      except (OSError, ValueError, TypeError):
        cloudlog.exception('Defender FPGA onroad confirmation could not be saved')

  def _run(self):
    sock = None
    try:
      from openpilot.cereal import messaging
      from openpilot.common.realtime import drop_realtime
      drop_realtime()
      # Hashing stays off the UI thread; the choice is frozen for this receiver.
      assets, _, _ = load_release(release_id=self.release.id)
      self.manifest_hash = hashlib.sha256(assets[0]).hexdigest()
      try:
        with (self.directory / 'identity-observation.json').open('rb') as f:
          value = json.loads(f.read(16385))
        if isinstance(value, dict) and value.get('release') == self.release.image_sha256:
          self.saved = value
      except (OSError, ValueError):
        pass
      self.ready = True
      last_io = -math.inf
      while not self.stop_event.is_set():
        observing = self.active and (self.until is None or time.monotonic() < self.until)
        if observing:
          if sock is None:
            sock = messaging.sub_sock('can', conflate=False)
          start = time.monotonic()
          for _ in range(64):
            event = messaging.recv_one_or_none(sock)
            if event is None:
              break
            now = time.monotonic()
            stamp = event.logMonoTime / 1e9
            if event.valid and event.which() == 'can' and 0 <= now-stamp < FRESH_SECONDS:
              for frame in event.can:
                if frame.address == 0x1FA and frame.src == self.bus and len(frame.dat) == 8:
                  identity = decode_firmware(frame.address, frame.src, bytes(frame.dat), self.bus)
                  if identity is not None:
                    with self.lock:
                      self.dropped += len(self.events) == self.events.maxlen
                      self.events.append((identity, stamp))
            if now-start >= .005:
              break
        elif sock is not None:
          sock = None  # Reopen for the next drive/menu check without an old backlog.
        now = time.monotonic()
        if now-last_io >= 1.:
          self._flush()
          self.receipt = read_status(self.directory)
          last_io = now
        self.stop_event.wait(.05 if observing else 1.)
    except Exception as error:
      self.error = str(error)[:256]
      self.ready = True
      cloudlog.exception('Defender FPGA identity observer stopped')
    finally:
      sock = None
      self._flush()


def verified_completion(receipt, manifest_hash, bus, boot, now):
  if not isinstance(receipt, dict):
    return None
  stamp = receipt.get('updated_at')
  if (receipt.get('phase') != 'complete' or receipt.get('image_verified') is not True or receipt.get('boot_verified') is not True
      or not manifest_hash or receipt.get('manifest_sha256') != manifest_hash
      or type(receipt.get('diagnostic_bus')) is not int or receipt['diagnostic_bus'] != bus or receipt.get('boot_id') != boot
      or type(stamp) not in (int, float) or not math.isfinite(stamp) or not 0 <= stamp <= now):
    return None
  after = receipt.get('observation_after', stamp)
  return after if type(after) in (int, float) and math.isfinite(after) and 0 <= after <= stamp else None


class FirmwareMonitor:
  def __init__(self, params, *, supported=True, directory=STATE_DIR, receiver_factory=IdentityReceiver, clock=time.monotonic):
    self.params, self.supported, self.directory = params, supported, Path(directory)
    self.receiver_factory, self.clock = receiver_factory, clock
    self.boot = boot_id()
    self.receiver = self.policy = None
    self.view = NoticeView()
    self.context = None
    self.next_poll = 0.
    self.saved_revision = -1
    self.restored = False
    self.retry_at = 0.
    self.retry_delay = 1.
    self.check_until = None
    self.check_state = 'idle'
    self.check_started = 0.
    self.release = get_release()
    self.menu_owner = None
    self.menu_request = 0
    self.menu_handled = -1
    self.menu_until = None
    self.menu_started = 0.
    self.menu_state = 'idle'

  def set_menu_visible(self, owner, visible):
    if visible and self.menu_owner is not owner:
      self.menu_owner = owner
      self.menu_request += 1
    elif not visible and self.menu_owner is owner:
      self.menu_owner = None
      if self.receiver is not None and not self.view.onroad:
        self.receiver.active = False

  def restart_menu_check(self, owner):
    if self.menu_owner is owner:
      self.menu_request += 1

  def stop(self):
    if self.receiver is not None:
      self.receiver.stop()
    self.receiver = None

  def update(self, onroad, vehicle=None, *, force=False):
    now = self.clock()
    if not force and now < self.next_poll and onroad == self.view.onroad:
      return
    self.next_poll = now + 1.
    try:
      selection = self.params.get('CarPlatformBundle') if self.supported else None
      platform = selection.get('platform') if isinstance(selection, dict) else None
      selected = self.supported and platform in (None, CAR.LANDROVER_DEFENDER_2023)
      selected = selected and (vehicle == CAR.LANDROVER_DEFENDER_2023 or
                               (vehicle is None and (not onroad or platform == CAR.LANDROVER_DEFENDER_2023)
                                and defender_selected(self.params)))
      # This Defender harness uses CAN1. Legacy optional logging statistics do
      # not enable, disable or redirect the short firmware identification check.
      bus = FIRMWARE_BUS if selected else -1
      release = selected_release(self.params) if selected else get_release()
      target = FirmwareIdentity(*release.identity)
      context = (selected, bus, release.id)
      if context != self.context:
        self.stop()
        self.release = release
        self.context, self.policy = context, UpdatePolicy(target, bus, self.boot)
        self.restored, self.saved_revision = False, -1
        self.retry_at, self.retry_delay = 0., 1.
        self.check_until, self.check_state = None, 'idle'
        self.menu_until, self.menu_state, self.menu_handled = None, 'idle', -1
      if not selected:
        self.view = NoticeView(onroad=onroad)
        return
      if not onroad:
        self.check_until = None
        if self.check_state == 'checking':
          self.check_state = 'interrupted'
      elif self.check_until is None:
        self.check_until, self.check_state = now + CHECK_SECONDS, 'checking'
        self.check_started = now
      if self.receiver is None and now >= self.retry_at and (not onroad or self.check_state == 'checking'):
        self.receiver = self.receiver_factory(bus, self.directory, release_id=release.id)
      worker = self.receiver
      if worker is not None and worker.ready and not self.restored:
        self.policy = UpdatePolicy(target, bus, self.boot, worker.saved)
        self.restored = True
      self.policy.transition(onroad, now)
      if onroad:
        self.policy.started_at = max(self.policy.started_at, self.check_started)
      error = worker.error if worker is not None else ''
      menu = not onroad and self.menu_owner is not None
      maintenance_active = worker is not None and worker.receipt.get('phase') in ACTIVE_PHASES
      if not menu or maintenance_active:
        self.policy.end_menu_check()
        self.menu_until, self.menu_state = None, 'idle'
        self.menu_handled = -1
      elif self.menu_handled != self.menu_request:
        self.menu_handled = self.menu_request
        self.menu_started, self.menu_until, self.menu_state = now, now + CHECK_SECONDS, 'checking'
        self.policy.begin_menu_check(now)
      if worker is not None:
        worker.until = self.check_until if onroad else self.menu_until
        worker.active = not error and (
          (onroad and self.check_state == 'checking' and now < self.check_until)
          or (menu and self.menu_state == 'checking' and now < self.menu_until))
        for identity, stamp in worker.drain():
          if (onroad and self.check_state == 'checking' and stamp <= self.check_until
              and self.policy.accept(identity, stamp, now)):
            self.check_state = 'complete'
            worker.active = False
            cloudlog.info(f'Defender FPGA drive-start check: bus={bus} firmware={identity.version} '
                          + f'build={identity.build_id} result={classify(identity, target)}')
            break
          if (menu and self.menu_state == 'checking' and stamp <= self.menu_until
              and self.policy.accept_menu(identity, stamp, now)):
            self.menu_state = 'complete'
            worker.active = False
            break
        if worker.ready and not error:
          completed = verified_completion(worker.receipt, worker.manifest_hash, bus, self.boot, now)
          if completed is not None:
            self.policy.completed(completed)
      if onroad and self.check_state == 'checking' and now >= self.check_until:
        self.check_state = 'expired'
        cloudlog.info('Defender FPGA drive-start check timed out; firmware not confirmed')
      if menu and self.menu_state == 'checking' and now >= self.menu_until:
        self.menu_state = 'expired'
        if worker is not None:
          worker.active = False
      update_phase = worker.receipt.get('phase', '') if worker is not None else ''
      if update_phase == 'complete' and worker.receipt.get('verified_identity_at', 0.) < self.check_started:
        update_phase = ''  # Do not repeat a previous drive's completion notice.
      if onroad and update_phase in PENDING_PHASES and not error:
        # Persist receipts on the existing I/O worker, never on the UI thread.
        if self.check_state == 'complete' and self.policy.record is not None:
          worker.confirm(self.check_started, (self.policy.record.identity, self.policy.record.stamp))
        elif self.check_state == 'expired':
          worker.confirm(self.check_started)
      if error:
        self.stop()
        self.retry_at = now + self.retry_delay
        self.retry_delay = min(30., self.retry_delay*2)
      record = self.policy.record
      age = now-record.stamp if record is not None and record.boot == self.boot and now >= record.stamp else None
      ready = worker is not None and worker.ready and not error
      checked = bool(ready and self.check_state == 'complete' and record is not None and record.stamp > self.policy.completed_at)
      menu_checked = bool(ready and menu and self.menu_state == 'complete' and record is not None
                          and record.source == 'menu' and record.stamp >= self.menu_started)
      state = ('unavailable' if error else classify(record.identity, target) if checked or menu_checked
               else self.policy.live_state(now) if ready else 'waiting')
      self.view = NoticeView(
        enabled=True, state=state, bus=bus, target=target,
        current=record.identity if record else None, pending=self.policy.pending.identity if self.policy.pending else None,
        age=age, historical=True,
        onroad=onroad, onroad_due=bool(ready and onroad and self.policy.pending is not None
                                     and not self.policy.conflicting and not self.policy.onroad_shown),
        offroad_due=bool(ready and self.policy.offroad_due()), cycle=self.policy.cycle, error=error,
        check_state=self.menu_state if menu else self.check_state,
        update_phase=update_phase,
        observation_mode='menu' if menu else 'onroad', identity_source=record.source if record else 'onroad',
        check_started=self.menu_started if menu else self.check_started, menu_visible=menu,
      )
      self._save()
    except Exception:
      self.stop()
      self.view = NoticeView(enabled=True, state='unavailable', onroad=onroad)
      self.retry_at = now + 30.
      cloudlog.exception('Defender FPGA notification status unavailable')

  def _save(self):
    if self.receiver is not None and self.receiver.ready and not self.receiver.error and self.policy.revision != self.saved_revision:
      self.receiver.save(self.policy.as_dict() | {'release': self.release.image_sha256})
      self.saved_revision = self.policy.revision

  def acknowledge(self, stage):
    if self.policy is not None:
      self.policy.acknowledge(stage)
      self._save()
      self.view = replace(self.view, **{f'{stage}_due': False})
