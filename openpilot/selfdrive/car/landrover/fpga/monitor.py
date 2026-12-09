"""Bounded, read-only onroad CAN observation and deferred reminder storage."""
from collections import deque
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import threading
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.landrover.fpga.maintenance import STATE_DIR, boot_id, read_status, write_json
from openpilot.selfdrive.car.landrover.fpga.update_policy import UpdatePolicy, FRESH_SECONDS
from openpilot.selfdrive.car.landrover.fpga.worker import EXPECTED_RELEASE, TRUSTED_IMAGE_SHA256, load_release
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity, decode_firmware
from opendbc.car.landrover.values import CAR

TARGET = FirmwareIdentity(*(int(v) for v in EXPECTED_RELEASE['firmware_version'].split('.')), EXPECTED_RELEASE['build_id'])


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


class IdentityReceiver:
  def __init__(self, bus, directory=STATE_DIR):
    self.bus, self.directory = bus, Path(directory)
    self.active = False
    self.stop_event = threading.Event()
    self.lock = threading.Lock()
    self.events = deque(maxlen=16)
    self.dropped = 0
    self.pending_save = None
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

  def stop(self):
    self.active = False
    self.stop_event.set()

  def _flush(self):
    with self.lock:
      value, self.pending_save = self.pending_save, None
    if value is not None:
      try:
        write_json(self.directory / 'identity-observation.json', value)
      except (OSError, ValueError):
        cloudlog.exception('Defender FPGA identity history could not be saved')

  def _run(self):
    sock = None
    try:
      from openpilot.cereal import messaging
      from openpilot.common.realtime import drop_realtime
      drop_realtime()
      assets, _, _ = load_release()  # Hashing stays off the UI thread; no USB access.
      self.manifest_hash = hashlib.sha256(assets[0]).hexdigest()
      try:
        with (self.directory / 'identity-observation.json').open('rb') as f:
          value = json.loads(f.read(16385))
        if isinstance(value, dict) and value.get('release') == TRUSTED_IMAGE_SHA256:
          self.saved = value
      except (OSError, ValueError):
        pass
      self.ready = True
      last_io = -math.inf
      while not self.stop_event.is_set():
        if self.active:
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
          sock = None  # Reopen at the next drive; do not consume old offroad backlog.
        now = time.monotonic()
        if now-last_io >= 1.:
          self.receipt = read_status(self.directory)
          self._flush()
          last_io = now
        self.stop_event.wait(.05)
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
  return stamp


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
      selected = isinstance(selection, dict) and selection.get('platform') == CAR.LANDROVER_DEFENDER_2023
      selected = selected and vehicle in (None, CAR.LANDROVER_DEFENDER_2023)
      bus = self.params.get('FlexrayDiagnosticBus', return_default=True) if selected else -1
      bus = bus if type(bus) is int and bus in range(4) else -1
      context = (selected, bus)
      if context != self.context:
        self.stop()
        self.context, self.policy = context, UpdatePolicy(TARGET, bus, self.boot)
        self.restored, self.saved_revision = False, -1
        self.retry_at, self.retry_delay = 0., 1.
      if not selected:
        self.view = NoticeView(onroad=onroad)
        return
      if bus < 0:
        self.view = NoticeView(enabled=True, onroad=onroad)
        return
      if self.receiver is None and now >= self.retry_at:
        self.receiver = self.receiver_factory(bus, self.directory)
      worker = self.receiver
      if worker is not None and worker.ready and not self.restored:
        self.policy = UpdatePolicy(TARGET, bus, self.boot, worker.saved)
        self.restored = True
      self.policy.transition(onroad, now)
      error = worker.error if worker is not None else ''
      if worker is not None:
        worker.active = onroad and not bool(error)
        for identity, stamp in worker.drain():
          self.policy.accept(identity, stamp, now)
        if worker.ready and not error:
          completed = verified_completion(worker.receipt, worker.manifest_hash, bus, self.boot, now)
          if completed is not None:
            self.policy.completed(completed)
      if error:
        self.stop()
        self.retry_at = now + self.retry_delay
        self.retry_delay = min(30., self.retry_delay*2)
      record = self.policy.record
      age = now-record.stamp if record is not None and record.boot == self.boot and now >= record.stamp else None
      ready = worker is not None and worker.ready and not error
      self.view = NoticeView(
        enabled=True, state='unavailable' if error else self.policy.live_state(now) if ready else 'waiting', bus=bus,
        current=record.identity if record else None, pending=self.policy.pending.identity if self.policy.pending else None,
        age=age, historical=not onroad or record is None or record.boot != self.boot,
        onroad=onroad, onroad_due=bool(ready and self.policy.onroad_due(now)),
        offroad_due=bool(ready and self.policy.offroad_due()), cycle=self.policy.cycle, error=error,
      )
      self._save()
    except Exception:
      self.stop()
      self.view = NoticeView(enabled=True, state='unavailable', onroad=onroad)
      self.retry_at = now + 30.
      cloudlog.exception('Defender FPGA notification status unavailable')

  def _save(self):
    if self.receiver is not None and self.receiver.ready and not self.receiver.error and self.policy.revision != self.saved_revision:
      self.receiver.save(self.policy.as_dict() | {'release': TRUSTED_IMAGE_SHA256})
      self.saved_revision = self.policy.revision

  def acknowledge(self, stage):
    if self.policy is not None:
      self.policy.acknowledge(stage)
      self._save()
      self.update(self.view.onroad, force=True)
