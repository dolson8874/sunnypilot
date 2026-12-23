"""Read-only notification policy and observer lifecycle, without vehicle hardware."""
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.selfdrive.car.landrover.fpga import monitor as module
from openpilot.selfdrive.car.landrover.fpga.update_policy import UpdatePolicy, classify
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity, decode_firmware

OLD = FirmwareIdentity(1, 1, 0, 6)
TARGET = module.TARGET
BOOT = 'test-boot'


def confirmed():
  policy = UpdatePolicy(TARGET, 1, BOOT)
  policy.transition(True, 10.)
  assert not policy.accept(OLD, 10., 10.)
  assert policy.accept(OLD, 11., 11.)
  return policy


@pytest.mark.parametrize('identity,state', [(OLD, 'recommended'), (FirmwareIdentity(1, 0, 0, 1), 'recommended'),
                                           (TARGET, 'matching'), (FirmwareIdentity(10, 0, 0, 0), 'newer'),
                                           (FirmwareIdentity(2, 0, 0, 0), 'recommended'),
                                           (FirmwareIdentity(2, 0, 0, 1), 'recommended'),
                                           (FirmwareIdentity(2, 0, 0, 2), 'recommended'),
                                           (FirmwareIdentity(2, 0, 0, 3), 'recommended'),
                                           (FirmwareIdentity(2, 0, 0, 4), 'recommended'),
                                           (FirmwareIdentity(2, 0, 0, 6), 'different'),
                                           (FirmwareIdentity(1, 1, 0, 999), 'different')])
def test_release_policy_does_not_order_manual_build_ids(identity, state):
  assert classify(identity, TARGET) == state


def test_onroad_and_offroad_have_independent_reminders_and_next_drive_rearms():
  p = confirmed()
  assert p.onroad_due(11.)
  p.acknowledge('onroad')
  assert not p.onroad_due(11.) and p.pending.identity == OLD
  p.transition(False, 12.)
  assert p.offroad_due()
  p.acknowledge('offroad')
  assert not p.offroad_due() and p.pending.identity == OLD
  p.transition(True, 20.)
  assert not p.accept(OLD, 11., 20.)
  assert not p.accept(OLD, 20., 20.)
  assert p.accept(OLD, 21., 21.) and p.onroad_due(21.)


def test_freshness_duplicate_future_and_gaps_cannot_confirm_a_version():
  p = UpdatePolicy(TARGET, 1, BOOT)
  p.transition(True, 10.)
  for stamp, now in ((9., 10.), (11., 10.), (10., 13.)):
    assert not p.accept(OLD, stamp, now)
  assert not p.accept(OLD, 13., 13.)
  assert not p.accept(OLD, 13., 13.1)
  assert p.live_state(13.1) == 'waiting'
  assert not p.accept(OLD, 16., 16.)  # A three-second gap resets the two-record check.
  assert p.accept(OLD, 17., 17.)
  assert p.live_state(20.) == 'stale' and not p.onroad_due(20.)
  p.transition(False, 20.)
  assert p.offroad_due()  # Historical recommendation survives loss of live reception.


def test_conflicts_require_stability_and_matching_identity_clears_pending():
  p = confirmed()
  assert not p.accept(TARGET, 12., 12.)
  assert p.live_state(12.) == 'conflicting'
  assert not p.onroad_due(12.)
  assert not p.accept(TARGET, 13., 13.)
  assert not p.accept(TARGET, 14., 14.)
  assert p.accept(TARGET, 15., 15.)
  assert p.live_state(15.) == 'matching' and p.pending is None
  p.transition(False, 16.)
  assert not p.offroad_due()


def test_restored_history_is_never_fresh_and_phase_dismissals_are_preserved():
  p = confirmed()
  p.acknowledge('onroad')
  same = UpdatePolicy(TARGET, 1, BOOT, p.as_dict())
  assert same.live_state(11.) == 'waiting' and not same.onroad_due(11.)
  same.transition(False, 12.)
  assert same.offroad_due()
  same.acknowledge('offroad')
  assert not UpdatePolicy(TARGET, 1, BOOT, same.as_dict()).offroad_due()
  other_boot = UpdatePolicy(TARGET, 1, 'new-boot', same.as_dict())
  assert other_boot.live_state(100.) == 'waiting' and other_boot.offroad_due()
  assert UpdatePolicy(TARGET, 2, BOOT, same.as_dict()).pending is None


def test_completion_rejects_precompletion_backlog_and_does_not_hide_a_later_reversion():
  p = confirmed()
  p.completed(20.)
  p.transition(False, 20.)
  assert not p.offroad_due()
  p.transition(True, 21.)
  assert not p.accept(OLD, 19., 21.)
  assert not p.accept(OLD, 21., 21.)
  assert p.accept(OLD, 22., 22.) and p.onroad_due(22.)


@pytest.mark.parametrize('field,bad', [('phase', 'programming'), ('boot_verified', False), ('image_verified', False),
                                      ('manifest_sha256', 'other'), ('diagnostic_bus', 2), ('diagnostic_bus', True), ('boot_id', 'other'),
                                      ('updated_at', 200.), ('updated_at', float('nan'))])
def test_only_matching_verified_boot_receipts_clear_notifications(field, bad):
  receipt = {'phase': 'complete', 'image_verified': True, 'boot_verified': True, 'manifest_sha256': 'hash',
             'diagnostic_bus': 1, 'boot_id': BOOT, 'updated_at': 12.}
  assert module.verified_completion(receipt, 'hash', 1, BOOT, 20.) == 12.
  assert module.verified_completion(receipt | {field: bad}, 'hash', 1, BOOT, 20.) is None


def test_identity_decoder_reuses_bus_id_dlc_and_format_checks():
  data = b'\x2f\x01\x01\x00\x06\x00\x00\x00'
  assert decode_firmware(0x1fa, 1, data, 1) == OLD
  for address, bus, raw in [(0x1fb, 1, data), (0x1fa, 0, data), (0x1fa, 1, data[:7]),
                            (0x1fa, 1, b'\x27'+data[1:]), (0x1fa, 1, b'\x1f'+data[1:])]:
    assert decode_firmware(address, bus, raw, 1) is None


def test_build5_identity_vector_matches_the_release_without_becoming_statistics():
  data = bytes.fromhex('2F 02 00 00 05 00 00 00')
  assert decode_firmware(0x1fa, 1, data, 1) == TARGET == FirmwareIdentity(2, 0, 0, 5)
  assert decode_firmware(0x1fa, 0, data, 1) is None
  assert classify(TARGET, TARGET) == 'matching'


def test_build2_identity_is_preserved_as_a_predecessor_not_reinterpreted_as_current_release():
  data = bytes.fromhex('2F 02 00 00 02 00 00 00')
  previous = decode_firmware(0x1fa, 1, data, 1)
  assert previous == FirmwareIdentity(2, 0, 0, 2) and previous != TARGET
  assert classify(previous, TARGET) == 'recommended'


def test_reminder_saved_for_build2_target_does_not_become_current_runtime_evidence():
  old_target = FirmwareIdentity(2, 0, 0, 2)
  old_policy = UpdatePolicy(old_target, 1, BOOT)
  old_policy.transition(True, 10.)
  old_policy.accept(OLD, 10., 10.)
  assert old_policy.accept(OLD, 11., 11.) and old_policy.onroad_due(11.)
  current = UpdatePolicy(TARGET, 1, BOOT, old_policy.as_dict())
  assert current.record is None and current.pending is None
  current.transition(True, 20.)
  assert not current.accept(old_target, 20., 20.)
  assert current.accept(old_target, 21., 21.) and current.onroad_due(21.)


@pytest.mark.parametrize('field,value', [('bus', True), ('schema', 99), ('target', [2, 0, 0, False]),
                                        ('target', [2, 0, 0]), ('target', [2, 0, 0, -1])])
def test_invalid_saved_context_cannot_restore_an_update_reminder(field, value):
  saved = confirmed().as_dict() | {field: value}
  restored = UpdatePolicy(TARGET, 1, BOOT, saved)
  assert restored.record is None and restored.pending is None


class FakeReceiver:
  def __init__(self, bus, directory, *, release_id="build4"):
    self.release_id = release_id
    self.bus, self.directory = bus, directory
    self.active = False
    self.ready = True
    self.saved = None
    self.receipt = {}
    self.manifest_hash = 'hash'
    self.error = ''
    self.events = deque()
    self.saved_values = []
    self.stopped = False
    self.confirmations = []

  def drain(self):
    result = tuple(self.events)
    self.events.clear()
    return result

  def save(self, value):
    self.saved_values.append(value)

  def confirm(self, onroad_since, observation=None):
    self.confirmations.append((onroad_since, observation))

  def stop(self):
    self.stopped = True


def setup_monitor(tmp_path, monkeypatch, platform='LANDROVER_DEFENDER_2023', supported=True):
  values = {'CarPlatformBundle': {'platform': platform}, 'FlexrayDiagnosticBus': 1, 'FlexrayLoggingEnabled': False}
  params = SimpleNamespace(get=lambda key, **kwargs: values.get(key))
  clock = [10.]
  monkeypatch.setattr(module, 'boot_id', lambda: BOOT)
  factory = Mock(side_effect=FakeReceiver)
  monitor = module.FirmwareMonitor(params, supported=supported, directory=tmp_path, receiver_factory=factory, clock=lambda: clock[0])
  return monitor, values, clock, factory


@pytest.mark.parametrize('platform,supported', [('RANGEROVER_VOGUE_2017', True), ('TOYOTA', True),
                                               ('LANDROVER_DEFENDER_2023', False)])
def test_other_vehicles_and_non_c3_targets_do_not_start_observation(tmp_path, monkeypatch, platform, supported):
  m, _, _, factory = setup_monitor(tmp_path, monkeypatch, platform, supported)
  m.update(True)
  assert not m.view.enabled and not m.view.onroad_due
  factory.assert_not_called()
  assert not list(tmp_path.iterdir())


def test_recording_disabled_still_observes_and_settings_pages_do_not_change_drive_phase(tmp_path, monkeypatch):
  m, _, clock, factory = setup_monitor(tmp_path, monkeypatch)
  m.update(True)
  receiver = m.receiver
  assert receiver.active
  receiver.events.extend([(OLD, 10.), (OLD, 11.)])
  clock[0] = 11.
  m.update(True)
  assert m.view.onroad_due
  m.acknowledge('onroad')
  for now in (12., 13.):
    clock[0] = now
    m.update(True, force=True)  # Opening a settings page is not an offroad transition.
    assert not m.view.offroad_due and not m.view.onroad_due
  m.update(False, force=True)
  assert m.view.offroad_due and m.view.historical and not receiver.active
  m.acknowledge('offroad')
  assert not m.view.offroad_due
  assert receiver.saved_values[-1]['offroad_dismissed']
  factory.assert_called_once()


def test_legacy_diagnostic_bus_values_do_not_redirect_the_initial_check_and_other_cars_stop_it(tmp_path, monkeypatch):
  m, values, clock, factory = setup_monitor(tmp_path, monkeypatch)
  values['FlexrayDiagnosticBus'] = -1
  m.update(True)
  first = m.receiver
  assert first.bus == 1
  values['FlexrayDiagnosticBus'] = 2
  m.update(True, force=True)
  assert m.receiver is first and factory.call_count == 1
  first.error = 'test subscriber error'
  m.update(True, force=True)
  assert m.view.state == 'unavailable' and not m.view.onroad_due
  m.update(True, vehicle='RANGEROVER_VOGUE_2017', force=True)
  assert not m.view.enabled and m.receiver is None
  assert factory.call_count == 1


def test_verified_job_completion_clears_the_separate_offroad_reminder(tmp_path, monkeypatch):
  m, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  m.update(True)
  m.receiver.events.extend([(OLD, 10.), (OLD, 11.)])
  clock[0] = 11.
  m.update(True)
  m.update(False, force=True)
  assert m.view.offroad_due
  m.receiver.receipt = {'phase': 'complete', 'image_verified': True, 'boot_verified': True,
                        'manifest_sha256': 'hash', 'diagnostic_bus': 1, 'boot_id': BOOT, 'updated_at': 12.}
  clock[0] = 12.
  m.update(False)
  assert not m.view.offroad_due and m.view.pending is None


def test_real_receiver_is_bounded_persists_latest_state_and_never_opens_usb(tmp_path, monkeypatch):
  import time
  from openpilot.cereal import messaging
  from openpilot.common import realtime
  from openpilot.selfdrive.car.landrover.fpga.worker import TRUSTED_IMAGE_SHA256
  monkeypatch.setattr(realtime, 'drop_realtime', lambda: None)
  loader = Mock(return_value=((b'manifest', b'image'), {}, None))
  monkeypatch.setattr(module, 'load_release', loader)
  now = time.monotonic()
  identity = b'\x2f\x01\x01\x00\x06\x00\x00\x00'
  frame = SimpleNamespace(address=0x1fa, src=1, dat=identity)
  event = SimpleNamespace(logMonoTime=int((now-.5)*1e9), valid=True, which=lambda: 'can', can=[frame])
  incoming = deque([event]*70)
  sockets = []
  monkeypatch.setattr(messaging, 'sub_sock', lambda *args, **kwargs: sockets.append((args, kwargs)) or object())
  monkeypatch.setattr(messaging, 'recv_one_or_none', lambda sock: incoming.popleft() if incoming else None)
  receiver = module.IdentityReceiver(1, tmp_path)
  try:
    receiver.active = True
    deadline = time.monotonic()+2
    while (incoming or not receiver.ready) and time.monotonic() < deadline:
      time.sleep(.01)
    assert not incoming and receiver.ready and not receiver.error
    assert receiver.dropped == 54 and len(receiver.drain()) == 16
    receiver.save({'release': TRUSTED_IMAGE_SHA256, 'first': True})
    receiver.save({'release': TRUSTED_IMAGE_SHA256, 'latest': True})
  finally:
    receiver.stop()
    receiver.thread.join(1)
  assert not receiver.thread.is_alive()
  assert receiver.pending_save is None
  import json
  saved = json.loads((tmp_path/'identity-observation.json').read_text())
  assert saved == {'release': TRUSTED_IMAGE_SHA256, 'latest': True}
  assert len(sockets) == 1 and sockets[0][0] == ('can',) and not sockets[0][1]['conflate']
  loader.assert_called_once()


def test_bad_bundle_stops_notification_observation_without_crashing_ui(tmp_path, monkeypatch):
  monkeypatch.setattr(module, 'load_release', Mock(side_effect=ValueError('pinned image mismatch')))
  receiver = module.IdentityReceiver(1, tmp_path)
  receiver.thread.join(1)
  assert receiver.ready and 'pinned image mismatch' in receiver.error
  assert receiver.drain() == ()



def test_initial_check_closes_after_confirmation_and_rearms_only_on_the_next_drive(tmp_path, monkeypatch):
  m, values, clock, factory = setup_monitor(tmp_path, monkeypatch)
  values['FlexrayDiagnosticBus'] = -1
  values['CarPlatformBundle'] = None  # Automatic vehicle recognition, as in route 0016.
  m.update(True, vehicle='LANDROVER_DEFENDER_2023')
  receiver = m.receiver
  assert receiver.active and receiver.until == 20.
  receiver.events.extend([(OLD, 10.), (OLD, 11.)])
  clock[0] = 11.
  m.update(True, vehicle='LANDROVER_DEFENDER_2023')
  assert m.view.onroad_due and m.view.check_state == 'complete' and not receiver.active
  clock[0] = 30.
  m.update(True, vehicle='LANDROVER_DEFENDER_2023')
  assert not receiver.active and m.view.historical and m.view.age == 19.
  assert m.view.onroad_due  # Driving alerts may defer the information notice.
  m.acknowledge('onroad')
  assert not m.view.onroad_due
  m.update(False, vehicle='LANDROVER_DEFENDER_2023', force=True)
  assert m.view.offroad_due
  clock[0] = 40.
  m.update(True, vehicle='LANDROVER_DEFENDER_2023')
  assert receiver.active and receiver.until == 50. and m.view.check_state == 'checking'
  assert factory.call_count == 1


def test_initial_check_timeout_stops_can_and_does_not_reuse_a_cached_version(tmp_path, monkeypatch):
  m, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  m.update(True)
  receiver = m.receiver
  receiver.events.append((OLD, 10.))
  m.update(True, force=True)
  clock[0] = 20.
  receiver.events.append((OLD, 20.1))
  m.update(True)
  assert m.view.check_state == 'expired' and not receiver.active
  assert m.view.current is None and not m.view.onroad_due
  clock[0] = 100.
  m.update(True)
  assert not receiver.active and m.view.check_state == 'expired'


def test_receiver_deadline_does_not_depend_on_ui_polling(tmp_path, monkeypatch):
  import time
  from openpilot.cereal import messaging
  monkeypatch.setattr(module, 'load_release', Mock(return_value=((b'manifest', b'image'), {}, None)))
  subscribe = Mock(return_value=object())
  monkeypatch.setattr(messaging, 'sub_sock', subscribe)
  receiver = module.IdentityReceiver(1, tmp_path)
  receiver.until = time.monotonic()-.1
  receiver.active = True
  time.sleep(.05)
  receiver.stop()
  receiver.thread.join(1)
  subscribe.assert_not_called()
  assert not receiver.thread.is_alive()


@pytest.mark.parametrize('persistent,selected', [('LANDROVER_DEFENDER_2023', True), ('RANGEROVER_VOGUE_2017', False), ('MOCK', False)])
def test_automatic_vehicle_selection_is_preserved_offroad_without_a_manual_bundle(persistent, selected):
  from opendbc.car.structs import car
  from openpilot.selfdrive.car.landrover.fpga.worker import defender_selected, BOARD_PROFILES
  raw = car.CarParams.new_message(carFingerprint=persistent).to_bytes()
  params = SimpleNamespace(get=lambda key: raw if key == 'CarParamsPersistent' else None)
  assert defender_selected(params) == selected
  assert module.FIRMWARE_BUS == BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-v1'].diagnostic_bus == 1


@pytest.mark.parametrize('selection', ({}, {'platform': None}, 'invalid'))
def test_invalid_manual_selection_cannot_enable_automatic_maintenance(selection):
  from opendbc.car.structs import car
  from openpilot.selfdrive.car.landrover.fpga.worker import defender_selected
  raw = car.CarParams.new_message(carFingerprint='LANDROVER_DEFENDER_2023').to_bytes()
  params = SimpleNamespace(get=lambda key: selection if key == 'CarPlatformBundle' else raw)
  assert not defender_selected(params)



@pytest.mark.parametrize("old_build", [0, 1, 2, 3])
def test_build4_target_and_explicit_predecessors_remind_without_writes(old_build):
  assert TARGET == FirmwareIdentity(2, 0, 0, 5)
  p = UpdatePolicy(TARGET, 1, BOOT)
  p.transition(True, 10.)
  legacy = FirmwareIdentity(2, 0, 0, old_build)
  assert not p.accept(legacy, 10., 10.)
  assert p.accept(legacy, 11., 11.) and p.onroad_due(11.)
  p.acknowledge('onroad')
  p.transition(False, 12.)
  assert p.offroad_due() and p.pending.identity == legacy
  p.transition(True, 20.)
  p.completed(20.)
  assert not p.accept(TARGET, 21., 21.)
  assert p.accept(TARGET, 22., 22.)
  assert p.live_state(22.) == 'matching' and p.pending is None
  p.transition(False, 23.)
  assert not p.offroad_due()


def test_unknown_builds_are_not_ordered_and_legacy_target_rule_is_preserved():
  legacy = FirmwareIdentity(2, 0, 0, 0)
  assert classify(OLD, legacy) == 'recommended'
  assert classify(TARGET, legacy) == 'different'
  assert classify(legacy, FirmwareIdentity(2, 0, 0, 100)) == 'different'


def test_update_confirmation_is_queued_only_after_new_consistent_onroad_records(tmp_path, monkeypatch):
  m, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  m.update(False)
  receiver = m.receiver
  receiver.receipt = {'phase': 'awaiting_onroad'}
  clock[0] = 20.
  m.update(True)
  receiver.events.append((TARGET, 19.9))
  m.update(True, force=True)
  assert not receiver.confirmations
  receiver.events.append((TARGET, 20.))
  m.update(True, force=True)
  assert not receiver.confirmations
  receiver.events.append((TARGET, 21.))
  clock[0] = 21.
  m.update(True)
  assert receiver.confirmations == [(20., (TARGET, 21.))]


def test_missing_post_update_identity_reports_timeout_without_reprogramming(tmp_path, monkeypatch):
  m, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  m.update(True)
  receiver = m.receiver
  receiver.receipt = {'phase': 'awaiting_onroad'}
  clock[0] = 20.
  m.update(True)
  assert m.view.check_state == 'expired' and receiver.confirmations == [(10., None)]
  assert not receiver.active
