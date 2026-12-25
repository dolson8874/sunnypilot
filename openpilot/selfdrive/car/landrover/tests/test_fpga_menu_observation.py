"""Menu-scoped CAN observation stays separate from drive-start reminders."""
from openpilot.selfdrive.car.landrover.tests.test_fpga_notifications import setup_monitor, TARGET, OLD
from openpilot.selfdrive.car.landrover.fpga.update_policy import UpdatePolicy


def receive(monitor, clock, identity, start, *, onroad=False):
  monitor.receiver.events.extend([(identity, start), (identity, start + 1.)])
  clock[0] = start + 1.
  monitor.update(onroad, force=True)


def test_offroad_observation_is_only_for_a_visible_supported_vehicle_menu(tmp_path, monkeypatch):
  monitor, values, clock, factory = setup_monitor(tmp_path, monkeypatch)
  monitor.update(False)
  receiver = monitor.receiver
  assert not receiver.active
  receive(monitor, clock, TARGET, 10.)
  assert monitor.view.current is None
  owner = object()
  monitor.set_menu_visible(owner, True)
  clock[0] = 12.
  monitor.update(False, force=True)
  assert receiver.active and receiver.until == 22.
  receive(monitor, clock, TARGET, 12.)
  assert monitor.view.current == TARGET and monitor.view.check_state == 'complete'
  assert monitor.view.observation_mode == 'menu' and not monitor.view.onroad
  assert monitor.policy.record.source == 'menu' and not receiver.active
  monitor.set_menu_visible(owner, False)
  monitor.update(False, force=True)
  assert not monitor.view.menu_visible and not receiver.active
  values['CarPlatformBundle'] = {'platform': 'TOYOTA'}
  monitor.set_menu_visible(owner, True)
  monitor.update(False, force=True)
  assert not monitor.view.enabled and receiver.stopped
  assert factory.call_count == 1


def test_menu_timeout_is_bounded_and_does_not_rearm_each_ui_tick(tmp_path, monkeypatch):
  monitor, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  owner = object()
  monitor.set_menu_visible(owner, True)
  monitor.update(False)
  assert monitor.receiver.active and monitor.receiver.until == 20.
  clock[0] = 20.
  monitor.update(False)
  assert monitor.view.check_state == 'expired' and not monitor.receiver.active
  clock[0] = 100.
  monitor.set_menu_visible(owner, True)
  monitor.update(False)
  assert monitor.view.check_state == 'expired' and monitor.receiver.until == 20.
  monitor.restart_menu_check(owner)
  monitor.update(False, force=True)
  assert monitor.receiver.active and monitor.receiver.until == 110.
  monitor.set_menu_visible(object(), False)
  assert monitor.receiver.active
  monitor.set_menu_visible(owner, False)
  assert not monitor.receiver.active


def test_menu_checks_do_not_create_drive_start_update_reminders(tmp_path, monkeypatch):
  monitor, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  monitor.set_menu_visible(object(), True)
  monitor.update(False)
  receive(monitor, clock, OLD, 10.)
  assert monitor.view.current == OLD
  assert monitor.policy.pending is None and not monitor.view.offroad_due
  clock[0] = 20.
  monitor.update(True)
  assert monitor.receiver.active  # Menu closure does not disable drive-start checks.
  receive(monitor, clock, OLD, 20., onroad=True)
  assert monitor.view.onroad_due and monitor.policy.pending.identity == OLD
  assert monitor.receiver.saved_values[-1]['pending']['identity'] == [1, 1, 0, 6]


def test_saved_drive_reminder_survives_no_can_and_clears_only_after_consistent_new_identity(tmp_path, monkeypatch):
  monitor, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  monitor.update(True)
  receive(monitor, clock, OLD, 10., onroad=True)
  saved = monitor.receiver.saved_values[-1]
  monitor.update(False, force=True)
  assert monitor.view.offroad_due and monitor.policy.pending.identity == OLD
  owner = object()
  monitor.set_menu_visible(owner, True)
  clock[0] = 20.
  monitor.update(False)
  clock[0] = 30.
  monitor.update(False)
  assert monitor.view.check_state == 'expired' and monitor.policy.pending.identity == OLD
  monitor.restart_menu_check(owner)
  clock[0] = 40.
  monitor.update(False)
  monitor.receiver.events.append((TARGET, 39.9))  # Previous check/USB epoch.
  monitor.update(False, force=True)
  assert monitor.policy.pending.identity == OLD
  monitor.receiver.events.append((TARGET, 40.))
  monitor.update(False, force=True)
  assert monitor.policy.pending.identity == OLD
  receive(monitor, clock, TARGET, 40.)  # Duplicate stamp is not a second record.
  assert monitor.policy.pending is None and not monitor.view.offroad_due
  latest = monitor.receiver.saved_values[-1]
  assert latest['pending'] is None
  assert UpdatePolicy(TARGET, 1, 'another-boot', saved).pending.identity == OLD
  assert UpdatePolicy(TARGET, 1, 'another-boot', latest).pending is None


def test_matching_onroad_identity_clears_history_with_the_menu_closed(tmp_path, monkeypatch):
  monitor, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  monitor.update(True)
  receive(monitor, clock, OLD, 10., onroad=True)
  monitor.update(False, force=True)
  assert monitor.view.offroad_due and monitor.menu_owner is None
  clock[0] = 20.
  monitor.update(True)
  receive(monitor, clock, TARGET, 20., onroad=True)
  assert monitor.policy.pending is None and not monitor.view.onroad_due
  monitor.update(False, force=True)
  assert not monitor.view.offroad_due
  assert monitor.receiver.saved_values[-1]['pending'] is None


def test_programming_pauses_menu_observation_and_reboot_receipt_starts_a_new_window(tmp_path, monkeypatch):
  monitor, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  monitor.set_menu_visible(object(), True)
  monitor.update(False)
  monitor.receiver.receipt = {'phase': 'programming'}
  clock[0] = 11.
  monitor.update(False)
  assert not monitor.receiver.active
  monitor.receiver.events.append((OLD, 11.))
  monitor.receiver.receipt = {'phase': 'awaiting_onroad', 'rebooted_at': 12.}
  clock[0] = 13.
  monitor.update(False)
  assert monitor.receiver.active and monitor.menu_started == 13.
  assert monitor.policy.record is None
  receive(monitor, clock, TARGET, 13.)
  assert monitor.view.check_state == 'complete' and monitor.view.current == TARGET
  assert not monitor.receiver.confirmations  # A menu CAN record alone does not certify a USB flash job.


def test_hidden_menu_records_do_not_become_fresh_when_reopened(tmp_path, monkeypatch):
  monitor, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  owner = object()
  monitor.set_menu_visible(owner, True)
  monitor.update(False)
  monitor.receiver.events.append((TARGET, 10.))
  monitor.set_menu_visible(owner, False)
  clock[0] = 11.
  monitor.update(False)
  assert monitor.policy.record is None
  monitor.set_menu_visible(owner, True)
  monitor.update(False, force=True)
  receive(monitor, clock, TARGET, 11.)
  assert monitor.policy.record.stamp == 12. and monitor.view.check_state == 'complete'


def test_pending_drive_reminder_is_available_at_next_drive_without_menu_or_new_can(tmp_path, monkeypatch):
  monitor, _, clock, _ = setup_monitor(tmp_path, monkeypatch)
  monitor.update(True)
  receive(monitor, clock, OLD, 10., onroad=True)
  monitor.acknowledge('onroad')
  monitor.update(False, force=True)
  assert monitor.view.offroad_due
  clock[0] = 30.
  monitor.update(True)
  assert monitor.view.onroad_due and monitor.view.pending == OLD
  assert monitor.view.check_state == 'checking' and monitor.menu_owner is None
  clock[0] = 40.
  monitor.update(True)
  assert monitor.view.check_state == 'expired' and monitor.view.onroad_due
  assert monitor.policy.pending.identity == OLD
