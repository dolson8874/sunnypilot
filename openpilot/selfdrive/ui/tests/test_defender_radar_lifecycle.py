from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
import pytest

from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
from openpilot.selfdrive.ui.landrover.radar_motion import Motion
from openpilot.selfdrive.ui.onroad.defender_radar import MAX_RECEIVE_GAP_NS, RadarMarkerScans, Target, select_radar_target, target_is_current
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.tests.radar_test_messages import seal_frames


START = 2_000_000_000
PERIOD = 110_000_000
SLOT = 4


def scan_frames(scans, counter, *, occupied=True, restart=False, speed_raw=2048, source=1):
  m0, _, m2, _, m4, _ = scans.decoder.layout.slots[SLOT]
  payloads = {m0: (0x1fdfc50 << 36) if restart else 0,
              m2: 300 << 28 | speed_raw << 39 | 1032 << 51,
              m4: ((SLOT + 1) if occupied else 0) << 20 | 7 << 16}
  frames = [CanData(address, ((counter & 15) | payloads.get(address, 0)).to_bytes(message.size, 'little'), source)
            for address, message in sorted(scans.decoder.layout.messages.items())]
  return [CanData(*frame) for frame in seal_frames(frames, counter)]


def tracked_scan():
  scans = RadarMarkerScans()
  for i in range(3):
    scans.update(START + i * PERIOD, scan_frames(scans, i))
  assert len(scans.targets) == 1 and scans.targets[0].stable
  return scans


def test_observed_slot_generation_tracks_empty_reuse_restart_and_timeout_without_vehicle_identity():
  scans = tracked_scan()
  first = scans.lifecycles[SLOT]
  assert first.generation == 1 and first.publication_counter_u8 == 1
  for index, occupied, restart in ((3, False, False), (4, True, False), (5, True, False)):
    scans.update(START + index * PERIOD, scan_frames(scans, index, occupied=occupied, restart=restart))
  reused = scans.lifecycles[SLOT]
  assert reused.generation == first.generation + 1
  assert reused.boundary_reason == 'OCCUPIED_AFTER_EMPTY_OR_UNKNOWN'
  scans.update(START + 6 * PERIOD, scan_frames(scans, 6, restart=True))
  scans.update(START + 7 * PERIOD, scan_frames(scans, 7, restart=True))
  assert scans.lifecycles[SLOT].generation == reused.generation + 1
  assert scans.lifecycles[SLOT].boundary_reason == 'REINITIALIZATION_OBSERVED'
  scans.expire(START + 20 * PERIOD)
  assert not scans.lifecycles
  scans.update(START + 21 * PERIOD, scan_frames(scans, 8))
  scans.update(START + 22 * PERIOD, scan_frames(scans, 9))
  assert scans.lifecycles[SLOT].generation == reused.generation + 2
  assert scans.lifecycles[SLOT].boundary_reason == 'PUBLICATION_CONTINUITY_LOST'


def test_f_zero_does_not_remove_an_occupied_slot_when_q_and_r_change():
  outputs = []
  for f in (0, 1):
    scans = RadarMarkerScans()
    for i in range(3):
      members = scans.decoder.layout.slots[SLOT]
      frames = []
      for address, data, source in scan_frames(scans, i):
        word = int.from_bytes(data, 'little')
        if address == members[2]:
          word = (word & ~(2047 << 17)) | ((1279 + i) << 17)
        elif address == members[3]:
          word = (word & ~(127 << 32)) | ((22 - i) << 32)
        elif address == members[4]:
          word = (word & ~(1 << 26)) | (f << 26)
        frames.append(CanData(address, word.to_bytes(len(data), 'little'), source))
      scans.update(START + i * PERIOD, [CanData(*frame) for frame in seal_frames(frames, i)])
    assert len(scans.targets) == 1 and scans.targets[0].stable
    outputs.append(scans.targets)
  assert outputs[0] == outputs[1]


@pytest.mark.parametrize('flag', [0, 1])
@pytest.mark.parametrize('q_values', [(1440, 480, 160), (1458, 648, 288), (1458, 972, 648), (0, 0, 0)])
def test_raw_fqr_decay_patterns_do_not_invalidate_a_stable_display_candidate(flag, q_values):
  # Preserve the observed raw patterns without interpreting Q as quality/time.
  scans = RadarMarkerScans()
  for i, q in enumerate(q_values):
    members = scans.decoder.layout.slots[SLOT]
    frames = []
    for address, data, source in scan_frames(scans, i):
      word = int.from_bytes(data, 'little')
      if address == members[2]:
        word = (word & ~(2047 << 17)) | (q << 17)
      elif address == members[3]:
        word = (word & ~(127 << 32)) | ((0, 127, 3)[i] << 32)
      elif address == members[4]:
        word = (word & ~(1 << 26)) | (flag << 26)
      frames.append(CanData(address, word.to_bytes(len(data), 'little'), source))
    scans.update(START + i * PERIOD, [CanData(*frame) for frame in seal_frames(frames, i)])
  assert len(scans.targets) == 1 and scans.targets[0].stable
  assert scans.targets[0].distance == 30. and scans.targets[0].speed == 0.


@pytest.mark.parametrize('address,bit', [(0x191, 61), (0x192, 55)])
def test_observed_header_bits_are_not_physical_validity_gates(address, bit):
  scans = RadarMarkerScans()
  for i in range(3):
    frames = [CanData(a, (int.from_bytes(data, 'little') | (1 << bit)).to_bytes(len(data), 'little') if a == address else data, bus)
              for a, data, bus in scan_frames(scans, i)]
    scans.update(START + i * PERIOD, [CanData(*frame) for frame in seal_frames(frames, i)])
  assert len(scans.targets) == 1 and scans.targets[0].stable


def test_live_snapshot_survives_old_member_age_without_rewriting_measurement_time():
  scans = tracked_scan()
  target = scans.targets[0]
  assert target.time_ns == START + PERIOD
  assert scans.received_ns == START + 2 * PERIOD
  assert scans.deadline_ns == scans.received_ns + 3 * PERIOD
  now = scans.received_ns + PERIOD - 1
  scans.expire(now)
  assert now - target.time_ns > 200_000_000
  assert target_is_current(target, now)
  assert select_radar_target(scans.targets, None, [0., 100.], [-1., -1.], now) == (target, False)
  assert not target_is_current(target, target.time_ns - 1)
  assert not target_is_current(target, target.valid_until_ns + 1)


def test_new_complete_vacancy_clears_old_slot_and_reuse_needs_new_history():
  scans = tracked_scan()
  scans.update(START + 3 * PERIOD, scan_frames(scans, 3, occupied=False))
  assert scans.targets[0].stable  # The vacancy scan is still being assembled.
  scans.update(START + 4 * PERIOD, scan_frames(scans, 4))
  assert scans.targets == ()  # The verified vacancy immediately removes the old target.
  scans.update(START + 5 * PERIOD, scan_frames(scans, 5))
  assert not scans.targets[0].stable
  scans.update(START + 6 * PERIOD, scan_frames(scans, 6))
  assert scans.targets[0].stable


def test_restart_cannot_reuse_the_old_identity_even_with_unchanged_position():
  scans = tracked_scan()
  scans.update(START + 3 * PERIOD, scan_frames(scans, 3, restart=True))
  scans.update(START + 4 * PERIOD, scan_frames(scans, 4))
  assert not scans.targets[0].stable
  scans.update(START + 5 * PERIOD, scan_frames(scans, 5))
  assert not scans.targets[0].stable
  scans.update(START + 6 * PERIOD, scan_frames(scans, 6))
  assert scans.targets[0].stable


@pytest.mark.parametrize('traffic', ['none', 'headers', 'wrong_bus', 'duplicate', 'missing_member', 'wrong_counter'])
def test_incomplete_or_unrelated_traffic_cannot_refresh_the_watchdog(traffic):
  scans = tracked_scan()
  frames = scan_frames(scans, 3)
  if traffic == 'headers':
    frames = frames[:1]
  elif traffic == 'wrong_bus':
    frames = scan_frames(scans, 3, source=0)
  elif traffic == 'duplicate':
    frames.insert(2, frames[1])
  elif traffic == 'missing_member':
    frames.pop(2)
  elif traffic == 'wrong_counter':
    address, data, source = frames[2]
    frames[2] = CanData(address, bytes([(data[0] & 0xf0) | 9]) + data[1:], source)
  elif traffic == 'none':
    frames = []
  scans.update(START + 3 * PERIOD, frames)
  # The first header may still legitimately publish the preceding complete scan.
  old = scans.targets
  deadline = scans.deadline_ns
  for i in range(4, 9):
    bad = scan_frames(scans, i)[:1] if traffic not in ('none', 'wrong_bus') else []
    scans.update(START + i * PERIOD, bad)
    assert scans.deadline_ns in (deadline, 0)
  assert scans.targets == () and scans.deadline_ns == 0
  assert not target_is_current(old[0], deadline + 1)


def test_receive_watchdog_is_bounded_and_old_packets_cannot_revive_it():
  scans = RadarMarkerScans()
  period = 170_000_000
  for i in range(3):
    scans.update(START + i * period, scan_frames(scans, i))
  target = scans.targets[0]
  assert scans.deadline_ns == scans.received_ns + MAX_RECEIVE_GAP_NS
  assert target.valid_until_ns <= target.time_ns + MAX_RECEIVE_GAP_NS
  scans.expire(scans.deadline_ns + 1)
  assert scans.targets == ()
  scans.update(START + period, scan_frames(scans, 1))
  assert scans.targets == ()


def test_unknown_scan_then_recovery_requires_consecutive_new_observations():
  scans = tracked_scan()
  broken = scan_frames(scans, 3)
  broken.pop(2)
  scans.update(START + 3 * PERIOD, broken)
  scans.update(START + 4 * PERIOD, scan_frames(scans, 4))
  assert scans.targets[0].stable  # No verified vacancy; bounded receive wait.
  scans.update(START + 5 * PERIOD, scan_frames(scans, 5))
  assert not scans.targets[0].stable  # The gap cannot carry the old history.
  scans.update(START + 6 * PERIOD, scan_frames(scans, 6))
  assert scans.targets[0].stable


def test_counter_wrap_and_zero_relative_speed_preserve_occupied_track():
  scans = RadarMarkerScans()
  for i, counter in enumerate((254, 255, 0, 1)):
    scans.update(START + i * PERIOD, scan_frames(scans, counter))
  assert scans.targets[0].stable
  assert scans.targets[0].speed == 0.
  now = START + 3 * PERIOD
  assert select_radar_target(scans.targets, None, [0., 100.], [-1., -1.], now)[0] is scans.targets[0]
  assert select_radar_target(scans.targets, None, [0., 100.], [5., 5.], now) == (None, False)


def test_display_uses_new_snapshot_immediately_and_keeps_fresh_model_separate(monkeypatch):
  scans = tracked_scan()
  widget = markers.DefenderLeadMarkers()
  widget._motion = Motion(time_ns=scans.received_ns+PERIOD-1,car_ns=scans.received_ns+PERIOD-1,
                          speed=20.,curvature=.0022,curvature_error=.0001,reason=None)
  monkeypatch.setattr(widget, '_start', lambda: None)
  monkeypatch.setattr(widget, '_readout_bounds', lambda *a, **kw: None)
  draw = Mock(return_value=[])
  monkeypatch.setattr(widget, '_draw_leads', draw)
  model = SimpleNamespace(timestampEof=0, leadsV3=[], velocity=SimpleNamespace(x=[10.]),
                          position=SimpleNamespace(x=[0., 100.], y=[-1., -1.]))

  class State:
    valid = {'modelV2': True}
    logMonoTime = {'modelV2': 0}

    def __getitem__(self, key):
      assert key == 'modelV2'
      return model

  now = scans.received_ns + PERIOD - 1
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: now)
  model.timestampEof = now
  widget._targets = scans.targets
  renderer = SimpleNamespace(project_defender_lead=lambda *args, **kwargs: (100., 100.))
  rect = rl.Rectangle(0., 0., 2160., 1080.)
  widget.draw(rect, renderer, State())
  assert draw.call_args.args[2] == (100., 100.)
  assert widget._markers[1] is scans.targets[0]
  # A new empty snapshot must remove the marker without waiting for a timer/model frame.
  widget._targets = ()
  widget.draw(rect, renderer, State())
  assert draw.call_args.args[2] is None
  widget._targets = scans.targets
  widget.draw(rect, renderer, State())
  assert draw.call_args.args[2] == (100., 100.)
  now = scans.deadline_ns + 1
  model.timestampEof = now
  widget.draw(rect, renderer, State())
  assert draw.call_args.args[2] is None


def test_receiver_expires_on_socket_timeout_without_any_new_can(monkeypatch):
  scans = tracked_scan()
  widget = markers.DefenderLeadMarkers()
  widget._targets = scans.targets
  monkeypatch.setattr(markers, 'RadarMarkerScans', lambda: scans)
  monkeypatch.setattr(markers, 'drop_realtime', lambda: None)
  monkeypatch.setattr(markers.messaging, 'sub_sock', lambda *args, **kwargs: object())
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: scans.received_ns + MAX_RECEIVE_GAP_NS + 1)

  def empty(_):
    widget._stop.set()
    return None

  monkeypatch.setattr(markers.messaging, 'recv_one', empty)
  widget._run()
  assert widget._targets == ()


def display_fixture(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  widget._motion = Motion(time_ns=START,car_ns=START,speed=20.,curvature=.0022,curvature_error=.0001,reason=None)
  monkeypatch.setattr(widget, '_start', lambda: None)
  monkeypatch.setattr(widget, '_readout_bounds', lambda *a, **kw: None)
  monkeypatch.setattr(widget, '_draw_leads', Mock(return_value=[]))
  widget._targets = (Target(START, 30., 1., -1., slot=SLOT, valid_until_ns=START + 1_000_000_000),)
  model = SimpleNamespace(timestampEof=START, leadsV3=[], velocity=SimpleNamespace(x=[10.]),
                          position=SimpleNamespace(x=[0., 100.], y=[-1., -1.]))

  class State:
    valid = {'modelV2': True}
    logMonoTime = {'modelV2': START}

    def __getitem__(self, key):
      assert key == 'modelV2'
      return model

  return widget, model, State(), rl.Rectangle(0., 0., 2160., 1080.), SimpleNamespace(project_defender_lead=lambda *args, **kwargs: (100., 100.))


def test_fast_display_refresh_samples_only_detailed_audit(monkeypatch):
  widget, model, sm, rect, renderer = display_fixture(monkeypatch)
  selector = Mock(wraps=markers.select_motion_target)
  monkeypatch.setattr(markers, 'select_motion_target', selector)
  now = START
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: now)
  for offset in range(0, 300_000_000, 10_000_000):
    now = model.timestampEof = START + offset
    widget._motion = Motion(time_ns=now,car_ns=now,speed=20.,curvature=.0022,curvature_error=.0001,reason=None)
    widget.draw(rect, renderer, sm)
    assert widget._markers[1] is widget._targets[0] and not widget._markers[2]
    assert widget._pending_audit['decision']['decision_ns'] == now
  assert selector.call_count == 30
  samples = [call.kwargs['audit']['audit_ns'] for call in selector.call_args_list if call.kwargs['audit'] is not None]
  assert samples == [START, START + 100_000_000, START + 200_000_000]
  assert widget._pending_audit['sample']['audit_ns'] == START + 200_000_000


def test_model_stale_and_same_slot_recovery_have_separate_display_transitions(monkeypatch):
  widget, model, sm, rect, renderer = display_fixture(monkeypatch)
  now = START
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: now)
  widget.draw(rect, renderer, sm)
  selected_change = widget._pending_audit['trace']['last_selection_change']
  sm.valid['modelV2'] = False
  now += 10_000_000
  widget.draw(rect, renderer, sm)
  trace = widget._pending_audit['trace']
  assert widget._markers[1] is widget._targets[0] and trace['display_state'] == 'RADAR_NOT_PROJECTED'
  assert trace['last_selector_slot'] == trace['last_valid_radar_slot'] == SLOT
  assert trace['last_selection_change'] is selected_change
  # Repeated stale draws must not grow history; recovery does not invent a new radar track.
  now += 10_000_000
  widget.draw(rect, renderer, sm)
  sm.valid['modelV2'] = True
  now += 10_000_000
  model.timestampEof = now
  widget.draw(rect, renderer, sm)
  trace = widget._pending_audit['trace']
  assert trace['last_selection_change'] is selected_change
  assert trace['last_selector_slot'] == trace['last_valid_radar_slot'] == SLOT
  assert widget._markers[1] is widget._targets[0]
  events = widget._pending_audit['display_transitions']
  assert [(e['to_state'], e['to_slot'], e['time_ns']) for e in events] == [
    ('RADAR_VISIBLE', SLOT, START), ('RADAR_NOT_PROJECTED', SLOT, START + 10_000_000), ('RADAR_VISIBLE', SLOT, START + 30_000_000),
  ]
  assert events[-1]['previous_since_ns'] == START + 10_000_000


def test_bad_crc_retains_last_complete_observation_without_refreshing_it():
  scans = tracked_scan()
  packets = scan_frames(scans, 3)
  address = scans.decoder.layout.slots[SLOT][2]
  packets = [CanData(a, bytes([data[0]]) + bytes([data[1] ^ 0x10]) + data[2:] if a == address else data, bus)
             for a, data, bus in packets]
  scans.update(START + 3 * PERIOD, packets)
  previous_receipts = scans.receipts
  previous_deadline = scans.deadline_ns
  scans.update(START + 4 * PERIOD, scan_frames(scans, 4))
  assert scans.decoder.last_result.reason == 'SLOT_CRC'
  assert scans.receipts is previous_receipts and scans.deadline_ns == previous_deadline
  assert scans.slot_states[SLOT][0] == 'occupied'  # Last accepted scan, not the rejected input.
  scans.expire(previous_deadline + 1)
  assert scans.targets == () and scans.slot_states[SLOT][0] == 'stale'


def test_received_empty_is_distinct_from_missing_or_invalid_input():
  scans = tracked_scan()
  scans.update(START + 3 * PERIOD, scan_frames(scans, 3, occupied=False))
  scans.update(START + 4 * PERIOD, scan_frames(scans, 4))
  assert scans.slot_states[SLOT] == ('observed-empty', 'ZERO_SLOT_INDEX')
  assert scans.targets == ()
