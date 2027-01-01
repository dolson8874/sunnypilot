"""Request rejection evidence, bounded logging and isolation from the policy."""

import json
import logging
import socket
from unittest.mock import Mock

import pytest
import zstandard

from openpilot.cereal import log, messaging
from openpilot.common.hardware.hw import Paths
from openpilot.common.logging_extra import SwagLogger, SwagFormatter
from openpilot.common.swaglog import UnixDomainSocketHandler
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.mads.landrover import LandroverMadsPolicy
from openpilot.sunnypilot.mads.landrover_diagnostics import LIFECYCLE_LIMIT, STATE_LIMIT, MAX_EVENT_NAMES, age_ns
from openpilot.sunnypilot.mads.tests.test_defender_acc_linked import E, Settings, PandaStream, config, state, step
from openpilot.tools.lib.logreader import LogReader


START = 1_000_000_000


@pytest.fixture
def diagnosed(monkeypatch):
  sink = Mock()
  monkeypatch.setattr('openpilot.sunnypilot.mads.landrover.cloudlog.event', sink)
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  stream.logMonoTime['carState'] = START
  return policy, stream, sink


def records(sink, action=None):
  return [call.kwargs for call in sink.call_args_list if action is None or call.kwargs.get('action') == action]


@pytest.mark.parametrize('cause', ['no_entry', 'brake'])
def test_initial_rejection_is_logged_without_starting_or_retrying(diagnosed, cause):
  policy, stream, sink = diagnosed
  step(policy, stream, state(False), now=START)
  events, esp = Events(), EventsSP()
  if cause == 'no_entry':
    events.add(log.OnroadEvent.EventName.selfdriveInitializing)
  policy.update_defender(state(True, brakePressed=cause == 'brake'), False, events, esp, stream, START+10_000_000)
  rejected = records(sink, 'reject')
  assert len(rejected) == 1 and not policy.pending_until_ns and not esp.has(E.lkasEnable)
  assert rejected[0]['reason'] == ('no_entry' if cause == 'no_entry' else 'brake_disengage')
  assert rejected[0]['request_basis'] == 'validated_edge'
  assert ('selfdriveInitializing' in rejected[0]['blocking_events']) == (cause == 'no_entry')
  assert rejected[0]['raw_hud_state'] is None and rejected[0]['hud_received_ns'] is None
  assert rejected[0]['car_state_age_ns'] == rejected[0]['panda_age_ns'] == 10_000_000
  step(policy, stream, state(True), now=START+20_000_000)
  assert not policy.pending_until_ns and not records(sink, 'request')
  step(policy, stream, state(False), now=START+30_000_000)
  step(policy, stream, state(True), now=START+40_000_000)
  assert len(records(sink, 'request')) == 1


@pytest.mark.parametrize('uem,block,reason', [(True, False, 'on_without_valid_off_edge'),
                                          (True, True, 'on_without_valid_off_edge'), (False, False, 'uem_disabled')])
def test_startup_or_recovery_is_reported_without_inventing_a_driver_request(monkeypatch, uem, block, reason):
  sink = Mock()
  monkeypatch.setattr('openpilot.sunnypilot.mads.landrover.cloudlog.event', sink)
  cp = config(Settings(MadsUnifiedEngagementMode=uem))
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  step(policy, stream, state(True, blockPcmEnable=block), now=START)
  q = records(sink, 'reject')[0]
  assert q['request_basis'] == 'reported_rise_only' and q['reason'] == reason
  assert not records(sink, 'request') and not policy.pending_until_ns
  step(policy, stream, state(True), now=START+10_000_000)
  assert len(records(sink, 'reject')) == 1


def test_permission_wait_and_finish_keep_the_original_deadline(diagnosed):
  policy, stream, sink = diagnosed
  stream.panda.controlsAllowedLateral = False
  step(policy, stream, state(False), now=START)
  step(policy, stream, state(True), now=START+10_000_000)
  deadline = policy.pending_until_ns
  step(policy, stream, state(True), now=START+20_000_000)
  assert policy.pending_until_ns == deadline == START+260_000_000
  assert records(sink, 'request')[0]['pending_until_ns'] == deadline
  assert records(sink, 'request')[0]['panda_controls_allowed_lateral'] is False
  step(policy, stream, state(True), now=deadline)
  assert records(sink, 'finish')[0]['reason'] == 'timeout' and not policy.pending_until_ns
  stream.panda.controlsAllowedLateral = True
  stream.logMonoTime['pandaStates'] = deadline+1
  assert not step(policy, stream, state(True), now=deadline+1).has(E.lkasEnable)


@pytest.mark.parametrize('mode,expected', [(0, True), (1, False), (2, False)])
def test_brake_diagnostic_reuses_explicit_button_request_policy(monkeypatch, mode, expected):
  sink = Mock()
  monkeypatch.setattr('openpilot.sunnypilot.mads.landrover.cloudlog.event', sink)
  cp = config(Settings(MadsSteeringMode=mode))
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  result = step(policy, stream, state(False, brakePressed=True), now=START, request=True)
  assert result.has(E.lkasEnable) == expected
  assert bool(records(sink, 'reject')) != expected
  if expected:
    assert not any(r.get('reason') == 'brake_at_request' for r in records(sink))


@pytest.mark.parametrize('fresh,transport,valid', [(True, True, True), (False, True, True),
                                                 (True, False, True), (True, True, False)])
def test_hud_hold_diagnosis_never_changes_panda_permission_or_deadline(diagnosed, fresh, transport, valid):
  from types import SimpleNamespace as NS
  policy, stream, sink = diagnosed
  stream.panda.controlsAllowedLateral = False
  step(policy, stream, state(False), now=START, request=True)
  deadline = policy.pending_until_ns
  original_get = stream.__class__.__getitem__
  class WithHud(type(stream)):
    def __getitem__(self, key):
      if key == 'carStateSP':
        return NS(defenderHud=NS(state='lateralHold', transportValid=transport,
                                receivedMonoTime=deadline - (10_000_000 if fresh else 250_000_000)))
      return original_get(self, key)

    def all_checks(self, keys):
      return valid if keys == ['carStateSP'] else self.good
  stream.__class__ = WithHud
  stream.logMonoTime['carStateSP'] = deadline
  result = step(policy, stream, state(False), now=deadline)
  assert not result.has(E.lkasEnable) and not policy.pending_until_ns
  assert stream.panda.controlsAllowedLateral is False
  assert records(sink, 'finish')[-1]['reason'] == ('hud_hold_new_request_blocked' if fresh and transport and valid else 'timeout')


def test_stable_state_has_no_periodic_payload_and_disable_is_deduplicated(diagnosed):
  policy, stream, sink = diagnosed
  for i in range(1000):
    step(policy, stream, state(False), now=START+i*10_000_000)
  assert len(records(sink)) == 1
  cs = state(True, canValid=False)
  for i in range(100):
    policy.update_defender(cs, True, Events(), EventsSP(), stream, START+20_000_000_000+i*10_000_000)
  assert len(records(sink, 'disable')) == 1
  assert policy.diagnostics.repeated == 99


def test_flood_is_bounded_and_counts_include_only_local_suppression(diagnosed):
  policy, stream, sink = diagnosed
  for i in range(1000):
    events = Events()
    if i % 2:
      events.add(log.OnroadEvent.EventName.selfdriveInitializing)
    policy.update_defender(state(bool(i % 2)), False, events, EventsSP(), stream, START+i*100_000)
  rows = records(sink)
  assert len(rows) <= LIFECYCLE_LIMIT+STATE_LIMIT+1
  assert records(sink, 'reject')[0]['reason'] == 'no_entry'
  assert policy.diagnostics.rate_limited > 0
  step(policy, stream, state(False), now=START+1_000_000_000)
  summary = records(sink, 'summary')[0]
  assert summary['rate_limited_total'] > 0 and summary['emit_failures_total'] == 0
  assert 'ipc_drops' not in summary
  assert max(len(json.dumps(row)) for row in records(sink)) < 4096
  assert all('error' not in row for row in records(sink))


def test_first_rejection_has_a_reserved_record_after_other_budget_is_exhausted(diagnosed):
  policy, stream, sink = diagnosed
  step(policy, stream, state(False), now=START)
  for _ in range(LIFECYCLE_LIMIT+5):
    policy.diagnostics.emit('request', source='test')
  events = Events()
  events.add(log.OnroadEvent.EventName.selfdriveInitializing)
  policy.update_defender(state(True), False, events, EventsSP(), stream, START+1)
  assert records(sink, 'reject')[0]['reason'] == 'no_entry'
  assert len(records(sink)) <= LIFECYCLE_LIMIT+STATE_LIMIT+1


def test_backward_time_does_not_refill_budget_and_bad_times_remain_unknown(diagnosed):
  policy, stream, sink = diagnosed
  step(policy, stream, state(False), now=START)
  for _ in range(LIFECYCLE_LIMIT+5):
    policy.diagnostics.emit('request')
  count = sink.call_count
  policy.diagnostics.context = (*policy.diagnostics.context[:-1], START-100_000_000)
  policy.diagnostics.emit('request')
  assert sink.call_count == count
  assert age_ns(START, None) is None and age_ns(START, 0) is None
  assert age_ns(START, START+1) is None and age_ns(START, START) == 0


@pytest.mark.parametrize('failure', ['logger', 'snapshot'])
def test_logging_failure_does_not_change_enable_or_disable(diagnosed, failure):
  policy, stream, sink = diagnosed
  if failure == 'logger':
    sink.side_effect = OSError('test logger unavailable')
  else:
    policy.diagnostics._snapshot = Mock(side_effect=ValueError('test metadata unavailable'))
  step(policy, stream, state(False), now=START)
  assert step(policy, stream, state(True), now=START+10_000_000).has(E.lkasEnable)
  assert policy.diagnostics.emit_failures > 0
  assert step(policy, stream, state(True, brakePressed=True), now=START+20_000_000, active=True).has(E.lkasDisable)


def test_event_details_are_bounded_and_do_not_hide_the_need_for_more_evidence(diagnosed):
  policy, stream, sink = diagnosed
  events = Events()
  mapping = events.get_events_mapping()
  from openpilot.selfdrive.selfdrived.events import ET
  for key, types in mapping.items():
    if ET.NO_ENTRY in types:
      events.add(key)
  policy.update_defender(state(True, vEgo=float('nan')), False, events, EventsSP(), stream, START)
  row = records(sink, 'reject')[0]
  assert len(row['blocking_events']) == MAX_EVENT_NAMES and row['events_truncated']
  assert row['v_ego_mps'] is None and row['raw_hud_state'] is None
  assert len(json.dumps(row, allow_nan=False)) < 4096


def test_non_defender_policy_does_not_create_diagnostics():
  from opendbc.car import structs
  from opendbc.car.landrover.values import CAR
  cp = structs.CarParams(carFingerprint=CAR.RANGEROVER_VOGUE_2017, brand='landrover')
  policy = LandroverMadsPolicy(cp)
  assert policy.diagnostics is None


def test_real_nonblocking_cloudlog_packet_roundtrips_into_rlog(monkeypatch, tmp_path):
  address = str(tmp_path/'log.sock')
  monkeypatch.setattr(Paths, 'swaglog_ipc', staticmethod(lambda: address))
  receiver = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  receiver.bind(address)
  receiver.settimeout(.5)
  logger = SwagLogger()
  logger.setLevel(logging.INFO)
  handler = UnixDomainSocketHandler(SwagFormatter(logger))
  logger.addHandler(handler)
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  policy.diagnostics.logger = logger
  try:
    step(policy, stream, state(True), now=START)
    packets = [receiver.recv(16384), receiver.recv(16384)]
    assert all(packet[0] == logging.INFO for packet in packets)
    assert handler.sock.getblocking() is False
    # logmessaged forwards this exact JSON string as logMessage. This is a
    # serialization test, not an execution of native loggerd on a device.
    payloads = [p[1:].decode() for p in packets]
    path = tmp_path/'rlog.zst'
    path.write_bytes(zstandard.ZstdCompressor().compress(b''.join(
      messaging.new_message(None, valid=True, logMessage=p).to_bytes() for p in payloads)))
    recovered = [json.loads(e.logMessage) for e in LogReader(str(path))]
    assert [r['msg']['action'] for r in recovered] == ['reject', 'state']
    assert recovered[0]['msg']['reason'] == 'on_without_valid_off_edge'
  finally:
    logger.removeHandler(handler)
    handler.close()
    receiver.close()
