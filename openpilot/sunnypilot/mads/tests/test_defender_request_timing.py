"""Exercise delayed and stale Panda replies without a synchronous test adapter."""
import pytest

from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.mads.landrover import LandroverMadsPolicy
from openpilot.sunnypilot.mads.tests.test_defender_acc_linked import E, Settings, PandaStream, config, state

START = 1_000_000_000


def poll(policy, stream, now, *, request=False, enabled=False, acc=False, brake=False, disable=False):
  events, sp = Events(), EventsSP()
  if request:
    sp.add(E.lkasEnable)
  if disable:
    sp.add(E.lkasDisable)
  policy.update_defender(state(acc, brakePressed=brake), enabled, events, sp, stream, now)
  return sp


@pytest.mark.parametrize('uem', (False, True))
@pytest.mark.parametrize('delay_ms', (0, 10, 50, 100, 200, 249, 250, 300))
def test_button_request_waits_for_a_post_request_reply_with_acc_off(uem, delay_ms):
  cp = config(Settings(MadsUnifiedEngagementMode=uem))
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  stream.panda.controlsAllowedLateral = False
  assert not poll(policy, stream, START, request=True).has(E.lkasEnable)
  deadline = policy.pending_until_ns
  for ms in range(1, max(1, delay_ms)):
    assert not poll(policy, stream, START + ms * 1_000_000).has(E.lkasEnable)
    assert policy.pending_until_ns == (deadline if ms < 250 else 0)
  now = START + max(1, delay_ms) * 1_000_000
  stream.logMonoTime['pandaStates'] = now
  stream.panda.controlsAllowedLateral = True
  assert poll(policy, stream, now).has(E.lkasEnable) == (delay_ms < 250)
  assert not policy.pending_until_ns
  assert not poll(policy, stream, now + 1_000_000).has(E.lkasEnable)


def test_cached_permission_cannot_enable_the_opposite_button_transition():
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  stream.logMonoTime['pandaStates'] = START - 20_000_000
  assert not poll(policy, stream, START, request=True).has(E.lkasEnable)
  stream.logMonoTime['pandaStates'] = START + 10_000_000
  stream.panda.controlsAllowedLateral = False  # Native toggled OFF, as in route 001c.
  assert not poll(policy, stream, START + 10_000_000).has(E.lkasEnable)
  assert not poll(policy, stream, START + 250_000_000).has(E.lkasEnable)


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_explicit_off_cancels_a_pending_request_even_with_brake_held(mode):
  cp = config(Settings(MadsSteeringMode=mode))
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  stream.panda.controlsAllowedLateral = False
  poll(policy, stream, START, request=True)
  poll(policy, stream, START + 10_000_000, brake=True, disable=True)
  assert not policy.pending_until_ns
  stream.logMonoTime['pandaStates'] = START + 20_000_000
  stream.panda.controlsAllowedLateral = True
  assert not poll(policy, stream, START + 20_000_000).has(E.lkasEnable)


def test_acc_request_is_cancelled_by_acc_off_but_button_request_is_not():
  cp = config()
  for button in (False, True):
    policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
    stream.panda.controlsAllowedLateral = False
    poll(policy, stream, START - 10_000_000)
    poll(policy, stream, START, request=button, acc=True)
    poll(policy, stream, START + 10_000_000)
    assert bool(policy.pending_until_ns) == button


def test_repeated_request_does_not_extend_deadline_or_accept_equal_timestamp():
  cp = config()
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  poll(policy, stream, START, request=True)
  assert policy.pending_until_ns == START + 250_000_000
  assert not poll(policy, stream, START + 100_000_000, request=True).has(E.lkasEnable)
  assert policy.pending_until_ns == START + 250_000_000


@pytest.mark.parametrize('uem', (False, True))
@pytest.mark.parametrize('mode', (0, 1, 2))
def test_explicit_request_at_standstill_matches_brake_mode(uem, mode):
  cp = config(Settings(MadsUnifiedEngagementMode=uem, MadsSteeringMode=mode))
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  stream.panda.controlsAllowedLateral = False
  poll(policy, stream, START, brake=True)  # No request from standing/brake alone.
  assert not policy.pending_until_ns
  assert not poll(policy, stream, START + 1, request=True, brake=True).has(E.lkasEnable)
  assert bool(policy.pending_until_ns) == (mode == 0)
  stream.logMonoTime['pandaStates'] = START + 10_000_000
  stream.panda.controlsAllowedLateral = mode == 0
  assert poll(policy, stream, START + 10_000_000, brake=True).has(E.lkasEnable) == (mode == 0)
  assert not poll(policy, stream, START + 20_000_000).has(E.lkasEnable)


@pytest.mark.parametrize('uem', (False, True))
def test_asl_non_enabling_report_does_not_disable_established_mads_or_start_another(uem):
  cp = config(Settings(MadsUnifiedEngagementMode=uem, MadsSteeringMode=0))
  policy, stream = LandroverMadsPolicy(cp), PandaStream(cp)
  poll(policy, stream, START, acc=True, enabled=True)
  # CarState keeps availability only while the independent transport/LKAS
  # inputs remain valid. UNKNOWN ACC sets blockPcmEnable instead of availability.
  for index, acc in enumerate((False, False, True)):
    now = START + (index + 1) * 10_000_000
    stream.logMonoTime['pandaStates'] = now
    events, sp = Events(), EventsSP()
    policy.update_defender(state(acc, blockPcmEnable=True), True, events, sp, stream, now)
    assert not sp.has(E.lkasDisable) and not sp.has(E.lkasEnable)
  stream.good = False
  assert poll(policy, stream, START + 50_000_000, enabled=True).has(E.lkasDisable)
