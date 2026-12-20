"""Private read-only radar observer. No UI imports, CAN publisher or control API.

The inherited socketpair is the only IPC endpoint. Pickle is used only between
our own parent/child, never on a named socket or for externally supplied data.
Raw CAN is ordered; only assembled observer snapshots may be coalesced/dropped.
"""

# Scheduler/affinity setup intentionally precedes native library imports.
from collections import Counter
from itertools import islice
import os
import pickle
import select
import socket
import sys
import time


def configure_background(cpus):
  # Restore the pre-renderer permitted mask, as the existing video worker does.
  # Do not assign control/model cores or change the UI's FIFO/core5 policy.
  os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  os.sched_setaffinity(0, set(cpus))
  return {'pid': os.getpid(), 'affinity': sorted(os.sched_getaffinity(0)), 'scheduler': os.sched_getscheduler(0), 'clock': 'CLOCK_MONOTONIC'}


# Configure before importing numpy/DBC/messaging so native helper threads also
# inherit the background mask rather than the renderer's single core.
BOOT_STATUS = configure_background([int(cpu) for cpu in sys.argv[2].split(',')]) if __name__ == '__main__' else None

from capnp import KjException

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans
from openpilot.selfdrive.ui.onroad.defender_radar import MAX_RECEIVE_GAP_NS
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, MotionEstimator, StationaryTrack, CorridorHistory, select_motion_target
from openpilot.selfdrive.ui.landrover.candidate_ranking import CandidateRanker
from openpilot.selfdrive.ui.landrover.marker_pending import PendingDisplay, reject_pending_selection, REASON as PENDING_REASON
from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker, observation_key
from openpilot.selfdrive.ui.landrover.marker_scan_diagnostics import AcceptanceRecovery
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.radar_dbc import RADAR_BUS
from opendbc.car.landrover.radar_ccm_comparison import header_angles

CAN_FRAMES_PER_STEP = 64
PUBLISH_NS = 50_000_000
MOTION_POLL_S = 0.02
MAX_PACKET = 128 << 10
MAX_DRAIN = 16
IPC_VERSION = 9  # Eligible-observation evidence; mixed policies fail closed.


def consume_can(decoder, msg, stopped=lambda: False, after_step=None):
  start = time.monotonic_ns()
  iterator = iter(msg.can) if msg.valid else iter(())
  first = True
  while not stopped():
    chunk = list(islice(iterator, CAN_FRAMES_PER_STEP))
    if not chunk and not first:
      break
    first = False
    decoder.receive_counts['can_frames'] += len(chunk)
    decoder.receive_counts['max_can_frames_per_step'] = max(decoder.receive_counts['max_can_frames_per_step'], len(chunk))
    frames = [CanData(m.address, m.dat, m.src) for m in chunk if m.src == RADAR_BUS and m.address in decoder.decoder.layout.messages]
    decoder.update(msg.logMonoTime, frames, processed_ns=time.monotonic_ns())
    if after_step is not None:
      after_step()
    decoder.receive_counts['invalid_events'] += int(not msg.valid)
    if len(chunk) < CAN_FRAMES_PER_STEP:
      break
    decoder.receive_counts['scheduling_yields'] += 1
    time.sleep(0)
  decoder.receive_counts['events'] += 1
  decoder.receive_counts['max_process_duration_ns'] = max(decoder.receive_counts['max_process_duration_ns'], time.monotonic_ns() - start)


def send_snapshot(channel, packet, counts):
  data = pickle.dumps(packet, protocol=5)
  if len(data) > MAX_PACKET:
    counts['oversize'] += 1
    return
  try:
    channel.send(data, socket.MSG_DONTWAIT)
    counts['sent'] += 1
    return True
  except BlockingIOError:
    counts['snapshot_drops'] += 1  # Never block CAN on a slow/hidden/dead UI.
  return False


def receive_latest(channel):
  latest = None
  for _ in range(MAX_DRAIN):
    try:
      data, _, flags, _ = channel.recvmsg(MAX_PACKET, 0, socket.MSG_DONTWAIT)
    except BlockingIOError:
      break
    if not data:
      raise EOFError('Marker receiver closed')
    if flags & socket.MSG_TRUNC:
      raise ValueError('Oversize marker IPC')
    try:
      packet = pickle.loads(data)
    except (pickle.PickleError, EOFError, ImportError, AttributeError, TypeError) as error:
      raise ValueError('Invalid marker IPC payload') from error
    if not isinstance(packet, tuple) or len(packet) != 6 or packet[0] != IPC_VERSION:
      raise ValueError('Unsupported marker IPC')
    latest = packet
    channel.send(b'1', socket.MSG_DONTWAIT)  # One snapshot credit, never raw CAN.
  return latest


def poll_motion(sm, estimator, previous):
  start = time.monotonic_ns()
  try:
    sm.update(0)
    value = estimator.update(sm, time.monotonic_ns())
  except (ValueError, TypeError, OverflowError, AttributeError, KeyError, RuntimeError, KjException):
    value = Motion(time_ns=time.monotonic_ns(), reason='MOTION_OBSERVER_ERROR')
  end = time.monotonic_ns()
  gap = start - previous['started_ns'] if previous else None
  return value, {
    'started_ns': start,
    'finished_ns': end,
    'duration_ns': end - start,
    'poll_gap_ns': gap,
    'max_poll_gap_ns': max(previous.get('max_poll_gap_ns', 0), gap or 0),
    'period_s': MOTION_POLL_S,
    'clock': 'CLOCK_MONOTONIC',
    'last_input_reason': value.reason,
  }


class OrderedReceiver:
  def __init__(self, epoch=None):
    self.decoder = RadarMarkerScans()
    self.pending_display = PendingDisplay()
    self.counts = Counter()
    self.catching_up = False
    self.epoch = epoch
    self.motion = Motion()
    self.qualifier = EmphasisTracker()
    self.candidate_qualifiers = {}
    self.observation_qualifiers = {}
    self.observation_breaks = {}  # At most one diagnostic per physical slot.
    self.ranker = CandidateRanker()
    self.stationary = StationaryTrack()
    self.corridor_history = CorridorHistory()
    self.qualified_publication = None
    self.recovery = AcceptanceRecovery()
    self.selection_decision = {}
    self.selection_validation = {}
    self._alignment_scan = None
    self._alignment = None

  def set_motion(self, motion):
    self.motion = motion
    if motion.reason not in (None, 'STOPPED_WITHOUT_RECENT_HEADING'):
      for slot in self.observation_qualifiers:
        self.observation_breaks[slot] = (motion.checked_ns or motion.time_ns, motion.reason, self.observation_qualifiers[slot].key)
      self.qualifier.clear(motion.reason)
      for tracker in self.candidate_qualifiers.values():
        tracker.clear(motion.reason)
      self.candidate_qualifiers.clear()
      self.observation_qualifiers.clear()
      self.ranker.clear()
      self.stationary.clear(motion.reason)
      self.corridor_history.clear()
    if self.qualified_publication is not None:
      self.validate_selection(motion.checked_ns or motion.time_ns)

  def validate_selection(self, now_ns):
    # Revalidate the accepted choice on fresh motion, but never count motion
    # polls or promote a different slot without another normal accepted scan.
    start = time.process_time_ns()
    snapshot = (*self.snapshot(now_ns), (*self.epoch, self.counts['stream_epoch']))
    decision = {}
    self.ranker.blocked_slots = frozenset(i for i, state in enumerate(snapshot[2]) if state == ('incomplete', PENDING_REASON))
    candidate, _ = select_motion_target(snapshot[0], self.motion, now_ns, decision=decision,
      stationary=self.stationary, lifecycles=snapshot[7], receipts=snapshot[1], continuity=snapshot[8].get('continuity', ()),
      history=self.corridor_history, publication=self.decoder.publication, ranker=self.ranker)
    candidate = reject_pending_selection(candidate, snapshot, decision, stationary=self.stationary)
    # Receive-state conflicts retire the observation immediately. A geometric
    # motion veto hides selection, not the evidence from normal accepted scans;
    # only the next actual scan can continue or break eligible membership.
    retained = {t.slot: self.observation_qualifiers[t.slot] for t in snapshot[0]
      if t.slot in self.observation_qualifiers and snapshot[2][t.slot] == ('occupied', None)
      and observation_key(snapshot, t) == self.observation_qualifiers[t.slot].key}
    for slot in self.observation_qualifiers.keys() - retained.keys():
      self.observation_breaks[slot] = (now_ns, snapshot[2][slot][1] or 'CURRENT_OBSERVATION_STATE_CHANGED',
                                       self.observation_qualifiers[slot].key)
    self.observation_qualifiers = retained
    expected = self.selection_decision.get('selected_slot')
    current_slots = (decision.get('candidate_ranking') or {}).get('slots') or ((candidate.slot,) if candidate is not None else ())
    accepted_slots = (self.selection_decision.get('candidate_ranking') or {}).get('slots') or ((expected,) if expected is not None else ())
    valid_slots = tuple(slot for slot in accepted_slots if slot in current_slots and snapshot[2][slot] == ('occupied', None))
    same = candidate is not None and expected in valid_slots
    reason = None if same else decision.get('selection_reason') if candidate is None else 'CURRENT_CANDIDATE_CONFLICT'
    self.selection_validation = {'validated_ns': now_ns, 'reason': reason, 'selected_slot': expected if same else None,
                                 'current_candidate_slot': candidate.slot if candidate is not None else None,
                                 'valid_slots': valid_slots,
                                 'ambiguous_pair': (decision.get('candidate_ranking') or {}).get('state') == 'ambiguous_pair',
                                 'current_selection_reason': decision.get('selection_reason'),
                                 'current_selection_status': decision.get('selection_status'),
                                 'motion_ns': self.motion.time_ns, 'car_ns': self.motion.car_ns,
                                 'sensor_ns': self.motion.sensor_ns, 'curvature': decision['motion']['curvature'],
                                 'curvature_error': decision['motion']['curvature_error']}
    # A current veto hides immediately. It does not turn a motion poll into a
    # missing/accepted CAN scan; original scan evidence stays separate. Invalid
    # input, a new acceptance or source reset still clears that evidence.
    self.counts['selection_validation_calls'] += 1
    self.counts['selection_validation_cpu_ns'] += time.process_time_ns()-start

  def observe_accepted(self, now_ns):
    self.recovery.observe_result(self.decoder.decoder.last_result)
    publication = self.decoder.publication
    if publication is None or publication == self.qualified_publication:
      return
    self.qualified_publication = publication
    start = time.process_time_ns()
    snapshot = (*self.snapshot(now_ns), (*self.epoch, self.counts['stream_epoch']))
    decision = {}
    audit = {}
    self.ranker.blocked_slots = frozenset(i for i, state in enumerate(snapshot[2]) if state == ('incomplete', PENDING_REASON))
    candidate, _ = select_motion_target(snapshot[0], self.motion, now_ns, decision=decision,
      stationary=self.stationary, lifecycles=snapshot[7], receipts=snapshot[1], continuity=snapshot[8].get('continuity', ()),
      history=self.corridor_history, publication=publication, accept_history=True, ranker=self.ranker, audit=audit)
    candidate = reject_pending_selection(candidate, snapshot, decision, stationary=self.stationary)
    group_slots = (decision.get('candidate_ranking') or {}).get('slots') or ((candidate.slot,) if candidate is not None else ())
    if candidate is None:
      group_slots = ()  # A contradicted winner never promotes a farther pending alternative.
    group = tuple(t for slot in group_slots for t in snapshot[0] if t.slot == slot and snapshot[2][slot] == ('occupied', None))
    eligible = decision.get('eligible_observation_slots', ())
    pool = tuple(t for t in snapshot[0] if t.slot in eligible and snapshot[2][t.slot] == ('occupied', None))
    # Diagnose actual eligibility breaks without retaining their qualification.
    # Ranking-only changes leave this pool intact; partial/reused observations
    # still lose support immediately. No extra draw/publication counts accrue.
    reasons = {row['slot']: row['reason'] if row['stable'] else 'UNSTABLE_OBSERVATION' for row in audit.get('candidates', ())}
    for slot in self.observation_qualifiers.keys() - {t.slot for t in pool}:
      self.observation_breaks[slot] = (now_ns, snapshot[2][slot][1] or reasons.get(slot) or 'NOT_ELIGIBLE_ON_ACCEPTED_SCAN',
                                       self.observation_qualifiers[slot].key)
    self.observation_qualifiers = {t.slot: (self.observation_qualifiers.get(t.slot) or EmphasisTracker()) for t in pool}
    for target in pool:
      tracker = self.observation_qualifiers[target.slot]
      tracker.update(target, snapshot, now_ns)
      prior = self.observation_breaks.get(target.slot)
      tracker.report['eligibility_restart'] = ((prior[:2] if prior[2] == tracker.key else (now_ns, 'OBSERVATION_KEY_CHANGED'))
                                                if tracker.count == 1 and prior is not None else None)
    # Rank membership is distinct from valid scan evidence. Only the current
    # selected group is published; an ordinary slot is never promoted by this.
    self.candidate_qualifiers = {t.slot: self.observation_qualifiers[t.slot] for t in group if t.slot in self.observation_qualifiers}
    self.qualifier = self.candidate_qualifiers[candidate.slot] if candidate is not None and candidate.slot in self.candidate_qualifiers else EmphasisTracker()
    decision['display_candidate_slots'] = tuple(t.slot for t in group)
    self.selection_decision = {**decision, 'decision_ns': now_ns}
    self.selection_validation = {'validated_ns': now_ns, 'reason': None if candidate is not None else decision['selection_reason'],
                                 'selected_slot': candidate.slot if candidate is not None else None,
                                 'current_candidate_slot': candidate.slot if candidate is not None else None,
                                 'current_selection_reason': decision['selection_reason'], 'valid_slots': tuple(t.slot for t in group),
                                 'ambiguous_pair': len(group) > 1 and (decision.get('candidate_ranking') or {}).get('state') == 'ambiguous_pair'}
    self.recovery.observe_acceptance(publication, self.qualifier.report, now_ns, decision)
    self.counts['qualified_scans'] += 1
    self.counts['qualification_cpu_ns'] += time.process_time_ns()-start

  def qualification(self):
    # Only the current accepted publication owns selection. Current motion may
    # veto it, never qualify another candidate or restore cleared scan evidence.
    fields = ('key', 'publication', 'count', 'first_eligible_ns', 'first_eligible_closed_ns',
              'first_emphasized_ns', 'confirmation_delay_ns', 'candidate_slot', 'reason',
              'observation_event', 'eligibility_restart')
    def proof(tracker):
      return {'revision': 4, 'source': 'normal_accepted_eligible_observations',
              'qualification_basis': 'consecutive_accepted_eligible_observations',
              **{key: tracker.report.get(key) for key in fields}}
    primary = self.selection_decision.get('selected_slot')
    return {**proof(self.qualifier), 'selection_revision': 2,
            'selection_decision': self.selection_decision, 'selection_validation': self.selection_validation,
            'alternatives': tuple(proof(tracker) for slot, tracker in self.candidate_qualifiers.items() if slot != primary)}

  def consume(self, msg, now_ns):
    self.counts['last_input_event_ns'] = msg.logMonoTime
    self.counts['last_input_age_ns'] = now_ns - msg.logMonoTime
    self.counts['max_input_age_ns'] = max(self.counts['max_input_age_ns'], now_ns - msg.logMonoTime)
    if now_ns - msg.logMonoTime > MAX_RECEIVE_GAP_NS:
      self.counts['expired_input_events'] += 1
      self.counts['expired_input_frames'] += len(msg.can)
      if not self.catching_up:
        previous = self.decoder
        self.decoder = RadarMarkerScans()
        self.decoder.decoder.result_counts.update(previous.decoder.result_counts)
        self.decoder.receive_counts.update(previous.receive_counts)
        self.counts['stream_epoch'] += 1
        self.counts['backlog_resets'] += 1
        self.qualifier.clear('SOURCE_EPOCH_CHANGED')
        self.candidate_qualifiers.clear()
        self.observation_qualifiers.clear()
        self.observation_breaks.clear()
        self.ranker.clear()
        self.stationary.clear('SOURCE_EPOCH_CHANGED')
        self.corridor_history.clear()
        self.qualified_publication = None
        self.selection_decision, self.selection_validation = {}, {}
        self.recovery = AcceptanceRecovery()
      self.catching_up = True
    else:
      self.catching_up = False
      consume_can(self.decoder, msg, after_step=(lambda: self.observe_accepted(time.monotonic_ns())) if self.epoch else None)

  def snapshot(self, now_ns):
    self.decoder.expire_display(now_ns)
    snapshot = self.pending_display.snapshot(self.decoder, now_ns)
    snapshot[8]['acceptance_recovery'] = self.recovery.report()
    scan = self.decoder.previous_scan
    if scan is not self._alignment_scan:
      self._alignment_scan = scan
      self._alignment = None
      if scan is not None and snapshot[3] is not None and scan.start_ns == snapshot[3].start_ns:
        native = self.decoder.decoder
        self._alignment = {**header_angles(*native.layout.alignment_raw(scan.raw)),
          'publication': snapshot[3], 'event_ns': tuple(native.alignment_times.get((scan.start_ns, a))
            for a in native.layout.alignment_headers),
          'event_names': tuple(native.layout.messages[a].name for a in native.layout.alignment_headers),
          'clock': 'producer Event.logMonoTime; aligned with original slot receipt',
          'direct_diagnostic_observation': False}
    snapshot[8]['ccm_alignment'] = self._alignment
    return snapshot


def run(channel, cpus):
  status = BOOT_STATUS or configure_background(cpus)
  channel.setblocking(False)
  cpu_start, wall_start = time.process_time_ns(), time.monotonic_ns()
  core, estimator = OrderedReceiver((status['pid'], wall_start)), MotionEstimator()
  try:
    sm = messaging.SubMaster(['carState', 'deviceMotion', 'extrinsicsCalibration'])
  except (OSError, RuntimeError, KeyError, KjException):
    sm = None
  sock = messaging.sub_sock('can', timeout=5)
  counts = core.counts
  motion, poll = Motion(reason='MOTION_OBSERVER_UNAVAILABLE'), {}
  published = polled = 0
  credit = True
  while True:
    # EOF also stops an orphan if UI crashes. No signal/manager state is changed.
    if select.select([channel], [], [], 0)[0]:
      try:
        reply = channel.recv(MAX_DRAIN)
      except ConnectionResetError:
        return
      if not reply:
        return
      credit = True
    now = time.monotonic_ns()
    if now - polled >= int(MOTION_POLL_S * 1e9):
      if sm is not None:
        motion, poll = poll_motion(sm, estimator, poll)
        core.set_motion(motion)
      polled = now
    # Poll motion and shutdown between every bounded Event, not after queue drain.
    msg = messaging.recv_one(sock)
    if msg is not None:
      begin = time.process_time_ns()
      # Drop only already un-displayable observer input, never latest-only CAN
      # conflation. Restart the assembler/history once, then require fresh scans.
      # Original pandad, loggerd and vehicle consumers are completely untouched.
      core.consume(msg, time.monotonic_ns())
      counts['decode_cpu_ns'] += time.process_time_ns() - begin
    now = time.monotonic_ns()
    if now - published >= PUBLISH_NS:
      begin = time.process_time_ns()
      # Refresh immediately before handoff, not only before the CAN decode step.
      if sm is not None:
        motion, poll = poll_motion(sm, estimator, poll)
        core.set_motion(motion)
        polled = time.monotonic_ns()
      now = time.monotonic_ns()
      snapshot = (*core.snapshot(now), (status['pid'], wall_start, counts['stream_epoch']), core.qualification())
      report = {
        'ipc_version': IPC_VERSION,
        **status,
        **counts,
        'started_ns': wall_start,
        'published_ns': now,
        'cpu_ns': time.process_time_ns() - cpu_start,
        'elapsed_ns': now - wall_start,
        'semantics': 'observer process CPU; snapshot drops are not raw CAN loss',
      }
      if credit:
        credit = not send_snapshot(channel, (IPC_VERSION, now, snapshot, motion, poll, report), counts)
      else:
        counts['snapshot_coalesced'] += 1
      counts['publish_cpu_ns'] += time.process_time_ns() - begin
      published = now


if __name__ == '__main__':
  with socket.socket(fileno=int(sys.argv[1])) as endpoint:
    try:
      run(endpoint, [int(cpu) for cpu in sys.argv[2].split(',')])
    except (BrokenPipeError, ConnectionResetError):
      pass
