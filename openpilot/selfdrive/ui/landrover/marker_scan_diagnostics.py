"""Bounded observer diagnostics; acceptance and vehicle radar outputs are unchanged."""
from collections import deque

from opendbc.car.landrover.radar_interface import RadarScanDecoder, SCAN_TIMEOUT_NS
from opendbc.car.landrover.radar_dbc import RADAR_BUS

REVISION = 1
HISTORY_LIMIT = 4
MISSING_LIMIT = 8
RECOVERY_COLUMNS = ('loss_start_ns', 'loss_reason', 'first_normal_closed_ns', 'emphasized_ns',
                    'slot', 'accepted_scans_after_loss', 'qualification_count', 'selection_reason')


class MarkerScanDecoder(RadarScanDecoder):
  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self.processed_ns = None
    self.result_sequence = 0
    self.results = deque(maxlen=HISTORY_LIMIT)
    self.result_evictions = 0
    self.last_loss = None
    self.member_names = {
      address: (self.layout.messages[address].name, slot, member)
      for slot, members in enumerate(self.layout.slots) for member, address in enumerate(members)
    }
    self.alignment_times = {}

  def update(self, can_packets):
    # Passive Event timestamps only. Native decoder still owns all acceptance.
    start = self.current.start_ns if self.current is not None else None
    watermark = self.last_ns
    for stamp, frames in can_packets:
      if stamp < watermark:
        continue
      watermark = stamp
      for address, data, source in frames:
        message = self.layout.messages.get(address)
        if source != RADAR_BUS or message is None or len(data) != message.size:
          continue
        if address == self.layout.scan_header:
          start = stamp
        elif start is not None and address in self.layout.alignment_headers:
          self.alignment_times.setdefault((start, address), stamp)
        while len(self.alignment_times) > 8:
          self.alignment_times.pop(next(iter(self.alignment_times)))
    super().update(can_packets)

  def _result(self, scan, state, reason, observed_ns, slot=None, *, closed_ns=None, time_kind):
    super()._result(scan, state, reason, observed_ns, slot, closed_ns=closed_ns, time_kind=time_kind)
    # Compute only when the native decoder reports an outcome, never on draw.
    missing = tuple(address for address in self.layout.messages if address not in scan.seen)
    names = tuple(self.member_names.get(address, (self.layout.messages[address].name, None, None))
                  for address in missing[:MISSING_LIMIT])
    self.result_sequence += 1
    self.result_evictions += int(len(self.results) == HISTORY_LIMIT)
    self.results.append({
      'sequence': self.result_sequence, 'state': state, 'reason': reason,
      'start_ns': scan.start_ns, 'completed_ns': scan.completed_ns or None,
      'observed_ns': observed_ns, 'closed_ns': closed_ns, 'counter_low4': scan.counter,
      'time_kind': time_kind, 'processed_ns': self.processed_ns,
      'event_to_process_ns': self.processed_ns-observed_ns if self.processed_ns is not None else None,
      'expected_members': len(self.layout.messages), 'received_members': len(scan.seen),
      'missing_count': len(missing), 'missing': names, 'missing_omitted': max(0, len(missing)-MISSING_LIMIT),
      'error_slot': slot,
    })
    if state != 'complete':
      self.last_loss = self.results[-1]

  def diagnostics(self):
    return {'revision': REVISION, 'sequence': self.result_sequence, 'history': tuple(self.results),
            'history_evictions': self.result_evictions, 'history_limit': HISTORY_LIMIT,
            'missing_columns': ('dbc_message', 'slot', 'member'), 'missing_limit': MISSING_LIMIT,
            'semantics': 'decoder outcomes on ordered radar Event time; no raw CAN duplication; '
                         'missing here does not identify FPGA/Panda/host/logger loss; '
                         'processing age is not physical CAN latency or a draw transition count'}


class AcceptanceRecovery:
  """Measure normal-scan recovery without granting any additional eligibility."""
  def __init__(self):
    self.result = self.publication = None
    self.loss = None
    self.current = None
    self.history = deque(maxlen=HISTORY_LIMIT)
    self.evictions = 0

  def observe_result(self, result):
    if result is None or result == self.result:
      return
    self.result = result
    if result.state != 'complete':
      self.loss = result
      self.publication = self.current = None

  def observe_acceptance(self, publication, qualifier, now_ns, selection=None):
    if self.loss is None or publication is None or publication == self.publication:
      return
    self.publication = publication
    count = self.current['accepted_scans_after_loss']+1 if self.current is not None else 1
    first = self.current['first_normal_closed_ns'] if self.current is not None else publication.closed_ns
    self.current = {
      'loss_reason': self.loss.reason, 'loss_start_ns': self.loss.start_ns,
      'loss_observed_ns': self.loss.observed_ns, 'first_normal_closed_ns': first,
      'accepted_scans_after_loss': count, 'current_closed_ns': publication.closed_ns,
      'evaluated_ns': now_ns, 'candidate_slot': qualifier.get('candidate_slot'),
      'qualification_reason': qualifier.get('reason'), 'qualification_count': qualifier.get('count', 0),
      'selection_reason': (selection or {}).get('selection_reason'),
      'emphasized_slot': qualifier.get('highlighted_slot'),
      'normal_to_now_ns': now_ns-first,
      'loss_to_now_ns': now_ns-self.loss.observed_ns,
    }
    if qualifier.get('highlighted_slot') is not None:
      self.evictions += int(len(self.history) == HISTORY_LIMIT)
      self.history.append((self.loss.start_ns, self.loss.reason, first, now_ns, qualifier['highlighted_slot'],
                           count, qualifier.get('count', 0), (selection or {}).get('selection_reason')))
      self.loss = None

  def report(self):
    return {'revision': REVISION, 'current': self.current, 'history': tuple(self.history),
            'history_columns': RECOVERY_COLUMNS,
            'history_evictions': self.evictions,
            'semantics': 'accepted-scan qualification recovery, not same physical vehicle, '
                         'draw/presentation recovery, or permission to accept a partial scan'}


class ReceiveLineage:
  """Link a current generation to a recorded scan loss, not its physical cause."""
  def __init__(self):
    self.origins = {}

  def observe(self, snapshot, last_loss):
    for life in snapshot[7]:
      previous = self.origins.get(life.slot)
      if previous is not None and previous[0] == life.generation:
        continue
      self.origins.pop(life.slot, None)
      if (life.boundary_reason == 'PUBLICATION_CONTINUITY_LOST' and last_loss is not None
          and snapshot[3] is not None
          and 0 <= snapshot[3].start_ns-last_loss['observed_ns'] <= SCAN_TIMEOUT_NS):
        self.origins[life.slot] = (life.generation, snapshot[3].closed_ns, last_loss)

  def report(self, snapshot, slots):
    generations, losses = [], {}
    lives = {life.slot: life for life in snapshot[7]}
    for slot in dict.fromkeys(slots):
      origin, life = self.origins.get(slot), lives.get(slot)
      if origin is None or life is None or life.generation != origin[0]:
        continue
      generation, closed_ns, loss = origin
      generations.append((slot, generation, closed_ns, loss['sequence']))
      losses[loss['sequence']] = loss
      if len(generations) == 2:
        break
    return {'revision': 1, 'generations': tuple(generations), 'losses': tuple(losses.values())}


def panda_receive_health(sm, now_ns):
  """Small optional can-bus witness. Never read serials or authorize a target."""
  report = {'state': 'UNKNOWN', 'event_ns': None}
  if 'pandaStates' not in getattr(sm, 'logMonoTime', {}):
    return report
  stamp = sm.logMonoTime['pandaStates']
  report['event_ns'] = stamp or None
  if not stamp or not sm.valid.get('pandaStates', False):
    report['state'] = 'INVALID_OR_MISSING'
    return report
  report['age_ns'] = now_ns-stamp
  if now_ns < stamp or not getattr(sm, 'alive', {}).get('pandaStates', False):
    report['state'] = 'FUTURE_OR_NOT_ALIVE'
    return report
  pandas = sm['pandaStates']
  index, bus = divmod(RADAR_BUS, 4)
  report.update(panda_index=index, bus=bus)
  if index >= len(pandas):
    report['state'] = 'PANDA_NOT_REPORTED'
    return report
  panda = pandas[index]
  health = getattr(panda, f'canState{bus}', None)
  report.update(state='OBSERVED', rx_overflow=getattr(panda, 'rxBufferOverflow', None),
                spi_errors=getattr(panda, 'spiErrorCount', None),
                bus_off=getattr(health, 'busOff', None), rx_lost=getattr(health, 'totalRxLostCnt', None),
                rx_count=getattr(health, 'totalRxCnt', None), errors=getattr(health, 'totalErrorCnt', None))
  return report
