"""Bounded candidate publication windows, matching the existing raw analysis assumptions."""

from opendbc.car import Bus
from opendbc.car.landrover.radar_dbc import RADAR_BUS, RadarLayout
from opendbc.car.landrover.values import CAR, DBC

LAYOUT = RadarLayout(DBC[CAR.LANDROVER_DEFENDER_2023][Bus.radar])
EXPECTED = frozenset(LAYOUT.messages)


class RadarWindows:
  def __init__(self):
    self.current = None
    self.last_closed = None
    self.started = 0
    self.pre_boundary = 0
    self.closed = 0
    self.complete = 0

  def add(self, address, data, stamp, valid):
    message = LAYOUT.messages[address]
    counter = message.sigs["COUNTER_LOW4_RAW"].get_raw_value(data) if data else None
    if address == LAYOUT.scan_header:
      if self.current is not None:
        self.last_closed = self.summary(closed=True)
        self.closed += 1
        self.complete += int(self.last_closed['completeCandidate'])
      self.started += 1
      self.current = {'sequence': self.started, 'counterRaw': counter,
                      'firstEventMonoTime': stamp, 'lastEventMonoTime': stamp, 'seen': {},
                      'lengthErrors': 0, 'counterMismatches': 0, 'invalidEvents': 0, 'duplicateFrames': 0}
    if self.current is None:
      self.pre_boundary += 1
      return
    c = self.current
    c['lastEventMonoTime'] = stamp
    c['duplicateFrames'] += int(address in c['seen'])
    c['seen'][address] = c['seen'].get(address, 0) + 1
    c['lengthErrors'] += int(len(data) != message.size)
    c['counterMismatches'] += int(counter is None or counter != c['counterRaw'])
    c['invalidEvents'] += int(not valid)

  def summary(self, closed=False):
    if self.current is None:
      return None
    c = self.current
    missing = sorted(EXPECTED - set(c['seen']))
    complete = not missing and not any(c[k] for k in ('duplicateFrames', 'lengthErrors', 'counterMismatches', 'invalidEvents'))
    return {k: v for k, v in c.items() if k != 'seen'} | {
      'closed': closed, 'missingAddresses': missing, 'completeCandidate': complete,
      'interpretation': 'addressLengthCounterStructureOnly;notPhysicalValidity',
      'slotMasks': [sum(1 << member for member, address in enumerate(slot) if address in c['seen']) for slot in LAYOUT.slots]}

  def snapshot(self):
    return {'current': self.summary(), 'lastClosed': self.last_closed,
            'closedCount': self.closed, 'completeCandidateCount': self.complete,
            'preBoundaryFrames': self.pre_boundary, 'boundaryHypothesis': f'src{RADAR_BUS}:{LAYOUT.scan_header:#x};counterLow4'}
