"""JSON-only child; no CAN socket, UI, inference or vehicle-control API."""
import sys
from openpilot.selfdrive.ui.landrover.marker_runtime import configure_background

BOOT_STATUS = configure_background([int(v) for v in sys.argv[2].split(',')]) if __name__ == '__main__' else None

import json
import pickle
import socket
import struct
import time

from openpilot.selfdrive.ui.landrover.marker_journal import MarkerJournal, JournalProfile
from openpilot.selfdrive.ui.landrover.marker_journal_transport import BRIDGE_REVISION, encode_receipt

MAX_PENDING_BYTES = 2 << 20


def receive_exact(channel, count):
  data = bytearray()
  while len(data) < count:
    block = channel.recv(min(count-len(data), 65536))
    if not block:
      raise EOFError('Incomplete journal transport')
    data.extend(block)
  return data


def run(channel, config, boot_status=None):
  journal = MarkerJournal(directory=config['directory'], profile=JournalProfile(**config['profile']),
                          route_getter=(lambda: config['route']) if config.get('route') else None)
  journal.execution = {'mode': 'private_json_process', 'background': boot_status,
                       'bridge_pickle': 'background parent thread, still shares the UI process GIL'}
  cpu, wall = time.process_time_ns(), time.monotonic_ns()
  def items():
    number = 0
    coalesced = 0
    while True:
      length, = struct.unpack('!I', receive_exact(channel, 4))
      if length == 0:
        return
      if length > MAX_PENDING_BYTES:
        raise ValueError('Journal transport frame exceeds bound')
      pending, bridge_counts = pickle.loads(receive_exact(channel, length))
      for key in ('queue_drops', 'oversize_inputs', 'serialization_errors'):
        journal.counts['bridge_'+key] = bridge_counts.get(key, 0)
      newer = bridge_counts.get('coalesced_draws', 0)
      if newer < coalesced:
        raise ValueError('Journal bridge count regression')
      journal.counts['coalesced_draws'] += newer-coalesced
      journal.counts['bridge_coalesced_draws'] = coalesced = newer
      for key in ('history_events_pruned', 'history_projections_pruned', 'compaction_fallbacks', 'sent'):
        journal.counts['bridge_'+key] = bridge_counts.get(key, 0)
      journal.counts['worker_cpu_ns'] = time.process_time_ns()-cpu
      journal.counts['worker_wall_ns'] = time.monotonic_ns()-wall
      if pending is not None:
        yield pending
        number += 1
        if config.get('bridge_revision') == BRIDGE_REVISION:
          response = encode_receipt(number, journal)
          try:
            sent = channel.send(response, socket.MSG_DONTWAIT)
          except OSError as error:
            raise RuntimeError('Journal receipt send failed') from error
          if sent != len(response):
            raise RuntimeError('Short journal receipt write')
  journal.run_items(items())
  return 1 if journal.last_error else 0


if __name__ == '__main__':
  with socket.socket(fileno=int(sys.argv[1])) as endpoint:
    raise SystemExit(run(endpoint, json.loads(sys.argv[3]), BOOT_STATUS))
