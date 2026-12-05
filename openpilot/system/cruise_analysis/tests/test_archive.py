"""Regression checks for archived cruise-analysis snapshots."""
import json

import pytest

from openpilot.cereal import messaging
from openpilot.cereal.services import QueueSize
from openpilot.system.cruise_analysis import archive
from openpilot.system.cruise_analysis.observer import Observer
from openpilot.tools.lib.logreader import LogReader


def test_serialized_unicode_budget_and_minimal_fallback():
  observer = Observer('budget')
  observer.context['unicode'] = '가' * 80000
  message = archive.make_message(observer, 100)
  snapshot = json.loads(message.cruiseAnalysis.snapshotJson)
  assert snapshot['snapshotOmitted']
  assert snapshot['counts']['budgetExceeded'] == 1
  assert archive.message_fits(len(message.to_bytes()))
  observer.last_error = 'x' * 300000
  message = archive.make_message(observer, 200)
  snapshot = json.loads(message.cruiseAnalysis.snapshotJson)
  assert snapshot['epoch'] == 'budget' and 'lastError' not in snapshot
  assert snapshot['counts']['budgetExceeded'] == 2
  assert archive.message_fits(len(message.to_bytes()))


def test_queue_boundary_and_application_boundary(monkeypatch):
  monkeypatch.setattr(archive, 'MAX_SNAPSHOT_BYTES', 1000000)
  monkeypatch.setattr(archive, 'LEGACY_QUEUE_SIZE', 250 * 1024)
  assert archive.message_fits(85320)
  assert not archive.message_fits(85321)
  monkeypatch.setattr(archive, 'LEGACY_QUEUE_SIZE', QueueSize.MEDIUM)
  monkeypatch.setattr(archive, 'MAX_SNAPSHOT_BYTES', 200000)
  assert archive.message_fits(200000)
  assert not archive.message_fits(200001)


def test_impossible_queue_rejected_before_native_send(monkeypatch):
  monkeypatch.setattr(archive, 'LEGACY_QUEUE_SIZE', 8)
  with pytest.raises(ValueError, match='minimal snapshot'):
    archive.make_message(Observer('tiny'), 1)


def test_archived_rlog_with_cruise_analysis(tmp_path):
  can = messaging.new_message('can', 1)
  can.can[0] = {'src': 1, 'address': 0x190, 'dat': bytes(8)}
  can.logMonoTime = 1
  summary = archive.make_message(Observer('legacy'), 2)
  summary.logMonoTime = 2
  route = tmp_path / 'rlog'
  route.write_bytes(can.to_bytes() + summary.to_bytes())

  reader = LogReader(str(route))
  assert reader.first('can')[0].address == 0x190
  archived = reader.first('cruiseAnalysis')
  assert archived.version == 1
  assert json.loads(archived.snapshotJson)['epoch'] == 'legacy'
