"""Actual private child owns files; queueing cannot block the draw caller."""
import gzip
import json
import time

from openpilot.selfdrive.ui.landrover.marker_journal_process import JournalProcess
from openpilot.selfdrive.ui.landrover.marker_journal import JournalProfile
from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import pending, ROUTE, STAMP


def test_real_child_records_and_closes_with_same_route_and_provenance(tmp_path):
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(min_free_bytes=0),route=ROUTE)
  journal.start()
  for i in range(5):
    assert journal.submit(pending(STAMP+i*200_000_000,slot=4))
  journal.close()
  assert journal.last_error is None and journal.state=='stopped'
  paths=list((tmp_path/ROUTE).glob('*.jsonl.gz'))
  assert len(paths)==1 and '.partial.' not in paths[0].name
  records=[json.loads(v) for v in gzip.open(paths[0],'rt')]
  samples=[v for v in records if v.get('kind')=='sample']
  assert len(samples)==5
  assert [v['draw_ns'] for v in samples]==[STAMP+i*200_000_000 for i in range(5)]
  assert all(v['render']['latest']['items'][1]['target']['distance']==25. for v in samples)
  status=json.loads((tmp_path/ROUTE/'journal-status.json').read_text())
  assert status['complete'] and not status['error']
  assert status['counts']['bridge_queue_drops']==0


def test_full_queue_new_sample_drops_immediately_and_does_not_start_a_child(tmp_path):
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(queue_size=1,min_free_bytes=0),route=ROUTE)
  assert journal.submit(pending())
  begin=time.monotonic()
  for _ in range(100):assert not journal.submit(pending())
  assert time.monotonic()-begin<.2
  assert journal.counts['queue_drops']==100 and journal.process is None
  journal.close()


def test_child_write_failure_isolated_and_reported(tmp_path):
  bad=tmp_path/'file';bad.write_text('preserve')
  journal=JournalProcess(directory=bad,route=ROUTE)
  journal.start();journal.submit(pending());journal.close()
  assert journal.last_error is not None and journal.state=='failed'
  assert bad.read_text()=='preserve'


import os
import pickle
import socket
import struct
import threading
from dataclasses import asdict

from openpilot.selfdrive.ui.landrover.marker_journal_worker import run


def test_child_does_not_change_parent_affinity_or_policy(tmp_path):
  affinity,policy=os.sched_getaffinity(0),os.sched_getscheduler(0)
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(min_free_bytes=0),route=ROUTE)
  journal.start();journal.submit(pending());journal.close()
  assert journal.last_error is None
  assert os.sched_getaffinity(0)==affinity and os.sched_getscheduler(0)==policy
  assert journal.process.pid!=os.getpid() and journal.process.returncode==0


def test_truncated_stream_marks_partial_record_not_success(tmp_path):
  parent,child=socket.socketpair()
  code=[]
  config={'directory':str(tmp_path),'profile':asdict(JournalProfile(min_free_bytes=0)),'route':ROUTE}
  worker=threading.Thread(target=lambda:code.append(run(child,config)))
  worker.start()
  data=pickle.dumps((pending(),{'queue_drops':3}),protocol=5)
  # Exact framing is independent of socket read boundaries.
  raw=struct.pack('!I',len(data))+data+struct.pack('!I',100)+b'partial'
  for offset in range(0,len(raw),13):parent.sendall(raw[offset:offset+13])
  parent.shutdown(socket.SHUT_WR);worker.join(timeout=3.)
  parent.close();child.close()
  assert not worker.is_alive() and code==[1]
  status=json.loads((tmp_path/ROUTE/'journal-status.json').read_text())
  assert not status['complete'] and 'Incomplete journal transport' in status['error']
  assert status['counts']['bridge_queue_drops']==3
  assert list((tmp_path/ROUTE).glob('*.partial.jsonl.gz'))


def test_queue_drops_at_shutdown_are_in_child_manifest(tmp_path):
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(queue_size=1,min_free_bytes=0),route=ROUTE)
  assert journal.submit(pending())
  assert not journal.submit(pending(STAMP+200_000_000))
  journal.start();journal.close()
  status=json.loads((tmp_path/ROUTE/'journal-status.json').read_text())
  assert status['complete'] and status['counts']['bridge_queue_drops']==1


def test_pickle_failure_does_not_kill_bridge_or_change_source(tmp_path):
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(min_free_bytes=0),route=ROUTE)
  journal.submit(lambda:None)
  journal.submit(pending())
  journal.start();journal.close()
  assert journal.state=='stopped' and journal.counts['serialization_errors']==1
  status=json.loads((tmp_path/ROUTE/'journal-status.json').read_text())
  assert status['counts']['bridge_serialization_errors']==1 and status['counts']['records']==1


def test_oversize_input_is_dropped_and_stream_resumes(tmp_path):
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(min_free_bytes=0),route=ROUTE)
  journal.submit(b'x'*(2<<20))
  journal.submit(pending())
  journal.start();journal.close()
  assert journal.state=='stopped' and journal.counts['oversize_inputs']==1
  status=json.loads((tmp_path/ROUTE/'journal-status.json').read_text())
  assert status['counts']['bridge_oversize_inputs']==1 and status['counts']['records']==1


def test_slow_child_cannot_hold_close_past_fixed_bound(tmp_path,monkeypatch):
  import subprocess
  from openpilot.selfdrive.ui.landrover import marker_journal_process as module
  real=subprocess.Popen
  # Our test child never consumes the inherited private socket. No UI or CAN.
  monkeypatch.setattr(module.subprocess,'Popen',lambda *a,**k:real(
    [module.sys.executable,'-c','import time;time.sleep(30)'],**k))
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(min_free_bytes=0),route=ROUTE)
  # Larger than a Unix stream send buffer but below the accepted frame cap.
  journal.submit(b'x'*1_000_000)
  journal.start()
  begin=time.monotonic();journal.close()
  assert time.monotonic()-begin<2.5
  journal._thread.join(timeout=1.)
  assert not journal._thread.is_alive() and journal.last_error is not None
  assert journal.process.poll() is not None and not list(tmp_path.glob('*/journal-status.json'))



def test_real_child_exit_is_detected_without_waiting_for_a_new_draw(tmp_path):
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(min_free_bytes=0),route=ROUTE)
  journal.start()
  until=time.monotonic()+2.
  while journal.process is None and time.monotonic()<until:time.sleep(.005)
  assert journal.process is not None
  journal.process.kill()
  journal._thread.join(timeout=2.)
  assert not journal._thread.is_alive() and journal.state=='failed'
  assert not journal.submit(pending())
  journal.close()


def test_worker_rejects_oversize_frame_before_payload_allocation(tmp_path):
  parent,child=socket.socketpair()
  code=[]
  config={'directory':str(tmp_path),'profile':asdict(JournalProfile(min_free_bytes=0)),'route':ROUTE}
  worker=threading.Thread(target=lambda:code.append(run(child,config)))
  worker.start();parent.sendall(struct.pack('!I',(2<<20)+1));worker.join(timeout=2.)
  parent.close();child.close()
  assert code==[1] and not worker.is_alive()
  assert not list(tmp_path.glob('*/journal-status.json'))  # No false completed route.


def test_optional_cost_fields_omit_first_without_mutating_draw_evidence(tmp_path):
  from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import writer
  original=pending()
  context={**original[2],'marker_cpu_phases':'x'*140000}
  item=(*original[:2],context,*original[3:])
  journal=writer(tmp_path)
  journal._accept(item);journal._finish_file(True)
  rows=[json.loads(v) for v in gzip.open(next((tmp_path/ROUTE).glob('*.jsonl.gz')),'rt')]
  row=next(v for v in rows if v.get('kind')=='sample')
  assert row['render']['latest']['items'][1]['target']['distance']==25.
  assert row['performance_omitted_fields']==['marker_cpu_phases']
  assert context['marker_cpu_phases']=='x'*140000
  assert journal.counts['performance_omissions']==1
