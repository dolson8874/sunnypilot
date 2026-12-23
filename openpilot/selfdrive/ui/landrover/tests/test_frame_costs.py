"""Frame diagnostics are bounded, optional and separate CPU from elapsed time."""
import threading
import json
import os
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.ui.landrover import frame_costs as fc
from openpilot.selfdrive.ui.landrover.render_costs import road_costs
from openpilot.system.ui.sunnypilot.lib.application import default_ui_fps


class Sink:
  def __init__(self):
    self.items = []
    self.closed = False

  def put(self, value):
    self.items.append(value)

  def close(self):
    self.closed = True


def clock(monkeypatch):
  value = NS(now=10_000_000_000, cpu=0, wall=0)
  monkeypatch.setattr(fc.time, 'monotonic_ns', lambda: value.now)
  monkeypatch.setattr(fc.time, 'thread_time_ns', lambda: value.cpu)
  monkeypatch.setattr(fc.time, 'perf_counter_ns', lambda: value.wall)
  return value


@pytest.mark.parametrize('device,expected', [('tici',20),('tizi',20),('mici',60),('pc',60)])
def test_device_default_and_explicit_fps(device, expected):
  assert default_ui_fps(device) == expected
  for fps in ('15','20','30','60'):
    assert default_ui_fps(device, fps) == int(fps)
  with pytest.raises(ValueError):
    default_ui_fps(device, 'bad')


def test_fixed_counters_generation_and_road_baseline(monkeypatch):
  timer = clock(monkeypatch)
  sink = Sink()
  reporter = fc.FrameCostReporter(sink)
  reporter.set_context(onroad=False, developer_ui=True, target_fps=20)
  assert reporter.start() is None
  reporter.set_context(onroad=True, developer_ui=True, target_fps=20)
  costs = road_costs()
  costs.record('hud', 100, 200)  # Earlier marker diagnostics must not leak in.
  reporter.bind_road(costs)
  old = reporter.start()
  for i in range(100):
    token = reporter.start()
    timer.cpu += 10
    timer.wall += 50
    timer.now += 50_000_000
    costs.record('hud', 3, 8)
    reporter.finish('widgets', token)
    reporter.end_frame(token)
  assert len(sink.items) == 1
  record = sink.items[0]
  assert record['window_draws'] == record['drawn_frames'] == 100
  assert record['target_fps'] == 20
  assert next(row for row in record['frame'] if row[0]=='widgets') == ('widgets',100,1000,5000)
  assert next(row for row in record['road_view'] if row[0]=='hud') == ('hud',100,300,800)
  assert len(record['frame']) == len(fc.FRAME_PHASES)
  reporter.set_context(onroad=True, developer_ui=True, target_fps=60)
  reporter.finish('widgets', old)
  reporter.end_frame(old)
  assert reporter.frames == 0
  reporter.set_context(onroad=True, developer_ui=False, target_fps=60)
  reporter.end_frame(reporter.start())
  assert reporter.frames == 0
  reporter.close()
  assert sink.closed


def test_clock_rewind_optional_failure_and_disabled_calls(monkeypatch):
  timer = clock(monkeypatch)
  reporter = fc.FrameCostReporter(Sink())
  reporter.set_context(onroad=True, developer_ui=True, target_fps=20)
  timer.now -= 1
  reporter.end_frame(reporter.start(), drawn=False)
  assert reporter.reported_at == timer.now and reporter.frames == 1 and reporter.drawn_frames == 0
  reporter.bind_road(NS(snapshot=lambda: (_ for _ in ()).throw(RuntimeError('fault'))))
  assert reporter.road is None and reporter.errors == 1
  reporter.finish('no_such_phase', reporter.start())
  assert reporter.errors == 2
  reporter.set_context(onroad=True, developer_ui=True, target_fps='bad')
  assert not reporter.enabled and reporter.errors == 3


def test_slow_consumer_bounded_queue_close_and_background_policy(monkeypatch):
  entered, release = threading.Event(), threading.Event()
  calls = []
  def policy(mask):
    calls.append((threading.get_ident(),mask))
    return {'affinity':sorted(mask)}
  def emit(value):
    assert value['logging_thread']['affinity'] == sorted(fc.BACKGROUND_AFFINITY)
    entered.set()
    assert release.wait(2)
    raise OSError('injected logger failure')
  monkeypatch.setattr(fc, 'configure_background', policy)
  sink = fc.CostSummarySink(emit)
  sink.put({'test':True})
  assert entered.wait(2)
  for _ in range(100):
    sink.put({'test':True})
  assert sink.queue.qsize() == 1 and sink.counts['queue_drops'] == 99
  sink.close()  # Must return while the worker remains blocked.
  assert sink.thread.is_alive()
  release.set()
  sink.thread.join(2)
  assert not sink.thread.is_alive() and sink.counts['emit_errors'] == 2
  assert all(tid!=threading.get_ident() for tid,_ in calls)


def test_sink_policy_failure_still_logs_and_does_not_change_caller(monkeypatch):
  output=[]
  def fail(mask):
    raise PermissionError('policy denied')
  monkeypatch.setattr(fc, 'configure_background', fail)
  sink=fc.CostSummarySink(output.append)
  sink.put({'event':'test'})
  sink.close()
  sink.thread.join(2)
  assert output[0]['logging_thread'] is None and sink.counts['policy_errors']==1


def test_native_summary_thread_serializes_without_changing_renderer_policy():
  if not hasattr(os,'sched_getaffinity'):
    pytest.skip('Linux scheduling API')
  renderer_policy=(os.sched_getscheduler(0),os.sched_getaffinity(0))
  emitted=threading.Event()
  values=[]
  def emit(record):
    values.append(json.loads(json.dumps(record,allow_nan=False)))
    emitted.set()
  sink=fc.CostSummarySink(emit)
  reporter=fc.FrameCostReporter(sink)
  try:
    reporter.set_context(onroad=True,developer_ui=True,target_fps=20)
    reporter.reported_at-=reporter.period_ns
    reporter.end_frame(reporter.start())
    assert emitted.wait(2)
    record=values[0]
    assert record['event']=='ui_render_costs' and record['target_fps']==20
    assert record['logging_thread']['scheduler']==os.SCHED_OTHER
    assert record['logging_thread']['affinity']==sorted(fc.BACKGROUND_AFFINITY)
    assert (os.sched_getscheduler(0),os.sched_getaffinity(0))==renderer_policy
  finally:
    reporter.close()
    sink.thread.join(2)


def test_actual_render_generator_preserves_order_and_capture_when_observed(monkeypatch):
  from openpilot.system.ui.lib import application as app
  trace=[]
  mark=lambda name:lambda *a,**k:trace.append(name)
  for attr in ('begin_drawing','clear_background','end_drawing'):
    monkeypatch.setattr(app.rl,attr,mark(attr))
  monkeypatch.setattr(app.rl,'get_frame_time',lambda:.05)
  monkeypatch.setattr(app,'PC',False)
  def run(observer):
    count=iter([False,False,False,True])
    monkeypatch.setattr(app.rl,'window_should_close',lambda:next(count))
    value=NS(_profile_render_frames=0,_window_close_requested=False,_should_render=True,
             _mouse=NS(get_events=lambda:()),_scale=1.,_nav_stack_ticks=[mark('tick')],
             _nav_stack=[NS(covers_screen=False,render=mark('widget'))],_nav_stack_widgets_to_render=1,
             width=2160,height=1080,_dim_color=NS(a=0),_show_fps=False,_show_touches=False,
             _show_mouse_coords=False,_grid_size=0,_frame=0,render_observer=observer,
             _draw_recording_indicator=mark('indicator'),_update_screen_recorder=mark('recorder_update'),
             _capture_screen_recording=mark('capture'))
    for should_render,frame_time,cpu_time in app.GuiApplication.render(value):
      assert should_render and frame_time==.05 and cpu_time>=0
      trace.append('ui_state_yield')
    return value
  run(None)
  baseline=list(trace)
  trace.clear()
  reporter=fc.FrameCostReporter(Sink())
  reporter.set_context(onroad=True,developer_ui=True,target_fps=20)
  value=run(reporter)
  assert trace==baseline and value._frame==3 and reporter.drawn_frames==3
  rows={row[0]:row[1] for row in reporter.costs.snapshot()}
  assert all(rows[k]==3 for k in ('input','frame_begin','widgets','tail_draw','present','capture','frame_total'))


@pytest.mark.parametrize('publish_error',[False,True])
def test_c3_main_tracks_state_and_publication_closes_on_failure(monkeypatch,publish_error):
  from openpilot.selfdrive.ui import ui
  reporter=fc.FrameCostReporter(Sink())
  monkeypatch.setattr(fc,'FrameCostReporter',lambda:reporter)
  monkeypatch.setattr(ui.HARDWARE,'get_device_type',lambda:'tici')
  monkeypatch.setattr(ui,'config_realtime_process',lambda *a:None)
  monkeypatch.setattr(ui,'COMMA_HARDWARE',False)
  monkeypatch.setattr(ui.sys,'setswitchinterval',lambda *a:None)
  monkeypatch.setattr(ui,'MainLayout',lambda:None)
  monkeypatch.setattr(ui,'MiciMainLayout',lambda:None)
  def render():
    for _ in range(3):
      frame=reporter.start()
      yield True,.05,.002
      reporter.end_frame(frame)
  application=NS(init_window=lambda *a:None,target_fps=20,render=render)
  monkeypatch.setattr(ui,'gui_app',application)
  monkeypatch.setattr(ui,'ui_state',NS(started=True,developer_ui=1,update=lambda:None))
  messages=[]
  def send(channel,msg):
    assert channel=='uiDebug'
    if publish_error:
      raise RuntimeError('publication failure')
    messages.append(msg.as_reader())
  monkeypatch.setattr(ui.messaging,'PubMaster',lambda *a:NS(send=send))
  if publish_error:
    with pytest.raises(RuntimeError,match='publication failure'):
      ui.main()
  else:
    ui.main()
    assert len(messages)==3
    assert all(m.uiDebug.frameTimeMillis==pytest.approx(50) and m.uiDebug.cpuTimeMillis>=2 for m in messages)
    assert next(row[1] for row in reporter.costs.snapshot() if row[0]=='ui_state')==2
    assert next(row[1] for row in reporter.costs.snapshot() if row[0]=='ui_publish')==3
  assert reporter.sink.closed and not reporter.enabled
