"""Passive cost counters preserve calls, arguments, order and normal exceptions."""
from types import SimpleNamespace as NS

import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.landrover import render_costs as costs
from openpilot.selfdrive.ui.onroad import augmented_road_view as road
from openpilot.selfdrive.ui.sunnypilot.onroad import hud_renderer as hud


def test_disabled_instrumentation_calls_directly_without_a_timer(monkeypatch):
  monkeypatch.setattr(costs.MarkerCosts, 'call', lambda *a, **k: pytest.fail('No timer when disabled'))
  calls=[]
  assert costs.render_call(None,'hud',lambda *a,**k:calls.append((a,k)) or 7,1,key=2)==7
  assert calls==[((1,),{'key':2})]


def test_enabled_counter_records_exceptions_without_suppressing_them():
  value=costs.road_costs()
  with pytest.raises(RuntimeError,match='injected'):
    costs.render_call(value,'hud',lambda:(_ for _ in ()).throw(RuntimeError('injected')))
  row=next(r for r in value.snapshot() if r[0]=='hud')
  assert row[1]==1 and row[2]>=0 and row[3]>=0


class Probe(road.AugmentedRoadView):
  def __init__(self):pass
  def close(self):pass


def test_actual_road_render_order_and_arguments_unchanged_when_costs_enabled(monkeypatch):
  calls=[]
  def mark(name):return lambda *a,**k:calls.append((name,a,k))
  monkeypatch.setattr(rl,'begin_scissor_mode',mark('scissor_begin'))
  monkeypatch.setattr(rl,'end_scissor_mode',mark('scissor_end'))
  monkeypatch.setattr(road.CameraView,'_render',mark('camera'))
  monkeypatch.setattr(road.AugmentedRoadViewSP,'update_fade_out_bottom_overlay',mark('fade'))
  monkeypatch.setattr(road.gui_app,'sunnypilot_ui',lambda:True)
  sm={'carParams':NS(carFingerprint=road.CAR.LANDROVER_DEFENDER_2023)}
  class SM(dict):pass
  sm=SM(sm);sm.valid={'carParams':True};sm.recv_frame={'carParams':2}
  state=NS(started=True,defender_lead_markers=False,sm=sm,started_frame=1,developer_ui=road.DeveloperUiState.OFF,defender_fpga=None)
  monkeypatch.setattr(road,'ui_state',state)
  view=Probe();view._camera_metadata=NS(reset=lambda *a:None);view._lead_markers=None
  view._oem_warning=None  # Optional overlay is disabled in this render-cost comparison.
  view._road_costs=costs.road_costs();view._camera_metadata_enabled=False
  view._switch_stream_if_needed=mark('switch');view._update_calibration=mark('calibration')
  view.model_renderer=NS(render=mark('model'));view._render_defender_leads=mark('markers')
  view._hud_renderer=NS(render=mark('hud'));view._flexray_status_renderer=NS(render=mark('flexray'))
  view._render_defender_gear=mark('gear');view.alert_renderer=NS(render=mark('alerts'),get_alert=lambda *a:None)
  view.driver_state_renderer=NS(render=mark('driver'));view._lane_preference=NS(is_open=False)
  view._render_lane_preference=mark('lane');view._fpga_notice=NS(render=mark('fpga'));view._draw_border=mark('border')
  rect=rl.Rectangle(0,0,2160,1080)
  view._render(rect);baseline=list(calls);calls.clear()
  state.defender_lead_markers=True;view._render(rect)
  # Rectangles are reallocated each frame: compare scalar contents, not IDs.
  def shape(v):
    if isinstance(v,rl.Rectangle):return v.x,v.y,v.width,v.height
    return v
  norm=lambda trace:[(n,tuple(map(shape,a)),{k:shape(v) for k,v in kw.items()}) for n,a,kw in trace]
  assert norm(calls)==norm(baseline)
  counted={r[0]:r[1] for r in view._road_costs.snapshot()}
  assert all(counted[k]==1 for k in ('camera_view','model_overlay','fade','hud','flexray_status','gear','alerts','driver','lane_preference','fpga_notice','border'))
  assert counted['developer_ui']==counted['torque_bar']==0
  state.defender_lead_markers=False;view._render(rect)
  assert view._hud_renderer._landrover_costs is None
  assert counted=={r[0]:r[1] for r in view._road_costs.snapshot()}
  # Developer diagnostics remain usable with every radar marker option off.
  from openpilot.selfdrive.ui.landrover.frame_costs import FrameCostReporter
  reporter=FrameCostReporter(NS(put=lambda value:None,close=lambda:None))
  reporter.set_context(onroad=True,developer_ui=True,target_fps=20)
  monkeypatch.setattr(road.gui_app,'render_observer',reporter)
  calls.clear();view._render(rect)
  assert norm(calls)==norm(baseline)
  assert view._hud_renderer._landrover_costs is view._road_costs
  assert reporter.road is view._road_costs
  assert next(row[1] for row in reporter.costs.snapshot() if row[0]=='markers')==1


def test_hud_nested_developer_and_torque_costs_preserve_draw_calls(monkeypatch):
  trace=[]
  mark=lambda name:lambda *a,**k:trace.append((name,a,k))
  monkeypatch.setattr(hud.HudRenderer,'_render',mark('base_hud'))
  monkeypatch.setattr(hud,'ui_state',NS(torque_bar=True,developer_ui=hud.DeveloperUiState.OFF,sm='sm'))
  view=object.__new__(hud.HudRendererSP)
  for name in ('developer_ui','road_name_renderer','speed_limit_renderer','smart_cruise_control_renderer',
               'turn_signal_controller','circular_alerts_renderer','rocket_fuel','_torque_bar'):
    setattr(view,name,NS(render=mark(name)))
  rect=rl.Rectangle(0,0,2160,1080);view._render(rect);before=list(trace);trace.clear()
  view._landrover_costs=costs.road_costs();view._render(rect)
  assert trace==before
  counts={r[0]:r[1] for r in view._landrover_costs.snapshot()}
  assert counts['developer_ui']==counts['torque_bar']==1
  assert ('hud',('developer_ui','torque_bar')) in costs.UI_COST_HIERARCHY
