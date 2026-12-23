"""Passive Defender marker diagnostics; no renderer or scheduling policy."""
from openpilot.selfdrive.ui.landrover.marker_costs import MarkerCosts

UI_RENDER_COST_REVISION = 2
ROAD_PHASES = ('camera_view', 'model_overlay', 'fade', 'hud', 'developer_ui', 'torque_bar',
               'flexray_status', 'gear', 'alerts', 'driver', 'lane_preference', 'fpga_notice', 'border')
UI_COST_HIERARCHY = (('camera_view', ('native_camera_call',)), ('hud', ('developer_ui', 'torque_bar')))


def road_costs():
  return MarkerCosts(ROAD_PHASES)


def render_call(costs, phase, function, *args, **kwargs):
  # Enabled by the existing marker gate or the optional C3 developer profiler.
  # Otherwise keep the direct call without timers, retained frames or IPC.
  return costs.call(phase, function, *args, **kwargs) if costs is not None else function(*args, **kwargs)
