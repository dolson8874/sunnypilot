import numpy as np
import raylib_nb as rl
from openpilot.cereal import log
from openpilot.common.hardware import HARDWARE
from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.ui.onroad.defender_lead_markers import DefenderLeadMarkers
from openpilot.selfdrive.ui.onroad.defender_gear import DefenderGearReadout
from openpilot.selfdrive.ui.landrover.stock_acc import StockAccRenderer
from openpilot.selfdrive.ui.landrover.fpga_notice import OnroadFpgaNotice
from openpilot.selfdrive.ui.landrover.oem_warning import OemWarningRenderer
from openpilot.selfdrive.ui.landrover.camera_metadata import CameraFrameMetadata
from openpilot.selfdrive.ui.landrover.render_costs import road_costs, render_call, UI_RENDER_COST_REVISION, UI_COST_HIERARCHY
from openpilot.selfdrive.ui.landrover.marker_projection import valid_ground_calibration
from openpilot.selfdrive.ui.onroad.flexray_status import FlexrayStatusRenderer
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.ui_state import device, ui_state, UIStatus
from openpilot.selfdrive.ui.onroad.alert_renderer import Alert, AlertRenderer, ALERT_HEIGHTS
from openpilot.selfdrive.ui.onroad.driver_state import DriverStateRenderer
from openpilot.selfdrive.ui.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer
from openpilot.selfdrive.ui.onroad.cameraview import CameraView
from openpilot.system.ui.lib.application import gui_app
from openpilot.common.transformations.camera import DEVICE_CAMERAS, DeviceCameraConfig, view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler

if gui_app.sunnypilot_ui():
  from openpilot.selfdrive.ui.sunnypilot.onroad.alert_renderer import AlertRendererSP as AlertRenderer
  from openpilot.selfdrive.ui.sunnypilot.onroad.augmented_road_view import BORDER_COLORS_SP, AugmentedRoadViewSP
  from openpilot.selfdrive.ui.sunnypilot.onroad.driver_state import DriverStateRendererSP as DriverStateRenderer
  from openpilot.selfdrive.ui.sunnypilot.onroad.hud_renderer import HudRendererSP as HudRenderer
  from openpilot.selfdrive.ui.sunnypilot.onroad.lane_preference import OnroadLanePreference, is_low_speed_notice
  from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import DeveloperUiState
  from openpilot.selfdrive.ui.sunnypilot.ui_state import OnroadTimerStatus

OpState = log.SelfdriveState.OpenpilotState
CALIBRATED = log.ExtrinsicsCalibration.Status.calibrated
NARROW_ROAD_CAM = VisionStreamType.VISION_STREAM_NARROW_ROAD
WIDE_CAM = VisionStreamType.VISION_STREAM_WIDE_ROAD
DEFAULT_DEVICE_CAMERA = DEVICE_CAMERAS["tici", "ar0231"]

BORDER_COLORS = {
  UIStatus.DISENGAGED: rl.Color(0x12, 0x28, 0x39, 0xFF),  # Blue for disengaged state
  UIStatus.OVERRIDE: rl.Color(0x89, 0x92, 0x8D, 0xFF),  # Gray for override state
  UIStatus.ENGAGED: rl.Color(0x16, 0x7F, 0x40, 0xFF),  # Green for engaged state
  **BORDER_COLORS_SP,
}

WIDE_CAM_MAX_SPEED = 5.0  # m/s (11 mph)
ROAD_CAM_MIN_SPEED = 10.0  # m/s (22 mph)
INF_POINT = np.array([1000.0, 0.0, 0.0])


class AugmentedRoadView(CameraView, AugmentedRoadViewSP):
  def __init__(self, stream_type: VisionStreamType = VisionStreamType.VISION_STREAM_NARROW_ROAD):
    CameraView.__init__(self, "camerad", stream_type)
    AugmentedRoadViewSP.__init__(self)
    self._set_placeholder_color(BORDER_COLORS[UIStatus.DISENGAGED])

    self.device_camera: DeviceCameraConfig | None = None
    self.view_from_calib = view_frame_from_device_frame.copy()
    self.view_from_wide_calib = view_frame_from_device_frame.copy()

    self._matrix_cache_key = (0, 0.0, 0.0, stream_type)
    self._cached_matrix: np.ndarray | None = None
    self._content_rect = rl.Rectangle()

    self.model_renderer = ModelRenderer()
    self._lead_markers = DefenderLeadMarkers() if HARDWARE.get_device_type() == "tici" else None
    self._camera_metadata = CameraFrameMetadata() if self._lead_markers is not None else None
    self._road_costs = road_costs()
    self._camera_metadata_enabled = False
    self._gear_readout = DefenderGearReadout() if HARDWARE.get_device_type() == "tici" else None
    self._fpga_notice = OnroadFpgaNotice()
    self._oem_warning = OemWarningRenderer() if HARDWARE.get_device_type() == "tici" else None
    self._stock_acc = StockAccRenderer() if HARDWARE.get_device_type() == "tici" else None
    self._hud_renderer = HudRenderer()
    self._flexray_status_renderer = FlexrayStatusRenderer()
    self.alert_renderer = AlertRenderer()
    self.driver_state_renderer = DriverStateRenderer()
    self._lane_preference = OnroadLanePreference(compact=False) if gui_app.sunnypilot_ui() else None

  def _render(self, rect):
    # Only render when system is started to avoid invalid data access
    if not ui_state.started:
      self._camera_metadata_enabled = False
      if self._camera_metadata is not None:
        self._camera_metadata.reset('STOPPED')
      if self._lead_markers is not None:
        self._lead_markers.stop()
      if self._gear_readout is not None:
        self._gear_readout.stop()
      return

    sm = ui_state.sm
    self._camera_metadata_enabled = bool(self._camera_metadata is not None and ui_state.defender_lead_markers
                                        and sm.valid['carParams'] and sm.recv_frame['carParams'] >= ui_state.started_frame
                                        and sm['carParams'].carFingerprint == CAR.LANDROVER_DEFENDER_2023)
    if self._camera_metadata is not None and not self._camera_metadata_enabled:
      self._camera_metadata.reset('INACTIVE')

    self._switch_stream_if_needed(ui_state.sm)

    # Update calibration before rendering
    self._update_calibration()

    # Create inner content area with border padding
    self._content_rect = rl.Rectangle(
      rect.x + UI_BORDER_SIZE,
      rect.y + UI_BORDER_SIZE,
      rect.width - 2 * UI_BORDER_SIZE,
      rect.height - 2 * UI_BORDER_SIZE,
    )

    # Enable scissor mode to clip all rendering within content rectangle boundaries
    # This creates a rendering viewport that prevents graphics from drawing outside the border
    rl.begin_scissor_mode(
      int(self._content_rect.x),
      int(self._content_rect.y),
      int(self._content_rect.width),
      int(self._content_rect.height)
    )

    # Render the base camera view
    observer = getattr(gui_app, 'render_observer', None)
    profiling = observer is not None and observer.enabled
    costs = getattr(self, '_road_costs', None) if self._camera_metadata_enabled or profiling else None
    if profiling and costs is not None:
      observer.bind_road(costs)
    self._hud_renderer._landrover_costs = costs
    render_call(costs, 'camera_view', super()._render, self._content_rect)

    # Draw all UI overlays
    render_call(costs, 'model_overlay', self.model_renderer.render, self._content_rect)
    marker_token = observer.start() if profiling else None
    self._render_defender_leads()
    if profiling:
      observer.finish('markers', marker_token)
    render_call(costs, 'fade', AugmentedRoadViewSP.update_fade_out_bottom_overlay, self, self._content_rect)
    render_call(costs, 'hud', self._hud_renderer.render, self._content_rect)
    render_call(costs, 'flexray_status', self._flexray_status_renderer.render, self._content_rect)
    render_call(costs, 'gear', self._render_defender_gear)
    render_call(costs, 'alerts', self.alert_renderer.render, self._content_rect)
    render_call(costs, 'driver', self.driver_state_renderer.render, self._content_rect)
    if self._lane_preference is not None:
      render_call(costs, 'lane_preference', self._render_lane_preference)

    alert = self.alert_renderer.get_alert(ui_state.sm)
    right_debug = gui_app.sunnypilot_ui() and ui_state.developer_ui in (DeveloperUiState.RIGHT, DeveloperUiState.BOTH)
    render_call(costs, 'fpga_notice', self._fpga_notice.render, self._content_rect, getattr(ui_state, 'defender_fpga', None),
                             allowed=(alert is None or (gui_app.sunnypilot_ui() and is_low_speed_notice(alert.alert_type, alert.size)))
                                     and not (self._lane_preference and self._lane_preference.is_open), right_debug=right_debug)

    if self._oem_warning is not None:
      self._oem_warning.render(self._content_rect,
                               allowed=(alert is None or alert.size == 0)
                                       and not (self._lane_preference and self._lane_preference.is_open))
    stock_acc = getattr(self, '_stock_acc', None)
    if stock_acc is not None:
      stock_acc.render(self._content_rect,
                       allowed=(alert is None or alert.size == 0
                                or (gui_app.sunnypilot_ui() and is_low_speed_notice(alert.alert_type, alert.size)))
                               and not (self._lane_preference and self._lane_preference.is_open))

    # Custom UI extension point - add custom overlays here
    # Use self._content_rect for positioning within camera bounds

    # End clipping region
    rl.end_scissor_mode()

    # Draw colored border based on driving state
    render_call(costs, 'border', self._draw_border, rect)

  def _observe_camera_frame(self, event, frame=None, client=None, stream=None):
    metadata = getattr(self, '_camera_metadata', None)
    if metadata is not None and (getattr(self, '_camera_metadata_enabled', False) or
                                 event in ('DISCONNECTED', 'ONROAD_RECONNECT', 'CLOSED')):
      metadata.observe(event, frame, client, stream)

  def _render_defender_leads(self):
    if self._lead_markers is None:
      return
    sm = ui_state.sm
    cp = sm["carParams"]
    if (not ui_state.defender_lead_markers or not sm.valid["carParams"] or sm.recv_frame["carParams"] < ui_state.started_frame
        or cp.carFingerprint != CAR.LANDROVER_DEFENDER_2023):
      reason = ('OPTION_OFF' if not ui_state.defender_lead_markers else 'INVALID_CAR_PARAMS' if not sm.valid['carParams']
                else 'OLD_CAR_PARAMS' if sm.recv_frame['carParams'] < ui_state.started_frame else 'UNSUPPORTED_VEHICLE')
      metadata = getattr(self, '_camera_metadata', None)
      if metadata is not None:
        metadata.reset(reason)
      self._lead_markers.stop(reason)
      return
    metadata = getattr(self, '_camera_metadata', None)
    self._lead_markers.camera_context = (metadata.context(getattr(self, 'frame', None), getattr(self, 'client', None), self.stream_type)
                                         if metadata is not None else None)
    costs = getattr(self, '_road_costs', None)
    self._lead_markers.ui_render_costs = {
      'revision': UI_RENDER_COST_REVISION, 'configured_fps': gui_app.target_fps, 'hierarchy': UI_COST_HIERARCHY,
      'road_view': costs.snapshot() if costs is not None else None,
      'native_camera': metadata.costs.snapshot() if metadata is not None else None,
      'columns': ('phase','calls','thread_cpu_ns','wall_ns'),
      'semantics': 'completed cumulative calls before marker handoff; hierarchy children overlap their parents; excludes application frame begin/end, UIState and presentation',
    }
    content = getattr(self, '_content_rect', None)
    self._lead_markers.viewport_context = {
      'rect': (content.x, content.y, content.width, content.height) if content is not None else None,
      'canvas': (gui_app.width, gui_app.height),
    }
    self._lead_markers.model_clock_context = ({
      'timestamp_eof_ns': int(sm['modelV2'].timestampEof) or None,
      'event_log_mono_ns': sm.logMonoTime['modelV2'],
      'draw_model_time_basis': 'timestampEof' if sm['modelV2'].timestampEof else 'Event.logMonoTime fallback',
    } if sm.valid.get('modelV2', False) else None)
    self._lead_markers.started_frame = ui_state.started_frame
    self._lead_markers.distance_comparison = bool(getattr(ui_state, 'defender_distance_comparison', False))
    self._lead_markers._start()  # Record suppression too, independently of screen recording.
    calibration = sm["extrinsicsCalibration"]
    reason = None
    self._lead_markers.projection_gate_reason = None
    if (not sm.valid["extrinsicsCalibration"] or calibration.calStatus != CALIBRATED or len(calibration.rpyCalib) != 3
        or (self.stream_type == WIDE_CAM and len(calibration.wideFromDeviceEuler) != 3)
        or sm.recv_frame["extrinsicsCalibration"] < ui_state.started_frame
        or not valid_ground_calibration(calibration, self.stream_type == WIDE_CAM)):
      self._lead_markers.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
    elif sm.recv_frame["modelV2"] < ui_state.started_frame:
      self._lead_markers.projection_gate_reason = 'MODEL_NOT_STARTED'
    if sm["selfdriveState"].alertSize in (log.SelfdriveState.AlertSize.mid, log.SelfdriveState.AlertSize.full):
      reason = 'ALERT_PRIORITY'
    elif self._lane_preference is not None and self._lane_preference.is_open:
      reason = 'LANE_EDITOR'
    if reason is not None:
      self._lead_markers.suppress(reason)
      return
    right_debug = gui_app.sunnypilot_ui() and ui_state.developer_ui in (DeveloperUiState.RIGHT, DeveloperUiState.BOTH)
    bottom_debug = gui_app.sunnypilot_ui() and ui_state.developer_ui in (DeveloperUiState.BOTTOM, DeveloperUiState.BOTH)
    self._lead_markers.draw(self._content_rect, self.model_renderer, sm, ui_state.defender_surrounding_radar_markers,
                            metric=ui_state.is_metric, bottom_debug=bottom_debug, right_debug=right_debug,
                            alert_height=ALERT_HEIGHTS.get(sm['selfdriveState'].alertSize, 0),
                            all_slots=getattr(ui_state, 'defender_all_radar_slots', False))

  def _render_defender_gear(self):
    if self._gear_readout is None:
      return
    sm = ui_state.sm
    if (not ui_state.defender_gear_candidate or not sm.valid['carParams']
        or sm.recv_frame['carParams'] < ui_state.started_frame
        or sm['carParams'].carFingerprint != CAR.LANDROVER_DEFENDER_2023):
      self._gear_readout.stop()
      return
    if (sm['selfdriveState'].alertSize in (log.SelfdriveState.AlertSize.mid, log.SelfdriveState.AlertSize.full)
        or (self._lane_preference is not None and self._lane_preference.is_open)):
      return
    right_debug = gui_app.sunnypilot_ui() and ui_state.developer_ui in (DeveloperUiState.RIGHT, DeveloperUiState.BOTH)
    bottom_debug = gui_app.sunnypilot_ui() and ui_state.developer_ui in (DeveloperUiState.BOTTOM, DeveloperUiState.BOTH)
    self._gear_readout.draw(self._content_rect, bottom_debug=bottom_debug, right_debug=right_debug,
                            alert_height=ALERT_HEIGHTS.get(sm['selfdriveState'].alertSize, 0))

  def _update_lane_preference(self, alert: Alert | None) -> None:
    trigger = None
    if self.enabled and device.awake and (alert is None or is_low_speed_notice(alert.alert_type, alert.size)):
      trigger = self._hud_renderer.speed_renderer.speed_touch_rect
    content = self._content_rect
    center = (content.x + content.width / 2, content.y + content.height / 2)
    self._lane_preference.update(gui_app.mouse_events, trigger, center)

  def _render_lane_preference(self) -> None:
    alert = self.alert_renderer.get_alert(ui_state.sm)
    self._update_lane_preference(alert)
    if alert is None and self.enabled and device.awake and not self._lane_preference.is_open:
      self.model_renderer.blendful.draw_preference_readout(self._content_rect, self._hud_renderer.speed_renderer.unit_bottom + 13)
    self._lane_preference.render()

  def _handle_mouse_press(self, _):
    if self._click_callback is not None:
      self._click_callback()

  def _handle_mouse_release(self, _):
    # We only call click callback on press
    pass

  def _draw_border(self, rect: rl.Rectangle):
    rl.draw_rectangle_lines_ex(rect, UI_BORDER_SIZE, rl.BLACK)
    border_roundness = 0.12
    border_color = BORDER_COLORS.get(ui_state.status, BORDER_COLORS[UIStatus.DISENGAGED])
    border_rect = rl.Rectangle(rect.x + UI_BORDER_SIZE, rect.y + UI_BORDER_SIZE,
                               rect.width - 2 * UI_BORDER_SIZE, rect.height - 2 * UI_BORDER_SIZE)
    rl.draw_rectangle_rounded_lines_ex(border_rect, border_roundness, 10, UI_BORDER_SIZE, border_color)

  def _switch_stream_if_needed(self, sm):
    if sm['carParams'].openpilotLongitudinalControl and WIDE_CAM in self.available_streams:
      v_ego = sm['carState'].vEgo
      if v_ego < WIDE_CAM_MAX_SPEED:
        target = WIDE_CAM
      elif v_ego > ROAD_CAM_MIN_SPEED:
        target = NARROW_ROAD_CAM
      else:
        # Hysteresis zone - keep current stream
        target = self.stream_type
    else:
      target = NARROW_ROAD_CAM

    if self.stream_type != target:
      self.switch_stream(target)

  def _update_calibration(self):
    # Update device camera if not already set
    sm = ui_state.sm
    if not self.device_camera and sm.seen['narrowRoadCameraState'] and sm.seen['deviceState']:
      self.device_camera = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['narrowRoadCameraState'].sensor))]

    # Check if camera calibration data is available and valid
    if not (sm.updated["extrinsicsCalibration"] and sm.valid['extrinsicsCalibration']):
      return

    calib = sm['extrinsicsCalibration']
    if len(calib.rpyCalib) != 3 or calib.calStatus != CALIBRATED:
      return

    # Update view_from_calib matrix
    device_from_calib = rot_from_euler(calib.rpyCalib)
    self.view_from_calib = view_frame_from_device_frame @ device_from_calib

    # Update wide calibration if available
    if hasattr(calib, 'wideFromDeviceEuler') and len(calib.wideFromDeviceEuler) == 3:
      wide_from_device = rot_from_euler(calib.wideFromDeviceEuler)
      self.view_from_wide_calib = view_frame_from_device_frame @ wide_from_device @ device_from_calib

  def _calc_frame_matrix(self, rect: rl.Rectangle) -> np.ndarray:
    # Check if we can use cached matrix
    cache_key = (
      ui_state.sm.recv_frame['extrinsicsCalibration'],
      self._content_rect.width,
      self._content_rect.height,
      self.stream_type
    )
    if cache_key == self._matrix_cache_key and self._cached_matrix is not None:
      return self._cached_matrix

    # Get camera configuration
    device_camera = self.device_camera or DEFAULT_DEVICE_CAMERA
    is_wide_camera = self.stream_type == WIDE_CAM
    intrinsic = device_camera.wide_road.intrinsics if is_wide_camera else device_camera.narrow_road.intrinsics
    calibration = self.view_from_wide_calib if is_wide_camera else self.view_from_calib
    zoom = 2.0 if is_wide_camera else 1.1

    # Calculate transforms for vanishing point
    calib_transform = intrinsic @ calibration
    kep = calib_transform @ INF_POINT

    # Calculate center points and dimensions
    x, y = self._content_rect.x, self._content_rect.y
    w, h = self._content_rect.width, self._content_rect.height
    cx, cy = intrinsic[0, 2], intrinsic[1, 2]

    # Ensure zoom views the whole area
    zoom = max(zoom, w / (2 * cx), h / (2 * cy))

    # Calculate max allowed offsets with margins
    margin = 5
    max_x_offset = max(0.0, cx * zoom - w / 2 - margin)
    max_y_offset = max(0.0, cy * zoom - h / 2 - margin)

    # Calculate and clamp offsets to prevent out-of-bounds issues
    try:
      if abs(kep[2]) > 1e-6:
        x_offset = np.clip((kep[0] / kep[2] - cx) * zoom, -max_x_offset, max_x_offset)
        y_offset = np.clip((kep[1] / kep[2] - cy) * zoom, -max_y_offset, max_y_offset)
      else:
        x_offset, y_offset = 0, 0
    except (ZeroDivisionError, OverflowError):
      x_offset, y_offset = 0, 0

    # Cache the computed transformation matrix to avoid recalculations
    self._matrix_cache_key = cache_key
    self._cached_matrix = np.array([
      [zoom * 2 * cx / w, 0, -x_offset / w * 2],
      [0, zoom * 2 * cy / h, -y_offset / h * 2],
      [0, 0, 1.0]
    ])

    video_transform = np.array([
      [zoom, 0.0, (w / 2 + x - x_offset) - (cx * zoom)],
      [0.0, zoom, (h / 2 + y - y_offset) - (cy * zoom)],
      [0.0, 0.0, 1.0]
    ])
    self.model_renderer.set_transform(video_transform @ calib_transform)

    return self._cached_matrix

  def show_event(self):
    if gui_app.sunnypilot_ui():
      ui_state.reset_onroad_sleep_timer(OnroadTimerStatus.RESUME)

  def hide_event(self):
    if self._lead_markers is not None:
      self._lead_markers.stop()
    if self._gear_readout is not None:
      self._gear_readout.stop()
    if gui_app.sunnypilot_ui():
      self._lane_preference.close()
      ui_state.reset_onroad_sleep_timer(OnroadTimerStatus.PAUSE)


if __name__ == "__main__":
  gui_app.init_window("OnRoad Camera View")
  road_camera_view = AugmentedRoadView(NARROW_ROAD_CAM)
  gui_app.push_widget(road_camera_view)
  print("***press space to switch camera view***")
  try:
    for _ in gui_app.render():
      ui_state.update()
      if rl.is_key_released(rl.KeyboardKey.KEY_SPACE):
        if WIDE_CAM in road_camera_view.available_streams:
          stream = NARROW_ROAD_CAM if road_camera_view.stream_type == WIDE_CAM else WIDE_CAM
          road_camera_view.switch_stream(stream)
  finally:
    road_camera_view.close()
