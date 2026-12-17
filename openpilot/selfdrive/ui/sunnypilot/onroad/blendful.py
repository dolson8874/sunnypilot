"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time

import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
from openpilot.sunnypilot.modeld_v2.blendful import LANE_WIDTH_CLIP, LOOKAHEAD_TIME, MIN_LOOKAHEAD
from openpilot.sunnypilot.modeld_v2.constants import PREFERENCE_LEVELS
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached

BLENDFUL_COLOR = (0, 200, 255)
FULL_BAR = 1.0


class BlendfulRenderer:
  def __init__(self, inline_readout: bool = True, rect_relative: bool = False):
    self._inline_readout = inline_readout
    self._rect_relative = rect_relative
    self._center_points = np.empty((0, 2), dtype=np.float32)
    self._trust = 0.0
    self._readout_level = 0
    self._readout_sample_time = -1.0
    self._font = gui_app.font(FontWeight.BOLD)
    self._pull_display = FirstOrderFilter(0.0, 0.5, DT_MDL)
    self._trust_display = FirstOrderFilter(0.0, 0.5, DT_MDL)
    self._alpha = FirstOrderFilter(0.0, 0.3, DT_MDL)

  def update(self, renderer, max_idx: int, *map_args) -> None:
    blendful = ui_state.sm['modelDataV2SP']
    if ui_state.sm.updated['modelDataV2SP']:
      self._alpha.update(float(blendful.blendfulTrust > 0.0))
      if blendful.blendfulTrust > 0.0:
        self._trust = blendful.blendfulTrust
      if self._inline_readout:
        self._update_readout(blendful)

    left, right = renderer._lane_lines[1].raw_points, renderer._lane_lines[2].raw_points
    stds = list(ui_state.sm['modelV2'].laneLineStds)
    if self._alpha.x < 0.01 or len(left) == 0 or len(right) != len(left) or len(stds) < 3:
      self._center_points = np.empty((0, 2), dtype=np.float32)
      return

    l_prob, r_prob = blendful.blendfulLeftProb, blendful.blendfulRightProb
    if blendful.blendfulTrust > 0.0 and l_prob + r_prob > 0.0:
      half_width = np.clip(right[:, 1] - left[:, 1], *LANE_WIDTH_CLIP) / 2 if l_prob * r_prob > 0.5 else blendful.blendfulLaneWidth / 2
      l_var = stds[1] ** 2 / max(l_prob, 1e-4)
      r_var = stds[2] ** 2 / max(r_prob, 1e-4)
      center = left.copy()
      center[:, 1] = (r_var * (left[:, 1] + half_width) + l_var * (right[:, 1] - half_width)) / (l_var + r_var)
      self._center_points = renderer._map_line_to_polygon(center, 0.15, 0.0, max_idx, *map_args)

  def _update_readout(self, blendful) -> None:
    lookahead = max(ui_state.sm['carState'].vEgo * LOOKAHEAD_TIME, MIN_LOOKAHEAD)
    pull = blendful.blendfulCurvature * lookahead ** 2 / 2
    if not self._inline_readout:
      if not math.isfinite(pull):
        self._readout_level = 0
        return
      level = blendful.blendfulPreference
      if self._readout_level != level:
        # Do not smooth an acknowledged new preference with the previous one's reading.
        self._pull_display.x = pull
        self._trust_display.x = self._trust
        self._readout_level = level
        return
    self._pull_display.update(pull)
    self._trust_display.update(self._trust)

  def _color(self, rgb, alpha: float) -> rl.Color:
    return rl.Color(*rgb, int(alpha * self._alpha.x))

  def draw(self, rect: rl.Rectangle) -> None:
    if not UIStateSP.lateral_active(ui_state):
      return
    if self._center_points.size and self._trust > 0.05:
      points = self._center_points + (rect.x, rect.y) if self._rect_relative else self._center_points
      draw_polygon(rect, points, self._color(BLENDFUL_COLOR, np.clip(self._trust, 0.2, 1.0) * 255))
    if self._center_points.size and self._inline_readout:
      self._draw_readout(rl.Rectangle(rect.x + (rect.width - 190) / 2, rect.y + 10, 190, 76))

  def draw_preference_readout(self, rect: rl.Rectangle, top: float) -> None:
    if not self._center_points.size:
      self._readout_level = 0
      return
    sm = ui_state.sm
    now = time.monotonic()
    if not all(sm.valid[s] and 0 <= now - sm.recv_time[s] <= 0.25 for s in ('modelDataV2SP', 'carState', 'carControl')):
      self._readout_level = 0
      return
    car_state, blendful = sm['carState'], sm['modelDataV2SP']
    level = blendful.blendfulPreference
    preference_ready = level != 0 and level in PREFERENCE_LEVELS and blendful.blendfulPreferenceReady and blendful.blendfulTrust > 0.0
    if (not sm['carControl'].latActive or not car_state.canValid or car_state.steerFaultTemporary or car_state.steerFaultPermanent or
        not preference_ready):
      self._readout_level = 0
      return
    received_at = sm.recv_time['modelDataV2SP']
    if received_at != self._readout_sample_time or self._readout_level != level:
      self._update_readout(blendful)
      self._readout_sample_time = received_at
    if self._readout_level != level:
      return
    width, height = 260, 90
    if rect.width >= width and rect.y <= top and top + height <= rect.y + rect.height:
      self._draw_readout(rl.Rectangle(rect.x + (rect.width - width) / 2, top, width, height), show_units=True)

  def _draw_readout(self, rect: rl.Rectangle, *, show_units: bool = False) -> None:
    pull, trust = self._pull_display.x, self._trust_display.x
    x, y, w, h = rect.x, rect.y, rect.width, rect.height
    cx, cy = x + w / 2, y + h / 2 - 8
    rl.draw_rectangle_rounded(rect, 0.5, 12, self._color((0, 0, 0), 170))

    if ui_state.is_metric:
      text = f"{abs(pull) * 100:.0f}" + (" cm" if show_units else "")
    else:
      text = f"{abs(pull) / .0254:.1f} in"
    text_w = measure_text_cached(self._font, text, 44, 0).x
    rl.draw_text_ex(self._font, text, rl.Vector2(cx - text_w / 2, cy - 24), 44, 0, self._color((255, 255, 255), 255))

    active = self._color(BLENDFUL_COLOR, np.clip(abs(pull) / 0.1, 0.0, 1.0) * 255)
    idle = self._color((255, 255, 255), 40)
    lx, rx = x + 18, x + w - 18
    rl.draw_triangle_fan([rl.Vector2(lx, cy), rl.Vector2(lx + 16, cy + 12), rl.Vector2(lx + 16, cy - 12)], 3, active if pull < 0 else idle)
    rl.draw_triangle_fan([rl.Vector2(rx - 16, cy - 12), rl.Vector2(rx - 16, cy + 12), rl.Vector2(rx, cy)], 3, active if pull > 0 else idle)

    bar = rl.Rectangle(x + 24, y + h - 16, w - 48, 6)
    rl.draw_rectangle_rounded(bar, 1.0, 6, self._color((255, 255, 255), 40))
    rl.draw_rectangle(int(cx - 1), int(bar.y - 2), 2, int(bar.height + 4), self._color((255, 255, 255), 120))
    fill = bar.width / 2 * float(np.sqrt(np.clip(abs(pull) / FULL_BAR, 0.0, 1.0)))
    if fill > 1:
      fill_x = cx if pull > 0 else cx - fill
      rl.draw_rectangle_rounded(rl.Rectangle(fill_x, bar.y, fill, bar.height), 1.0, 6,
                                self._color(BLENDFUL_COLOR, np.clip(0.3 + 0.7 * trust, 0.0, 1.0) * 255))
