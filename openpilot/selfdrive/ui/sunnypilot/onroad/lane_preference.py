from __future__ import annotations

import time

import raylib_nb as rl

from openpilot.cereal import log
from openpilot.selfdrive.ui.sunnypilot.model_info import (BELOW_STEER_SPEED_WARNING, current_lane_preference, lane_preference_label,
                                                         lane_preference_status, onroad_lane_preference_edit_allowed,
                                                         save_lane_preference)
from openpilot.sunnypilot.modeld_v2.constants import PREFERENCE_LEVELS
from openpilot.system.ui.lib.application import MouseEvent, MousePos, TextAlignment
from openpilot.system.ui.widgets.label import gui_label


def is_low_speed_notice(alert_type: str, size: int) -> bool:
  return alert_type == BELOW_STEER_SPEED_WARNING and size == log.SelfdriveState.AlertSize.small


class OnroadLanePreference:
  AUTO_CLOSE_SECONDS = 5.0
  COMPACT_PANEL_HEIGHT = 64

  def __init__(self, *, compact: bool):
    self.compact = compact
    self._position: tuple[float, float] | None = None
    self._deadline: float | None = None
    self._level = 0
    self._trigger: rl.Rectangle | None = None
    self._press_trigger: rl.Rectangle | None = None
    self._capturing = False
    self._pressed: str | None = None

  @property
  def is_open(self) -> bool:
    return self._deadline is not None

  def _panel(self) -> rl.Rectangle | None:
    if self._position is None or self._deadline is None:
      return None
    x, y = self._position
    width, height = (244, self.COMPACT_PANEL_HEIGHT) if self.compact else (440, 112)
    return rl.Rectangle(x - width / 2, y - height / 2, width, height)

  def _button_width(self) -> int:
    return 54 if self.compact else 100

  def _target(self, pos: MousePos) -> str | None:
    panel = self._panel()
    if panel is None:
      trigger = self._press_trigger if self._press_trigger is not None else self._trigger
      return "open" if trigger is not None and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), trigger) else None
    if not rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), panel):
      return None
    if pos.x < panel.x + self._button_width():
      return "left"
    if pos.x >= panel.x + panel.width - self._button_width():
      return "right"
    return "label"

  def close(self) -> None:
    self._deadline = None
    self._pressed = None
    self._press_trigger = None

  def update(self, events: list[MouseEvent], trigger: rl.Rectangle | None, position: tuple[float, float] | None,
             *, consume_unavailable_trigger: bool = False) -> None:
    # Capture before the camera and its parent scroller process this frame's touches.
    now = time.monotonic()
    can_open = trigger is not None and position is not None and onroad_lane_preference_edit_allowed()
    if not can_open and not consume_unavailable_trigger:
      trigger = None
    if not can_open or position != self._position or (self._deadline is not None and now >= self._deadline):
      self.close()
    self._trigger, self._position = trigger, position

    if not events:
      return
    remaining = []
    for event in events:
      if event.slot != 0:
        remaining.append(event)
        continue
      if event.left_pressed:
        self._press_trigger = None
      hit = self._target(event.pos)
      if event.left_pressed:
        self._capturing = hit is not None
        # A blocked wheel tap belongs to the HUD even if the panel can open by release.
        self._pressed = hit if can_open else None
        if self._pressed == "open" and not self.compact:
          # The speed digits can change width between press and release.
          self._press_trigger = trigger
      if not self._capturing:
        remaining.append(event)
        continue
      if hit != self._pressed:
        self._pressed = None
      if event.left_released:
        if self._pressed == "open" and can_open:
          self._level = current_lane_preference()
          self._deadline = now + self.AUTO_CLOSE_SECONDS
        elif self._pressed in ("left", "right"):
          level = self._level + (-1 if self._pressed == "left" else 1)
          if save_lane_preference(level, from_driving_view=True):
            self._level = level
            self._deadline = now + self.AUTO_CLOSE_SECONDS
        self._capturing = False
        self._pressed = None
        self._press_trigger = None
    events[:] = remaining

  def render(self) -> None:
    panel = self._panel()
    if panel is None:
      return
    rl.draw_rectangle_rounded(panel, 0.35, 8, rl.Color(8, 13, 19, 220))
    font_size, status_size, button_size = (24, 18, 42) if self.compact else (48, 36, 78)
    w = self._button_width()
    for glyph, x, step in (("-", panel.x, -1), ("+", panel.x + panel.width - w, 1)):
      color = rl.WHITE if self._level + step in PREFERENCE_LEVELS else rl.GRAY
      gui_label(rl.Rectangle(x, panel.y, w, panel.height), glyph, button_size, color=color, alignment=TextAlignment.CENTER)
    label = rl.Rectangle(panel.x + w, panel.y, panel.width - 2 * w, panel.height * 0.56)
    status_rect = rl.Rectangle(label.x, label.y + label.height, label.width, panel.height - label.height)
    gui_label(label, lane_preference_label(self._level, compact=True), font_size, alignment=TextAlignment.CENTER)
    gui_label(status_rect, lane_preference_status(self._level), status_size, color=rl.LIGHTGRAY, alignment=TextAlignment.CENTER)
