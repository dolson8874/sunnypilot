"""C3 backdrop restricted to the torque footprint and bottom information strip."""
from functools import lru_cache
import math

import raylib_nb as rl

SIDE_FEATHER = 48


@lru_cache(maxsize=32)
def fade_regions(content, torque_bounds, info_height):
  # Scalar keys only; no retained camera, vehicle state or mutable rectangles.
  if not all(math.isfinite(v) for v in (*content, *torque_bounds, info_height)):
    return ()
  x, y, w, h = content
  tx, ty, tw, th = torque_bounds
  if w <= 0 or h <= 0 or tw <= 0 or th <= 0:
    return ()
  bottom = y+h
  strip = max(y, bottom-max(0, min(h, info_height)))
  regions = []
  left, right = max(x, tx-SIDE_FEATHER), min(x+w, tx+tw+SIDE_FEATHER)
  top, low = max(y, ty), min(strip, ty+th)
  if right > left and low > top:
    regions.append((left, top, right-left, low-top))
  if strip < bottom:
    regions.append((x, strip, w, bottom-strip))
  return tuple(regions)


def draw_local_fade(content, torque_bounds, info_height, fade_alpha, bands, height_fraction):
  scalar = lambda r: (r.x, r.y, r.width, r.height)
  regions = fade_regions(scalar(content), scalar(torque_bounds), info_height)
  h = content.height * height_fraction
  y = content.y + content.height - h
  for f0, f1, a0, a1 in bands:
    y0, y1 = int(y+h*f0), int(y+h*f1)
    if y1 <= y0:
      continue
    for rx, ry, rw, rh in regions:
      low, high = max(y0, math.floor(ry)), min(y1, math.ceil(ry+rh))
      if high <= low:
        continue
      alpha = lambda at: int((a0+(a1-a0)*(at-y0)/(y1-y0))*fade_alpha)
      # Regions are disjoint: the info strip never receives a second blend.
      left, right = math.floor(rx), math.ceil(rx+rw)
      top, bottom = rl.Color(0, 0, 0, alpha(low)), rl.Color(0, 0, 0, alpha(high))
      feather = min(SIDE_FEATHER, (right-left)//4) if ry < content.y+content.height-info_height else 0
      if feather:
        # Fade the narrower backdrop into the live image, not a hard black box.
        rl.draw_rectangle_gradient_ex(rl.Rectangle(left, low, feather, high-low), rl.BLANK, rl.BLANK, bottom, top)
        rl.draw_rectangle_gradient_ex(rl.Rectangle(right-feather, low, feather, high-low), top, bottom, rl.BLANK, rl.BLANK)
      rl.draw_rectangle_gradient_v(left+feather, low, right-left-2*feather, high-low, top, bottom)
