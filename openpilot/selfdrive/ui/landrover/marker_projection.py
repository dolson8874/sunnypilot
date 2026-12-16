"""Display-only ground support; never extrapolate the motion path or select leads."""
import math

import numpy as np


GROUND_PROJECTION_REVISION = 1
MIN_LANE_PROBABILITY = .5
MAX_LANE_STD = .6
MAX_GROUND_GRADE = .25
MAX_CROSS_SLOPE = .15


def valid_ground_calibration(calibration, wide=False):
  return (len(calibration.height) == 1 and .5 <= calibration.height[0] <= 3.
          and np.isfinite(calibration.rpyCalib).all()
          and (not wide or np.isfinite(calibration.wideFromDeviceEuler).all()))


def curve(points):
  points = np.asarray(points, dtype=float)
  if (points.ndim != 2 or points.shape[1] != 3 or not 2 <= len(points) <= 64
      or not np.isfinite(points).all() or not (np.diff(points[:, 0]) > 0).all()):
    return None
  return points


class GroundSurface:
  def __init__(self, path, lanes, probabilities, stds, camera_offset):
    self.path = curve(path)
    self.lanes = []
    for i, (points, probability, std) in enumerate(zip(lanes, probabilities, stds, strict=False)):
      line = curve(points)
      if line is not None and MIN_LANE_PROBABILITY <= probability <= 1. and 0 <= std <= MAX_LANE_STD:
        self.lanes.append((i, line))
    self.camera_offset = camera_offset

  def height(self, distance, lateral, calibration_height, audit):
    if not (.5 <= calibration_height <= 3. and math.isfinite(self.camera_offset)):
      audit['reason'] = 'INVALID_GROUND_CALIBRATION'
      return None
    path = self.path
    if path is not None and path[0, 0] <= distance <= path[-1, 0]:
      audit['source'] = 'motion_path_ground'
      audit['support_range_m'] = (float(path[0, 0]), float(path[-1, 0]))
      return float(np.interp(distance, path[:, 0], path[:, 2])) + calibration_height

    # Lane z already includes ground height in model camera/calibrated space;
    # unlike position.z, do not add the camera height a second time.
    support = []
    for i, line in self.lanes:
      if not line[0, 0] <= distance <= line[-1, 0]:
        continue
      y = float(np.interp(distance, line[:, 0], line[:, 1])) - self.camera_offset
      z = float(np.interp(distance, line[:, 0], line[:, 2]))
      j = min(max(1, int(np.searchsorted(line[:, 0], distance))), len(line)-1)
      grade = abs((line[j, 2]-line[j-1, 2]) / (line[j, 0]-line[j-1, 0]))
      if abs(line[0, 2]-calibration_height) <= .5 and grade <= MAX_GROUND_GRADE:
        support.append((i, y, z, line))
    y = -lateral  # Model lateral is right positive; radar lateral is left positive.
    for left, right in zip(support, support[1:]):
      li, ly, lz, lc = left
      ri, ry, rz, rc = right
      width = ry-ly
      if ri-li == 1 and 2. <= width <= 5. and ly <= y <= ry and abs(rz-lz)/width <= MAX_CROSS_SLOPE:
        audit.update(source='lane_ground', lane_indices=(li, ri),
                     support_range_m=(float(max(lc[0, 0], rc[0, 0])), float(min(lc[-1, 0], rc[-1, 0]))))
        return lz + (rz-lz)*(y-ly)/width
    audit['reason'] = 'NO_CONFIDENT_GROUND_SUPPORT'
    return None

  def project(self, distance, lateral, calibration_height, transform, clip, *, audit=None):
    audit = audit if audit is not None else {}
    audit.update(reason=None, source=None)
    if not (math.isfinite(distance) and math.isfinite(lateral) and distance > 0):
      audit['reason'] = 'INVALID_PROJECTION_POSITION'
      return None
    matrix = np.asarray(transform)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all() or abs(np.linalg.det(matrix)) < 1e-6
        or clip is None):
      audit['reason'] = 'INVALID_PROJECTION_TRANSFORM'
      return None
    height = self.height(distance, lateral, calibration_height, audit)
    if height is None or not math.isfinite(height):
      return None
    audit['ground_height_m'] = height
    point = matrix @ np.array([distance, -lateral, height])
    if not np.isfinite(point).all() or point[2] <= 1e-6:
      audit['reason'] = 'BEHIND_CAMERA'
      return None
    x, y = (point[:2] / point[2]).tolist()
    if not (clip.x <= x <= clip.x+clip.width and clip.y <= y <= clip.y+clip.height):
      audit['reason'] = 'OUTSIDE_PROJECTION_CLIP'
      return None
    return x, y
