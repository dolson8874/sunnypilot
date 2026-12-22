"""Display-only ground support; never extrapolate the motion path or select leads."""
import math

import numpy as np


GROUND_PROJECTION_REVISION = 5
MIN_LANE_PROBABILITY = .5
MAX_LANE_STD = .6
MAX_GROUND_GRADE = .25
MAX_CROSS_SLOPE = .15
MAX_HEIGHT_DISAGREEMENT = .15  # Display consistency bound, not a measured vertical sigma.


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


def monotonic_segments(points):
  points = np.asarray(points, dtype=float)
  if points.ndim != 2 or points.shape[1] != 3 or not 2 <= len(points) <= 64 or not np.isfinite(points).all():
    return ()
  boundaries = np.flatnonzero(np.diff(points[:, 0]) <= 0)+1
  return tuple(part for part in np.split(points, boundaries) if len(part) >= 2)


class GroundSurface:
  def __init__(self, path, lanes, probabilities, stds, camera_offset, *, edges=(), edge_stds=()):
    self._transform_key = self._transform_valid = None
    self.path = curve(path)
    self.path_segments = monotonic_segments(path) if self.path is None else ()
    self.lanes = []
    self.height_lanes = {}
    issues = set()
    for i, (points, probability, std) in enumerate(zip(lanes, probabilities, stds, strict=False)):
      line = curve(points)
      if line is None:
        issues.add('INVALID_CURVE')
      if not 0 <= probability <= 1.:
        issues.add('INVALID_PROBABILITY')
      elif probability < MIN_LANE_PROBABILITY:
        issues.add('LOW_PROBABILITY')
      if not 0 <= std <= MAX_LANE_STD:
        issues.add('INVALID_OR_HIGH_STD')
      # Published lane std is lateral y at the first distance point, not a z
      # uncertainty. A larger lateral std can still leave a valid enclosure;
      # height-only support must pass the full four-curve consensus below.
      if line is not None and 0 <= probability <= 1. and math.isfinite(std) and std >= 0:
        self.height_lanes[i] = (line, std)
      if line is not None and MIN_LANE_PROBABILITY <= probability <= 1. and 0 <= std <= MAX_LANE_STD:
        self.lanes.append((i, line))
    self.edges = [(curve(line), std) for line, std in zip(edges, edge_stds, strict=False)]
    self.camera_offset = camera_offset
    self.lane_input_issues = tuple(sorted(issues))

  def _sample_ground(self, line, distance, calibration_height, *, audit=None):
    def fail(reason):
      if audit is not None:
        audit['consensus'] = reason
      return None
    if line is None:
      return fail('INVALID_CURVE')
    if not line[0, 0] <= distance <= line[-1, 0]:
      return fail('OUTSIDE_OBSERVED_RANGE')
    j = min(max(1, int(np.searchsorted(line[:, 0], distance))), len(line)-1)
    grade = abs((line[j, 2]-line[j-1, 2]) / (line[j, 0]-line[j-1, 0]))
    if abs(line[0, 2]-calibration_height) > .5:
      return fail('HEIGHT_ORIGIN_MISMATCH')
    if grade > MAX_GROUND_GRADE:
      return fail('EXCESSIVE_GRADE')
    return (float(np.interp(distance, line[:, 0], line[:, 1]))-self.camera_offset,
            float(np.interp(distance, line[:, 0], line[:, 2])))

  def _consensus_height(self, distance, lateral, calibration_height, audit):
    checks = audit['ground_checks']
    def fail(reason):
      checks['consensus'] = reason
      return None
    # Lane probability describes painted-line existence, not ground z accuracy.
    # Without that evidence require BOTH inner curves AND enclosing road edges
    # to agree at this actual x. These are correlated model outputs, not four
    # independent sensor votes; the result remains a display-only trial surface.
    if not all(i in self.height_lanes for i in (1, 2)):
      return fail('INNER_CURVE_OR_STD_INVALID')
    if len(self.edges) != 2:
      return fail('MISSING_ROAD_EDGES')
    lines = [self.height_lanes[i] for i in (1, 2)] + self.edges
    samples = []
    for line, std in lines:
      if not math.isfinite(std) or std < 0:
        return fail('INVALID_EDGE_UNCERTAINTY')
      value = self._sample_ground(line, distance, calibration_height, audit=checks)
      if value is None:
        return None
      samples.append((*value, std))
    left, right, edge_left, edge_right = samples
    y = -lateral
    width, road_width = right[0]-left[0], edge_right[0]-edge_left[0]
    if not 2. <= width <= 5.:
      return fail('INVALID_INNER_WIDTH')
    if road_width < width:
      return fail('ROAD_EDGES_NARROWER_THAN_LANES')
    lane_enclosed = left[0]+left[2] <= y <= right[0]-right[2]
    edges_enclose_lanes = edge_left[0]+edge_left[2] <= left[0] and right[0] <= edge_right[0]-edge_right[2]
    audit['lane_membership'] = 'WITHIN_LATERAL_ENCLOSURE' if lane_enclosed else 'UNCERTAIN'
    audit['road_encloses_lane_uncertainty'] = bool(edges_enclose_lanes)
    # Lateral uncertainty about a painted lane is not a vertical height sigma.
    # A display-only road surface can also support points outside the inner
    # lane, but only inside the CURRENT road-edge uncertainty enclosure, with
    # ordered observed curves and the same z/grade checks. Never extrapolate.
    road_only = not (lane_enclosed and edges_enclose_lanes)
    if road_only:
      if not edge_left[0] <= left[0] < right[0] <= edge_right[0]:
        return fail('UNORDERED_LANE_ROAD_CURVES')
      if not edge_left[0]+edge_left[2] <= y <= edge_right[0]-edge_right[2]:
        return fail('POINT_OUTSIDE_ROAD_UNCERTAINTY_ENCLOSURE')
    if abs(right[1]-left[1])/width > MAX_CROSS_SLOPE or abs(edge_right[1]-edge_left[1])/road_width > MAX_CROSS_SLOPE:
      return fail('EXCESSIVE_CROSS_SLOPE')
    def edge_z(at_y):
      return edge_left[1]+(edge_right[1]-edge_left[1])*(at_y-edge_left[0])/road_width
    disagreement = max(abs(left[1]-edge_z(left[0])), abs(right[1]-edge_z(right[0])))
    if disagreement > MAX_HEIGHT_DISAGREEMENT:
      return fail('LANE_EDGE_HEIGHT_DISAGREEMENT')
    checks['consensus'] = 'ACCEPTED'
    audit.update(source='road_ground_consensus', display_trial=True, height_disagreement_m=disagreement,
                 ground_support_policy=('four_current_curves_height_agreement_and_road_enclosure' if road_only
                                        else 'four_current_curves_height_agreement_and_lateral_enclosure'),
                 lateral_enclosure_stds=tuple(float(value[2]) for value in samples),
                 vertical_uncertainty='NOT_PUBLISHED_FOR_LANE_OR_EDGE_CURVES',
                 support_range_m=(float(max(line[0, 0] for line, _ in lines)),
                                  float(min(line[-1, 0] for line, _ in lines))))
    return edge_z(y) if road_only else left[1]+(right[1]-left[1])*(y-left[0])/width

  def height(self, distance, lateral, calibration_height, audit):
    checks = audit['ground_checks'] = {'revision': 1, 'path': 'NOT_EVALUATED',
                                      'lanes': (), 'consensus': 'NOT_EVALUATED'}
    if not (.5 <= calibration_height <= 3. and math.isfinite(self.camera_offset)):
      audit['reason'] = 'INVALID_GROUND_CALIBRATION'
      return None
    path = self.path
    if path is not None and path[0, 0] <= distance <= path[-1, 0]:
      checks['path'] = 'ACCEPTED'
      audit['source'] = 'motion_path_ground'
      audit['support_range_m'] = (float(path[0, 0]), float(path[-1, 0]))
      return float(np.interp(distance, path[:, 0], path[:, 2])) + calibration_height
    segments = [part for part in self.path_segments if part[0, 0] <= distance <= part[-1, 0]]
    checks['path'] = ('OUTSIDE_OBSERVED_RANGE' if path is not None else 'MULTIPLE_SEGMENTS_COVER_POINT'
                      if len(segments) > 1 else 'INVALID_OR_SHORT_SEGMENT_RANGE')
    if len(segments) == 1:
      part = segments[0]
      j = min(max(1, int(np.searchsorted(part[:, 0], distance))), len(part)-1)
      if abs((part[j, 2]-part[j-1, 2])/(part[j, 0]-part[j-1, 0])) <= MAX_GROUND_GRADE:
        checks['path'] = 'ACCEPTED_UNIQUE_SEGMENT'
        audit.update(source='motion_segment_ground', display_trial=True,
                     support_range_m=(float(part[0, 0]), float(part[-1, 0])))
        return float(np.interp(distance, part[:, 0], part[:, 2]))+calibration_height
      checks['path'] = 'EXCESSIVE_GRADE'

    # Lane z already includes ground height in model camera/calibrated space;
    # unlike position.z, do not add the camera height a second time.
    support = []
    lane_failures = set(self.lane_input_issues)
    for i, line in self.lanes:
      if not line[0, 0] <= distance <= line[-1, 0]:
        lane_failures.add('OUTSIDE_OBSERVED_RANGE')
        continue
      y = float(np.interp(distance, line[:, 0], line[:, 1])) - self.camera_offset
      z = float(np.interp(distance, line[:, 0], line[:, 2]))
      j = min(max(1, int(np.searchsorted(line[:, 0], distance))), len(line)-1)
      grade = abs((line[j, 2]-line[j-1, 2]) / (line[j, 0]-line[j-1, 0]))
      if abs(line[0, 2]-calibration_height) <= .5 and grade <= MAX_GROUND_GRADE:
        support.append((i, y, z, line))
      else:
        lane_failures.add('HEIGHT_OR_GRADE_INVALID')
    y = -lateral  # Model lateral is right positive; radar lateral is left positive.
    for left, right in zip(support, support[1:]):
      li, ly, lz, lc = left
      ri, ry, rz, rc = right
      width = ry-ly
      if ri-li == 1 and 2. <= width <= 5. and ly <= y <= ry and abs(rz-lz)/width <= MAX_CROSS_SLOPE:
        checks['lanes'] = ('ACCEPTED',)
        audit.update(source='lane_ground', lane_indices=(li, ri),
                     support_range_m=(float(max(lc[0, 0], rc[0, 0])), float(min(lc[-1, 0], rc[-1, 0]))))
        return lz + (rz-lz)*(y-ly)/width
    lane_failures.add('NO_ENCLOSING_VALID_PAIR' if len(support) >= 2 else 'INSUFFICIENT_VALID_SUPPORT')
    checks['lanes'] = tuple(sorted(lane_failures))
    height = self._consensus_height(distance, lateral, calibration_height, audit)
    if height is None:
      audit['reason'] = 'NO_CONFIDENT_GROUND_SUPPORT'
    return height

  def _matrix(self, transform, clip, audit):
    matrix = np.asarray(transform)
    key = (matrix.shape, matrix.dtype.str, matrix.tobytes())
    if key != self._transform_key:
      self._transform_key = key
      self._transform_valid = (matrix.shape == (3, 3) and np.isfinite(matrix).all()
                               and abs(np.linalg.det(matrix)) >= 1e-6)
    if not self._transform_valid or clip is None:
      audit['reason'] = 'INVALID_PROJECTION_TRANSFORM'
      return None
    return matrix

  @staticmethod
  def _point(distance, lateral, height, matrix, clip, audit):
    point = matrix @ np.array([distance, -lateral, height])
    if not np.isfinite(point).all() or point[2] <= 1e-6:
      audit['reason'] = 'BEHIND_CAMERA'
      return None
    x, y = (point[:2] / point[2]).tolist()
    if not (clip.x <= x <= clip.x+clip.width and clip.y <= y <= clip.y+clip.height):
      audit.update(reason='OUTSIDE_PROJECTION_CLIP', unclipped_anchor=(x, y))
      return None
    return x, y

  def project(self, distance, lateral, calibration_height, transform, clip, *, audit=None):
    audit = audit if audit is not None else {}
    audit.update(reason=None, source=None)
    if not (math.isfinite(distance) and math.isfinite(lateral) and distance > 0):
      audit['reason'] = 'INVALID_PROJECTION_POSITION'
      return None
    matrix = self._matrix(transform, clip, audit)
    if matrix is None:
      return None
    height = self.height(distance, lateral, calibration_height, audit)
    if height is None or not math.isfinite(height):
      return None
    audit['ground_height_m'] = height
    return self._point(distance, lateral, height, matrix, clip, audit)

  def project_point(self, distance, lateral, height, transform, clip, *, audit=None):
    # A separately qualified display-only transformed ground point. Replacing
    # its z with a new ground lookup here would erase the pitch trial.
    audit = audit if audit is not None else {}
    audit.update(reason=None, source='explicit_display_trial_point')
    if not all(math.isfinite(v) for v in (distance, lateral, height)) or distance <= 0:
      audit['reason'] = 'INVALID_PROJECTION_POSITION'
      return None
    matrix = self._matrix(transform, clip, audit)
    if matrix is None:
      return None
    audit['trial_model_z_m'] = height
    return self._point(distance, lateral, height, matrix, clip, audit)
