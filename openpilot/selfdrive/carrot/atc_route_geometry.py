"""Junction angle and ramp curves for ATC from the navigation route path (3-5, 3-6; AtcRouteGeometrySpeed, default off).

carrot-wip measures the city junction angle and the ramp curves after a freeway fork on the Mapbox road graph (mapsd)
or takes them from stock navigation CAN data (0x098 ramp curves). This fork has neither on the EV6: the stock
navigation sends no ramp-path curves and mapsd is not part of this branch. The navigation route itself is the source
here: carrot_man resamples the route polyline ahead of the car every 10 m (coords: forward/right meters from the car,
distances: meters along the route) and passes it to carrot_serv.

Only what the path can show is used, and only when it agrees with the guidance:
- Junction angle: the strongest bend within TURN_MATCH_M of the guidance point. It must bend toward the announced
  turn and by at least ATC_TURN_SHALLOW_DEG; a straight or opposite path, a bend away from the point or a path that
  does not reach past the point is not an angle (None: the configured turn speed, the existing target).
- Ramp curves: curvature beyond a freeway fork/turn, three points RAMP_CURVE_SAMPLE_M apart (carrot_man's sampling),
  as the speed the fork must be taken at to reach each curve's speed (the same braking model as the ATC target).
  The junction vertex itself is not a ramp curve, and ramp targets stay at or above RAMP_MIN_KPH.

Both are kept for their guidance item: a frame without a path (a GPS or route update gap) keeps the last value
instead of jumping back, a new item (passed, rerouted, another maneuver) starts over. The ramp speed only ever lowers
the ATC fork target (carrot_serv takes the minimum).
"""
import math

import numpy as np

TURN_ARM_M = 30.0           # heading before/after the junction over this length
TURN_MATCH_M = 60.0         # the bend must lie this close to the guidance point (carrot-wip ATC_TURN_STATUS_MAX_DIST_ERR_M)
TURN_SCAN_STEP_M = 10.0
TURN_MIN_DEG = 15.0         # ATC_TURN_SHALLOW_DEG: a smaller bend cannot be told from a polyline error
RAMP_CURVE_SAMPLE_M = 40.0  # carrot_man: 3 points 4 samples (10 m) apart
RAMP_CURVE_MIN_PATH_M = 40.0
# A polyline vertex at the junction reads as a ~25 m radius (5 km/h): not a ramp. Samples centered on the guidance
# point are skipped, and no ramp target is lower than this (freeway loop ramps are designed for about 40 km/h).
RAMP_MIN_KPH = 40.0
ITEM_MOVE_BACK_M = 50.0

# route_speed V_CURVE_LOOKUP_BP / V_CRUVE_LOOKUP_VALS (curvature 1/m -> km/h)
CURVE_LOOKUP_BP = [0., 1./800., 1./670., 1./560., 1./440., 1./360., 1./265., 1./190., 1./135., 1./85., 1./55., 1./30., 1./25.]
CURVE_LOOKUP_VALS = [300, 150, 120, 110, 100, 90, 80, 70, 60, 50, 40, 15, 5]


def _valid_path(points, distances):
  try:
    if len(points) < 3 or len(points) != len(distances):
      return False
    prev = -math.inf
    for (x, y), d in zip(points, distances, strict=True):
      if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(d)) or d <= prev:
        return False
      prev = d
    return True
  except (TypeError, ValueError):
    return False


def _point_at(points, distances, s):
  i = int(np.searchsorted(distances, s))
  if i <= 0:
    return points[0]
  if i >= len(points):
    return points[-1]
  d0, d1 = distances[i - 1], distances[i]
  t = (s - d0) / (d1 - d0)
  (x0, y0), (x1, y1) = points[i - 1], points[i]
  return x0 + t * (x1 - x0), y0 + t * (y1 - y0)


def _heading(a, b):
  # points are (forward, right): 0 deg straight ahead, positive to the right
  return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def _bend(points, distances, s):
  """Signed heading change (deg, right positive) from s - TURN_ARM_M -> s to s -> s + TURN_ARM_M."""
  a, b, c = (_point_at(points, distances, s + k * TURN_ARM_M) for k in (-1, 0, 1))
  return (_heading(b, c) - _heading(a, b) + 180.0) % 360.0 - 180.0


def route_turn_angle(points, distances, turn_dist, turn_right):
  """Unsigned junction angle (deg) at the guidance point, or None when the path does not show it."""
  if not _valid_path(points, distances) or not math.isfinite(turn_dist):
    return None
  start, end = distances[0] + TURN_ARM_M, distances[-1] - TURN_ARM_M
  if not start <= turn_dist <= end:
    return None
  sign = 1.0 if turn_right else -1.0
  best_toward, best_away = 0.0, 0.0
  s = max(start, turn_dist - TURN_MATCH_M)
  while s <= min(end, turn_dist + TURN_MATCH_M) + 1e-6:
    bend = sign * _bend(points, distances, s)
    best_toward, best_away = max(best_toward, bend), max(best_away, -bend)
    s += TURN_SCAN_STEP_M
  if best_away >= TURN_MIN_DEG or best_toward < TURN_MIN_DEG:
    return None  # straight, conflicting or not at the guidance point
  return min(180.0, best_toward)


def route_curves_after(points, distances, start_dist):
  """[(distance along the route, curve speed km/h)] for path curvature beyond start_dist."""
  if not _valid_path(points, distances) or not math.isfinite(start_dist):
    return []
  if distances[-1] - max(start_dist, distances[0]) < RAMP_CURVE_MIN_PATH_M:
    return []
  curves = []
  half = RAMP_CURVE_SAMPLE_M / 2.0
  s = max(start_dist + half, distances[0] + half)
  while s <= distances[-1] - half + 1e-6:
    p1, p2, p3 = (_point_at(points, distances, s + k * half) for k in (-1, 0, 1))
    v1 = (p2[0] - p1[0], p2[1] - p1[1])
    v2 = (p3[0] - p2[0], p3[1] - p2[1])
    l1, l2 = math.hypot(*v1), math.hypot(*v2)
    if l1 > 0 and l2 > 0:
      curvature = abs(v1[0] * v2[1] - v1[1] * v2[0]) / (l1 * l2 * l1)
      curves.append((s, float(np.interp(curvature, CURVE_LOOKUP_BP, CURVE_LOOKUP_VALS))))
    s += 10.0
  return curves


class AtcRouteGeometry:
  """Per guidance item: the junction angle (city turns) and the ramp fork speed (freeway forks/turns)."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.item = None  # [turn_info, distance]
    self.angle = None
    self.ramp_fork_kph = None

  def _same_item(self, turn_info, distance):
    if self.item is None or self.item[0] != turn_info or not math.isfinite(distance) or distance <= 0:
      return False
    return distance <= self.item[1] + ITEM_MOVE_BACK_M

  def _track(self, turn_info, distance):
    if not self._same_item(turn_info, distance):
      self.reset()
      self.item = [turn_info, distance]
    self.item[1] = distance

  def turn_angle(self, turn_info, distance, points, distances):
    self._track(turn_info, distance)
    angle = route_turn_angle(points, distances, distance, turn_info == 2)
    if angle is not None:
      self.angle = angle
    elif _valid_path(points, distances) and distances[-1] - TURN_ARM_M >= distance >= distances[0] + TURN_ARM_M:
      self.angle = None  # the path reaches the point and does not show the turn: back to the configured speed
    return self.angle

  def ramp_fork_speed(self, turn_info, distance, points, distances, approach_kph, lower_limit_kph, speed_at):
    """Fork target that reaches every curve after the fork (speed_at(dist before curve, curve kph) -> kph)."""
    self._track(turn_info, distance)
    curves = route_curves_after(points, distances, distance)
    if curves:
      targets = [max(lower_limit_kph, RAMP_MIN_KPH, kph) for _, kph in curves]
      at_fork = min(speed_at(max(0.0, d - distance), t) for (d, _), t in zip(curves, targets, strict=True))
      self.ramp_fork_kph = min(max(approach_kph, min(targets)), at_fork)
    return self.ramp_fork_kph
