"""Vehicles and objects standing or driving on a line of the ego lane.

LanelessCentering (controls/lib/laneless_centering.py) pulls the car toward the lane centre. Where a parked or a wide
vehicle bites into the lane the model may keep a little away from it, and the pull must not take that back. This detector
tells it, for each side, whether something is on that line ahead; the pull toward that side is then released.

A radar point lies near the middle of a vehicle, so a vehicle bites into the lane when its point is less than about 0.8 m
outside the line (43 logged segments: cars driving normally in the next lane are 1.6-1.9 m outside, 0.7-1.1 m at the least).

The median barrier is 0.5-1 m left of the line on most multi-lane roads and would release the pull half of the time. A
standing point on the left does not count while the model's road edge follows right behind it or while it is one of a row;
only what stands on the line itself does. On the right, where vehicles park, everything standing counts. In the logs this
leaves the pull released for 3-18 % of the drive, mostly where a far barrier seems to stand in the lane in a bend.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

from openpilot.selfdrive.carrot.radar_motion.slow_object import (
  RADAR_TO_CAMERA_M,
  SCC,
  LaneGeometry,
  SlowPoint,
  _at,
  lane_geometry_from_model,
)

OUTSIDE_MAX_M = 0.8       # how far outside the line a vehicle's point may be when it bites into the lane
INSIDE_MAX_M = 0.6        # further inside than this it is in the lane, not on the line
MOVING_MPS = 2.5
HORIZON_S = 3.0           # the car needs about this long to move sideways
STANDING_MAX_D_M = 60.0
MOVING_MAX_D_M = 30.0     # beyond, the point's angle error is as large as OUTSIDE_MAX_M
MOVING_MIN_HORIZON_M = 15.0
MIN_LANE_WIDTH_M = 2.5
MAX_LANE_WIDTH_M = 4.4

MIN_LINE_PROB = 0.5
LINE_LOST_S = 0.5
CONFIRM_S = 0.28          # six radar frames
HOLD_S = 3.0              # after the last detection, for the car to pass it
MAX_GAP_S = 0.3

# A wall on the left: outside the line by more than this (all of it more tolerant with distance, as the angle error grows)
WALL_MIN_OUTSIDE_M = 0.3
MARGIN_PER_M = 0.015
# ... and close to the model's road edge, or
EDGE_MAX_STD_M = 1.0
EDGE_MIN_BEYOND_M = 0.3
EDGE_MARGIN_M = 0.5
# ... with at least two more standing points in a row with it.
ROW_POINTS = 2
ROW_MAX_Y_M = 0.5
ROW_D_M = (3.0, 50.0)

LEFT, RIGHT = 0, 1


@dataclass(frozen=True)
class LineSide:
  valid: bool = False      # the line is seen well enough to tell
  status: bool = False     # something is on it, or was within HOLD_S
  moving: bool = False
  d_rel: float = 0.0       # of the last detection
  outside: float = 0.0     # m from the line to the point, positive outside the lane


@dataclass(frozen=True)
class _Point:
  d_rel: float
  outside: tuple[float, float]
  beyond: tuple[float, float]   # m from each line to the road edge behind it
  v_rel: float
  moving: bool


def _lane_points(points: Sequence[SlowPoint], lane: LaneGeometry) -> list[_Point]:
  result = []
  for p in points:
    if p.source == SCC or p.d_rel > STANDING_MAX_D_M + ROW_D_M[1]:
      continue
    x = p.d_rel + RADAR_TO_CAMERA_M
    left, right = _at(lane.x, lane.left, x), _at(lane.x, lane.right, x)
    if not MIN_LANE_WIDTH_M <= right - left <= MAX_LANE_WIDTH_M:
      continue
    beyond = (left - _at(lane.x, lane.edge_left, x), _at(lane.x, lane.edge_right, x) - right)
    result.append(_Point(p.d_rel, (left + p.y_rel, -p.y_rel - right), beyond, p.v_rel, abs(p.v_object) > MOVING_MPS))
  return result


def _is_wall(point: _Point, points: list[_Point], lane: LaneGeometry) -> bool:
  outside, beyond, tolerance = point.outside[LEFT], point.beyond[LEFT], MARGIN_PER_M * point.d_rel
  if outside < WALL_MIN_OUTSIDE_M - tolerance:
    return False
  if lane.edge_left_std < EDGE_MAX_STD_M and beyond >= EDGE_MIN_BEYOND_M and beyond - outside < EDGE_MARGIN_M + tolerance:
    return True
  row = sum(1 for p in points if p is not point and not p.moving and abs(p.outside[LEFT] - outside) < ROW_MAX_Y_M
            and ROW_D_M[0] < abs(p.d_rel - point.d_rel) < ROW_D_M[1])
  return row >= ROW_POINTS


def nearest_on_line(points: Sequence[SlowPoint], lane: LaneGeometry, v_ego: float) -> tuple[_Point | None, _Point | None]:
  """The nearest object on the left and on the right line within reach, or None."""
  lane_points = _lane_points(points, lane)
  found: list[_Point | None] = [None, None]
  for side in (LEFT, RIGHT):
    for p in lane_points:
      if not -INSIDE_MAX_M <= p.outside[side] < OUTSIDE_MAX_M:
        continue
      reach = (min(MOVING_MAX_D_M, max(MOVING_MIN_HORIZON_M, -p.v_rel * HORIZON_S)) if p.moving
               else min(STANDING_MAX_D_M, v_ego * HORIZON_S))
      nearest = found[side]
      if p.d_rel > reach or (nearest is not None and nearest.d_rel <= p.d_rel):
        continue
      if side == LEFT and not p.moving and _is_wall(p, lane_points, lane):
        continue
      found[side] = p
  return found[LEFT], found[RIGHT]


class LineObjectDetector:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self._time_s: float | None = None
    self._line_s = [-math.inf, -math.inf]    # the line was last seen well
    self._since_s: list[float | None] = [None, None]
    self._last_s = [-math.inf, -math.inf]    # something was last on it
    self._object: list[_Point | None] = [None, None]

  def update(self, *, time_s: float, v_ego: float, points: Sequence[SlowPoint], model: Any,
             blindspot: tuple[bool, bool] = (False, False)) -> tuple[LineSide, LineSide]:
    """Every radar frame. blindspot: a vehicle beside the car, where the front radar no longer sees it."""
    if self._time_s is not None and not 0.0 <= time_s - self._time_s <= MAX_GAP_S:
      self.reset()
    self._time_s = time_s
    lane = lane_geometry_from_model(model)
    found = nearest_on_line(points, lane, v_ego) if lane is not None else (None, None)
    sides = []
    for side in (LEFT, RIGHT):
      if lane is not None and float(model.laneLineProbs[1 + side]) >= MIN_LINE_PROB:
        self._line_s[side] = time_s
      if found[side] is None:
        self._since_s[side] = None
      elif self._since_s[side] is None:
        self._since_s[side] = time_s
      since, last, held = self._since_s[side], self._last_s[side], self._object[side]
      if since is not None and (time_s - since >= CONFIRM_S or time_s - last < HOLD_S):
        self._last_s[side], self._object[side] = time_s, found[side]
      elif held is not None and held.moving and blindspot[side] and time_s - last < HOLD_S:
        self._last_s[side] = time_s
      valid = lane is not None and time_s - self._line_s[side] <= LINE_LOST_S
      status, obj = time_s - self._last_s[side] < HOLD_S, self._object[side]
      sides.append(LineSide(valid, True, obj.moving, obj.d_rel, obj.outside[side]) if status and obj is not None
                   else LineSide(valid))
    return sides[LEFT], sides[RIGHT]
