"""Lane-2 / lane-1 judgment for auto overtake (highway, Korean lane numbering: lane 1 = leftmost).

The driving model only reports the ego lane, one neighbor lane per side and the road edges, so the whole road
cannot be counted. Lane 2 is therefore judged as "exactly one real lane on the left":

  * a real lane is at least LANE_MIN_WIDTH_M wide (1 s average). Narrower space is a shoulder or road margin.
  * the space between lane 1's left line and the left road edge is narrower than a real lane (no lane 0).
  * the OEM camera's ego left line is not a lane 1 boundary (that would mean ego is in lane 1).

Lane 1 (after the overtake) is the reverse: the ego left line is a lane 1 boundary, or the left road edge is closer
than one real lane. Every value here is display/decision input only; nothing is actuated.

Lane 1 boundary (OEM camera): a yellow line that is not dashed, a road edge or a barrier, seen without a break for
LANE1_LINE_CONFIRM_S. Lane 1's left line is never dashed; the only dashed line there is the blue boundary of a
bus-only lane, which BusLaneMonitor handles. The camera reports a white dashed line as yellow dashed for a few
frames at a time, and a yellow color flickers onto other lines as well, so neither alone means lane 1.

Bus-only lane: on Korean highways the bus-only lane is lane 1 and its boundary with lane 2 is painted blue. The OEM
camera reports the line color, so a blue ego left line means lane 1 is a bus-only lane and must not be used for an
overtake. Navigation cannot be used instead: it only reports bus-lane enforcement points, not the lane itself.
"""
from collections import deque
import math

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants

LANE_MIN_WIDTH_M = 3.0          # minimum model-estimated highway lane width
GENERAL_ROAD_LANE_MIN_WIDTH_M = 2.5  # minimum model-estimated general road lane width (ATC lane judgment only)
LANE_LINE_MIN_PROB = 0.5
LANE_AVERAGE_S = 1.0
LANE_SEEN_SHARE = 0.5           # the outer line of a dashed lane fades between two dashes: seen this share of the time
LANE2_CONFIRM_S = 3.0
LANE1_LINE_CONFIRM_S = 1.0      # an OEM lane 1 boundary must be seen this long without a break (released at once)
SAMPLE_T = 1.0                  # same sampling point as lane_math.calculate_lane_width
BUS_LANE_HOLD_S = 30.0          # a camera color can flicker; a bus-only lane section lasts many kilometers

# OEM front camera lane info: color * 10 + type (-1: no lane)
LINE_COLOR_YELLOW = 2
LINE_COLOR_BLUE = 3             # bus-only lane boundary
LINE_TYPE_DASHED = (0, 5)       # 0: dashed, 5: DLM inner dashed
LINE_TYPE_BOUNDARY = (3, 8)     # 3: road edge, 8: barrier


def line_is_dashed(raw: int) -> bool:
  """Dashed line, whatever its color."""
  raw = int(raw)
  return raw >= 0 and raw % 10 in LINE_TYPE_DASHED


def line_is_lane1_boundary(raw: int) -> bool:
  """Yellow line that is not dashed, road edge or barrier: the leftmost line of lane 1.

  A dashed line is never one: lane 1's left line cannot be dashed (a bus-only lane's blue line is handled apart)."""
  raw = int(raw)
  if raw < 0 or line_is_dashed(raw):
    return False
  return raw // 10 == LINE_COLOR_YELLOW or raw % 10 in LINE_TYPE_BOUNDARY


def line_is_yellow(raw: int) -> bool:
  """Yellow line, whatever its type."""
  raw = int(raw)
  return raw >= 0 and raw // 10 == LINE_COLOR_YELLOW


def line_is_blue(raw: int) -> bool:
  """Blue line, whatever its type: the boundary of a bus-only lane."""
  raw = int(raw)
  return raw >= 0 and raw // 10 == LINE_COLOR_BLUE


class BusLaneMonitor:
  """The ego left line was blue within BUS_LANE_HOLD_S: lane 1 beside ego is a bus-only lane."""

  def __init__(self):
    self.hold = 0.0

  def update(self, left_lane_line: int) -> bool:
    self.hold = BUS_LANE_HOLD_S if line_is_blue(left_lane_line) else max(0.0, self.hold - DT_MDL)
    return self.active

  @property
  def active(self) -> bool:
    return self.hold > 0.0


def _sample_y(line) -> float:
  ys = getattr(line, "y", ())
  if len(ys) != len(ModelConstants.T_IDXS):
    return math.nan
  value = float(np.interp(SAMPLE_T, ModelConstants.T_IDXS, ys))
  return value if math.isfinite(value) else math.nan


class _Average:
  def __init__(self, seconds: float):
    self.values = deque(maxlen=max(1, int(round(seconds / DT_MDL))))

  def update(self, value: float) -> float:
    self.values.append(value if math.isfinite(value) else 0.0)
    return sum(self.values) / len(self.values)

  def seen(self, min_width: float) -> bool:
    """The lane was seen on LANE_SEEN_SHARE of the frames and is min_width wide on those (a frame without it is 0)."""
    widths = [value for value in self.values if value > 0.0]
    return len(widths) >= LANE_SEEN_SHARE * self.values.maxlen and sum(widths) >= min_width * len(widths)

  def reset(self):
    self.values.clear()


class LanePosition:
  def __init__(self):
    self._left_width = _Average(LANE_AVERAGE_S)        # lane 1 width while ego is in lane 2
    self._left_outer = _Average(LANE_AVERAGE_S)        # space between lane 1's left line and the left road edge
    self._ego_left_space = _Average(LANE_AVERAGE_S)    # space between ego left line and the left road edge
    self._right_width = _Average(LANE_AVERAGE_S)
    self._lane2_timer = 0.0
    self._lane1_line_timer = 0.0
    self.min_width = LANE_MIN_WIDTH_M

    self.left_lane_width = 0.0
    self.left_outer_space = 0.0
    self.ego_left_space = 0.0
    self.right_lane_width = 0.0

    self.left_lane_exists = False
    self.right_lane_exists = False
    self.in_lane1 = False
    self.oem_lane1 = False                             # LANE1_LINE_CONFIRM_S of an OEM lane 1 boundary
    self.in_lane2 = False
    self.lane2_confirmed = False

  def update(self, modeldata, left_lane_line: int, min_width: float = LANE_MIN_WIDTH_M) -> None:
    """min_width: the narrowest real lane. Auto overtake (highway) keeps LANE_MIN_WIDTH_M."""
    self.min_width = min_width
    lines = getattr(modeldata, "laneLines", ())
    probs = getattr(modeldata, "laneLineProbs", ())
    edges = getattr(modeldata, "roadEdges", ())
    if len(lines) < 4 or len(probs) < 4 or len(edges) < 2:
      self.reset()
      return

    y = [_sample_y(line) for line in lines]
    edge_left = _sample_y(edges[0])
    p = [float(probs[i]) for i in range(4)]  # capnp lists cannot be sliced

    # model y: left negative, right positive
    ego_left_ok = p[1] > LANE_LINE_MIN_PROB and math.isfinite(y[1])
    left_ok = ego_left_ok and p[0] > LANE_LINE_MIN_PROB and math.isfinite(y[0])
    right_ok = p[2] > LANE_LINE_MIN_PROB and p[3] > LANE_LINE_MIN_PROB and math.isfinite(y[2]) and math.isfinite(y[3])

    left_width = (y[1] - y[0]) if left_ok else 0.0
    right_width = (y[3] - y[2]) if right_ok else 0.0
    # A missing edge reads as an unlimited outer space, never as "no lane beyond lane 1".
    left_outer = (y[0] - edge_left) if (left_ok and math.isfinite(edge_left)) else math.inf
    ego_left_space = (y[1] - edge_left) if (ego_left_ok and math.isfinite(edge_left)) else math.inf

    self.left_lane_width = self._left_width.update(left_width)
    self.right_lane_width = self._right_width.update(right_width)
    self.left_outer_space = self._left_outer.update(left_outer) if math.isfinite(left_outer) else self._reset_outer()
    self.ego_left_space = (self._ego_left_space.update(ego_left_space) if math.isfinite(ego_left_space)
                           else self._reset_ego_left_space())

    self.left_lane_exists = self.left_lane_width >= min_width
    self.right_lane_exists = self.right_lane_width >= min_width

    self._lane1_line_timer = self._lane1_line_timer + DT_MDL if line_is_lane1_boundary(left_lane_line) else 0.0
    self.oem_lane1 = self._lane1_line_timer >= LANE1_LINE_CONFIRM_S - 1e-6
    vision_lane1 = self.ego_left_space < min_width
    self.in_lane1 = self.oem_lane1 or vision_lane1

    no_lane_beyond_lane1 = self.left_outer_space < min_width
    self.in_lane2 = self.left_lane_exists and no_lane_beyond_lane1 and not self.in_lane1

    self._lane2_timer = self._lane2_timer + DT_MDL if self.in_lane2 else 0.0
    self.lane2_confirmed = self._lane2_timer >= LANE2_CONFIRM_S

  @property
  def left_lane_seen(self) -> bool:
    """A real lane on the left although its outer line faded on some frames: left_lane_exists averages those as width 0
    and loses a 3.1 m lane on a single one. Weaker evidence, only for use with the shared estimate (LaneSides) sure
    that the lane exists."""
    return self._left_width.seen(self.min_width)

  @property
  def right_lane_seen(self) -> bool:
    return self._right_width.seen(self.min_width)

  def _reset_outer(self) -> float:
    self._left_outer.reset()
    return math.inf

  def _reset_ego_left_space(self) -> float:
    self._ego_left_space.reset()
    return math.inf

  def reset(self) -> None:
    for average in (self._left_width, self._left_outer, self._ego_left_space, self._right_width):
      average.reset()
    self._lane2_timer = self._lane1_line_timer = 0.0
    self.left_lane_width = self.right_lane_width = 0.0
    self.left_outer_space = self.ego_left_space = math.inf
    self.left_lane_exists = self.right_lane_exists = False
    self.in_lane1 = self.oem_lane1 = self.in_lane2 = self.lane2_confirmed = False
