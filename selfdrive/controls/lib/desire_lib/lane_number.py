"""Lane numbers for auto overtake: physical lane, bus-only lane and general (non-bus) lane.

Korean numbering: lane 1 is the leftmost lane. A general lane number counts only the lanes that are not a bus-only
lane, whatever the bus lane's operating hours: a lane marked as a bus-only lane is never a general lane.

Sources (vehicle CAN + camera), every one of them display/decision input only:
  * driving model (camera), through LanePosition: the ego lane, one neighbor lane per side and the road edges.
  * OEM front camera (carState.leftLaneLine / rightLaneLine, laneLineInfoValid): color and type of the two ego lines.
    On a Korean expressway the bus-only lane is lane 1 and its boundary with lane 2 is painted blue.
  * stock navigation 0x4B4 MAP_LANE_COUNT (carState.vehicleNaviMapLaneCount / Valid): the map's lane count.
    Whether that count includes the bus-only lane is NOT verified: the available drive logs hold no highway or bus-lane
    segment (see the PR). It therefore never numbers a lane; it is only a consistency check and a layout-change signal.
  * DesireHelper's lane change FSM state and LaneChangeCrossing: completed lane changes, for tracking.

What is confirmed, and how:
  physical 1   camera: OEM left boundary (yellow line, road edge, barrier) or the left road edge within one lane.
  physical 2   camera: exactly one real lane on the left (LanePosition.in_lane2).
  physical 3   only by tracking. Physical 2 was seen with a bus-only lane at physical 1 (blue ego-left line), then
               exactly one completed lane change to the right, and the camera now sees exactly one more real lane
               beyond the left neighbor lane (LANE_MIN_WIDTH_M <= left outer space < 2 * LANE_MIN_WIDTH_M) with a
               white ego-left line. That chain ends on any other lane change, a geometry mismatch, a blue ego-left
               line, a map lane count change or BUS_EVIDENCE_MAX_AGE_S.
  physical 4+  never numbered.

Bus-only lane:
  PRESENT  (position 1) physical 2 with a blue ego-left line (within BLUE_HOLD_S), or physical 1 with a blue
           ego-right line (ego is in the bus-only lane).
  ABSENT   physical 2 with a white ego-left line, or physical 1 with a white ego-right line, and no blue ego line
           within BLUE_HOLD_S.
  UNKNOWN  anything else. A general lane number is then unknown: nothing guesses it.

general lane = physical lane - 1 with the bus-only lane at physical 1, = physical lane without one.

Confidence: HIGH once the same estimate (physical, general, bus lane, map count) has held for CONFIRM_S with fresh OEM
line data and no count mismatch; LOW for an estimate that has not; NONE without a general lane number.
"""
from dataclasses import dataclass
from enum import IntEnum
import math

from cereal import log

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.lane_crossing import LaneChangeCrossing
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import (BUS_LANE_HOLD_S, LANE_MIN_WIDTH_M, LanePosition,
                                                                       line_is_blue)

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LINE_COLOR_WHITE = 1             # OEM color: 0 not detected, 1 white, 2 yellow, 3 blue
CONFIRM_S = 3.0                  # the same estimate this long: HIGH confidence
BLUE_HOLD_S = BUS_LANE_HOLD_S    # a camera color can flicker
TRACK_CONFIRM_S = 1.0            # physical 3: the camera must show it this long after the tracked lane change ...
TRACK_WINDOW_S = 5.0             # ... within this long after the lane change ended
TRACK_GRACE_S = 1.0              # physical 3: geometry dropouts tolerated this long once confirmed
ANCHOR_MAX_AGE_S = 1.0           # the estimate a lane change starts from may be this old
BUS_EVIDENCE_MAX_AGE_S = 300.0   # a tracked bus-only lane is at most this old (a bus-lane section can end)
MAP_LANE_COUNT_RANGE = (1, 14)


class BusLane(IntEnum):
  UNKNOWN = 0
  ABSENT = 1
  PRESENT = 2


class LaneConfidence(IntEnum):
  NONE = 0
  LOW = 1
  HIGH = 2


def line_is_white(raw: int) -> bool:
  raw = int(raw)
  return raw >= 0 and raw // 10 == LINE_COLOR_WHITE


@dataclass(frozen=True)
class LaneLayout:
  """The part of an estimate that describes the road rather than ego's place on it."""
  bus_lane: BusLane
  bus_lane_position: int     # physical lane number of the bus-only lane, 0 when none or unknown
  map_lane_count: int        # 0x4B4 MAP_LANE_COUNT, 0 when not valid

  def changed_to(self, other: "LaneLayout") -> bool:
    """A different known layout. An unknown bus lane or a lost map count is a loss of data, not a change."""
    if other.bus_lane != BusLane.UNKNOWN and (other.bus_lane, other.bus_lane_position) != (self.bus_lane,
                                                                                          self.bus_lane_position):
      return True
    return bool(self.map_lane_count and other.map_lane_count and self.map_lane_count != other.map_lane_count)


@dataclass
class _Track:
  """Physical 3 behind a bus-only lane at physical 1, reached by one lane change to the right."""
  ended_t: float
  bus_seen_t: float
  map_lane_count: int
  geometry_timer: float = 0.0
  mismatch_timer: float = 0.0
  confirmed: bool = False


@dataclass
class _Change:
  """A lane change the FSM is executing, and the estimate it started from."""
  direction: str
  physical_lane: int
  bus_lane: BusLane
  bus_lane_position: int
  bus_seen_t: float
  map_lane_count: int
  crossings: int = 0
  finished: bool = False


def _camera_lane(lane: LanePosition) -> int:
  """1 or 2: confirmed by the camera; 3: geometry of physical 3 (needs tracking); 4: physical 4 or more; 0: unknown."""
  if lane.in_lane1:
    return 1
  if lane.in_lane2:
    return 2
  if lane.left_lane_exists and math.isfinite(lane.left_outer_space):
    if LANE_MIN_WIDTH_M <= lane.left_outer_space < 2.0 * LANE_MIN_WIDTH_M:
      return 3
    if lane.left_outer_space >= 2.0 * LANE_MIN_WIDTH_M:
      return 4
  return 0


class LaneNumber:
  def __init__(self):
    self._crossing = LaneChangeCrossing()
    self.reset()

  def reset(self):
    self._t = 0.0
    self._left_blue_hold = 0.0
    self._right_blue_hold = 0.0
    self._bus_seen_t = -math.inf      # last frame with physical 2 and a blue ego-left line
    self._stable_timer = 0.0
    self._last_key = None
    self._last_valid = None           # (t, physical, bus lane, position, bus_seen_t, map count)
    self._track: _Track | None = None
    self._change: _Change | None = None
    self._crossing.reset()

    self.camera_lane = 0
    self.physical_lane = 0            # 0: unknown
    self.physical_lane_source = ""    # "camera" or "tracked"
    self.physical_lane_min = 0        # lower bound when the number itself is unknown (4: four or more)
    self.map_lane_count = 0           # 0x4B4 MAP_LANE_COUNT, 0 when not valid (bus-lane inclusion unverified)
    self.bus_lane = BusLane.UNKNOWN
    self.bus_lane_position = 0
    self.in_bus_lane = False
    self.general_lane = 0             # 0: unknown
    self.general_lane_min = 0
    self.general_lane_count = 0       # 0: unknown
    self.mismatch = ""
    self.confidence = LaneConfidence.NONE
    self.crossings = 0                # lane-line crossings confirmed during FSM lane changes since the reset

  # ───────────────────────── outputs ─────────────────────────
  @property
  def layout(self) -> LaneLayout:
    return LaneLayout(self.bus_lane, self.bus_lane_position, self.map_lane_count)

  @property
  def summary(self) -> str:
    bus = {BusLane.UNKNOWN: "?", BusLane.ABSENT: "no", BusLane.PRESENT: f"L{self.bus_lane_position}"}[self.bus_lane]
    parts = [f"P{self.physical_lane or '?'}{self.physical_lane_source[:1]}", f"G{self.general_lane or '?'}",
             f"bus:{bus}", f"map:{self.map_lane_count or '?'}", self.confidence.name, self.mismatch]
    return " ".join(part for part in parts if part)

  def start_block_reason(self) -> str:
    """'' only in general lane 2 with HIGH confidence: the one lane an automatic overtake may start from."""
    if self.in_bus_lane:
      return "in bus lane"
    if self.general_lane_min >= 3:
      return "general lane 3+"
    if self.bus_lane == BusLane.UNKNOWN:
      return "bus lane layout unknown"
    if self.general_lane == 0:
      return "lane number unknown"
    if self.mismatch:
      return self.mismatch
    if self.general_lane == 1:
      return "general lane 1"
    if self.general_lane >= 3:
      return "general lane 3+"
    if self.general_lane_count == 1:
      return "one general lane"
    if self.confidence != LaneConfidence.HIGH:
      return "lane number not confirmed"
    return ""

  def in_lane(self, general_lane: int, physical_lane: int, layout: LaneLayout) -> str:
    """'' when the estimate puts ego in this general and physical lane of this layout, otherwise why not."""
    if layout.changed_to(self.layout):
      return "lane layout changed"
    if self.bus_lane == BusLane.UNKNOWN:
      return "bus lane layout unknown"
    if self.mismatch:
      return self.mismatch
    if self.general_lane != general_lane or self.physical_lane != physical_lane:
      return f"not general lane {general_lane}"
    return ""

  # ───────────────────────── update ─────────────────────────
  def update(self, lane: LanePosition, modeldata, carstate, fsm_state, fsm_direction) -> None:
    """lane: the LanePosition already updated with this frame."""
    self._t += DT_MDL
    left_line = int(getattr(carstate, "leftLaneLine", -1))
    right_line = int(getattr(carstate, "rightLaneLine", -1))
    info_valid = bool(getattr(carstate, "laneLineInfoValid", False))
    # A blue line counts even from stale data: it can only restrict.
    self._left_blue_hold = BLUE_HOLD_S if line_is_blue(left_line) else max(0.0, self._left_blue_hold - DT_MDL)
    self._right_blue_hold = BLUE_HOLD_S if line_is_blue(right_line) else max(0.0, self._right_blue_hold - DT_MDL)
    white_left = info_valid and line_is_white(left_line)
    white_right = info_valid and line_is_white(right_line)
    no_blue = self._left_blue_hold <= 0.0 and self._right_blue_hold <= 0.0

    count = int(getattr(carstate, "vehicleNaviMapLaneCount", 0))
    map_valid = (bool(getattr(carstate, "vehicleNaviMapLaneCountValid", False))
                 and MAP_LANE_COUNT_RANGE[0] <= count <= MAP_LANE_COUNT_RANGE[1])
    self.map_lane_count = count if map_valid else 0

    camera = self.camera_lane = _camera_lane(lane)
    physical, source, bus, position, in_bus = 0, "", BusLane.UNKNOWN, 0, False
    if camera == 1:
      physical, source = 1, "camera"
      if self._right_blue_hold > 0.0 and self._left_blue_hold <= 0.0:
        bus, position, in_bus = BusLane.PRESENT, 1, True
      elif white_right and no_blue:
        bus = BusLane.ABSENT
    elif camera == 2:
      physical, source = 2, "camera"
      if self._left_blue_hold > 0.0 and self._right_blue_hold <= 0.0:
        bus, position = BusLane.PRESENT, 1
        if line_is_blue(left_line):
          self._bus_seen_t = self._t
      elif white_left and no_blue:
        bus = BusLane.ABSENT

    self._follow_lane_change(modeldata, fsm_state, fsm_direction)
    if self._update_track(camera, left_line, white_left) and physical == 0:
      physical, source, bus, position = 3, "tracked", BusLane.PRESENT, 1

    self.physical_lane, self.physical_lane_source = physical, source
    self.physical_lane_min = physical or (camera if camera >= 3 else 0)
    self.bus_lane, self.bus_lane_position, self.in_bus_lane = bus, position, in_bus

    general = 0
    if bus == BusLane.ABSENT:
      general = physical
    elif bus == BusLane.PRESENT and physical > position:
      general = physical - 1
    self.general_lane = general
    # Without the bus lane known, physical 4+ is still general 3+ (at most one bus-only lane).
    self.general_lane_min = general or (self.physical_lane_min - 1 if self.physical_lane_min >= 4 else 0)
    self.general_lane_count = self.map_lane_count if bus == BusLane.ABSENT else 0

    self.mismatch = ""
    if self.map_lane_count and physical:
      if physical > self.map_lane_count:
        self.mismatch = "lane count mismatch"
      elif bus == BusLane.ABSENT and physical == self.map_lane_count and lane.right_lane_exists:
        self.mismatch = "lane count mismatch"

    key = (physical, general, bus, position, self.map_lane_count)
    self._stable_timer = self._stable_timer + DT_MDL if key == self._last_key else 0.0
    self._last_key = key
    if general == 0:
      self.confidence = LaneConfidence.NONE
    elif self._stable_timer >= CONFIRM_S and info_valid and not self.mismatch:
      self.confidence = LaneConfidence.HIGH
    else:
      self.confidence = LaneConfidence.LOW

    if physical and bus != BusLane.UNKNOWN:
      self._last_valid = (self._t, physical, bus, position, self._bus_seen_t, self.map_lane_count)

  # ───────────────────────── tracking ─────────────────────────
  def _follow_lane_change(self, modeldata, fsm_state, fsm_direction) -> None:
    executing = fsm_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    direction = {LaneChangeDirection.left: "left", LaneChangeDirection.right: "right"}.get(fsm_direction)
    if executing and direction is not None:
      change = self._change
      if change is None or change.direction != direction:
        if change is not None:
          self._track = None  # the direction changed in the middle: nothing is known about where ego went
        self._change = change = self._begin_change(direction)
      if self._crossing.update(modeldata, direction):
        change.crossings += 1
        self.crossings += 1
        self._crossing.begin(direction)  # a second crossing in the same change is counted, not missed
      change.finished = change.finished or fsm_state == LaneChangeState.laneChangeFinishing
      return
    if self._change is not None:
      self._end_change(self._change)
      self._change = None

  def _begin_change(self, direction: str) -> _Change:
    self._crossing.begin(direction)
    last = self._last_valid
    if last is not None and self._t - last[0] <= ANCHOR_MAX_AGE_S:
      _, physical, bus, position, bus_seen_t, map_count = last
      return _Change(direction, physical, bus, position, bus_seen_t, map_count)
    return _Change(direction, 0, BusLane.UNKNOWN, 0, -math.inf, 0)

  def _end_change(self, change: _Change) -> None:
    moved = change.finished or change.crossings > 0
    if not moved:
      return  # aborted before the line: ego is still where it was
    self._track = None
    if (change.direction == "right" and change.finished and change.crossings <= 1 and change.physical_lane == 2
        and change.bus_lane == BusLane.PRESENT and change.bus_lane_position == 1):
      self._track = _Track(ended_t=self._t, bus_seen_t=change.bus_seen_t, map_lane_count=change.map_lane_count)

  def _update_track(self, camera: int, left_line: int, white_left: bool) -> bool:
    """True while tracking confirms physical 3 behind a bus-only lane."""
    track = self._track
    if track is None or self._change is not None:
      return False
    if (self._t - track.bus_seen_t > BUS_EVIDENCE_MAX_AGE_S
        or (track.map_lane_count and self.map_lane_count and self.map_lane_count != track.map_lane_count)):
      self._track = None
      return False
    if camera == 3 and white_left:
      track.geometry_timer += DT_MDL
      track.mismatch_timer = 0.0
    else:
      track.geometry_timer = 0.0
      track.mismatch_timer += DT_MDL
    if not track.confirmed:
      if track.geometry_timer >= TRACK_CONFIRM_S:
        track.confirmed = True
      elif self._t - track.ended_t > TRACK_WINDOW_S:
        self._track = None
        return False
    elif line_is_blue(left_line) or track.mismatch_timer > TRACK_GRACE_S:
      # A blue ego-left line puts ego next to the bus-only lane: not physical 3.
      self._track = None
      return False
    return track.confirmed and camera not in (1, 2)
