"""Lane numbers for auto overtake: physical lane, bus-only lane and general (non-bus) lane.

Korean numbering: lane 1 is the leftmost lane. A general lane number counts the lanes general traffic may drive in.

Bus-only lane and its operating hours (bus_lane_schedule.BusLaneSchedule, BusLaneSchedule param):
  * SHADOW (default): a bus-only lane is never a general lane, as before. The number the schedule would give is
    computed and logged only (scheduled_general_lane).
  * APPLY: while the lane operates (ACTIVE) it is not a general lane; once it is confirmed closed (INACTIVE: verified
    Gyeongbu section, cross-checked clock, holiday data) it is one; with the operation UNKNOWN the general lane
    number is unknown. A lane opened by the schedule is only counted: the blue-line hold still keeps every automatic
    lane change out of it (lane_position.BusLaneMonitor), and the time alone never lifts a lane restriction.
  * A general number that changes while ego stays in the same physical lane of the same layout (the schedule turned
    over) is held off for RENUMBER_HOLD_S: a renumbering alone never starts an automatic lane change.

Sources (vehicle CAN + camera), every one of them display/decision input only:
  * driving model (camera), through LanePosition: the ego lane, one neighbor lane per side and the road edges.
  * LaneSides: the probability of each number of lanes left and right of ego, from the same camera data, the OEM
    lines and the map count. ATC's LaneContext runs it; the automatic overtake's own LaneNumber reads the same one.
  * OEM front camera (carState.leftLaneLine / rightLaneLine, laneLineInfoValid): color and type of the two ego lines.
    On a Korean expressway the bus-only lane is lane 1 and its boundary with lane 2 is painted blue.
  * stock navigation 0x4B4 MAP_LANE_COUNT (carState.vehicleNaviMapLaneCount / Valid): the map's lane count.
    Whether that count includes the bus-only lane is NOT verified: the available drive logs hold no highway or bus-lane
    segment (see the PR). It therefore never numbers a lane by itself; it is a consistency check, a layout-change
    signal and one input of LaneSides.
  * DesireHelper's lane change FSM state and LaneChangeCrossing: completed lane changes, for tracking.

What is confirmed, and how:
  physical 1   camera: OEM left boundary (yellow non-dashed line, road edge, barrier, held 1 s) or the left road
               edge within one lane.
  physical 2   camera: exactly one real lane on the left (LanePosition.in_lane2).
  physical 3   only by tracking. Physical 2 was seen with a bus-only lane at physical 1 (blue ego-left line), then
               exactly one completed lane change to the right, and the camera now sees exactly one more real lane
               beyond the left neighbor lane (LANE_MIN_WIDTH_M <= left outer space < 2 * LANE_MIN_WIDTH_M) with a
               white ego-left line. That chain ends on any other lane change, a geometry mismatch, a blue ego-left
               line, a map lane count change or BUS_EVIDENCE_MAX_AGE_S.
  physical 4+  never numbered by the camera rules.
  With LaneSides a camera 1 or 2 stands while the estimate finds it likely (LANE_AGREES). Otherwise the estimate
  numbers ego from LANE_CONFIDENCE on (source "estimated"), except on a one-lane road of the map; below it
  physical_lane_min can still say "3 or more".

Bus-only lane:
  PRESENT  (position 1) physical 2 with a blue ego-left line (within BLUE_HOLD_S), or physical 1 with a blue
           ego-right line (ego is in the bus-only lane).
  ABSENT   physical 2 with a white ego-left line, or physical 1 with a white ego-right line, and no blue ego line
           within BLUE_HOLD_S. A white line read as yellow for less than YELLOW_FLICKER_S stays white. In physical 1
           the camera can read the dashed white line on the right as yellow for much longer (up to 35 s in the logs,
           16 % of the highway time): there ABSENT stands for LANE1_NO_BUS_HOLD_S after the last white reading of the
           line between lanes 1 and 2, from either side of it, until a blue line is seen.
  UNKNOWN  anything else. A general lane number is then unknown: nothing guesses it.

general lane = physical lane - 1 with an excluded bus-only lane at physical 1, = physical lane without one or with
an included one.

ATC lane change gate (LaneContext.atc_lane_gate, "atc left/right" and the lane changes of "turn left/right", either
navigation): whether a lane exists on the side an ATC lane change would go to (LaneSides.exists). For a turn only its
lane change is held, never its turn signal.
  hold    a one-lane road (map), or neither a lane nor its absence is certain enough
  block   no lane on that side: a road edge, a shoulder, a gore area or oncoming lanes
  ""      the existing safety conditions (lines, BSD, lane width, steering, lamp) decide as before
Fork guidance ("fork left/right") is judged too, but only recorded (AtcForkLaneRecord), also with AtcLaneCountGate 1.
The gate evaluates the current estimate on each update. The CONFIRM_S confidence check is used by auto overtake.
An estimate that turns uncertain for a moment keeps the judgment made just before it for up to
ATC_GATE_DROPOUT_HOLD_S (AtcGateDropoutHold), for the same guidance item and side.

Confidence: HIGH once the same estimate (physical, general, bus lane, map count) has held for CONFIRM_S with fresh OEM
line data and no count mismatch; LOW for an estimate that has not; NONE without a general lane number.
"""
from dataclasses import dataclass
from enum import IntEnum
import math

from openpilot.cereal import log

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import OPERATION_TEXT, BusOperation
from openpilot.selfdrive.controls.lib.desire_lib.atc_request import NO_ITEM, AtcItem, same_item
from openpilot.selfdrive.controls.lib.desire_lib.lane_crossing import LaneChangeCrossing
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import (BUS_LANE_HOLD_S, GENERAL_ROAD_LANE_MIN_WIDTH_M,
                                                                       LANE1_LINE_CONFIRM_S, LANE_MIN_WIDTH_M,
                                                                       LanePosition, line_is_blue, line_is_yellow)
from openpilot.selfdrive.controls.lib.desire_lib.lane_sides import LEFT, RIGHT, LaneSides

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
RENUMBER_HOLD_S = 10.0           # a general number changed by the schedule alone: no start for this long
YELLOW_FLICKER_S = LANE1_LINE_CONFIRM_S  # a white line read as yellow for less than this is still the white line
LANE1_NO_BUS_HOLD_S = 60.0       # in lane 1: "no bus-only lane" stands this long after the last white reading
ATC_GATE_DROPOUT_HOLD_S = 1.0    # ATC lane gate: an estimate dropout keeps the previous judgment this long
ATC_GATE_UNKNOWN_REASON = "lane beside ego unknown"
ATC_GATE_DROPOUT_REASONS = (ATC_GATE_UNKNOWN_REASON,)
ATC_FORK_RECORD_S = 1.0          # fork guidance: at most one record of the judgment in this time


class BusLane(IntEnum):
  UNKNOWN = 0
  ABSENT = 1
  PRESENT = 2


class LaneConfidence(IntEnum):
  NONE = 0
  LOW = 1
  HIGH = 2


def general_lane_for(physical: int, bus: BusLane, position: int, operation: BusOperation) -> int:
  """The general lane number of a physical lane, 0 when unknown. operation: of the bus-only lane, as numbered."""
  if physical <= 0 or bus == BusLane.UNKNOWN:
    return 0
  if bus == BusLane.ABSENT:
    return physical
  if operation == BusOperation.INACTIVE:
    return physical
  if operation == BusOperation.ACTIVE:
    return physical - 1 if physical > position else 0
  return 0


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


def map_lane_count(carstate) -> int:
  """0x4B4 MAP_LANE_COUNT, 0 when not valid."""
  count = int(getattr(carstate, "vehicleNaviMapLaneCount", 0))
  valid = bool(getattr(carstate, "vehicleNaviMapLaneCountValid", False))
  return count if valid and MAP_LANE_COUNT_RANGE[0] <= count <= MAP_LANE_COUNT_RANGE[1] else 0


def _camera_lane(lane: LanePosition) -> int:
  """1 or 2: confirmed by the camera; 3: geometry of physical 3 (needs tracking); 4: physical 4 or more; 0: unknown."""
  if lane.in_lane1:
    return 1
  if lane.in_lane2:
    return 2
  width = getattr(lane, "min_width", LANE_MIN_WIDTH_M)
  if lane.left_lane_exists and math.isfinite(lane.left_outer_space):
    if width <= lane.left_outer_space < 2.0 * width:
      return 3
    if lane.left_outer_space >= 2.0 * width:
      return 4
  return 0


class LaneNumber:
  def __init__(self) -> None:
    self._crossing = LaneChangeCrossing()
    self.reset()

  def reset(self) -> None:
    self._t = 0.0
    self._left_blue_hold = 0.0
    self._right_blue_hold = 0.0
    self._left_white_age = math.inf   # time since the ego line was last read white
    self._right_white_age = math.inf
    self._no_bus_age = math.inf       # time since physical 1 or 2 showed no bus-only lane; a blue line ends it
    self._info_gap = 0.0              # time without valid OEM line data
    self._bus_seen_t = -math.inf      # last frame with physical 2 and a blue ego-left line
    self._stable_timer = 0.0
    self._last_key: tuple[int, int, BusLane, int, int] | None = None
    self._last_valid: tuple[float, int, BusLane, int, float, int] | None = None           # (t, physical, bus lane, position, bus_seen_t, map count)
    self._track: _Track | None = None
    self._change: _Change | None = None
    self._crossing.reset()

    self.camera_lane = 0
    self.physical_lane = 0            # 0: unknown
    self._last_numbered: tuple[int, BusLane, int, int] | None = None        # (physical, bus lane, position, general) of the last numbered frame
    self.physical_lane_source = ""    # "camera", "estimated" (LaneSides) or "tracked"
    self.physical_lane_min = 0        # lower bound when the number itself is unknown (4: four or more)
    self.map_lane_count = 0           # 0x4B4 MAP_LANE_COUNT, 0 when not valid (bus-lane inclusion unverified)
    self.bus_lane = BusLane.UNKNOWN
    self.bus_lane_position = 0
    self.in_bus_lane = False
    self.bus_operation = BusOperation.UNKNOWN        # from the schedule
    self.numbering_operation = BusOperation.ACTIVE   # what general_lane counts with (ACTIVE: excluded)
    self.schedule_applied = False
    self.scheduled_general_lane = 0   # the number the schedule gives (logged in SHADOW)
    self.renumber_hold = 0.0
    self.general_lane = 0             # 0: unknown
    self.general_lane_min = 0
    self.general_lane_count = 0       # 0: unknown
    self.mismatch = ""
    self.confidence = LaneConfidence.NONE
    self.crossings = 0                # lane-line crossings confirmed during FSM lane changes since the reset
    self.right_lane_seen = False      # camera: a real lane right of ego (LanePosition)

  # ───────────────────────── outputs ─────────────────────────
  @property
  def layout(self) -> LaneLayout:
    return LaneLayout(self.bus_lane, self.bus_lane_position, self.map_lane_count)

  @property
  def summary(self) -> str:
    bus = {BusLane.UNKNOWN: "?", BusLane.ABSENT: "no", BusLane.PRESENT: f"L{self.bus_lane_position}"}[self.bus_lane]
    physical = self.physical_lane or (f"{self.physical_lane_min}+" if self.physical_lane_min else "?")
    parts = [f"P{physical}{self.physical_lane_source[:1]}", f"G{self.general_lane or '?'}",
             f"bus:{bus}", f"op:{OPERATION_TEXT[self.bus_operation]}", f"map:{self.map_lane_count or '?'}",
             self.confidence.name, self.mismatch]
    if not self.schedule_applied and self.scheduled_general_lane != self.general_lane:
      parts.append(f"sched:G{self.scheduled_general_lane or '?'}")
    if self.renumber_hold > 0.0:
      parts.append("renumbered")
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
      return "bus lane operation unknown" if self.bus_lane == BusLane.PRESENT and self.physical_lane else \
        "lane number unknown"
    if self.mismatch:
      return self.mismatch
    if self.renumber_hold > 0.0:
      return "lane renumbered"
    if self.general_lane == 1:
      return "general lane 1"
    if self.general_lane >= 3:
      return "general lane 3+"
    if self.general_lane_count == 1:
      return "one general lane"
    if self.confidence != LaneConfidence.HIGH:
      return "lane number not confirmed"
    return ""

  def in_lane(self, general_lane: int, physical_lane: int, layout: LaneLayout, operation: BusOperation) -> str:
    """'' when the estimate puts ego in this general and physical lane of this layout, otherwise why not.

    operation: how the bus-only lane was numbered when general_lane was recorded. The current estimate is numbered
    the same way, so a schedule that turns over in the meantime does not move the recorded lane."""
    if layout.changed_to(self.layout):
      return "lane layout changed"
    if self.bus_lane == BusLane.UNKNOWN:
      return "bus lane layout unknown"
    if self.mismatch:
      return self.mismatch
    general = general_lane_for(self.physical_lane, self.bus_lane, self.bus_lane_position, operation)
    if general != general_lane or self.physical_lane != physical_lane:
      return f"not general lane {general_lane}"
    return ""

  # ───────────────────────── update ─────────────────────────
  def update(self, lane: LanePosition, modeldata, carstate, fsm_state, fsm_direction, *,
             bus_operation: BusOperation = BusOperation.UNKNOWN, apply_schedule: bool = False,
             sides: LaneSides | None = None) -> None:
    """lane: the LanePosition already updated with this frame. bus_operation: BusLaneSchedule's answer.
    apply_schedule: number with it (APPLY); otherwise a bus-only lane is always excluded (SHADOW).
    sides: LaneSides already updated with this frame; None keeps the camera rules alone."""
    self._t += DT_MDL
    self.bus_operation = bus_operation
    self.schedule_applied = apply_schedule
    self.numbering_operation = bus_operation if apply_schedule else BusOperation.ACTIVE
    left_line = int(getattr(carstate, "leftLaneLine", -1))
    right_line = int(getattr(carstate, "rightLaneLine", -1))
    info_valid = bool(getattr(carstate, "laneLineInfoValid", False))
    # A blue line counts even from stale data: it can only restrict.
    self._left_blue_hold = BLUE_HOLD_S if line_is_blue(left_line) else max(0.0, self._left_blue_hold - DT_MDL)
    self._right_blue_hold = BLUE_HOLD_S if line_is_blue(right_line) else max(0.0, self._right_blue_hold - DT_MDL)
    # Followed on every frame, valid or not, so a white line seen before a gap never covers a yellow one after it.
    white_left = self._white(left_line, "left", info_valid)
    white_right = self._white(right_line, "right", info_valid)
    no_blue = self._left_blue_hold <= 0.0 and self._right_blue_hold <= 0.0

    self.map_lane_count = map_lane_count(carstate)

    camera = self.camera_lane = _camera_lane(lane)
    self.right_lane_seen = lane.right_lane_exists
    # The estimate numbers ego where the camera rules do not, and overrides them where it contradicts them. On a
    # one-lane road of the map (a ramp) its number would only repeat the map, also where the ramp has already merged.
    numbered = camera if camera in (1, 2) else 0
    if sides is not None and not (numbered and sides.agrees(numbered)):
      numbered = sides.lane if self.map_lane_count != 1 else 0
    by_camera = numbered == camera and camera in (1, 2)
    physical, source = numbered, ("" if not numbered else "camera" if by_camera else "estimated")
    bus, position, in_bus = BusLane.UNKNOWN, 0, False
    no_bus = no_blue and (white_right if numbered == 1 else white_left)
    self._info_gap = 0.0 if info_valid else self._info_gap + DT_MDL
    if not no_blue or self._info_gap > YELLOW_FLICKER_S:
      self._no_bus_age = math.inf
    else:
      self._no_bus_age = 0.0 if no_bus and numbered in (1, 2) else self._no_bus_age + DT_MDL
    if numbered == 1:
      if self._right_blue_hold > 0.0 and self._left_blue_hold <= 0.0:
        bus, position, in_bus = BusLane.PRESENT, 1, True
      elif no_bus or info_valid and self._no_bus_age <= LANE1_NO_BUS_HOLD_S:
        bus = BusLane.ABSENT
    elif numbered == 2:
      if self._left_blue_hold > 0.0 and self._right_blue_hold <= 0.0:
        bus, position = BusLane.PRESENT, 1
        if line_is_blue(left_line):
          self._bus_seen_t = self._t
      elif no_bus:
        bus = BusLane.ABSENT

    self._follow_lane_change(modeldata, fsm_state, fsm_direction)
    if self._update_track(camera, left_line, white_left) and physical in (0, 3):
      physical, source, bus, position = 3, "tracked", BusLane.PRESENT, 1

    self.physical_lane, self.physical_lane_source = physical, source
    beyond = sides.lane_min if sides is not None else camera
    self.physical_lane_min = physical or (beyond if beyond >= 3 else 0)
    self.bus_lane, self.bus_lane_position, self.in_bus_lane = bus, position, in_bus

    general = general_lane_for(physical, bus, position, self.numbering_operation)
    self.scheduled_general_lane = general_lane_for(physical, bus, position, bus_operation)
    self.renumber_hold = max(0.0, self.renumber_hold - DT_MDL)
    if general:
      # The same physical lane of the same layout under another number (also across an unknown gap): renumbered.
      last = self._last_numbered
      if last is not None and last[:3] == (physical, bus, position) and last[3] != general:
        self.renumber_hold = RENUMBER_HOLD_S
      self._last_numbered = (physical, bus, position, general)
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

  def _white(self, raw: int, side: str, info_valid: bool) -> bool:
    """A white ego line in valid OEM data. The OEM camera reads a white line as yellow for a few frames at a time
    (dashed or not): a yellow reading within YELLOW_FLICKER_S of the last valid white one is still that white line.
    A blue line never is (its BLUE_HOLD_S restricts on its own), and a yellow line that stays is not white."""
    name = f"_{side}_white_age"
    if info_valid and line_is_white(raw):
      setattr(self, name, 0.0)
      return True
    age = getattr(self, name) + DT_MDL
    setattr(self, name, age)
    return info_valid and line_is_yellow(raw) and age <= YELLOW_FLICKER_S + 1e-6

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


def on_highway(carstate) -> bool:
  """Highway / IC / JC link of the stock navigation (0x4A3 navLinkClass 1..3), fresh."""
  return int(getattr(carstate, "navLinkClass", 0)) in (1, 2, 3) and bool(getattr(carstate, "navDataValid", False))


def lane_min_width(carstate) -> float:
  """The narrowest real lane for ATC's lane judgment: a highway keeps the highway width, every other road (or no link
  data) uses the general road width."""
  return LANE_MIN_WIDTH_M if on_highway(carstate) else GENERAL_ROAD_LANE_MIN_WIDTH_M


class AtcGateDropoutHold:
  """Keeps the ATC lane gate judgment through a short dropout of the lane estimate.

  The estimate can turn uncertain for a few frames at a time (a dip of the model lines, a change of the map count).
  Each dropout turns the gate to hold; an open gate turning to hold uses one of the guidance item's retries
  (DesireHelper ATC_LANE_GATE_MAX_DROPS), so a flicker can use them all in a few seconds. For up to
  ATC_GATE_DROPOUT_HOLD_S the judgment made with an estimate just before stands, for the same side. The caller resets
  it for a new guidance item and whenever the gate is not judged. A longer dropout holds as before.
  """
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.side = 0
    self.last: tuple[str, str] | None = None   # the last judgment made with an estimate
    self.dropout_timer = 0.0

  @property
  def holding(self) -> bool:
    return self.last is not None and 0.0 < self.dropout_timer <= ATC_GATE_DROPOUT_HOLD_S + 1e-6

  def update(self, side: int, gate: tuple[str, str]) -> tuple[str, str]:
    """gate: atc_lane_gate(side) this frame. Returns the judgment to use."""
    if side != self.side:
      self.reset()
      self.side = side
    if gate[0] == "hold" and gate[1] in ATC_GATE_DROPOUT_REASONS:
      self.dropout_timer += DT_MDL
      return self.last if self.holding and self.last is not None else gate
    self.dropout_timer = 0.0
    self.last = gate
    return gate


class AtcForkLaneRecord:
  """The gate's judgment during fork guidance ("fork left/right": exits and splits). Record only, never a decision.

  AtcLaneCountGate does not reach forks in either mode: the lane of an exit opens just before the fork and the estimate
  sees it late (more than 3 s in one logged exit). The records tell how it does there. The first judgment of a guidance
  item and every change of it are recorded, at most one per ATC_FORK_RECORD_S. A record waits in event until
  DesireHelper logs it.
  """
  def __init__(self) -> None:
    self.gate: tuple[str, str] | None = None   # this frame's judgment, None while no fork is judged
    self.event = ""
    self._item = NO_ITEM
    self._recorded: tuple[int, tuple[str, str]] | None = None
    self._timer = 0.0

  def update(self, judged: bool, atc_type: str, item: AtcItem, side: int, context: "LaneContext") -> None:
    self._timer = max(0.0, self._timer - DT_MDL)
    self.gate = context.atc_lane_gate(side) if judged else None
    if self.gate is None:
      return
    if not same_item(self._item, item):
      self._item, self._recorded, self._timer = item, None, 0.0
    if (side, self.gate) != self._recorded and self._timer <= 0.0:
      self._recorded, self._timer = (side, self.gate), ATC_FORK_RECORD_S
      self.event = f"ATC lane gate [record only] {atc_type}: {gate_text(self.gate)} | {context.summary}"

  def take(self) -> str:
    event, self.event = self.event, ""
    return event


def gate_text(gate: tuple[str, str]) -> str:
  return f"{gate[0]}: {gate[1]}" if gate[0] else "evaluate"


class LaneContext:
  """The lanes around ego for ATC to refer to: updated on every frame on every road.

  sides  LaneSides: whether a lane exists on each side. The ATC lane gate judges with it.
  lanes  LaneNumber: physical lane, bus-only lane and its operation, numbered with the estimate of sides.
  The general-lane-2 rule of the automatic overtake is not applied to ATC. The overtake keeps its own LaneNumber (its
  LanePosition uses 3.0 m on every road, the one here lane_min_width(): 2.5 m off the highway) and reads sides."""
  def __init__(self) -> None:
    self.lane = LanePosition()
    self.lanes = LaneNumber()
    self.sides = LaneSides()

  def update(self, modeldata, carstate, fsm_state, fsm_direction, *, bus_operation: BusOperation,
             apply_schedule: bool) -> None:
    self.lane.update(modeldata, carstate.leftLaneLine, lane_min_width(carstate))
    self.sides.update(modeldata, carstate, map_lane_count(carstate), on_highway(carstate))
    crossings = self.lanes.crossings
    self.lanes.update(self.lane, modeldata, carstate, fsm_state, fsm_direction, bus_operation=bus_operation,
                      apply_schedule=apply_schedule, sides=self.sides)
    if self.lanes.crossings > crossings:
      self.sides.crossed("left" if fsm_direction == LaneChangeDirection.left else "right")

  def reset(self) -> None:
    self.lane.reset()
    self.lanes.reset()
    self.sides.reset()

  def atc_lane_gate(self, side: int) -> tuple[str, str]:
    """("hold" | "block" | "", reason) for an ATC lane change toward side (1 left, 2 right)."""
    name = "left" if side == 1 else "right"
    exists = self.sides.exists(LEFT if side == 1 else RIGHT)
    if self.lanes.map_lane_count == 1:
      return "hold", "one-lane road (map)" + (", merging space on the right" if self.lanes.right_lane_seen else "")
    if exists is None:
      return "hold", ATC_GATE_UNKNOWN_REASON
    if not exists:
      return "block", f"no lane on the {name}"
    return "", ""

  @property
  def physical_lane(self) -> int:
    return self.lanes.physical_lane

  @property
  def bus_operation(self) -> BusOperation:
    return self.lanes.bus_operation

  @property
  def summary(self) -> str:
    return f"{self.lanes.summary} {self.sides.summary}"
