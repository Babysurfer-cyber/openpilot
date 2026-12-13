"""Stock-navigation ADASIS turn hints for the EV6 legacy 8-byte protocol.

Reads 0x4B4 POSITION (liveness), 0x4B9 SEGMENT (route state, path index) and
0x4BF STUB (branches). Only stubs of an active selected destination route
(route state 1, STUB_ROAD_ATTR bit 3) become city-turn hints for the existing
ATC input (Carrot xTurnInfo 1 left / 2 right). On motorway, IC and JC links a
junction's route frame (sub-path 0) and the frames of the branches the route
does not take (sub-path flags set, type 0x49) give a highway exit/fork hint
(Carrot xTurnInfo 3 fork left / 4 fork right); a junction where the route keeps
the main carriageway gives none. The unguided most-probable path (MPP, route
state 0) and the raw lane fields are published as read-only diagnostics.
Nothing here is a steering, blinker or lane-change command.

Offsets are dead-reckoned from the odometer at receipt (a stub is sent once,
near the ~2 km horizon edge). Recorded EV6 drives (log analysis, not a vehicle
test) show a positive angle is to the right, and a junction pair announced
~2 km ahead lands within ~20 m of the LinkClass change at the real exit.
"""
from dataclasses import dataclass
import math

SEGMENT, STUB, POSITION = 0x4B9, 0x4BF, 0x4B4
PADDING = b"\xff" * 8

ROUTE_MPP, ROUTE_SELECTED, ROUTE_RESET, ROUTE_INVALID, ROUTE_UNKNOWN = 0, 1, 2, 3, 4
INVALID_PATHS = (0, 63)
INVALID_OFFSET = 8191
STUB_BRANCH_TYPE = 0xA9
STUB_ROUTE_ATTR_BIT = 0x08

RECEIPT_MAX_AGE_NS = 2_000_000_000  # accepted receipts of this parser update
POSITION_TIMEOUT_NS = 1_000_000_000
ROUTE_TIMEOUT_NS = 600_000_000_000  # sparse SEGMENT frames; no route update for 10 min ends the route
PUBLISH_DELAY_NS = 1_000_000_000  # neighboring stubs of a compound junction arrive ~0.5 s apart
PASSED_HOLD_M = 35.0  # a published turn continues through the junction, never re-armed
PASSED_HOLD_NS = 8_000_000_000
MAX_OFFSET_M = 2000.0
MIN_TURN_ANGLE, MAX_TURN_ANGLE = 45.0, 135.0  # clear city turns; not bends, forks or U-turns
SAME_POINT_M = 15.0
COMPOUND_M = 60.0
COMPOUND_ANGLE = 135.0
MAX_POINTS = 32
CITY_LINK_CLASSES = (0, 5)  # 4A3 LinkClass observed on EV6 ordinary roads; motorway/IC/JC excluded
ODOMETER_JITTER_M = 0.5
MPP_MAX_AGE_NS = 10_000_000_000
LANE_COUNT_RANGE = (1, 14)  # 0 and 15 are unknown codes

# Highway exits and forks (selected route only). Observed on recorded EV6 drives:
# each junction sends the route branch (sub-path 0, type 0xA9) and ~0.5 s later
# one frame per other branch (sub-path flags 1): 0x49 a branch the car could take,
# 0x01 a link merging into the junction, 0x21 at the end of a motorway section.
HIGHWAY_LINK_CLASSES = (1, 2, 3)  # 4A3 LinkClass: motorway, IC link, JC link
BRANCH_OUT_TYPE = 0x49
MAIN_ROAD_FOW = 2  # STUB/SEGMENT form of way of a motorway main carriageway
BRANCH_MAX_ANGLE = 45.0  # wider branches are side roads or turns, never a fork
BRANCH_MIN_ANGLE_GAP = 4.0  # deg between the route branch and every other branch (LSB 1.40625)
BRANCH_SAME_ANGLE = 1.5  # a repeated route frame with another angle makes the junction ambiguous
FORK_LEFT, FORK_RIGHT = 3, 4  # Carrot xTurnInfo
FORK_KIND_EXIT, FORK_KIND_SPLIT = 1, 2


def accepted_navigation_batch(cp, address, key, now):
  """Accepted payloads paired with their own receipt times, in receive order.

  vl keeps only the last frame of a burst (often all-FF padding); vl_all and
  the parser timestamps hold every accepted frame of this update in order.
  """
  state = cp.message_states.get(address)
  values = cp.vl_all.get(address, {})
  count = len(values.get(key, ()))
  if state is None or not count or count > len(state.timestamps) or any(len(v) != count for v in values.values()):
    return
  for i, timestamp in enumerate(list(state.timestamps)[-count:]):
    if timestamp > 0 and 0 <= now - timestamp <= RECEIPT_MAX_AGE_NS:
      yield timestamp, {k: samples[i] for k, samples in values.items()}


def turn_side(angle):
  return 1 if angle < 0 else 2


@dataclass
class NaviTurnOutput:
  turn_info: int = 0  # 0 none, 1 left, 2 right (selected route only)
  turn_distance: float = 0.0
  route_state: int = ROUTE_UNKNOWN  # last non-padding SEGMENT route state
  route_active: bool = False  # a selected route is held and the position stream is live
  route_path: int = 0
  mpp_turn_info: int = 0  # diagnostics only: 0 small angle/none, 1 left, 2 right
  mpp_distance: float = 0.0
  mpp_angle: float = 0.0
  mpp_path: int = 0
  mpp_age: float = -1.0
  mpp_valid: bool = False
  map_lane_count: int = 0
  map_lane_count_valid: bool = False
  segment_lane_count: int = 0
  segment_fow: int = 0
  segment_lane_valid: bool = False
  fork_info: int = 0  # 0 none, 3 fork left, 4 fork right (selected route on a motorway/IC/JC link)
  fork_distance: float = 0.0
  fork_kind: int = 0  # 0 none, 1 exit (the route leaves the main carriageway), 2 split
  fork_lane_count: int = 0  # lanes of the route branch, 0 unknown


def classify_branch(route, others):
  """(fork_info, kind) of one selected-route junction, (0, 0) when the route keeps its road or the side is unclear.

  route and others are (angle, lane count, form of way); others holds only 0x49 branches narrower than
  BRANCH_MAX_ANGLE. A route on the main carriageway with only slip roads beside it passes an exit.
  """
  if route is None or not others:
    return 0, 0
  angle, _, fow = route
  if fow == MAIN_ROAD_FOW and all(other[2] != MAIN_ROAD_FOW for other in others):
    return 0, 0
  angles = [other[0] for other in others]
  if angle >= max(angles) + BRANCH_MIN_ANGLE_GAP:
    side = FORK_RIGHT
  elif angle <= min(angles) - BRANCH_MIN_ANGLE_GAP:
    side = FORK_LEFT
  else:
    return 0, 0
  leaves_main = fow != MAIN_ROAD_FOW and any(other[2] == MAIN_ROAD_FOW for other in others)
  return side, FORK_KIND_EXIT if leaves_main else FORK_KIND_SPLIT


class NaviTurn:
  def __init__(self):
    self.seen = {SEGMENT: 0, STUB: 0}
    self.path = None  # selected-route path index
    self.route_time = self.reset_time = 0
    self.points = []
    self.branches = []  # highway junctions of the selected route, sorted by target
    self.last_time = self.last_distance = None
    self.explicit_tbt_seen = False
    self.route_state = ROUTE_UNKNOWN
    self.segment_path = None  # path of the last non-padding SEGMENT, any route state
    self.segment_lanes = None  # (lane count, fow) of the last usable SEGMENT
    self.mpp = None
    self.output = NaviTurnOutput()

  def _reset(self, now, *, keep_path=False):
    self.points = []
    self.branches = []
    self.mpp = None
    if not keep_path:
      self.path = None
    self.reset_time = now
    self.seen = {SEGMENT: max(self.seen[SEGMENT], now), STUB: max(self.seen[STUB], now)}

  def _position_live(self, cp, now):
    state = cp.message_states.get(POSITION)
    position_time = state.timestamps[-1] if state is not None and state.timestamps else 0
    position = cp.vl.get(POSITION, {})
    live = (position_time > 0 and 0 <= now - position_time <= POSITION_TIMEOUT_NS and
            int(position.get("POS_OFFSET", INVALID_OFFSET)) != INVALID_OFFSET and
            int(position.get("POS_RANGE_AVG_SPEED", 511)) < 510)
    return live, position

  def update(self, cp, distance, *, hda_fresh, link_class, tbt_present=False, reverse=False):
    now = cp._last_update_nanos
    out = self.output = NaviTurnOutput()
    # An explicit TBT stream owns guidance; once seen, its loss is a fault or
    # cancel boundary, not permission to fall back to horizon geometry.
    self.explicit_tbt_seen |= bool(tbt_present)
    if not math.isfinite(distance):
      self._reset(now)
      return None
    if ((self.last_time is not None and now < self.last_time) or
        (self.last_distance is not None and distance < self.last_distance - ODOMETER_JITTER_M)):
      self._reset(now)
      self.last_distance = distance
    self.last_time = now
    # Sub-meter standstill jitter neither resets nor moves targets back.
    self.last_distance = max(distance, self.last_distance if self.last_distance is not None else distance)
    distance = self.last_distance
    if reverse:
      # Wheel-speed odometry keeps counting up while reversing: anchored
      # targets would move the wrong way. Keep the route, drop its points.
      self._reset(now, keep_path=True)

    position_live, position = self._position_live(cp, now)
    live = hda_fresh and position_live
    if not live or self.explicit_tbt_seen:
      self.points = []
      self.branches = []

    packets = []
    for address, key in ((SEGMENT, "BYTE_1"), (STUB, "STUB_OFFSET")):
      state, values = cp.message_states.get(address), cp.vl_all.get(address, {})
      count = len(values.get(key, ()))
      if count and (state is None or count > len(state.timestamps) or any(len(v) != count for v in values.values())):
        # A reset hidden in an unalignable burst must not leave old turns armed.
        self._reset(now)
        self.route_state, self.segment_lanes = ROUTE_UNKNOWN, None
        self._publish_diagnostics(out, cp, now, distance, live, position)
        return None
      for timestamp, payload in accepted_navigation_batch(cp, address, key, now):
        if timestamp > self.seen[address]:
          packets.append((timestamp, address, payload))
    # A recalculation cannot hide behind a later SEGMENT of the same update:
    # SEGMENT first at equal receipts, stubs at the reset receipt discarded.
    packets.sort(key=lambda item: (item[0], item[1] != SEGMENT))
    for timestamp, address, payload in packets:
      self.seen[address] = max(self.seen[address], timestamp)
      if address == SEGMENT:
        self._segment(timestamp, payload)
      else:
        self._stub(timestamp, payload, distance, live, route_allowed=not self.explicit_tbt_seen)

    if self.path is None or not 0 <= now - self.route_time <= ROUTE_TIMEOUT_NS:
      self.path, self.points, self.branches = None, [], []
    self._publish_diagnostics(out, cp, now, distance, live, position)
    if not live or self.explicit_tbt_seen:
      return None
    self.points = self._remaining(self.points, distance, now)
    self.branches = self._remaining(self.branches, distance, now)
    if link_class in HIGHWAY_LINK_CLASSES:
      self._publish_fork(out, distance, now)
    if link_class not in CITY_LINK_CLASSES or not self.points or self.points[0]["side"] == 0:
      return None
    point = self.points[0]
    if now - point["created"] < PUBLISH_DELAY_NS:
      return None
    out.turn_info, out.turn_distance = point["side"], point["target"] - distance
    return out.turn_info, out.turn_distance

  @staticmethod
  def _remaining(points, distance, now):
    remaining = []
    for point in points:
      offset = point["target"] - distance
      if offset <= 0 and point["passed"] is None:
        point["passed"] = now
      if offset > -PASSED_HOLD_M and (point["passed"] is None or now - point["passed"] < PASSED_HOLD_NS):
        remaining.append(point)
    return remaining

  def _publish_fork(self, out, distance, now):
    # The nearest junction the route takes a side at; junctions it passes on the main road are skipped.
    for branch in self.branches:
      if now - branch["created"] < PUBLISH_DELAY_NS or branch["ambiguous"]:
        continue
      info, kind = classify_branch(branch["route"], branch["others"])
      if info:
        out.fork_info, out.fork_kind = info, kind
        out.fork_distance = branch["target"] - distance
        lanes = branch["route"][1]
        out.fork_lane_count = lanes if LANE_COUNT_RANGE[0] <= lanes <= LANE_COUNT_RANGE[1] else 0
        return

  def _branch(self, timestamp, target, angle, lane_fow, *, route_frame):
    """Record a route frame or a 0x49 other-branch frame of a junction near target."""
    branch = next((b for b in self.branches if abs(b["target"] - target) < SAME_POINT_M), None)
    if branch is None:
      if not route_frame:
        return  # another branch without the route's own frame says nothing about the route's side
      branch = {"target": target, "route": None, "others": [], "ambiguous": False, "created": timestamp, "passed": None}
      self.branches.append(branch)
      self.branches.sort(key=lambda b: b["target"])
      del self.branches[MAX_POINTS:]
      if not any(b is branch for b in self.branches):
        return
    entry = (angle, (lane_fow >> 4) & 0xF, lane_fow & 0xF)
    if route_frame:
      if branch["route"] is None:
        branch["route"] = entry
      elif abs(branch["route"][0] - angle) > BRANCH_SAME_ANGLE:
        branch["ambiguous"] = True  # two route directions at one point: no side
    elif all(abs(other[0] - angle) > BRANCH_SAME_ANGLE for other in branch["others"]):
      branch["others"].append(entry)

  def _segment(self, timestamp, payload):
    data = bytes(int(payload[f"BYTE_{i + 1}"]) & 0xFF for i in range(8))
    if data == PADDING:
      return  # Padding neither cancels nor renews the selected route.
    raw = int.from_bytes(data, "little")
    route, path = (raw >> 22) & 3, (raw >> 13) & 63
    if raw & INVALID_OFFSET == INVALID_OFFSET:
      route = ROUTE_INVALID
    self.route_state, self.segment_path = route, path
    lane_count, fow = (raw >> 36) & 0xF, (raw >> 32) & 0xF
    usable = route in (ROUTE_MPP, ROUTE_SELECTED) and path not in INVALID_PATHS
    self.segment_lanes = (lane_count, fow) if usable and LANE_COUNT_RANGE[0] <= lane_count <= LANE_COUNT_RANGE[1] else None
    if route != ROUTE_SELECTED or path in INVALID_PATHS or path != self.path:
      # Cancel, recalculation, MPP or a new path: old candidates are void.
      self.points = []
      self.branches = []
      self.reset_time = timestamp
    if route != ROUTE_MPP or path != (self.mpp or {}).get("path"):
      self.mpp = None
    self.path = path if route == ROUTE_SELECTED and path not in INVALID_PATHS else None
    self.route_time = timestamp

  def _stub(self, timestamp, payload, distance, live, *, route_allowed):
    if not live or timestamp <= self.reset_time:
      return
    branch_type, sub_path = int(payload["STUB_BRANCH_TYPE"]), int(payload["STUB_SUB_PATH_FLAGS"])
    path = int(payload["STUB_PATH_INDEX"])
    offset, angle = float(payload["STUB_OFFSET"]), float(payload["STUB_TURN_ANGLE"])
    lane_fow = int(payload.get("STUB_LANE_FOW", 0))
    if sub_path != 0 or branch_type != STUB_BRANCH_TYPE:
      # Another branch of a junction on the selected route: highway fork evidence only, never a turn,
      # and its own attribute bits never end the route.
      if (sub_path != 0 and branch_type == BRANCH_OUT_TYPE and self.path is not None and path == self.path and
          route_allowed and 0 < offset <= MAX_OFFSET_M and abs(angle) < BRANCH_MAX_ANGLE):
        self._branch(timestamp, distance + offset, angle, lane_fow, route_frame=False)
      return
    on_route = bool(int(payload["STUB_ROAD_ATTR"]) & STUB_ROUTE_ATTR_BIT)
    if self.path is None:
      # MPP horizon: diagnostics only, never a turn candidate.
      if (not on_route and self.route_state == ROUTE_MPP and path == self.segment_path and
          path not in INVALID_PATHS and 0 < offset <= MAX_OFFSET_M):
        self.mpp = {"target": distance + offset, "angle": angle, "path": path, "time": timestamp}
      return
    if path != self.path or not route_allowed:
      return
    if not on_route:
      # The stream left the selected route: stop using it until a new SEGMENT.
      self.points, self.branches, self.path = [], [], None
      self.reset_time = timestamp
      return
    if 0 < offset <= MAX_OFFSET_M and abs(angle) < BRANCH_MAX_ANGLE:
      self._branch(timestamp, distance + offset, angle, lane_fow, route_frame=True)
    if not (0 < offset <= MAX_OFFSET_M and MIN_TURN_ANGLE <= abs(angle) <= MAX_TURN_ANGLE):
      return
    target = distance + offset
    side = turn_side(angle)
    # A repeated horizon frame never moves a turn with the car; a nearby
    # contradictory direction invalidates the point instead of picking one.
    near = next((p for p in self.points if abs(p["target"] - target) < SAME_POINT_M), None)
    if near is not None:
      if near["side"] != side:
        near["side"] = 0
      return
    point = {"target": target, "side": side, "angle": angle, "created": timestamp, "passed": None}
    for other in self.points:
      # Two sharp nearby turns may be a U-turn or compound junction: not two city turns.
      if abs(other["target"] - target) < COMPOUND_M and abs(other["angle"] + angle) > COMPOUND_ANGLE:
        other["side"] = point["side"] = 0
    self.points.append(point)
    self.points.sort(key=lambda p: p["target"])
    del self.points[MAX_POINTS:]

  def _publish_diagnostics(self, out, cp, now, distance, live, position):
    out.route_state = self.route_state
    out.route_path = self.path or 0
    out.route_active = live and self.path is not None and not self.explicit_tbt_seen
    if self.mpp is not None:
      age = now - self.mpp["time"]
      angle = self.mpp["angle"]
      out.mpp_turn_info = turn_side(angle) if MIN_TURN_ANGLE <= abs(angle) <= MAX_TURN_ANGLE else 0
      out.mpp_distance = self.mpp["target"] - distance
      out.mpp_angle, out.mpp_path, out.mpp_age = angle, self.mpp["path"], max(age, 0) * 1e-9
      out.mpp_valid = live and self.route_state == ROUTE_MPP and 0 <= age <= MPP_MAX_AGE_NS and out.mpp_distance > 0
    lanes = int(position.get("MAP_LANE_COUNT", 0)) if live else 0
    out.map_lane_count = lanes
    out.map_lane_count_valid = LANE_COUNT_RANGE[0] <= lanes <= LANE_COUNT_RANGE[1]
    if self.segment_lanes is not None:
      out.segment_lane_count, out.segment_fow = self.segment_lanes
      out.segment_lane_valid = live and self.route_state in (ROUTE_MPP, ROUTE_SELECTED)
