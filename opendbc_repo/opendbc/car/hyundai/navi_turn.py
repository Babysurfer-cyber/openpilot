"""Stock-navigation ADASIS turn hints for the EV6 legacy 8-byte protocol.

Reads 0x4B4 POSITION (liveness), 0x4B9 SEGMENT (route state, path index) and
0x4BF STUB (branches). Only stubs of an active selected destination route
(route state 1, STUB_ROAD_ATTR bit 3) become city-turn hints for the existing
ATC input (Carrot xTurnInfo 1 left / 2 right). On motorway, IC and JC links a
junction's route frame (sub-path 0) and the frames of the branches the route
does not take (sub-path flags set, type 0x49) give a highway exit/fork hint
(Carrot xTurnInfo 3 fork left / 4 fork right); a junction where the route keeps
the main carriageway gives none. A roundabout is not a right turn: before it the
point is a roundabout (Carrot xTurnInfo 5: slowdown only, no blinker, no steering),
and the right turn follows at its exit. A flat roundabout (no turn angle at any node) is announced the same way, but
gives no right turn at its exit. Every roundabout marks its last metres before the exit for the right turn signal
alone. A recalculation of the route shortly before
a motorway exit/fork keeps that hint for a few seconds. The 0x4BA curvature profile of the selected
route becomes a short list of curves ahead (distance, radius) for an optional
route-curve speed limit. The unguided most-probable path (MPP, route state 0)
and the raw lane fields are published as read-only diagnostics. The exits of the motorway ahead and their
deceleration lanes are listed so that an ATC lane change does not start into an exit before the route's own. Nothing
here is a steering, blinker or lane-change command.

Offsets are dead-reckoned from the odometer at receipt (a stub is sent once,
near the ~2 km horizon edge). Recorded EV6 drives (log analysis, not a vehicle
test) show a positive angle is to the right, and a junction pair announced
~2 km ahead lands within ~20 m of the LinkClass change at the real exit.
"""
from dataclasses import dataclass, field
import math

SEGMENT, STUB, POSITION, PROFILE_SHORT = 0x4B9, 0x4BF, 0x4B4, 0x4BA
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

# Roundabouts (selected route). Observed on 14 recorded EV6 passages: every node of the ring, the entry first, has form
# of way 9, the exit is the next node with another one (12-50 m after the entry), and the 4A3 LinkClass is 6 from 0-16 m
# before the entry node until 3-17 m before the exit node, so nothing is published inside the ring.
ROUNDABOUT = 5  # Carrot xTurnInfo
ROUNDABOUT_FOW = 9
ROUNDABOUT_LINK_CLASS = 6
RING_NODE_GAP_M = 60.0  # nodes of one ring
RING_EXIT_MAX_M = 80.0  # exit node after the last ring node
RING_ENTRY_AHEAD_M = 30.0  # LinkClass 6 this close before an entry node means that ring
RING_ENTERED_M = 20.0  # past the entry node: entered, even without LinkClass 6
# Right turn signal at every roundabout exit (owner decision 2026-12-26): no slowdown, no steering, whatever the angles.
RING_EXIT_SIGNAL_M = 25.0  # before the exit node, but never before the entry
RING_EXIT_SIGNAL_END_M = 10.0  # past it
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

# Route recalculation (route state 2) before a published exit/fork (owner decision 2026-12-26). In the recorded drives
# the route was selected again after 1.5-3.6 s (90 %) and its junction frame followed 0.1-0.2 s later, 5-14 m off, but
# the hint was gone for 2.7-5.2 s. It is kept until the new route shows whether it has the junction, never longer.
FORK_HOLD_M = 500.0
FORK_HOLD_NS = 6_000_000_000
FORK_HOLD_MATCH_M = 40.0  # the same junction, re-sent from the new position

# Exits ahead on a motorway/IC/JC link (selected route only), for the ATC lane change (atc_earlier_exit.py; adapted from
# carrot-wip's vehicleNaviExitPoints). A side is where a road leaves the route's own one, or the route leaves the main
# road. 209 recorded junctions: no branch within 4 degrees of the route, 171 right exits passed on the main road.
# Deceleration lane: 0x4BA type 16, VALUE_0 1. PROSHORT_DISTANCE is in 2 m on the EV6 (151 recorded lanes: the branch
# lies ~22 m before the end; carrot-wip reads 1 m). 28 % of the recorded right exits had none.
EXIT_BRANCH, EXIT_LANE = 1, 2  # VehicleNaviExitPoint.source
EXIT_LEFT, EXIT_RIGHT = 1, 2
FACILITY_PROFILE_TYPE, DECELERATION_LANE = 16, 1
EXIT_LANE_UNIT_M = 2.0
EXIT_LANE_INVALID = 1023
EXIT_AHEAD_M = 1250.0  # the earliest ATC lane change (1000 m) and the tolerance of its guidance point (250 m)
EXIT_HOLD_NS = FORK_HOLD_NS  # through a route recalculation, like the exit/fork itself

# Curvature profile (0x4BA PROFILE SHORT, type 1) of the selected route. Recorded EV6 drives (steering-angle
# fit, log analysis only): VALUE_0 0..511 is a right curve and 512..1022 a left one (s = value - 1024), and the
# radius is about 3.6-4.0 m * (512 - |s|) on motorways, ramps and city roads alike; 3.6 keeps the estimate on
# the tight side. Each point is sent once, near the ~2 km horizon edge; a recalculation re-sends the profile
# from the car at ~2 points/s. A point's value covers PROSHORT_DISTANCE * 2 m from the point: in 15 recorded drives
# that was the distance to the next point for 73 % of consecutive pairs (+-3 m). Most of the rest were re-sends
# 3-8 m apart or missing points (the span still ends the value). Every passed point therefore holds for its own
# span, not up to a fixed distance: a short intersection point (20-40 m) no longer drags its speed along the
# following straight, and a long curve (190-280 m) keeps it to the end. Where a re-sent profile overlaps an
# earlier one (one long point over several short ones), the tighter radius limits until its span ends.
CURVATURE_PROFILE_TYPE = 1
PROFILE_INVALID_VALUE = 1023
CURVE_RADIUS_STEP_M = 3.6
CURVE_SAME_POINT_M = 2.0  # profile points are >= ~4 m apart; a closer one is the same point again
CURVE_SPAN_UNIT_M = 2.0  # PROSHORT_DISTANCE unit
CURVE_HOLD_M = 100.0  # span of a point without one (PROSHORT_DISTANCE 0)
MAX_CURVE_POINTS = 512
MAX_PUBLISHED_CURVES = 16
MOTORWAY_LINK_CLASS = 1
MISSED_EXIT_M = 30.0  # still on the motorway this far past a route exit: its curves belong to a road not taken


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


def position_live(cp, now):
  """(live, values) of the 0x4B4 POSITION stream: the car's place on the stock navigation's horizon."""
  state = cp.message_states.get(POSITION)
  position_time = state.timestamps[-1] if state is not None and state.timestamps else 0
  position = cp.vl.get(POSITION, {})
  live = (position_time > 0 and 0 <= now - position_time <= POSITION_TIMEOUT_NS and
          int(position.get("POS_OFFSET", INVALID_OFFSET)) != INVALID_OFFSET and
          int(position.get("POS_RANGE_AVG_SPEED", 511)) < 510)
  return live, position


def turn_side(angle):
  return 1 if angle < 0 else 2


def curve_radius(value):
  """Signed radius in m (+ right, - left) of a raw 0x4BA curvature VALUE_0, None for the invalid code."""
  if not 0 <= value < PROFILE_INVALID_VALUE:
    return None
  s = value - 1024 if value >= 512 else value
  return math.copysign(CURVE_RADIUS_STEP_M * (512 - min(abs(s), 511)), s)


def curve_span(distance_field):
  """m a profile point's value covers from the point (PROSHORT_DISTANCE * 2), CURVE_HOLD_M without one."""
  return distance_field * CURVE_SPAN_UNIT_M if distance_field > 0 else CURVE_HOLD_M


def curve_staircase(curves, limit=MAX_PUBLISHED_CURVES):
  """(distance, radius) pairs, each tighter than every nearer one: a further, gentler curve never needs a
  lower speed. Over the limit, the closest neighbors merge into the nearer distance with the tighter radius,
  which is never less restrictive."""
  stairs, tightest = [], math.inf
  for distance, radius in curves:
    if abs(radius) < tightest:
      tightest = abs(radius)
      stairs.append((distance, radius))
  while len(stairs) > limit:
    i = min(range(len(stairs) - 1), key=lambda k: stairs[k + 1][0] - stairs[k][0])
    stairs[i] = (stairs[i][0], stairs[i + 1][1])
    del stairs[i + 1]
  return stairs


@dataclass
class NaviTurnOutput:
  turn_info: int = 0  # 0 none, 1 left, 2 right, 5 roundabout ahead (selected route only)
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
  ring_exit: bool = False  # right turn signal for a roundabout exit of the selected route, nothing else
  fork_info: int = 0  # 0 none, 3 fork left, 4 fork right (selected route on a motorway/IC/JC link)
  fork_distance: float = 0.0
  fork_kind: int = 0  # 0 none, 1 exit (the route leaves the main carriageway), 2 split
  fork_lane_count: int = 0  # lanes of the route branch, 0 unknown
  exits: list[tuple[int, int, float, float]] = field(default_factory=list)  # (source, side, distance, length) ahead, m
  curve_valid: bool = False  # selected route held, position live, curves not dropped after a missed exit
  curve_distances: list[float] = field(default_factory=list)  # m from the car; a first entry <= 0 is the current curve
  curve_radii: list[float] = field(default_factory=list)  # m, + right / - left; each tighter than every nearer one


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


def exit_sides(route, others):
  """Sides on which a road leaves the route's own one at a junction, and the side the route itself takes."""
  if route is None or not others:
    return ()
  gaps = [other[0] - route[0] for other in others]
  info, _ = classify_branch(route, others)
  left = info == FORK_LEFT or min(gaps) <= -BRANCH_MIN_ANGLE_GAP
  right = info == FORK_RIGHT or max(gaps) >= BRANCH_MIN_ANGLE_GAP
  return (EXIT_LEFT,) * left + (EXIT_RIGHT,) * right


class NaviTurn:
  def __init__(self):
    self.seen = {SEGMENT: 0, STUB: 0, PROFILE_SHORT: 0}
    self.path = None  # selected-route path index
    self.route_time = self.reset_time = 0
    self.points = []
    self.rings = []  # roundabouts of the selected route, sorted by target
    self.branches = []  # highway junctions of the selected route, sorted by target
    self.fork = None  # exit/fork published in this update: target, info, kind, lanes, route frame
    self.fork_hold = None  # the same, kept through a route recalculation: + until
    self.exit_lanes = []  # deceleration lanes of the selected route, sorted by target
    self.exit_hold = None  # (exits with their targets, until), kept through a route recalculation
    self.curves = []  # curvature profile points of the selected route, sorted by target
    self.curve_blocked = False  # a route exit was missed: no curves until the route changes
    self.last_time = self.last_distance = None
    self.explicit_tbt_seen = False
    self.route_state = ROUTE_UNKNOWN
    self.segment_path = None  # path of the last non-padding SEGMENT, any route state
    self.segment_lanes = None  # (lane count, fow) of the last usable SEGMENT
    self.mpp = None
    self.output = NaviTurnOutput()

  def _reset(self, now, *, keep_path=False):
    self._clear_junctions()
    self.fork = self.fork_hold = self.exit_hold = None
    self.curves = []
    self.mpp = None
    if not keep_path:
      self.path = None
      self.curve_blocked = False
    self.reset_time = now
    self.seen = {address: max(seen, now) for address, seen in self.seen.items()}

  def _clear_junctions(self):
    self.points = []
    self.rings = []
    self.branches = []
    self.exit_lanes = []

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

    on_horizon, position = position_live(cp, now)
    live = hda_fresh and on_horizon
    if not live or self.explicit_tbt_seen:
      self._clear_junctions()
      self.fork = self.fork_hold = self.exit_hold = None
    if not live:
      self.curves = []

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
        self._segment(timestamp, payload, distance)
      else:
        self._stub(timestamp, payload, distance, live, route_allowed=not self.explicit_tbt_seen)
    self._read_profiles(cp, now, distance, live)

    if self.path is None or not 0 <= now - self.route_time <= ROUTE_TIMEOUT_NS:
      self._clear_junctions()
      self.path, self.curves, self.curve_blocked = None, [], False
    self._publish_diagnostics(out, cp, now, distance, live, position)
    if live:
      self._check_missed_exit(distance, link_class)
      self._publish_curves(out, distance)
    if not live or self.explicit_tbt_seen:
      return None
    self._update_rings(distance, link_class)
    out.ring_exit = link_class in (*CITY_LINK_CLASSES, ROUNDABOUT_LINK_CLASS) and self._at_ring_exit(distance, now)
    # A ring entry is only slowed down for: once passed, it gives way to the exit. A flat one ends in the ring.
    self.points = [p for p in self._remaining(self.points, distance, now)
                   if p["ring"] is None or p["ring_exit"] or (p["passed"] is None and not (p["flat"] and p["ring"]["entered"]))]
    self.branches = self._remaining(self.branches, distance, now)
    self.fork = self._find_fork(now) if link_class in HIGHWAY_LINK_CLASSES else None
    if self.fork is not None:
      self.fork_hold = None  # the new route publishes one itself
    out.exits = self._exits_ahead(distance, link_class, now)
    fork = self.fork if self.fork is not None else self._held_fork(distance, link_class, now)
    if fork is not None:
      out.fork_info, out.fork_kind, out.fork_lane_count = fork["info"], fork["kind"], fork["lanes"]
      out.fork_distance = fork["target"] - distance
    if link_class not in CITY_LINK_CLASSES or not self.points or self.points[0]["side"] == 0:
      return None
    point = self.points[0]
    if now - point["created"] < PUBLISH_DELAY_NS:
      return None
    ring = point["ring"]
    out.turn_info = ROUNDABOUT if ring is not None and not (point["ring_exit"] and ring["entered"]) else point["side"]
    out.turn_distance = point["target"] - distance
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

  def _find_fork(self, now):
    # The nearest junction the route takes a side at; junctions it passes on the main road are skipped.
    for branch in self.branches:
      if now - branch["created"] < PUBLISH_DELAY_NS or branch["ambiguous"]:
        continue
      info, kind = classify_branch(branch["route"], branch["others"])
      if info:
        lanes = branch["route"][1]
        return {"target": branch["target"], "info": info, "kind": kind, "route": branch["route"],
                "lanes": lanes if LANE_COUNT_RANGE[0] <= lanes <= LANE_COUNT_RANGE[1] else 0}
    return None

  def _held_fork(self, distance, link_class, now):
    """The exit/fork published before a route recalculation, until the new route answers for it."""
    hold = self.fork_hold
    if hold is None:
      return None
    if (link_class not in HIGHWAY_LINK_CLASSES or not 0 <= hold["until"] - now <= FORK_HOLD_NS or
        hold["target"] - distance <= -PASSED_HOLD_M):
      self.fork_hold = None
    elif self.path is not None:
      # Junction frames arrive in route order. The same route frame at the junction: kept until it is published again.
      # Another one there, or a farther junction without it: the new route does not take this exit.
      same = [b for b in self.branches if abs(b["target"] - hold["target"]) < FORK_HOLD_MATCH_M]
      if same:
        if not any(self._same_route_frame(b["route"], hold["route"]) for b in same):
          self.fork_hold = None
        elif all(now - b["created"] >= PUBLISH_DELAY_NS for b in same):
          self.fork_hold = None  # confirmed, and still no side to take there
      elif any(b["target"] > hold["target"] for b in self.branches):
        self.fork_hold = None
    return self.fork_hold

  def _exit_targets(self, now):
    """(source, side, target, length) of the exits and deceleration lanes of the selected route."""
    exits = [(EXIT_BRANCH, side, b["target"], 0.0) for b in self.branches
             if not b["ambiguous"] and now - b["created"] >= PUBLISH_DELAY_NS for side in exit_sides(b["route"], b["others"])]
    return exits + [(EXIT_LANE, 0, lane["target"], lane["length"]) for lane in self.exit_lanes] if exits else []

  def _exits_ahead(self, distance, link_class, now):
    self.exit_lanes = [lane for lane in self.exit_lanes if distance - lane["target"] <= lane["length"] + PASSED_HOLD_M]
    exits = self._exit_targets(now)
    if self.exit_hold is not None and (exits or link_class not in HIGHWAY_LINK_CLASSES or
                                       not 0 <= self.exit_hold[1] - now <= EXIT_HOLD_NS):
      self.exit_hold = None  # the new route lists them itself, or it is over
    if self.exit_hold is not None:
      exits = [e for e in self.exit_hold[0] if distance - e[2] <= e[3] + PASSED_HOLD_M]
    if link_class not in HIGHWAY_LINK_CLASSES:
      return []
    ahead = [(source, side, target - distance, length) for source, side, target, length in exits
             if target - distance <= EXIT_AHEAD_M]
    return sorted(ahead, key=lambda e: e[2])[:MAX_POINTS]

  @staticmethod
  def _same_route_frame(a, b):
    return a is not None and abs(a[0] - b[0]) <= BRANCH_SAME_ANGLE and a[2] == b[2]

  def _update_rings(self, distance, link_class):
    self.rings = [r for r in self.rings if distance - r["last"] <= RING_EXIT_MAX_M + PASSED_HOLD_M]
    for ring in self.rings:
      ahead = ring["entry"] - distance
      if ahead <= -RING_ENTERED_M or (link_class == ROUNDABOUT_LINK_CLASS and ahead <= RING_ENTRY_AHEAD_M):
        ring["entered"] = True

  def _at_ring_exit(self, distance, now):
    return any(r["entered"] and r["exit"] is not None and now - r["created"] >= PUBLISH_DELAY_NS and
               max(r["entry"], r["exit"] - RING_EXIT_SIGNAL_M) <= distance <= r["exit"] + RING_EXIT_SIGNAL_END_M
               for r in self.rings)

  def _ring_node(self, timestamp, target, fow):
    """(ring, is its exit) of a route node, (None, False) away from roundabouts. Nodes arrive in route order."""
    ring = next((r for r in reversed(self.rings) if r["entry"] - SAME_POINT_M < target), None)
    if fow == ROUNDABOUT_FOW:
      # The last ring node can lie on the exit node; a node clearly beyond the exit starts the next roundabout.
      end = ring and (ring["last"] + RING_NODE_GAP_M if ring["exit"] is None else ring["exit"] + SAME_POINT_M)
      if ring is None or target > end:
        ring = {"entry": target, "last": target, "exit": None, "entered": False, "created": timestamp}
        self.rings.append(ring)
        self.rings.sort(key=lambda r: r["entry"])
        del self.rings[MAX_POINTS:]
      ring["last"] = max(ring["last"], target)
      return ring, False
    if ring is None or target <= ring["entry"]:
      return None, False
    if ring["exit"] is None and target - ring["last"] <= RING_EXIT_MAX_M:
      ring["exit"] = target
    if ring["exit"] is None or abs(target - ring["exit"]) >= SAME_POINT_M:
      return None, False
    return ring, True

  def _read_profiles(self, cp, now, distance, live):
    # After this update's SEGMENT and STUB frames: a profile received before a reset in the same update is
    # older than reset_time. An unalignable burst drops the curves only; turns and forks keep their own data.
    state, values = cp.message_states.get(PROFILE_SHORT), cp.vl_all.get(PROFILE_SHORT, {})
    count = len(values.get("PROSHORT_OFFSET", ()))
    if count and (state is None or count > len(state.timestamps) or any(len(v) != count for v in values.values())):
      self.curves = []
      return
    for timestamp, payload in accepted_navigation_batch(cp, PROFILE_SHORT, "PROSHORT_OFFSET", now):
      if timestamp > self.seen[PROFILE_SHORT]:
        self.seen[PROFILE_SHORT] = timestamp
        self._profile(timestamp, payload, distance, live)

  def _profile(self, timestamp, payload, distance, live):
    if not live or timestamp <= self.reset_time or self.path is None or int(payload["PROSHORT_PATH_INDEX"]) != self.path:
      return
    kind = int(payload["PROSHORT_PROFILE_TYPE"])
    offset = float(payload["PROSHORT_OFFSET"])
    if kind == FACILITY_PROFILE_TYPE and int(payload["PROSHORT_VALUE_0"]) == DECELERATION_LANE:
      if 0 <= offset <= MAX_OFFSET_M:
        self._exit_lane(distance + offset, int(payload["PROSHORT_DISTANCE"]))
      return
    if kind != CURVATURE_PROFILE_TYPE or self.curve_blocked:
      return
    radius = curve_radius(int(payload["PROSHORT_VALUE_0"]))
    if radius is None or not 0 <= offset <= MAX_OFFSET_M:
      return
    target = distance + offset
    span = curve_span(int(payload["PROSHORT_DISTANCE"]))
    near = next((c for c in self.curves if abs(c["target"] - target) < CURVE_SAME_POINT_M), None)
    if near is not None:
      near["radius"], near["span"] = radius, span  # the same point sent again: its latest value
      return
    self.curves.append({"target": target, "radius": radius, "span": span})
    self.curves.sort(key=lambda c: c["target"])
    del self.curves[MAX_CURVE_POINTS:]

  def _exit_lane(self, target, distance_field):
    if self.explicit_tbt_seen:
      return
    length = distance_field * EXIT_LANE_UNIT_M if 0 <= distance_field < EXIT_LANE_INVALID else 0.0
    near = next((lane for lane in self.exit_lanes if abs(lane["target"] - target) < SAME_POINT_M), None)
    if near is not None:
      near["length"] = length  # the same lane sent again
      return
    self.exit_lanes.append({"target": target, "length": length})
    self.exit_lanes.sort(key=lambda lane: lane["target"])
    del self.exit_lanes[MAX_POINTS:]

  def _check_missed_exit(self, distance, link_class):
    """Past a route exit the profile follows the exit road: a car still on the motorway did not take it."""
    if link_class != MOTORWAY_LINK_CLASS or self.curve_blocked:
      return
    for branch in self.branches:
      if (not branch["ambiguous"] and distance - branch["target"] >= MISSED_EXIT_M and
          classify_branch(branch["route"], branch["others"])[1] == FORK_KIND_EXIT):
        self.curves, self.curve_blocked = [], True
        return

  def _publish_curves(self, out, distance):
    passed = [c for c in self.curves if c["target"] <= distance]
    held = [c for c in passed if distance - c["target"] <= c["span"]]  # each passed point limits for its own span
    self.curves = held + self.curves[len(passed):]
    out.curve_valid = self.path is not None and not self.curve_blocked
    if out.curve_valid:
      stairs = curve_staircase((c["target"] - distance, c["radius"]) for c in self.curves)
      out.curve_distances = [d for d, _ in stairs]
      out.curve_radii = [r for _, r in stairs]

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

  def _segment(self, timestamp, payload, distance):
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
      # Cancel, recalculation, MPP or a new path: old candidates are void. Only a recalculation keeps the exit/fork
      # it interrupted (_held_fork); the selected route that follows it is judged there.
      if route == ROUTE_RESET:
        if self.fork is not None and self.path is not None and 0 < self.fork["target"] - distance <= FORK_HOLD_M:
          self.fork_hold = {**self.fork, "until": timestamp + FORK_HOLD_NS}
        exits = self._exit_targets(timestamp) if self.path is not None else []
        if exits:
          self.exit_hold = exits, timestamp + EXIT_HOLD_NS
      elif route != ROUTE_SELECTED or self.path is not None:
        self.fork_hold = self.exit_hold = None
      self.fork = None
      self._clear_junctions()
      self.curves, self.curve_blocked = [], False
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
      self._clear_junctions()
      self.path = self.fork_hold = self.exit_hold = None
      self.curves, self.curve_blocked = [], False
      self.reset_time = timestamp
      return
    if 0 < offset <= MAX_OFFSET_M and abs(angle) < BRANCH_MAX_ANGLE:
      self._branch(timestamp, distance + offset, angle, lane_fow, route_frame=True)
    if not (0 < offset <= MAX_OFFSET_M and abs(angle) <= MAX_TURN_ANGLE):
      return
    target = distance + offset
    ring, ring_exit = self._ring_node(timestamp, target, lane_fow & 0xF)
    # A roundabout entered with a turn is also left with one: its right exit counts at any angle.
    turn = abs(angle) >= MIN_TURN_ANGLE or (ring_exit and angle > 0 and self._ring_point(ring, False))
    # Without a turn angle the entry alone announces the roundabout, until one of its nodes has one (owner decision
    # 2026-12-27; recorded: entry 38, exit 44 degrees). Never a turn.
    flat = not turn and ring is not None and not ring_exit
    created = timestamp
    if flat:
      if ring["entered"] or any(p["ring"] is ring for p in self.points):
        return
    elif not turn:
      return
    elif ring is not None:
      announced = [p for p in self.points if p["flat"] and p["ring"] is ring]
      if announced:
        created = announced[0]["created"]  # one roundabout: no gap when the node with the turn takes over
        self.points.remove(announced[0])
    side = ROUNDABOUT if flat else turn_side(angle)
    if ring is not None and self._ring_point(ring, ring_exit):
      return  # one point for the entry and one for the exit; each ring node repeats like any other
    # A repeated horizon frame never moves a turn with the car; a nearby
    # contradictory direction invalidates the point instead of picking one.
    near = next((p for p in self.points if ring is None is p["ring"] and abs(p["target"] - target) < SAME_POINT_M), None)
    if near is not None:
      if near["side"] != side:
        near["side"] = 0
      return
    point = {"target": target, "side": side, "angle": angle, "created": created, "passed": None,
             "ring": ring, "ring_exit": ring_exit, "flat": flat}
    for other in self.points:
      # Two sharp nearby turns may be a U-turn or compound junction: not two city turns. A roundabout's own
      # entry and exit are neither, nor is a flat roundabout beside a turn.
      if flat or other["flat"]:
        continue
      if (abs(other["target"] - target) < COMPOUND_M and abs(other["angle"] + angle) > COMPOUND_ANGLE and
          (ring is None or other["ring"] is not ring)):
        other["side"] = point["side"] = 0
    self.points.append(point)
    self.points.sort(key=lambda p: p["target"])
    del self.points[MAX_POINTS:]

  def _ring_point(self, ring, ring_exit):
    return any(p["ring"] is ring and p["ring_exit"] == ring_exit and not p["flat"] for p in self.points)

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
