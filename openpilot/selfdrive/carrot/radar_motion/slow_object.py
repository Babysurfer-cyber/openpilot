"""Slow moving object in the ego lane that the vision model does not report as a lead.

A cyclist or a slow vehicle that only the radars see is never selected as a
lead: vision-anchored matching needs the camera, the cut-in tracker needs an
outside-lane history, and the radar-only stationary alert accepts stopped
objects only. This detector looks for a front radar object that

* moves at 8-40 km/h in our direction and that we are closing in on,
* is also seen by a corner radar or by the stock SCC, and
* is inside our lane, measured between the lane lines at the object's distance.

Where another lane lies beyond a line, the object has to be 0.7 m inside that
line: cars in the next lane reach over it or are measured on it. Where the road
edge follows right behind the line (tunnel wall, kerb) there is no next lane,
and an object riding on the line counts as inside.

Every car we follow fulfils this too, so an object is reported only while the
planner has no lead for it: it was not a lead for a moment although it is still
in our lane and still getting closer. DPathRadarD publishes and logs a reported
object and, in apply mode, offers it as leadTwo. Objects at 40-60 km/h are
logged for reference only.
"""

from __future__ import annotations

import math
from bisect import bisect_left
from collections.abc import Callable, Iterable, Sequence
from dataclasses import asdict, dataclass, replace
from typing import Any

RADAR_TO_CAMERA_M = 1.52
KPH = 1.0 / 3.6

# Start conditions.
MIN_V_EGO_MPS = 20.0 * KPH
MAX_STEERING_DEG = 45.0
MIN_V_OBJECT_MPS = 8.0 * KPH
MAX_V_OBJECT_MPS = 40.0 * KPH
REFERENCE_MAX_V_OBJECT_MPS = 60.0 * KPH
MIN_CLOSING_SPEED_MPS = 0.8
MIN_D_M = 2.0
MAX_D_M = 70.0
CONFIRM_S = 0.5
SUPPORT_TAU_S = 0.5
MIN_SUPPORT = 0.3

# A corner radar or stock SCC return of the same object.
SUPPORT_MAX_D_DELTA_M = 4.0
SUPPORT_MAX_V_DELTA_MPS = 2.0
SUPPORT_MAX_Y_DELTA_M = 1.8

# Inside the lane.
MIN_LINE_PROB = 0.5
MIN_LANE_WIDTH_M = 2.5
MAX_LANE_WIDTH_M = 4.2
LINE_MARGIN_M = 0.7
EDGE_LINE_MARGIN_M = -0.15
HOLD_LINE_MARGIN_M = -0.3
HOLD_EDGE_LINE_MARGIN_M = -0.5
EDGE_MAX_BEYOND_LINE_M = 1.5
EDGE_MAX_STD_M = 1.0

# Track continuity, and taking over a re-created front track of the same object.
MAX_SAMPLE_GAP_S = 0.3
MAX_D_ERROR_M = 1.5
MAX_Y_JUMP_M = 0.8
MAX_V_JUMP_MPS = 1.5
HANDOVER_MAX_D_M = 3.0
HANDOVER_MAX_Y_M = 1.0
HANDOVER_MAX_V_MPS = 1.5

# A confirmed object is kept until it leaves the lane, is lost or drives away.
# It may slow down or stop meanwhile.
LOST_S = 0.5
OUTSIDE_S = 0.5
LANE_UNKNOWN_S = 1.0
# Without lane lines (junction, worn paint) a near object straight ahead is still in our way.
NO_LANE_MAX_D_M = 30.0
NO_LANE_MAX_Y_M = 1.8
HOLD_MAX_D_M = 80.0
HOLD_MIN_D_M = 0.5
HOLD_MIN_V_OBJECT_MPS = -1.0
HOLD_MAX_V_OBJECT_MPS = 70.0 * KPH

# The planner already handles it: a lead not beyond the object and not faster.
KNOWN_LEAD_MAX_BEYOND_M = 4.0
KNOWN_LEAD_MAX_FASTER_MPS = 2.5
REPORT_UNKNOWN_S = 0.5   # not a lead this long: report the object
RELEASE_KNOWN_S = 3.0    # a lead this long: the normal lead selection has it
SAME_LEAD_MAX_D_M = 4.0
SAME_LEAD_MAX_V_MPS = 2.5
COMFORT_BRAKE_MPS2 = 2.5
LEAD_A_LEAD_TAU_S = 1.5

# The same place shortly after an object was dropped is still the same object.
RESUME_S = 5.0
RESUME_MAX_D_M = 6.0

FRONT = "frontRadar"
SCC = "scc"
BAND_ALERT = "alert"
BAND_REFERENCE = "reference"


@dataclass(frozen=True)
class SlowPoint:
  source: str
  track_id: int
  d_rel: float
  y_rel: float  # left positive
  v_rel: float
  v_object: float


@dataclass(frozen=True)
class LaneGeometry:
  """Ego lane lines and road edges over the distance from the camera, right positive."""
  x: tuple[float, ...]
  left: tuple[float, ...]
  right: tuple[float, ...]
  edge_left: tuple[float, ...]
  edge_right: tuple[float, ...]
  line_prob: float
  edge_left_std: float
  edge_right_std: float


@dataclass(frozen=True)
class LanePosition:
  to_left_m: float   # from the left line to the object, positive inside
  to_right_m: float  # from the object to the right line, positive inside
  edge_left: bool    # the road ends right behind the left line
  edge_right: bool

  def inside(self, margin: float, edge_margin: float) -> bool:
    return (self.to_left_m >= (edge_margin if self.edge_left else margin)
            and self.to_right_m >= (edge_margin if self.edge_right else margin))


@dataclass(frozen=True)
class SlowObjectRecord:
  kind: str  # "start" or "end"
  object_id: int
  band: str
  track_id: int
  d_rel: float
  v_object_kph: float
  v_ego_kph: float
  to_left_m: float
  to_right_m: float
  edge_left: bool
  edge_right: bool
  corner: bool
  scc: bool
  stock_accel: float | None  # what the stock SCC would request now, m/s2
  # "end" only
  held_s: float = 0.0
  min_d_rel: float = 0.0
  min_stock_accel: float | None = None
  stock_brake_s: float | None = None   # first stock request at or below -0.3 m/s2, s after the start
  driver_brake_s: float | None = None  # first driver braking, s after the start
  reason: str = ""

  def log_fields(self) -> dict[str, Any]:
    return {key: round(value, 2) if isinstance(value, float) else value for key, value in asdict(self).items()}


STOCK_BRAKE_MPS2 = -0.3


@dataclass
class _Track:
  point: SlowPoint
  time_s: float
  support: float
  inside_since_s: float | None = None


@dataclass
class _Object:
  object_id: int
  band: str
  key: int
  point: SlowPoint
  last_seen_s: float
  last_inside_s: float
  last_lane_s: float
  position: LanePosition
  corner: bool
  scc: bool
  known_lead: bool
  known_changed_s: float
  strictly_inside: bool = True
  reported_s: float | None = None
  min_d_rel: float = math.inf
  min_stock_accel: float | None = None
  stock_brake_s: float | None = None
  driver_brake_s: float | None = None


def points_from_live_tracks(points: Iterable[Any]) -> tuple[SlowPoint, ...]:
  result = []
  for point in points:
    if not bool(getattr(point, "measured", False)):
      continue
    source = str(getattr(point, "radarSource", "")).rsplit(".", 1)[-1]
    if source not in (FRONT, SCC) and not source.startswith("corner"):
      continue
    values = tuple(float(getattr(point, name, math.nan)) for name in ("dRel", "yRel", "vRel", "vLead"))
    if all(math.isfinite(v) for v in values) and 0.0 < values[0] <= HOLD_MAX_D_M + SUPPORT_MAX_D_DELTA_M:
      result.append(SlowPoint(source, int(getattr(point, "trackId", -1)), *values))
  return tuple(result)


def lane_geometry_from_model(model: Any) -> LaneGeometry | None:
  """The ego lane of modelV2, or None when it cannot be used (lane change, missing data)."""
  if str(getattr(getattr(model, "meta", None), "laneChangeState", "off")) != "off":
    return None
  lines, probs = getattr(model, "laneLines", ()), getattr(model, "laneLineProbs", ())
  edges, stds = getattr(model, "roadEdges", ()), getattr(model, "roadEdgeStds", ())
  if len(lines) < 3 or len(probs) < 3 or len(edges) < 2 or len(stds) < 2:
    return None
  x = tuple(lines[1].x)
  curves = tuple(tuple(curve.y) for curve in (lines[1], lines[2], edges[0], edges[1]))
  if len(x) < 2 or any(len(curve) != len(x) for curve in curves):
    return None
  return LaneGeometry(x, *curves, float(min(probs[1], probs[2])), float(stds[0]), float(stds[1]))


def _at(xs: Sequence[float], ys: Sequence[float], x: float) -> float:
  if not xs[0] <= x <= xs[-1]:
    return math.nan
  i = min(max(bisect_left(xs, x), 1), len(xs) - 1)
  span = xs[i] - xs[i - 1]
  return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / span if span > 0.0 else math.nan


def lane_position(lane: LaneGeometry | None, d_rel: float, y_rel: float) -> LanePosition | None:
  """Where the object is between the lines at its own distance, or None when the lane is not reliable there."""
  if lane is None or not lane.line_prob >= MIN_LINE_PROB:
    return None
  x = d_rel + RADAR_TO_CAMERA_M
  left, right = _at(lane.x, lane.left, x), _at(lane.x, lane.right, x)
  if not MIN_LANE_WIDTH_M <= right - left <= MAX_LANE_WIDTH_M:
    return None
  y = -y_rel
  beyond_left = left - _at(lane.x, lane.edge_left, x)
  beyond_right = _at(lane.x, lane.edge_right, x) - right
  return LanePosition(
    y - left, right - y,
    beyond_left < EDGE_MAX_BEYOND_LINE_M and lane.edge_left_std < EDGE_MAX_STD_M,
    beyond_right < EDGE_MAX_BEYOND_LINE_M and lane.edge_right_std < EDGE_MAX_STD_M,
  )


def _obstacle(d_rel: float, v_lead: float) -> float:
  return d_rel + max(v_lead, 0.0) ** 2 / (2.0 * COMFORT_BRAKE_MPS2)


def _active(lead: dict[str, Any] | None) -> bool:
  return bool(lead) and bool(lead.get("status", True))


def lead_is_known(leads: Iterable[dict[str, Any] | None], point: SlowPoint) -> bool:
  """Whether the planner already slows down for this object or for something nearer and as slow."""
  return any(
    _active(lead) and float(lead["dRel"]) < point.d_rel + KNOWN_LEAD_MAX_BEYOND_M
    and float(lead["vLead"]) < point.v_object + KNOWN_LEAD_MAX_FASTER_MPS
    for lead in leads
  )


def merge_lead_two(
  slow_lead: dict[str, Any] | None, lead_one: dict[str, Any] | None, lead_two: dict[str, Any] | None,
) -> dict[str, Any] | None:
  """The leadTwo to publish: the slow object only when it is not leadOne and limits us more than leadTwo."""
  if slow_lead is None:
    return lead_two
  d_rel, v_lead = float(slow_lead["dRel"]), float(slow_lead["vLead"])
  if (_active(lead_one) and abs(float(lead_one["dRel"]) - d_rel) < SAME_LEAD_MAX_D_M
      and abs(float(lead_one["vLead"]) - v_lead) < SAME_LEAD_MAX_V_MPS):
    return lead_two
  if _active(lead_two) and _obstacle(float(lead_two["dRel"]), float(lead_two["vLead"])) <= _obstacle(d_rel, v_lead):
    return lead_two
  return slow_lead


class SlowObjectDetector:
  def __init__(self) -> None:
    self._tracks: dict[int, _Track] = {}
    self._last_time_s: float | None = None
    self._object: _Object | None = None
    self._ended: tuple[float, _Object] | None = None
    self._next_id = 1

  @property
  def object(self) -> _Object | None:
    """The reported object, alert band only."""
    obj = self._object
    return obj if obj is not None and obj.reported_s is not None and obj.band == BAND_ALERT else None

  def reset(self) -> list[SlowObjectRecord]:
    records = self._drop(self._last_time_s, 0.0, None, "reset")
    self._tracks.clear()
    self._last_time_s = None
    self._ended = None
    return records

  def update(
    self,
    time_s: float,
    v_ego: float,
    steering_deg: float,
    blinker: bool,
    points: tuple[SlowPoint, ...],
    lane: Callable[[], LaneGeometry | None],
    leads: tuple[dict[str, Any] | None, ...] = (),
    stock_accel: float | None = None,
    driver_brake: bool = False,
  ) -> list[SlowObjectRecord]:
    """Returns the records of this frame. `lane` is called only when an object has to be placed in it."""
    if not all(math.isfinite(v) for v in (time_s, v_ego, steering_deg)):
      return self.reset()
    records: list[SlowObjectRecord] = []
    if self._last_time_s is not None:
      if time_s == self._last_time_s:
        return records
      if not 0.0 < time_s - self._last_time_s <= MAX_SAMPLE_GAP_S:
        records += self.reset()
    self._last_time_s = time_s

    geometry: list[LaneGeometry | None] = []

    def place(point: SlowPoint) -> LanePosition | None:
      if not geometry:
        geometry.append(lane())
      return lane_position(geometry[0], point.d_rel, self._lateral(point, points))

    ready = self._update_tracks(time_s, v_ego, points, place, not blinker and abs(steering_deg) <= MAX_STEERING_DEG)
    if self._object is not None:
      reason = self._follow(time_s, points, place)
      if reason is not None:
        records += self._drop(time_s, v_ego, stock_accel, reason)
    if ready:
      point = min(ready, key=lambda p: p.d_rel)
      current = self._object
      replaces = current is not None and point.track_id != current.key and (
        point.d_rel < current.point.d_rel - HANDOVER_MAX_D_M or current.band == BAND_REFERENCE)
      if current is None or (replaces and self._band(point) == BAND_ALERT):
        records += self._drop(time_s, v_ego, stock_accel, "nearer object")
        position = place(point)
        if position is not None:
          self._object = self._new_object(time_s, point, position, points, leads)

    if self._object is not None and self._object.band == BAND_REFERENCE and self._object.point.v_object <= MAX_V_OBJECT_MPS:
      # It slowed into the alert band: a new object for the alert and the log.
      old = self._object
      records += self._drop(time_s, v_ego, stock_accel, "slowed down")
      self._object = replace(old, band=BAND_ALERT, reported_s=None, object_id=0, min_d_rel=math.inf,
                             min_stock_accel=None, stock_brake_s=None, driver_brake_s=None)

    obj = self._object
    if obj is not None:
      known = lead_is_known(leads, obj.point)
      if known != obj.known_lead:
        obj.known_lead, obj.known_changed_s = known, time_s
      steady_s = time_s - obj.known_changed_s
      if obj.reported_s is None:
        if (not known and steady_s >= REPORT_UNKNOWN_S - 1e-6 and obj.last_seen_s == time_s and obj.strictly_inside
            and obj.point.v_rel <= -MIN_CLOSING_SPEED_MPS):
          records.append(self._report(time_s, v_ego, obj, stock_accel))
      elif known and steady_s >= RELEASE_KNOWN_S:
        records.append(self._end(time_s, v_ego, stock_accel, "became a lead"))
      if obj.reported_s is not None:
        obj.min_d_rel = min(obj.min_d_rel, obj.point.d_rel)
        if stock_accel is not None:
          obj.min_stock_accel = stock_accel if obj.min_stock_accel is None else min(obj.min_stock_accel, stock_accel)
          if obj.stock_brake_s is None and stock_accel <= STOCK_BRAKE_MPS2:
            obj.stock_brake_s = time_s - obj.reported_s
        if obj.driver_brake_s is None and driver_brake:
          obj.driver_brake_s = time_s - obj.reported_s
    return records

  def lead(self) -> dict[str, Any] | None:
    """The reported object as a lead for the planner."""
    obj = self.object
    if obj is None:
      return None
    v_lead = max(obj.point.v_object, 0.0)
    return {
      "dRel": obj.point.d_rel, "yRel": obj.point.y_rel, "dPath": obj.point.y_rel, "vRel": obj.point.v_rel, "aRel": 0.0,
      "vLead": v_lead, "vLeadK": v_lead, "aLead": 0.0, "aLeadK": 0.0, "aLeadTau": LEAD_A_LEAD_TAU_S, "jLead": 0.0,
      "vLat": 0.0, "status": True, "fcw": False, "modelProb": 0.0, "radar": True, "radarTrackId": obj.point.track_id,
      "radarSource": FRONT, "score": 0.0,
    }

  @staticmethod
  def _band(point: SlowPoint) -> str:
    return BAND_ALERT if point.v_object <= MAX_V_OBJECT_MPS else BAND_REFERENCE

  @staticmethod
  def _support(point: SlowPoint, points: tuple[SlowPoint, ...]) -> tuple[SlowPoint | None, bool]:
    """The nearest corner return of the same object, and whether the stock SCC reports it."""
    same = [other for other in points if other.source != FRONT
            and abs(other.d_rel - point.d_rel) <= SUPPORT_MAX_D_DELTA_M
            and abs(other.v_object - point.v_object) <= SUPPORT_MAX_V_DELTA_MPS]
    corners = [other for other in same if other.source != SCC and abs(other.y_rel - point.y_rel) <= SUPPORT_MAX_Y_DELTA_M]
    return min(corners, key=lambda o: abs(o.d_rel - point.d_rel), default=None), any(o.source == SCC for o in same)

  def _lateral(self, point: SlowPoint, points: tuple[SlowPoint, ...]) -> float:
    # The corner radar measures the lateral position better than the front radar.
    corner, _ = self._support(point, points)
    return point.y_rel if corner is None else corner.y_rel

  def _update_tracks(
    self, time_s: float, v_ego: float, points: tuple[SlowPoint, ...],
    place: Callable[[SlowPoint], LanePosition | None], quiet: bool,
  ) -> list[SlowPoint]:
    """Age the candidate front tracks; returns those that fulfil every start condition now."""
    ready = []
    for point in points:
      if point.source != FRONT:
        continue
      track = self._tracks.get(point.track_id)
      dt = time_s - track.time_s if track is not None else 0.0
      if track is not None and (
        dt > MAX_SAMPLE_GAP_S or abs(point.d_rel - track.point.d_rel - track.point.v_rel * dt) > MAX_D_ERROR_M
        or abs(point.y_rel - track.point.y_rel) > MAX_Y_JUMP_M
        or abs(point.v_object - track.point.v_object) > MAX_V_JUMP_MPS
      ):
        track = None
      if not (MIN_V_OBJECT_MPS <= point.v_object <= REFERENCE_MAX_V_OBJECT_MPS and MIN_D_M <= point.d_rel <= MAX_D_M):
        self._tracks.pop(point.track_id, None)
        continue
      corner, scc = self._support(point, points)
      seen = 1.0 if corner is not None or scc else 0.0
      if track is None:
        track = self._tracks[point.track_id] = _Track(point, time_s, 0.0)
        dt = 0.05
      gain = 1.0 - math.exp(-dt / SUPPORT_TAU_S)
      track.support += gain * (seen - track.support)
      track.point, track.time_s = point, time_s
      good = (quiet and v_ego >= MIN_V_EGO_MPS and point.v_rel <= -MIN_CLOSING_SPEED_MPS
              and track.support >= MIN_SUPPORT)
      position = place(point) if good else None
      if position is None or not position.inside(LINE_MARGIN_M, EDGE_LINE_MARGIN_M):
        track.inside_since_s = None
        continue
      if track.inside_since_s is None:
        track.inside_since_s = time_s
      if time_s - track.inside_since_s >= CONFIRM_S - 1e-6:
        ready.append(point)
    self._tracks = {key: track for key, track in self._tracks.items() if time_s - track.time_s <= MAX_SAMPLE_GAP_S}
    return ready

  def _follow(
    self, time_s: float, points: tuple[SlowPoint, ...], place: Callable[[SlowPoint], LanePosition | None],
  ) -> str | None:
    """Update the followed object. Returns why it ended, or None."""
    obj = self._object
    assert obj is not None
    dt = time_s - obj.last_seen_s
    d_expected = obj.point.d_rel + obj.point.v_rel * dt

    def matches(point: SlowPoint, max_d: float, max_y: float, max_v: float) -> bool:
      return (abs(point.d_rel - d_expected) <= max_d and abs(point.y_rel - obj.point.y_rel) <= max_y
              and abs(point.v_object - obj.point.v_object) <= max_v)

    fronts = [p for p in points if p.source == FRONT]
    seen = next((p for p in fronts if p.track_id == obj.key
                 and matches(p, MAX_D_ERROR_M, MAX_Y_JUMP_M, MAX_V_JUMP_MPS)), None)
    if seen is None:
      # The radar re-creates tracks: take over a front return at the same place.
      near = [p for p in fronts if matches(p, HANDOVER_MAX_D_M, HANDOVER_MAX_Y_M, HANDOVER_MAX_V_MPS)]
      seen = min(near, key=lambda p: abs(p.d_rel - d_expected) + abs(p.y_rel - obj.point.y_rel), default=None)
    if seen is None:
      return "track lost" if dt > LOST_S else None
    obj.key, obj.point, obj.last_seen_s = seen.track_id, seen, time_s
    corner, scc = self._support(seen, points)
    obj.corner, obj.scc = obj.corner or corner is not None, obj.scc or scc
    position = place(seen)
    obj.strictly_inside = position is not None and position.inside(LINE_MARGIN_M, EDGE_LINE_MARGIN_M)
    if position is not None:
      obj.position, obj.last_lane_s = position, time_s
      if position.inside(HOLD_LINE_MARGIN_M, HOLD_EDGE_LINE_MARGIN_M):
        obj.last_inside_s = time_s
    elif seen.d_rel <= NO_LANE_MAX_D_M and abs(self._lateral(seen, points)) <= NO_LANE_MAX_Y_M:
      obj.last_lane_s = obj.last_inside_s = time_s
    if time_s - obj.last_lane_s > LANE_UNKNOWN_S:
      return "lane unknown"
    if position is not None and time_s - obj.last_inside_s > OUTSIDE_S:
      return "left the lane"
    if seen.d_rel < HOLD_MIN_D_M:
      return "alongside"
    if seen.d_rel > HOLD_MAX_D_M or seen.v_object > HOLD_MAX_V_OBJECT_MPS:
      return "drove away"
    if seen.v_object < HOLD_MIN_V_OBJECT_MPS:
      return "oncoming"
    return None

  def _new_object(
    self, time_s: float, point: SlowPoint, position: LanePosition, points: tuple[SlowPoint, ...],
    leads: tuple[dict[str, Any] | None, ...],
  ) -> _Object:
    corner, scc = self._support(point, points)
    # An object found now that is no lead has not been one while it was confirmed either.
    known = lead_is_known(leads, point)
    return _Object(0, self._band(point), point.track_id, point, time_s, time_s, time_s, position, corner is not None, scc,
                   known, time_s if known else -math.inf)

  def _report(self, time_s: float, v_ego: float, obj: _Object, stock_accel: float | None) -> SlowObjectRecord:
    if self._ended is not None:
      ended_s, old = self._ended
      dt = time_s - ended_s
      if (dt <= RESUME_S and old.band == obj.band
          and abs(old.point.d_rel + old.point.v_rel * dt - obj.point.d_rel) <= RESUME_MAX_D_M
          and abs(old.point.v_object - obj.point.v_object) <= SAME_LEAD_MAX_V_MPS):
        obj.object_id = old.object_id
    if obj.object_id == 0:
      obj.object_id = self._next_id
      self._next_id += 1
    obj.reported_s = time_s
    return self._record("start", obj, v_ego, stock_accel)

  def _drop(self, time_s: float | None, v_ego: float, stock_accel: float | None, reason: str) -> list[SlowObjectRecord]:
    """Stop following the object; the end record if it was reported."""
    obj = self._object
    records = [self._end(time_s, v_ego, stock_accel, reason)] if obj is not None and obj.reported_s is not None else []
    self._object = None
    return records

  def _end(self, time_s: float | None, v_ego: float, stock_accel: float | None, reason: str) -> SlowObjectRecord:
    obj = self._object
    assert obj is not None and obj.reported_s is not None
    end_s = time_s if time_s is not None else obj.last_seen_s
    record = replace(
      self._record("end", obj, v_ego, stock_accel), held_s=end_s - obj.reported_s, min_d_rel=obj.min_d_rel,
      min_stock_accel=obj.min_stock_accel, stock_brake_s=obj.stock_brake_s, driver_brake_s=obj.driver_brake_s,
      reason=reason,
    )
    self._ended = (obj.last_seen_s, replace(obj))
    # Keep following it silently; the same number is used if it is reported again soon.
    obj.reported_s = obj.min_stock_accel = obj.stock_brake_s = obj.driver_brake_s = None
    obj.object_id, obj.min_d_rel = 0, math.inf
    return record

  @staticmethod
  def _record(kind: str, obj: _Object, v_ego: float, stock_accel: float | None) -> SlowObjectRecord:
    return SlowObjectRecord(
      kind, obj.object_id, obj.band, obj.point.track_id, obj.point.d_rel, obj.point.v_object * 3.6, v_ego * 3.6,
      obj.position.to_left_m, obj.position.to_right_m, obj.position.edge_left, obj.position.edge_right,
      obj.corner, obj.scc, stock_accel,
    )
