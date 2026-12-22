"""Right shoulder from modelV2 (outer lane line, road edge) and the front radar tracks.

Distances are in the car frame: x forward, y to the right (modelV2). Radar yRel is positive to the left.
The 2.5 m width is a design minimum, not a proof of safety: the width must also hold along the whole stop length and
over CONFIRM_DIST_M driven, the model must be sure of both borders, the outer line must be a white solid line of the
rightmost lane, and the space must be verified free. The radar only shows vehicles and structures. No sensor of this
car confirms that people or debris are absent, so Shoulder.unverified stays set unless a caller provides that proof.
"""
from dataclasses import dataclass, field
import math

from openpilot.selfdrive.carrot.esa.const import (
  BARRIER_CLEARANCE_M, CONFIRM_DIST_M, ENTRY_SPEED, LINE_CLEARANCE_M, MAX_CURVATURE, MAX_EDGE_STD_M, MAX_FAR_LINE_PROB,
  MAX_LINE_STD_M, MAX_WIDTH_CHANGE_M, MAX_WIDTH_M, MIN_LINE_PROB, MIN_WIDTH_M, MIRROR_MARGIN_M, MODEL_RANGE_M,
  NOISE_DIST_M, OBSTACLE_AFTER_M, OBSTACLE_MARGIN_M, STD_NOISE_M, STOP_DECEL, STOP_MARGIN_M, STOP_REACTION_S, VEHICLE_WIDTH_M,
  WIDTH_NOISE_M)

GRID_M = tuple(float(x) for x in range(0, 100, 10)) + (MODEL_RANGE_M,)
OBSTACLE_MIN_X_M = 5.0
MOVING_HOLD_S = 1.0              # a moving object once seen stays for this long, a standing one until it is passed
STANDING_SPEED = 2.0
SAME_OBJECT_M = 5.0
OUTSIDE_CONFIRM_S = 0.5
WHITE_SOLID = 11
HALF_WIDTH_M = VEHICLE_WIDTH_M / 2 + MIRROR_MARGIN_M


def interp(x: float, xs, ys) -> float:
  if x <= xs[0]:
    return float(ys[0])
  for i in range(1, len(xs)):
    if x <= xs[i]:
      k = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
      return float(ys[i - 1] + k * (ys[i] - ys[i - 1]))
  return float(ys[-1])


def stop_distance(v: float) -> float:
  return v * STOP_REACTION_S + v * v / (2 * STOP_DECEL) + STOP_MARGIN_M


def entry_speed_for(length: float) -> float:
  """Highest speed that still stops within `length`, at most the design entry speed."""
  room = length - STOP_MARGIN_M
  if room <= 0:
    return 0.0
  v = STOP_DECEL * (-STOP_REACTION_S + math.sqrt(STOP_REACTION_S ** 2 + 2 * room / STOP_DECEL))
  return min(max(0.0, v), ENTRY_SPEED)


@dataclass(frozen=True)
class RoadGeometry:
  """One modelV2 frame on GRID_M. right_line: outer line of the ego lane; edge: right road edge."""
  valid: bool = False
  right_line: tuple = ()
  edge: tuple = ()
  line_prob: float = 0.0
  line_std: float = 9.9
  far_line_prob: float = 0.0     # laneLineProbs[3]: a line beyond the ego lane's right line
  far_line: float = 0.0          # its lateral distance from the right line at the car
  edge_std: float = 9.9
  curvature: float = 0.0


@dataclass(frozen=True)
class Track:
  x: float
  y: float      # + right
  v: float      # over ground, m/s
  id: int = 0   # liveTracks trackId


@dataclass(frozen=True)
class Shoulder:
  reason: str = 'edgeUnknown'    # first failed geometry check, '' when the shape qualifies
  width: float = 0.0             # at the car
  width_min: float = 0.0         # along the stop length
  width_change: float = 0.0
  confidence: float = 0.0        # 0..1, from the road-edge and line deviation
  confirmed: float = 0.0         # m driven with the shape qualified
  obstacles: tuple = ()          # (x from, x to, over-ground speed)
  free_from: float = 0.0         # nearest free part that fits the stop, m ahead (free_length 0: none in sight)
  free_length: float = 0.0
  unverified: bool = True        # nothing proves the space free of people and debris
  target_offset: float = 0.0     # wanted car centre, m right of the outer line
  clearance: float = 0.0         # mirror to road edge at target_offset

  @property
  def shape_ok(self) -> bool:
    return self.reason == ''


def lateral_target(width: float) -> tuple[float, float]:
  """Shoulder centre, moved toward the lane line when the road edge would be closer than wanted, but never so far
  that the mirror crosses the line."""
  center = width / 2
  offset = min(center, width - BARRIER_CLEARANCE_M - HALF_WIDTH_M)
  offset = max(offset, HALF_WIDTH_M + LINE_CLEARANCE_M)
  return offset, width - offset - HALF_WIDTH_M


def shape_reason(road: RoadGeometry, line_type: int, needed: float) -> tuple[str, float, float, float]:
  """(reason, width at the car, narrowest, change) of the strip between the outer line and the road edge."""
  if not road.valid or len(road.right_line) != len(GRID_M) or len(road.edge) != len(GRID_M):
    return 'edgeUnknown', 0.0, 0.0, 0.0
  widths = [e - r for e, r in zip(road.edge, road.right_line, strict=True)]
  if not all(math.isfinite(w) for w in widths):
    return 'edgeUnknown', 0.0, 0.0, 0.0
  span = [w for x, w in zip(GRID_M, widths, strict=True) if x <= needed + 10.0]
  low, change = min(span), max(span) - min(span)
  reason = ''
  if road.far_line_prob >= MAX_FAR_LINE_PROB:
    reason = 'notRightmost'
  elif road.line_prob < MIN_LINE_PROB or road.line_std > MAX_LINE_STD_M or line_type < 0:
    reason = 'laneInfoLost'
  elif line_type != WHITE_SOLID:
    reason = 'notRightmost' if line_type % 10 == 0 else 'lineUnknown'
  elif max(span) > MAX_WIDTH_M:
    reason = 'tooWide'
  elif low < MIN_WIDTH_M:
    reason = 'narrow'
  elif road.edge_std > MAX_EDGE_STD_M:
    reason = 'edgeUnknown'
  elif change > MAX_WIDTH_CHANGE_M:
    reason = 'widthChange'
  elif abs(road.curvature) > MAX_CURVATURE:
    reason = 'curve'
  elif needed > MODEL_RANGE_M:
    reason = 'stopSpace'
  return reason, widths[0], low, change


@dataclass
class SeenObject:
  id: int
  time: float                          # last measured inside the strip
  x: float
  v: float
  outside: float = 0.0                 # s, the same track has measured it outside the strip for


@dataclass
class ShoulderMonitor:
  confirmed: float | None = None            # metres driven beside a good shoulder
  good_odo: float = -math.inf
  seen: list = field(default_factory=list)  # SeenObject
  last_time: float = 0.0

  def _objects(self, road: RoadGeometry, tracks, now: float, moved: float) -> list[tuple[float, float, float]]:
    """Radar objects between the outer line and the road edge, merged to (from, to, speed). A track on the road edge
    itself is the guardrail; one inside the strip is an obstacle whether it moves or not. The radar loses a standing
    car before we are past it, so it stays at its place on the road until it is OBSTACLE_AFTER_M behind. A sign post
    behind the guardrail reads up to 2 m too near from afar: only the same track, measured outside from nearer for
    OUTSIDE_CONFIRM_S, takes an obstacle back."""
    dt = max(0.0, now - self.last_time)
    for item in self.seen:
      item.x += item.v * dt - moved
    self.seen = [item for item in self.seen if -OBSTACLE_AFTER_M < item.x <= MODEL_RANGE_M and
                 (abs(item.v) < STANDING_SPEED or now - item.time <= MOVING_HOLD_S)]
    for track in tracks:
      if not OBSTACLE_MIN_X_M <= track.x <= MODEL_RANGE_M:
        continue
      line, edge = interp(track.x, GRID_M, road.right_line), interp(track.x, GRID_M, road.edge)
      margin = 0.3 if track.x < 60 else 0.8  # lateral radar and model error grow with the distance
      inside = line - 0.2 < track.y < edge - margin
      # The radar gives a free id to the next object: far from where this one must be now, it is another one.
      item = next((s for s in self.seen if s.id == track.id and abs(s.x - track.x) < SAME_OBJECT_M), None)
      if item is None:
        if not inside:
          continue
        item = SeenObject(track.id, now, track.x, track.v)
        self.seen.append(item)
      item.time, item.outside = (now, 0.0) if inside else (item.time, item.outside + dt)
      item.x, item.v = track.x, track.v
    self.seen = [item for item in self.seen if item.outside < OUTSIDE_CONFIRM_S]
    objects = []
    for item in sorted(self.seen, key=lambda item: item.x):
      if objects and item.x - objects[-1][1] <= 10.0:
        objects[-1] = (objects[-1][0], item.x, min(objects[-1][2], item.v))
      else:
        objects.append((item.x, item.x, item.v))
    return objects

  def update(self, road: RoadGeometry, line_type: int, tracks, *, radar_ok: bool, verified_clear: bool,
             v_ego: float, now: float, odo: float, moved: float) -> Shoulder:
    v_entry = min(v_ego, ENTRY_SPEED)
    needed = stop_distance(v_entry)
    reason, width, low, change = shape_reason(road, line_type, needed)
    # Model noise of a few centimetres does not restart the confirmation, it only holds the entry meanwhile.
    noise = (reason == 'narrow' and low >= MIN_WIDTH_M - WIDTH_NOISE_M or
             reason == 'edgeUnknown' and low >= MIN_WIDTH_M and road.edge_std <= MAX_EDGE_STD_M + STD_NOISE_M)
    if not reason:
      self.confirmed, self.good_odo = 0.0 if self.confirmed is None else self.confirmed + moved, odo
    elif not noise or odo - self.good_odo > NOISE_DIST_M:
      self.confirmed = None
    if not road.valid or reason in ('notRightmost', 'laneInfoLost'):
      # No shoulder beside us: what the radar sees there is traffic.
      self.seen.clear()
      self.last_time = now
      return Shoulder(reason=reason, width=width, width_min=low, width_change=change)
    confirmed = self.confirmed or 0.0
    if not reason and confirmed < CONFIRM_DIST_M:
      reason = 'confirming'
    objects = self._objects(road, tracks, now, moved) if len(road.edge) == len(GRID_M) else []
    self.last_time = now
    # Free parts of the strip: before, between and after the objects, up to where the borders are known.
    start, best = 0.0, (0.0, 0.0)
    for first, last, _v in [*objects, (MODEL_RANGE_M + OBSTACLE_MARGIN_M, math.inf, 0.0)]:
      length = first - OBSTACLE_MARGIN_M - start
      if length >= needed and best[1] == 0.0:
        best = (start, length)
      start = max(0.0, last + OBSTACLE_AFTER_M)
    offset, clearance = lateral_target(low)
    deviation = max(road.edge_std / (2 * MAX_EDGE_STD_M), road.line_std / (2 * MAX_LINE_STD_M))
    return Shoulder(reason=reason, width=width, width_min=low, width_change=change, confidence=max(0.0, 1.0 - deviation),
                    confirmed=confirmed, obstacles=tuple(objects), free_from=best[0], free_length=best[1],
                    unverified=not (verified_clear and radar_ok), target_offset=offset, clearance=clearance)
