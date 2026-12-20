"""Shadow-only detector for cars that push only their nose into the ego lane at low speed.

In stop-and-go traffic a car beside us often creeps its nose into our lane.
TrajectoryCutInEstimator misses many of these, because:

* the front radar tends to create, or re-create, the nose track already
  inside |y| 2.1 m, so the track never has the outside-lane history a cut-in
  needs;
* the corner radar sees the body side of that car moving in parallel at
  |y| 2.3-2.7 m, which the side-motion vetoes treat as a car passing beside us;
* a close front return needs vision support, and the vision model reports the
  nose only once it is about 1.5 m or less from our centre line;
* a creeping or briefly stopped car is below the 0.5 m/s moving-lead gate.

The rule below was chosen on 21 logged drives (3.3 h at or below 20 km/h).
It fired about 1 s, and up to 5 s, before the existing pipeline recognised
the car, with about 1.8 unconfirmed fires per hour. Between 20 and 30 km/h it
never fired earlier than the existing pipeline, so only fires at or below
20 km/h count. Candidates up to 30 km/h are reported as "reference" data
only.

In shadow mode the detector only reports. In apply mode a nose that also
moved at least 0.2 m inwards (halving the unconfirmed fires in the logs) is
held and offered as leadTwo until it is back beyond 1.8 m, moves ahead, comes
alongside or is lost, or a closer nose appears; DPathRadarD publishes it only when it is closer than
the existing leadTwo and is not leadOne.
"""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Iterable
from dataclasses import asdict, dataclass
from typing import Any

from openpilot.selfdrive.carrot.radar_motion.primary import VisionLead

FIRE_MAX_V_EGO_MPS = 20.0 / 3.6
REFERENCE_MAX_V_EGO_MPS = 30.0 / 3.6
MAX_STEERING_DEG = 40.0

# Candidate: a front radar point inside our lane, closer than leadOne.
NOSE_MIN_D_M = 1.0
NOSE_MAX_D_M = 8.0
NOSE_MAX_ABS_Y_M = 1.5
LEAD_ONE_MARGIN_M = 1.5
MIN_TRACK_AGE_S = 0.5

# The car must have moved within the history window (it may be stopped now),
# and it must not be coming towards us.
MIN_MOVING_SPEED_MPS = 0.5
MIN_OBJECT_SPEED_MPS = -0.5

# Body evidence: another return on the same side, where the side of the car
# whose nose this is would be.
BODY_MIN_ABS_Y_M = 1.8
BODY_MAX_ABS_Y_M = 3.2
BODY_MAX_D_DELTA_M = 4.0

# Objects we are about to pass quickly (roadside clutter at walking speed)
# are left out: distance / closing speed must be at least this long.
MIN_TIME_TO_REACH_S = 2.0
MIN_CLOSING_SPEED_MPS = 0.1

# Logged only: inward motion over the history window.
INWARD_MIN_M = 0.2

# Track continuity, as the logged rule evaluated it.
HISTORY_S = 2.5
MAX_SAMPLE_GAP_S = 0.3
MAX_Y_JUMP_M = 0.6
MAX_D_JUMP_M = 1.5
POINT_MIN_D_M = -1.0
POINT_MAX_D_M = 15.0
POINT_MAX_ABS_Y_M = 3.5

REFIRE_S = 10.0

# Apply mode: start only in the fire band, with inward motion; hold until the
# nose leaves the lane, moves ahead, comes alongside, or its track is lost.
HOLD_MAX_ABS_Y_M = 1.8
HOLD_MIN_D_M = 0.5
HOLD_MAX_D_M = 10.0
HANDOVER_MAX_D_DELTA_M = 1.5
HANDOVER_MAX_Y_DELTA_M = 0.6
HANDOVER_MAX_V_DELTA_MPS = 1.5
CLOSER_NOSE_MARGIN_M = 1.0
NOSE_LEAD_A_LEAD_TAU_S = 1.5

# Recognition: an existing lead or cut-in at the nose position.
RECOGNISED_MAX_D_DELTA_M = 1.5
RECOGNISED_MAX_Y_DELTA_M = 1.2
VISION_MIN_PROBABILITY = 0.5
VISION_MAX_D_DELTA_M = 2.5
VISION_MAX_Y_DELTA_M = 1.0

FRONT = "front"
CORNER = "corner"
BAND_FIRE = "fire"
BAND_REFERENCE = "reference"


@dataclass(frozen=True)
class NoseInPoint:
  sensor: str
  track_id: int
  d_rel: float
  y_rel: float
  v_rel: float


@dataclass(frozen=True)
class NoseInEvent:
  band: str
  track_id: int
  d_rel: float
  y_rel: float
  v_object: float
  moving_speed: float
  age_s: float
  inward_m: float
  inward: bool
  body: bool
  time_to_reach_s: float
  v_ego_kph: float
  steering_deg: float
  lead_one_d: float
  recognised: bool
  vision: bool

  def log_fields(self) -> dict[str, Any]:
    fields = asdict(self)
    for key, value in fields.items():
      if isinstance(value, float):
        fields[key] = round(value, 2)
    return fields


@dataclass(frozen=True)
class NoseInHoldChange:
  kind: str  # "start" or "end"
  track_id: int
  d_rel: float
  y_rel: float
  v_ego_kph: float
  held_s: float
  reason: str

  def log_fields(self) -> dict[str, Any]:
    fields = asdict(self)
    for key, value in fields.items():
      if isinstance(value, float):
        fields[key] = round(value, 2)
    return fields


@dataclass(frozen=True)
class _Candidate:
  point: NoseInPoint
  age_s: float
  moving_speed: float
  v_object: float
  time_to_reach_s: float
  inward_m: float


@dataclass
class _Hold:
  key: tuple[str, int]
  point: NoseInPoint
  v_lead: float
  since_s: float
  last_seen_s: float
  model_probability: float


@dataclass(frozen=True)
class _Sample:
  time_s: float
  d_rel: float
  y_rel: float
  v_rel: float
  v_ego: float


def sensor_kind(source: Any) -> str | None:
  name = str(source).rsplit(".", 1)[-1]
  if name == "frontRadar":
    return FRONT
  if name.startswith("corner"):
    return CORNER
  return None


def points_from_live_tracks(points: Iterable[Any]) -> tuple[NoseInPoint, ...]:
  result = []
  for point in points:
    if not bool(getattr(point, "measured", False)):
      continue
    sensor = sensor_kind(getattr(point, "radarSource", ""))
    if sensor is None:
      continue
    d_rel = float(getattr(point, "dRel", math.nan))
    y_rel = float(getattr(point, "yRel", math.nan))
    v_rel = float(getattr(point, "vRel", math.nan))
    if not all(math.isfinite(v) for v in (d_rel, y_rel, v_rel)):
      continue
    if not (POINT_MIN_D_M < d_rel < POINT_MAX_D_M and abs(y_rel) < POINT_MAX_ABS_Y_M):
      continue
    result.append(NoseInPoint(sensor, int(getattr(point, "trackId", -1)), d_rel, y_rel, v_rel))
  return tuple(result)


def lead_positions(leads: Iterable[dict[str, Any] | None]) -> tuple[tuple[float, float], ...]:
  result = []
  for lead in leads:
    if not lead or not lead.get("status", True):
      continue
    d_rel, y_rel = float(lead.get("dRel", math.nan)), float(lead.get("yRel", math.nan))
    if math.isfinite(d_rel) and math.isfinite(y_rel):
      result.append((d_rel, y_rel))
  return tuple(result)


def _same_position(lead: dict[str, Any] | None, d_rel: float, y_rel: float) -> bool:
  if not lead or not lead.get("status", True):
    return False
  d, y = float(lead.get("dRel", math.nan)), float(lead.get("yRel", math.nan))
  return abs(d - d_rel) < RECOGNISED_MAX_D_DELTA_M and abs(y - y_rel) < RECOGNISED_MAX_Y_DELTA_M


def merge_lead_two(
  nose_lead: dict[str, Any] | None,
  lead_one: dict[str, Any] | None,
  lead_two: dict[str, Any] | None,
) -> dict[str, Any] | None:
  """The leadTwo to publish: the nose only when it is not leadOne and is closer than leadTwo."""
  if nose_lead is None:
    return lead_two
  d_rel, y_rel = float(nose_lead["dRel"]), float(nose_lead["yRel"])
  if _same_position(lead_one, d_rel, y_rel):
    return lead_two
  if lead_two and lead_two.get("status", True) and float(lead_two.get("dRel", math.inf)) <= d_rel:
    return lead_two
  return nose_lead


def _vision_probability(vision: VisionLead | None, point: NoseInPoint) -> float:
  if (vision is not None and vision.probability >= VISION_MIN_PROBABILITY
      and abs(vision.d_rel - point.d_rel) < VISION_MAX_D_DELTA_M
      and abs(vision.y_rel - point.y_rel) < VISION_MAX_Y_DELTA_M):
    return float(vision.probability)
  return 0.0


class LowSpeedNoseInDetector:
  def __init__(self, apply: bool = False) -> None:
    self.apply = apply
    self._history: dict[tuple[str, int], deque[_Sample]] = {}
    self._last_time_s: float | None = None
    self._fired: dict[tuple[str, str, int], float] = {}
    self._hold: _Hold | None = None
    # Apply mode outputs of the last update.
    self.lead: dict[str, Any] | None = None
    self.hold_changes: list[NoseInHoldChange] = []

  def reset(self) -> NoseInHoldChange | None:
    """Forget everything. Returns the end of a running hold, if there was one."""
    ended = self._end_hold(self._last_time_s, 0.0, "reset") if self._hold is not None else None
    self._history.clear()
    self._fired.clear()
    self._last_time_s = None
    self.lead = None
    return ended

  def update(
    self,
    time_s: float,
    v_ego: float,
    steering_deg: float,
    points: tuple[NoseInPoint, ...],
    lead_one_d: float | None,
    recognised_positions: tuple[tuple[float, float], ...] = (),
    vision: VisionLead | None = None,
  ) -> list[NoseInEvent]:
    self.hold_changes = []
    if not all(math.isfinite(v) for v in (time_s, v_ego, steering_deg)):
      self._keep_change(self.reset())
      return []
    if self._last_time_s is not None and time_s == self._last_time_s:
      return []
    if self._last_time_s is not None and not 0.0 < time_s - self._last_time_s <= MAX_SAMPLE_GAP_S:
      self._keep_change(self.reset())
    self._last_time_s = time_s
    self._record(time_s, v_ego, points)

    lead_d = lead_one_d if lead_one_d is not None and math.isfinite(lead_one_d) else math.inf
    candidates = []
    if v_ego <= REFERENCE_MAX_V_EGO_MPS and abs(steering_deg) <= MAX_STEERING_DEG:
      candidates = self._candidates(v_ego, points, lead_d)
    band = BAND_FIRE if v_ego <= FIRE_MAX_V_EGO_MPS else BAND_REFERENCE

    events = []
    for candidate in candidates:
      point = candidate.point
      fired_key = (band, point.sensor, point.track_id)
      last_fired = self._fired.get(fired_key)
      if last_fired is not None and time_s - last_fired < REFIRE_S:
        continue
      self._fired[fired_key] = time_s
      events.append(NoseInEvent(
        band=band,
        track_id=point.track_id,
        d_rel=point.d_rel,
        y_rel=point.y_rel,
        v_object=candidate.v_object,
        moving_speed=candidate.moving_speed,
        age_s=candidate.age_s,
        inward_m=candidate.inward_m,
        inward=candidate.inward_m >= INWARD_MIN_M,
        body=True,
        time_to_reach_s=min(candidate.time_to_reach_s, 99.0),
        v_ego_kph=v_ego * 3.6,
        steering_deg=steering_deg,
        lead_one_d=lead_d if math.isfinite(lead_d) else -1.0,
        recognised=any(
          abs(d - point.d_rel) < RECOGNISED_MAX_D_DELTA_M and abs(y - point.y_rel) < RECOGNISED_MAX_Y_DELTA_M
          for d, y in recognised_positions
        ),
        vision=_vision_probability(vision, point) > 0.0,
      ))
    self._fired = {k: t for k, t in self._fired.items() if time_s - t < REFIRE_S}
    if self.apply:
      self._update_hold(time_s, v_ego, points, candidates, vision)
    return events

  def _candidates(self, v_ego: float, points: tuple[NoseInPoint, ...], lead_d: float) -> list[_Candidate]:
    result = []
    for point in points:
      if (point.sensor != FRONT or not NOSE_MIN_D_M < point.d_rel <= NOSE_MAX_D_M
          or point.d_rel >= lead_d - LEAD_ONE_MARGIN_M or abs(point.y_rel) > NOSE_MAX_ABS_Y_M):
        continue
      history = self._history.get((point.sensor, point.track_id))
      if not history:
        continue
      age_s = history[-1].time_s - history[0].time_s
      moving_speed = max(s.v_ego + s.v_rel for s in history)
      v_object = v_ego + point.v_rel
      time_to_reach_s = point.d_rel / max(-point.v_rel, MIN_CLOSING_SPEED_MPS)
      if (age_s < MIN_TRACK_AGE_S or moving_speed < MIN_MOVING_SPEED_MPS
          or v_object < MIN_OBJECT_SPEED_MPS or time_to_reach_s < MIN_TIME_TO_REACH_S
          or not _body_beside(point, points)):
        continue
      same_side = [abs(s.y_rel) for s in history if s.y_rel * point.y_rel > 0.0]
      inward_m = (max(same_side) if same_side else abs(point.y_rel)) - abs(point.y_rel)
      result.append(_Candidate(point, age_s, moving_speed, v_object, time_to_reach_s, inward_m))
    return result

  def _update_hold(
    self, time_s: float, v_ego: float, points: tuple[NoseInPoint, ...],
    candidates: list[_Candidate], vision: VisionLead | None,
  ) -> None:
    hold = self._hold
    starts = [c for c in candidates if c.inward_m >= INWARD_MIN_M] if v_ego <= FIRE_MAX_V_EGO_MPS else []
    closest = min(starts, key=lambda c: c.point.d_rel).point if starts else None
    if (hold is not None and closest is not None and (closest.sensor, closest.track_id) != hold.key
        and closest.d_rel < hold.point.d_rel - CLOSER_NOSE_MARGIN_M):
      self.hold_changes.append(self._end_hold(time_s, v_ego, "closer nose"))
      hold = None
    if hold is None:
      if closest is None:
        self.lead = None
        return
      point = closest
      hold = self._hold = _Hold(
        (point.sensor, point.track_id), point, max(v_ego + point.v_rel, 0.0),
        time_s, time_s, _vision_probability(vision, point),
      )
      self.hold_changes.append(NoseInHoldChange(
        "start", point.track_id, point.d_rel, point.y_rel, v_ego * 3.6, 0.0, "nose in",
      ))
    else:
      seen = next((p for p in points if (p.sensor, p.track_id) == hold.key), None)
      if seen is None:
        # The radar re-creates tracks: take over a front return at the same place.
        near = [
          p for p in points
          if p.sensor == FRONT and abs(p.d_rel - hold.point.d_rel) <= HANDOVER_MAX_D_DELTA_M
          and abs(p.y_rel - hold.point.y_rel) <= HANDOVER_MAX_Y_DELTA_M and abs(p.y_rel) <= HOLD_MAX_ABS_Y_M
          and p.y_rel * hold.point.y_rel >= 0.0
          and abs(max(v_ego + p.v_rel, 0.0) - hold.v_lead) <= HANDOVER_MAX_V_DELTA_MPS
        ]
        seen = min(near, key=lambda p: abs(p.d_rel - hold.point.d_rel) + abs(p.y_rel - hold.point.y_rel), default=None)
      if seen is not None:
        hold.key, hold.point, hold.last_seen_s = (seen.sensor, seen.track_id), seen, time_s
        hold.v_lead = max(v_ego + seen.v_rel, 0.0)
        hold.model_probability = _vision_probability(vision, seen)
      reason = None
      if time_s - hold.last_seen_s > MAX_SAMPLE_GAP_S:
        reason = "track lost"
      elif v_ego > REFERENCE_MAX_V_EGO_MPS:
        reason = "ego speed"
      elif abs(hold.point.y_rel) > HOLD_MAX_ABS_Y_M:
        reason = "left the lane"
      elif hold.point.d_rel <= HOLD_MIN_D_M:
        reason = "alongside"
      elif hold.point.d_rel > HOLD_MAX_D_M:
        reason = "moved ahead"
      if reason is not None:
        self.hold_changes.append(self._end_hold(time_s, v_ego, reason))
        return
    self.lead = self._lead(hold)

  def _end_hold(self, time_s: float | None, v_ego: float, reason: str) -> NoseInHoldChange:
    hold = self._hold
    assert hold is not None
    self._hold = None
    self.lead = None
    held_s = (time_s - hold.since_s) if time_s is not None else 0.0
    return NoseInHoldChange("end", hold.point.track_id, hold.point.d_rel, hold.point.y_rel, v_ego * 3.6, held_s, reason)

  def _keep_change(self, change: NoseInHoldChange | None) -> None:
    if change is not None:
      self.hold_changes.append(change)

  @staticmethod
  def _lead(hold: _Hold) -> dict[str, Any]:
    point = hold.point
    return {
      "dRel": float(point.d_rel),
      "yRel": float(point.y_rel),
      "dPath": float(point.y_rel),
      "vRel": float(point.v_rel),
      "aRel": 0.0,
      "vLead": float(hold.v_lead),
      "vLeadK": float(hold.v_lead),
      "aLead": 0.0,
      "aLeadK": 0.0,
      "aLeadTau": NOSE_LEAD_A_LEAD_TAU_S,
      "jLead": 0.0,
      "vLat": 0.0,
      "status": True,
      "fcw": False,
      "modelProb": float(hold.model_probability),
      "radar": True,
      "radarTrackId": int(point.track_id),
      "radarSource": "frontRadar",
      "score": 0.0,
    }

  def _record(self, time_s: float, v_ego: float, points: tuple[NoseInPoint, ...]) -> None:
    for point in points:
      key = (point.sensor, point.track_id)
      history = self._history.setdefault(key, deque())
      if history:
        last = history[-1]
        if (time_s - last.time_s > MAX_SAMPLE_GAP_S or abs(point.y_rel - last.y_rel) > MAX_Y_JUMP_M
            or abs(point.d_rel - last.d_rel) > MAX_D_JUMP_M):
          history.clear()
      history.append(_Sample(time_s, point.d_rel, point.y_rel, point.v_rel, v_ego))
      while history and time_s - history[0].time_s > HISTORY_S:
        history.popleft()
    self._history = {
      key: history for key, history in self._history.items()
      if history and time_s - history[-1].time_s <= MAX_SAMPLE_GAP_S
    }


def _body_beside(point: NoseInPoint, points: tuple[NoseInPoint, ...]) -> bool:
  return any(
    (other.sensor, other.track_id) != (point.sensor, point.track_id)
    and other.y_rel * point.y_rel > 0.0
    and BODY_MIN_ABS_Y_M <= abs(other.y_rel) <= BODY_MAX_ABS_Y_M
    and abs(other.d_rel - point.d_rel) <= BODY_MAX_D_DELTA_M
    for other in points
  )
