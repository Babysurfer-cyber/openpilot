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

This module only reports. It never changes leads, cut-ins or control.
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


class LowSpeedNoseInDetector:
  def __init__(self) -> None:
    self._history: dict[tuple[str, int], deque[_Sample]] = {}
    self._last_time_s: float | None = None
    self._fired: dict[tuple[str, str, int], float] = {}

  def reset(self) -> None:
    self._history.clear()
    self._fired.clear()
    self._last_time_s = None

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
    if not all(math.isfinite(v) for v in (time_s, v_ego, steering_deg)):
      self.reset()
      return []
    if self._last_time_s is not None and time_s == self._last_time_s:
      return []
    if self._last_time_s is not None and not 0.0 < time_s - self._last_time_s <= MAX_SAMPLE_GAP_S:
      self.reset()
    self._last_time_s = time_s
    self._record(time_s, v_ego, points)

    if v_ego > REFERENCE_MAX_V_EGO_MPS or abs(steering_deg) > MAX_STEERING_DEG:
      return []
    band = BAND_FIRE if v_ego <= FIRE_MAX_V_EGO_MPS else BAND_REFERENCE
    lead_d = lead_one_d if lead_one_d is not None and math.isfinite(lead_one_d) else math.inf

    events = []
    for point in points:
      if (point.sensor != FRONT or not NOSE_MIN_D_M < point.d_rel <= NOSE_MAX_D_M
          or point.d_rel >= lead_d - LEAD_ONE_MARGIN_M or abs(point.y_rel) > NOSE_MAX_ABS_Y_M):
        continue
      key = (point.sensor, point.track_id)
      history = self._history.get(key)
      if not history:
        continue
      age_s = history[-1].time_s - history[0].time_s
      moving_speed = max(s.v_ego + s.v_rel for s in history)
      v_object = v_ego + point.v_rel
      closing = max(-point.v_rel, MIN_CLOSING_SPEED_MPS)
      time_to_reach_s = point.d_rel / closing
      body = _body_beside(point, points)
      if (age_s < MIN_TRACK_AGE_S or moving_speed < MIN_MOVING_SPEED_MPS
          or v_object < MIN_OBJECT_SPEED_MPS or not body or time_to_reach_s < MIN_TIME_TO_REACH_S):
        continue
      fired_key = (band, *key)
      last_fired = self._fired.get(fired_key)
      if last_fired is not None and time_s - last_fired < REFIRE_S:
        continue
      self._fired[fired_key] = time_s
      same_side = [abs(s.y_rel) for s in history if s.y_rel * point.y_rel > 0.0]
      inward_m = (max(same_side) if same_side else abs(point.y_rel)) - abs(point.y_rel)
      events.append(NoseInEvent(
        band=band,
        track_id=point.track_id,
        d_rel=point.d_rel,
        y_rel=point.y_rel,
        v_object=v_object,
        moving_speed=moving_speed,
        age_s=age_s,
        inward_m=inward_m,
        inward=inward_m >= INWARD_MIN_M,
        body=body,
        time_to_reach_s=min(time_to_reach_s, 99.0),
        v_ego_kph=v_ego * 3.6,
        steering_deg=steering_deg,
        lead_one_d=lead_d if math.isfinite(lead_d) else -1.0,
        recognised=any(
          abs(d - point.d_rel) < RECOGNISED_MAX_D_DELTA_M and abs(y - point.y_rel) < RECOGNISED_MAX_Y_DELTA_M
          for d, y in recognised_positions
        ),
        vision=bool(
          vision is not None and vision.probability >= VISION_MIN_PROBABILITY
          and abs(vision.d_rel - point.d_rel) < VISION_MAX_D_DELTA_M
          and abs(vision.y_rel - point.y_rel) < VISION_MAX_Y_DELTA_M
        ),
      ))
    self._fired = {k: t for k, t in self._fired.items() if time_s - t < REFIRE_S}
    return events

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
