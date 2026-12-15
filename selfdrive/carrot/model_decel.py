"""Model deceleration as a carrot speed source (ModelDecelSpeed, a wip setting).

The driving model's longitudinal output, modelV2.action.desiredAcceleration (comma Scarab's action head; a split
model's value comes from its plan), becomes a deceleration-only target speed among carrot_serv's speed sources,
the way the model turn speed was. As one of those sources it can only lower the speed. It never stops the car
either: the target stays at or above FLOOR_KPH, and stops stay with the signal logic and the radar.

ON once the model asks for ON_ACCEL or less for ON_TIME_S; OFF once it is back above OFF_ACCEL for OFF_TIME_S.
While ON the target is the current speed minus what the model's deceleration takes off in HORIZON_S, scaled by
ModelDecelSpeedFactor (50-200 %; 100 = the model's own deceleration, higher slows down more). As the car slows
the target keeps moving down with it, so the car follows the model's deceleration for as long as it lasts.
Speeds are in cluster units (carState.vCluRatio), like carrot_serv's other targets.

Not while openpilot does not control the speed, the driver presses a pedal, the car is at or below the floor, the
model or the radar is not arriving, or the radar follows a lead within max(LEAD_RANGE_MIN_M, LEAD_RANGE_S * vEgo):
the MPC already brakes for that lead.

0 off (default), 1 shadow (log only, nothing changes), 2 apply (the "MDECEL" speed source). The thresholds are
design choices checked against recorded drives (log replay only, not a vehicle test).
"""
from dataclasses import dataclass
import math

MODEL_DECEL_OFF, MODEL_DECEL_SHADOW, MODEL_DECEL_ACTIVE = 0, 1, 2
SOURCE = "MDECEL"

FACTOR_MIN_PCT, FACTOR_MAX_PCT, FACTOR_DEFAULT_PCT = 50, 200, 100
ON_ACCEL = -0.5  # m/s^2: the model asks for at least this much deceleration ...
ON_TIME_S = 0.3  # ... for this long
OFF_ACCEL = -0.2  # m/s^2: released once the model's request is back above this ...
OFF_TIME_S = 0.5  # ... for this long
HORIZON_S = 2.0  # s of the model's deceleration taken off the current speed
FLOOR_KPH = 30.0  # never a target below this (cluster km/h); at or below it the source is idle
LEAD_RANGE_MIN_M = 30.0
LEAD_RANGE_S = 3.0
FRAME_DT = 0.05  # s: carrot_man runs at 20 Hz (the first frame's interval)
_EPS = 1e-6


def factor_ratio(factor_pct):
  """ModelDecelSpeedFactor (%) -> multiplier on the model's speed reduction, clipped to 50-200 %."""
  try:
    pct = float(factor_pct)
  except (TypeError, ValueError):
    pct = FACTOR_DEFAULT_PCT
  if not math.isfinite(pct):
    pct = FACTOR_DEFAULT_PCT
  return min(FACTOR_MAX_PCT, max(FACTOR_MIN_PCT, pct)) / 100.0


def cluster_ratio(v_clu_ratio):
  """carState.vCluRatio (vEgo / cluster speed) when plausible, else 1."""
  try:
    ratio = float(v_clu_ratio)
  except (TypeError, ValueError):
    return 1.0
  return ratio if math.isfinite(ratio) and 0.5 < ratio <= 1.2 else 1.0


def lead_range_m(v_ego):
  return max(LEAD_RANGE_MIN_M, LEAD_RANGE_S * max(0.0, v_ego))


def model_decel_gate(mode, *, long_active, model_ok, radar_ok, a_model, v_ego, ratio, gas, brake, standstill,
                     lead_dist):
  """'' when the model may set a target now, otherwise why not (for the log)."""
  if mode == MODEL_DECEL_OFF:
    return "off"
  if not long_active:
    return "disengaged"
  if not model_ok or a_model is None or not math.isfinite(a_model):
    return "model"
  if not radar_ok:
    return "radar"
  if gas:
    return "gas"
  if brake:
    return "brake"
  if standstill or not math.isfinite(v_ego) or v_ego * 3.6 / ratio <= FLOOR_KPH:
    return "low_speed"
  if lead_dist is not None and math.isfinite(lead_dist) and lead_dist < lead_range_m(v_ego):
    return "lead"
  return ""


@dataclass
class Episode:
  start: float
  v_start_kph: float
  a_min: float
  target_min_kph: float
  drop_max_kph: float
  limit_s: float = 0.0  # time the target was below every other limit (it set, or would set, the speed)


class ModelDecel:
  def __init__(self, log=None):
    self.log = log  # callable(event dict); None -> cloudlog
    self.gate = "off"
    self.active = False
    self.speed = None  # cluster km/h target while ON, else None
    self._below_since = None
    self._above_since = None
    self._last_now = None
    self.episode = None

  def update(self, now, mode, factor_pct, *, long_active, model_ok, radar_ok, a_model, v_ego, v_clu_ratio=1.0,
             gas=False, brake=False, standstill=False, lead_dist=None, other_limit_kph=math.inf):
    """Target speed (cluster km/h) while ON, else None. Shadow mode computes and logs the same target."""
    dt = FRAME_DT if self._last_now is None else min(max(now - self._last_now, 0.0), 1.0)
    self._last_now = now
    ratio = cluster_ratio(v_clu_ratio)
    gate = model_decel_gate(mode, long_active=long_active, model_ok=model_ok, radar_ok=radar_ok, a_model=a_model,
                            v_ego=v_ego, ratio=ratio, gas=gas, brake=brake, standstill=standstill,
                            lead_dist=lead_dist)
    self.gate = gate
    if gate:
      self._below_since = self._above_since = None
      self._end(now, mode, gate, v_ego, ratio)
      return None

    if not self.active:
      if a_model <= ON_ACCEL:
        if self._below_since is None:
          self._below_since = now - dt  # this frame's interval counts
        if now - self._below_since >= ON_TIME_S - _EPS:
          self.active = True
          self._above_since = None
      else:
        self._below_since = None
    elif a_model > OFF_ACCEL:
      if self._above_since is None:
        self._above_since = now - dt
      if now - self._above_since >= OFF_TIME_S - _EPS:
        self._below_since = self._above_since = None
        self._end(now, mode, "recovered", v_ego, ratio)
        return None
    else:
      self._above_since = None

    if not self.active:
      return None
    v_kph = v_ego * 3.6 / ratio
    drop = max(0.0, -a_model) * HORIZON_S * 3.6 / ratio * factor_ratio(factor_pct)
    self.speed = max(FLOOR_KPH, v_kph - drop)
    ep = self.episode
    if ep is None:
      ep = self.episode = Episode(now, v_kph, a_model, self.speed, v_kph - self.speed)
      self._emit({"phase": "start", "mode": int(mode), "factor": round(factor_ratio(factor_pct) * 100),
                  "v_kph": round(v_kph, 1), "a_model": round(a_model, 2), "target_kph": round(self.speed, 1)})
    else:
      ep.a_min = min(ep.a_min, a_model)
      ep.target_min_kph = min(ep.target_min_kph, self.speed)
      ep.drop_max_kph = max(ep.drop_max_kph, v_kph - self.speed)
      if self.speed < other_limit_kph:
        ep.limit_s += dt
    return self.speed

  def _end(self, now, mode, reason, v_ego, ratio):
    ep = self.episode
    self.active = False
    self.speed = None
    self.episode = None
    if ep is None:
      return
    self._emit({"phase": "end", "mode": int(mode), "reason": reason, "duration_s": round(now - ep.start, 2),
                "v_start_kph": round(ep.v_start_kph, 1),
                "v_end_kph": round(v_ego * 3.6 / ratio, 1) if math.isfinite(v_ego) else None,
                "a_min": round(ep.a_min, 2), "target_min_kph": round(ep.target_min_kph, 1),
                "drop_max_kph": round(ep.drop_max_kph, 1), "limit_s": round(ep.limit_s, 2)})

  def _emit(self, event):
    try:
      if self.log is not None:
        self.log(event)
      else:
        from openpilot.common.swaglog import cloudlog
        cloudlog.event("model_decel", **event)
    except Exception:
      self.log = lambda _event: None  # a diagnostic must never interrupt navigation
