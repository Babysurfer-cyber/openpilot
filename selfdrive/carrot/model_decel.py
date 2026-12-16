"""Model deceleration as a carrot speed source (ModelDecelSpeed, a wip setting).

When the driving model asks to slow down, the speed its plan is slowing down to becomes a deceleration-only target
speed among carrot_serv's speed sources, the way the model turn speed was. As one of those sources it can only lower
the speed. It never stops the car either: the target stays at or above FLOOR_KPH, and stops stay with the signal
logic and the radar.

When: modelV2.action.desiredAcceleration (comma Scarab's action head; a split model's value comes from its plan).
ON once it asks for ON_ACCEL or less for ON_TIME_S; OFF once it is back above OFF_ACCEL for OFF_TIME_S.
Target: the model's final target speed, the lowest speed of modelV2.velocity (the plan) within PLAN_HORIZON_S,
times ModelDecelSpeedFactor (50-200 %; 100 = the model's own target, lower slows down more), like the route turn
speed ratio. On recorded decelerations the plan kept slowing through its whole 10 s (about 0.9 m/s^2), so the
horizon sets how far ahead "final" looks; 3 s matches the model turn speed's 3 s.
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

FACTOR_MIN_PCT, FACTOR_MAX_PCT, FACTOR_DEFAULT_PCT = 50, 200, 100  # % of the model's final target speed
ON_ACCEL = -0.5  # m/s^2: the model asks for at least this much deceleration ...
ON_TIME_S = 0.3  # ... for this long
OFF_ACCEL = -0.2  # m/s^2: released once the model's request is back above this ...
OFF_TIME_S = 0.5  # ... for this long
PLAN_HORIZON_S = 3.0  # s: the model's final target is its plan's lowest speed this far ahead
FLOOR_KPH = 30.0  # never a target below this (cluster km/h); at or below it the source is idle
LEAD_RANGE_MIN_M = 30.0
LEAD_RANGE_S = 3.0
FRAME_DT = 0.05  # s: carrot_man runs at 20 Hz (the first frame's interval)
_EPS = 1e-6


def factor_ratio(factor_pct):
  """ModelDecelSpeedFactor (%) -> multiplier on the model's final target speed, clipped to 50-200 %."""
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


def plan_final_speed(plan_t, plan_v, horizon=PLAN_HORIZON_S):
  """Lowest planned speed (m/s) within horizon (the speed at the horizon interpolated), None without a usable plan."""
  try:
    pairs = [(float(t), float(v)) for t, v in zip(plan_t, plan_v, strict=True)]
  except (TypeError, ValueError):
    return None
  if len(pairs) < 2 or not all(math.isfinite(t) and math.isfinite(v) for t, v in pairs) or pairs[0][0] > horizon:
    return None
  points = [v for t, v in pairs if t <= horizon + _EPS]
  for (t0, v0), (t1, v1) in zip(pairs, pairs[1:], strict=False):
    if t0 < horizon < t1:
      points.append(v0 + (v1 - v0) * (horizon - t0) / (t1 - t0))
      break
  return max(0.0, min(points))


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
  final_min_kph: float  # the model's final target before the ratio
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

  def update(self, now, mode, factor_pct, *, long_active, model_ok, radar_ok, a_model, plan_t, plan_v, v_ego,
             v_clu_ratio=1.0, gas=False, brake=False, standstill=False, lead_dist=None, other_limit_kph=math.inf):
    """Target speed (cluster km/h) while ON, else None. Shadow mode computes and logs the same target."""
    dt = FRAME_DT if self._last_now is None else min(max(now - self._last_now, 0.0), 1.0)
    self._last_now = now
    ratio = cluster_ratio(v_clu_ratio)
    final_ms = plan_final_speed(plan_t, plan_v) if model_ok else None
    gate = model_decel_gate(mode, long_active=long_active, model_ok=model_ok and final_ms is not None,
                            radar_ok=radar_ok, a_model=a_model,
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
    final_kph = final_ms * 3.6 / ratio
    self.speed = max(FLOOR_KPH, final_kph * factor_ratio(factor_pct))
    ep = self.episode
    if ep is None:
      ep = self.episode = Episode(now, v_kph, a_model, final_kph, self.speed, v_kph - self.speed)
      self._emit({"phase": "start", "mode": int(mode), "factor": round(factor_ratio(factor_pct) * 100),
                  "v_kph": round(v_kph, 1), "a_model": round(a_model, 2), "final_kph": round(final_kph, 1),
                  "target_kph": round(self.speed, 1)})
    else:
      ep.a_min = min(ep.a_min, a_model)
      ep.final_min_kph = min(ep.final_min_kph, final_kph)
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
                "a_min": round(ep.a_min, 2), "final_min_kph": round(ep.final_min_kph, 1),
                "target_min_kph": round(ep.target_min_kph, 1),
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
