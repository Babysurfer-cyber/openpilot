"""Suppress needless acceleration toward a slower lead that is still far ahead.

FarLeadAccelSuppress (live, read about once a second):
  0 off: existing control, the MPC acceleration ceiling is never touched.
  1 soften: from a time-to-approach of 20 s (lead within 100 m), cap the MPC acceleration ceiling at 0.2 m/s^2.
  2 suppress: from 40 s (lead within 120 m), cap it at 0.0 m/s^2 (hold the speed instead of accelerating).
  3 preview: reuse mode 2 lead eligibility; PreviewLimiter computes the actual ceiling with road targets.

Only the MPC's *upper* acceleration limit is lowered. The lower limit, the lead and stop constraints, the
cruise speed, the following distance and every braking path are untouched, so the planner can still brake
exactly as before (and brakes less, because it arrives slower). It never commands braking by itself.

Why: the long MPC looks 10 s ahead. When a slower lead is farther than that, the MPC accelerates toward the
set speed and then has to brake once the lead constraint binds. In EV6 logs (21 drives, 6.8 h engaged) the
acceleration that was later braked away started at time-to-approach 5-56 s; beyond ~100 m the leadOne drops
out 11-32 % of the time and is mostly vision-only, so mode 2 stops at 120 m and mode 1 at 100 m.

time-to-approach = (dRel - following distance) / closing speed, with the MPC's following distance for this
lead (t_follow * vEgo + stop distance + (vEgo^2 - vLead^2) / (2 * comfort brake)).

Active only while all hold (start / keep):
  - leadOne present, |dPath| <= 0.75 / 1.2 m, not cutting out, not oncoming (vLead > -1 m/s), the same object
  - radar-backed for 0.5 s, or vision-only with modelProb >= 0.9 for 1.0 s; a lead below 2 m/s for 2.0 s
  - closing (low-passed, 1 s) >= 0.5 / 0.2 m/s, and closing - 2 s * lead acceleration >= 0.5 / 0.0 m/s
  - at least 10 / 0 m beyond the following distance (closer than that the MPC is following anyway)
  - time-to-approach below the mode's start / release time, lead within the mode's distance
  - ego at least 15 / 10 km/h, steering within 45 deg
  - no lane change, no blinker, no automatic overtake (states 2 and 4 or its boost), long control active, no gas pedal
  - not within 3 s of the last release
The ceiling starts at the current acceleration target, ramps down at 0.5 m/s^3 and ramps out at 1.0 m/s^3.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from openpilot.common.realtime import DT_MDL

PARAM = "FarLeadAccelSuppress"
MODE_OFF, MODE_SOFTEN, MODE_SUPPRESS, MODE_PREVIEW = 0, 1, 2, 3
PARAM_READ_FRAMES = 20          # read the setting about once a second


@dataclass(frozen=True)
class ModeTuning:
  t_on: float       # time-to-approach that starts the ceiling, s
  t_off: float      # time-to-approach that releases it, s
  accel_cap: float  # upper acceleration limit while active, m/s^2
  d_on: float       # farthest lead that starts it, m
  d_off: float      # farthest lead that keeps it, m


TUNING = {
  MODE_SOFTEN: ModeTuning(t_on=20.0, t_off=25.0, accel_cap=0.20, d_on=100.0, d_off=110.0),
  MODE_SUPPRESS: ModeTuning(t_on=40.0, t_off=48.0, accel_cap=0.0, d_on=120.0, d_off=130.0),
}

MIN_CLOSING_ON = 0.5            # m/s
MIN_CLOSING_OFF = 0.2           # m/s
LEAD_ACCEL_HORIZON_S = 2.0      # closing speed predicted this far ahead from the lead's acceleration
MIN_PRED_CLOSING_ON = 0.5       # m/s, predicted closing needed to start
MIN_PRED_CLOSING_OFF = 0.0      # m/s, below this the lead is pulling away: release
MIN_GAP_ON = 10.0               # m beyond the desired following distance needed to start
REARM_DELAY_S = 3.0             # no restart this soon after an end
MAX_DPATH_ON = 0.75             # m
MAX_DPATH_OFF = 1.2             # m
MIN_VLEAD = -1.0                # m/s, below this the object is oncoming
MIN_V_EGO_ON = 15.0 / 3.6       # m/s
MIN_V_EGO_OFF = 10.0 / 3.6      # m/s
MAX_STEER_DEG = 45.0
RADAR_MIN_AGE_S = 0.5
VISION_MIN_AGE_S = 1.0
VISION_MIN_PROB = 0.9
STOPPED_LEAD_V = 2.0            # m/s, a (nearly) stopped lead may be parked at the roadside
STOPPED_LEAD_MIN_AGE_S = 2.0
CLOSING_TAU_S = 1.0             # low-pass on the closing speed (vRel is noisy far out)
LEAD_LOST_HOLD_S = 1.0          # keep the ceiling through short leadOne dropouts
LEAD_JUMP_M = 5.0               # a larger distance jump than vRel explains is a different lead ...
LEAD_JUMP_FRAC = 0.15           # ... or 15 % of the distance (radar/vision switches on one car jump 10-15 m at 100 m)
MIN_DESIRED_DISTANCE = 6.0      # m
COMFORT_BRAKE = 2.5             # m/s^2, long_mpc default
CAP_ENTRY_STEP = 0.5 * DT_MDL   # m/s^2 per plan (0.5 m/s^3)
CAP_RELEASE_STEP = 1.0 * DT_MDL  # m/s^2 per plan (1.0 m/s^3)
ACTIVE_LOG_FRAMES = 20          # one summary per second while active


@dataclass
class FarLeadInputs:
  v_ego: float
  a_ego: float
  a_desired: float              # planner's current acceleration (the ceiling ramps down from it)
  v_cruise: float
  steering_deg: float
  t_follow: float               # MPC following time, s
  lead: Any                     # radarState.leadOne
  lane_change: bool
  blinker: bool
  overtaking: bool              # automatic overtake states 2/4, or its acceleration boost still ramping out
  engaged: bool                 # long active, not reset, no gas, radarState current
  a_target: float = math.nan    # previous output acceleration target (the ceiling never starts below it)
  comfort_brake: float = COMFORT_BRAKE
  stop_distance: float = MIN_DESIRED_DISTANCE


@dataclass
class FarLeadDecision:
  active: bool = False
  cap: float = math.inf
  reason: str = "off"
  t_approach: float = math.inf
  gap: float = math.nan
  closing: float = math.nan
  lead_age: float = 0.0


def _finite(*values: float) -> bool:
  return all(math.isfinite(float(v)) for v in values)


def desired_follow_distance(x: FarLeadInputs, v_lead: float) -> float:
  """The long MPC's following distance for this lead (long_mpc.desired_follow_distance), from leadOne itself:
  the MPC's own value follows whichever lead it saw last cycle and jumps on dropouts."""
  cb = max(float(x.comfort_brake), 0.5)
  t_follow = float(x.t_follow) if math.isfinite(float(x.t_follow)) else 1.45
  return max((x.v_ego ** 2 - v_lead ** 2) / (2.0 * cb) + t_follow * x.v_ego + float(x.stop_distance), MIN_DESIRED_DISTANCE)


class FarLeadAccelSuppressor:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.mode = MODE_OFF
    self.frame = 0
    self.param_frame = 0
    self.active = False
    self.cap_now = math.inf      # current (ramped) ceiling; inf when idle
    self.lead_age = 0.0
    self.lead_lost = 0.0
    self.prev_d = math.nan
    self.since_end = math.inf
    self.closing_f = math.nan
    self.lead_changed = False
    self.decision = FarLeadDecision()
    self.events: list[tuple[str, dict]] = []   # (event, fields) for the caller to log

  def read_mode(self, params) -> None:
    """Called every plan; reads the setting about once a second so a change applies while driving."""
    self.param_frame += 1
    if self.param_frame % PARAM_READ_FRAMES == 1:
      try:
        value = params.get_int(PARAM)
        self.mode = MODE_PREVIEW if value == MODE_PREVIEW else int(min(max(value, MODE_OFF), MODE_SUPPRESS))
      except Exception:
        self.mode = MODE_OFF

  def _track_lead(self, lead: Any) -> bool:
    """Age of the current leadOne; a different object restarts it. Returns lead presence."""
    if not bool(getattr(lead, "status", False)):
      self.lead_lost += self.dt
      self.lead_changed = False
      if self.lead_lost > LEAD_LOST_HOLD_S:
        self.lead_age = 0.0
        self.prev_d = math.nan
        self.closing_f = math.nan
      return False
    d_rel = float(lead.dRel)
    expected = self.prev_d + float(lead.vRel) * (self.dt + self.lead_lost)
    new_object = not math.isfinite(self.prev_d) or abs(d_rel - expected) > max(LEAD_JUMP_M, LEAD_JUMP_FRAC * d_rel)
    self.lead_age = 0.0 if new_object else self.lead_age + self.dt + self.lead_lost
    self.lead_changed = new_object and math.isfinite(self.prev_d)
    closing = -float(lead.vRel)
    if new_object or not math.isfinite(self.closing_f):
      self.closing_f = closing
    elif math.isfinite(closing):
      self.closing_f += (closing - self.closing_f) * self.dt / (CLOSING_TAU_S + self.dt)
    self.lead_lost = 0.0
    self.prev_d = d_rel
    return True

  def _blocked(self, x: FarLeadInputs) -> str | None:
    if not x.engaged:
      return "not_engaged"
    if x.lane_change:
      return "lane_change"
    if x.blinker:
      return "blinker"
    if x.overtaking:
      return "overtake"
    if abs(x.steering_deg) > MAX_STEER_DEG:
      return "steer"
    if x.v_ego < (MIN_V_EGO_OFF if self.active else MIN_V_EGO_ON):
      return "slow"
    return None

  def _lead_reason(self, x: FarLeadInputs, tune: ModeTuning) -> tuple[str | None, float, float, float]:
    """None when the lead calls for the ceiling, else the reason it does not."""
    lead = x.lead
    d_rel, v_rel, v_lead = float(lead.dRel), float(lead.vRel), float(lead.vLead)
    a_lead = float(getattr(lead, "aLeadK", 0.0))
    d_path = float(getattr(lead, "dPath", 0.0))
    if not _finite(d_rel, v_rel, v_lead, a_lead, d_path):
      return "lead_invalid", math.inf, math.nan, math.nan
    closing = self.closing_f if math.isfinite(self.closing_f) else -v_rel
    gap = d_rel - desired_follow_distance(x, v_lead)
    t_app = max(gap, 0.0) / closing if closing > 0.1 else math.inf
    on = not self.active
    if self.active and self.lead_changed:
      return "lead_changed", t_app, gap, closing
    if v_lead < MIN_VLEAD:
      return "oncoming", t_app, gap, closing
    if float(getattr(lead, "cutOutConfidence", 0.0)) > 0.0:
      return "cut_out", t_app, gap, closing
    if abs(d_path) > (MAX_DPATH_ON if on else MAX_DPATH_OFF):
      return "out_of_path", t_app, gap, closing
    if d_rel > (tune.d_on if on else tune.d_off):
      return "far", t_app, gap, closing
    radar = bool(getattr(lead, "radar", False))
    prob = float(getattr(lead, "modelProb", 0.0))
    age = self.lead_age + 1e-6
    confident = (radar and age >= RADAR_MIN_AGE_S) or (prob >= VISION_MIN_PROB and age >= VISION_MIN_AGE_S)
    if v_lead < STOPPED_LEAD_V:
      confident = confident and age >= STOPPED_LEAD_MIN_AGE_S
    if on and not confident:
      return "low_confidence", t_app, gap, closing
    if closing < (MIN_CLOSING_ON if on else MIN_CLOSING_OFF):
      return "lead_not_slower", t_app, gap, closing
    if closing - max(a_lead, 0.0) * LEAD_ACCEL_HORIZON_S < (MIN_PRED_CLOSING_ON if on else MIN_PRED_CLOSING_OFF):
      return "lead_accelerating", t_app, gap, closing
    if gap < (MIN_GAP_ON if on else 0.0):
      return "following", t_app, gap, closing
    if t_app > (tune.t_on if on else tune.t_off):
      return "approach_time", t_app, gap, closing
    return None, t_app, gap, closing

  def update(self, x: FarLeadInputs) -> FarLeadDecision:
    self.frame += 1
    self.events = []
    present = self._track_lead(x.lead)
    tune = TUNING.get(MODE_SUPPRESS if self.mode == MODE_PREVIEW else self.mode)
    reason: str | None
    t_app = gap = closing = math.nan
    if tune is None:
      reason = "off"
    else:
      reason = self._blocked(x)
      if reason is None:
        if present:
          reason, t_app, gap, closing = self._lead_reason(x, tune)
        elif not (self.active and self.lead_lost <= LEAD_LOST_HOLD_S):
          reason = "no_lead"
        else:
          reason, t_app, gap, closing = None, self.decision.t_approach, self.decision.gap, self.decision.closing

    self.since_end += self.dt
    if reason is None and not self.active and self.since_end < REARM_DELAY_S:
      reason = "rearm_delay"
    want = reason is None
    cap_floor = tune.accel_cap if tune is not None else 0.0   # tune is set whenever want is
    if want and not self.active:
      self.active = True
      if self.mode != MODE_PREVIEW and not math.isfinite(self.cap_now):
        a_now = max(x.a_desired, x.a_target) if math.isfinite(x.a_target) else x.a_desired
        self.cap_now = max(cap_floor, a_now)
      self.events.append(("start", self._fields(x, "closing", t_app, gap, closing)))
    elif not want and self.active:
      self.active = False
      self.since_end = 0.0
      self.events.append(("end", self._fields(x, reason or "off", t_app, gap, closing)))

    # In mode 3 this state machine only validates the lead. The planner ramps once
    # after combining that lead with the independently validated road targets.
    if self.mode != MODE_PREVIEW and self.active:
      self.cap_now = max(cap_floor, self.cap_now - CAP_ENTRY_STEP)
    elif self.mode != MODE_PREVIEW and math.isfinite(self.cap_now):
      if not x.engaged:
        self.cap_now = math.inf      # MPC state is reset anyway
      else:
        self.cap_now += CAP_RELEASE_STEP

    if self.active and self.frame % ACTIVE_LOG_FRAMES == 0:
      self.events.append(("active", self._fields(x, "closing", t_app, gap, closing)))
    self.decision = FarLeadDecision(active=self.active, cap=self.cap_now, reason="closing" if self.active else (reason or "off"),
                                    t_approach=t_app, gap=gap, closing=closing, lead_age=self.lead_age)
    return self.decision

  def apply(self, max_accel: float) -> float:
    """Lower the MPC acceleration ceiling; the caller's bounded step keeps the MPC feasible."""
    if not math.isfinite(self.cap_now):
      return max_accel
    if not self.active and self.cap_now >= max_accel:
      self.cap_now = math.inf        # release ramp finished
      return max_accel
    return min(max_accel, self.cap_now)

  def _fields(self, x: FarLeadInputs, reason: str, t_app: float, gap: float, closing: float) -> dict:
    lead = x.lead
    status = bool(getattr(lead, "status", False))

    def r(value, n=2):
      value = float(value)
      return round(value, n) if math.isfinite(value) else None

    return {
      "mode": self.mode, "reason": reason, "active": self.active,
      "dRel": r(lead.dRel, 1) if status else None, "vLead": r(lead.vLead) if status else None,
      "vRel": r(lead.vRel) if status else None, "aLead": r(getattr(lead, "aLeadK", 0.0)) if status else None,
      "dPath": r(getattr(lead, "dPath", 0.0)) if status else None, "radar": bool(getattr(lead, "radar", False)) if status else None,
      "prob": r(getattr(lead, "modelProb", 0.0)) if status else None, "leadAge": r(self.lead_age, 1),
      "tApproach": r(t_app, 1), "gap": r(gap, 1), "closing": r(closing),
      "vEgo": r(x.v_ego), "vCruise": r(x.v_cruise), "aEgo": r(x.a_ego), "cap": r(self.cap_now),
    }
