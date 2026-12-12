"""Rear-side safety for the automatic overtake and return, from the OEM display corner radar (ADRV_0x1EA / CCNC_0x162).

carState.leftRearLongDist / rightRearLongDist: one object per rear corner, 0 when nothing is reported.

What the 2022 EV6 shows (four drives, 00000dc3 / dc4 / dc5 / dc9, about 103 minutes):
  * The value never exceeds 20.0 m. 19.9 and 20.0 hold 20-50 % of all non-zero frames: the display saturates there.
    The reference branch (carrot-ssikssik) saturates at 24.9-25.5 m; its 24.85 m threshold never fires on this car.
  * Cars that approach from far behind first appear at 19.9/20.0 and then fall below it; cars we pass rise smoothly
    into 19.9/20.0 and leave the display from there. From the closing / receding speed around the transition, a
    saturated object is roughly 20 m to 50-120 m behind (estimate, not measured: the drives have no rear camera).
  * Measured values move in 0.1-0.6 m steps per change; a step of 2.5 m or more is another object (the display shows
    the nearest one only; several cars behind are never reported separately).
  * The lateral distance at saturation is almost always 2.9 m whatever the car does, so it is not used there.
  * The OEM BSD often lights while the display still shows 19.9/20.0 for a fast car (lane change assist range), so
    the BSD hold stays the first line; this module covers the cars BSD does not flag yet.

States per side (all outputs are blocks: none of them can allow a lane change that the existing checks refuse):
  near          a measured object (0.1 .. 19.85 m) in the adjacent lane band; held REAR_NEAR_HOLD_S after it leaves
  far           the display saturated without a car smoothly receding into it: a car approaching from far behind;
                held FAR_HOLD_S after the saturation ends
  ttc           a measured object closing at >= TTC_MIN_CLOSING_MPS with a time-to-contact below the threshold;
                held TTC_HOLD_S, and bridged for TTC_HANDOFF_S when a far car becomes measurable
  invalid       the side's sensors cannot report a clear lane (side_state.side_bsd_data_valid) or the value is unusable
The TTC thresholds are the reference branch's values, kept because every measured EV6 object is already blocked by
`near`; on this car they only add the time-to-contact to the logs and the before-crossing abort. Re-check them
against more drives before they gate anything alone.
"""
from collections import deque
from dataclasses import dataclass
import math

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

REAR_MIN_DIST_M = 0.1           # 0 m: nothing detected
REAR_SAT_M = 19.85              # 19.9 (Float32 19.8999996) and 20.0 are the saturated display values on the EV6
RECEDE_MIN_M = 17.0             # the last measured value of a car smoothly receding into saturation
RECEDE_MAX_STEP_BACK_M = 0.05   # ... which must not have been closing on the frame before
RECEDE_GRACE_S = 0.5            # a dropout between the receding car and the saturation
FAR_HOLD_S = 1.0
NEAR_JUMP_M = 2.5               # a larger step between measured values is another object
ADJ_LAT_MIN_M = 1.8             # adjacent lane band, from ego's center line (unsigned), same as auto_overtake
ADJ_LAT_MAX_M = 5.4
REAR_NEAR_HOLD_S = 2.0

TTC_WINDOW_S = 0.5
TTC_MIN_SAMPLES = 6
TTC_MIN_CLOSING_MPS = 1.5
TTC_BASE_S = 4.5
TTC_HIGH_SPEED_S = 5.5
TTC_HIGH_SPEED_MPS = 95.0 * CV.KPH_TO_MS
TTC_HOLD_S = 1.0
TTC_HANDOFF_S = 0.5


def _finite(value, default: float = 0.0) -> float:
  try:
    value = float(value)
  except (TypeError, ValueError):
    return default
  return value if math.isfinite(value) else default


@dataclass(frozen=True)
class RearSideStatus:
  blocked: bool
  reason: str          # first blocking reason, "" when clear
  dist: float          # raw display distance (m), 0 = nothing
  saturated: bool
  closing_mps: float   # 0 when not measured
  ttc_s: float         # inf when not closing


class RearSideMonitor:
  def __init__(self, name: str):
    self.name = name
    self.reset()

  def reset(self) -> None:
    self.last_dist = 0.0
    self.prev_delta = 0.0
    self.receded_out = False
    self.recede_grace = 0
    self.far_approaching = False
    self.far_hold = 0
    self.near_hold = 0
    self.history: deque = deque(maxlen=1 + round(TTC_WINDOW_S / DT_MDL))
    self.closing = 0.0
    self.ttc = math.inf
    self.ttc_approaching = False
    self.ttc_hold = 0
    self.valid = False
    self.dist = 0.0
    self.lat = 0.0

  # ───────────────────────── outputs ─────────────────────────
  @property
  def saturated(self) -> bool:
    return self.dist >= REAR_SAT_M

  @property
  def far_blocked(self) -> bool:
    return self.far_approaching or self.far_hold > 0

  @property
  def ttc_blocked(self) -> bool:
    return self.ttc_approaching or self.ttc_hold > 0

  @property
  def near_blocked(self) -> bool:
    return self.near_hold > 0

  @property
  def new_risk(self) -> bool:
    """A car approaching right now (not a hold): used to abort a lane change before the line."""
    return self.valid and (self.far_approaching or self.ttc_approaching)

  def status(self) -> RearSideStatus:
    reason = ""
    if not self.valid:
      reason = f"{self.name} rear data invalid"
    elif self.near_blocked:
      reason = f"{self.name} rear car within {REAR_SAT_M:.0f} m"
    elif self.far_blocked:
      reason = f"{self.name} rear car approaching from far"
    elif self.ttc_blocked:
      reason = f"{self.name} rear TTC"
    return RearSideStatus(bool(reason), reason, self.dist, self.saturated, self.closing, self.ttc)

  @property
  def summary(self) -> str:
    ttc = f"{self.ttc:.1f}" if math.isfinite(self.ttc) else "-"
    flags = "".join(c for c, on in (("N", self.near_blocked), ("F", self.far_blocked), ("T", self.ttc_blocked),
                                    ("S", self.saturated), ("R", self.receded_out), ("X", not self.valid)) if on)
    return f"{self.name[0].upper()}r {self.dist:.1f}m v{self.closing:.1f} ttc{ttc} {flags or '-'}"

  # ───────────────────────── update ─────────────────────────
  def update(self, dist, lat, valid: bool, v_ego: float):
    d = _finite(dist, math.nan)
    if not math.isfinite(d) or d < 0.0:
      d, valid = 0.0, False  # an unusable value never reads as "nothing behind"
    self.valid = bool(valid)
    self.dist = d if d > REAR_MIN_DIST_M else 0.0
    self.lat = abs(_finite(lat))
    if not self.valid:
      # Nothing measured can be trusted: forget the history (the block comes from `valid`), keep no stale clearance.
      self.reset()
      self.valid = False
      self.dist = d if d > REAR_MIN_DIST_M else 0.0
      return
    was_far = self.far_approaching
    self._update_far()
    self._update_near()
    self._update_ttc(v_ego, was_far)
    self.last_dist = self.dist

  def _update_far(self):
    d, last = self.dist, self.last_dist
    if d <= 0.0:
      self.recede_grace = round(RECEDE_GRACE_S / DT_MDL) if self.receded_out else max(0, self.recede_grace - 1)
      self.receded_out = False
      self.far_approaching = False
      self.far_hold = max(0, self.far_hold - 1)
      self.prev_delta = 0.0
    elif d < REAR_SAT_M:
      self.prev_delta = d - last if 0.0 < last < REAR_SAT_M else 0.0
      self.receded_out = False
      self.recede_grace = 0
      self.far_approaching = False
      # Leaving saturation downward: the far car is now measured, `near` and `ttc` take over.
      self.far_hold = 0
    else:
      if last < REAR_SAT_M:
        smoothly = RECEDE_MIN_M <= last < REAR_SAT_M and self.prev_delta >= -RECEDE_MAX_STEP_BACK_M
        after_dropout = last <= 0.0 and self.recede_grace > 0
        self.receded_out = smoothly or after_dropout
      self.recede_grace = 0
      if self.receded_out:
        self.far_approaching = False
        self.far_hold = 0
      else:
        self.far_approaching = True
        self.far_hold = round(FAR_HOLD_S / DT_MDL)

  def _update_near(self):
    d = self.dist
    adjacent = ADJ_LAT_MIN_M <= self.lat <= ADJ_LAT_MAX_M
    if 0.0 < d < REAR_SAT_M and adjacent:
      self.near_hold = round(REAR_NEAR_HOLD_S / DT_MDL)
    else:
      self.near_hold = max(0, self.near_hold - 1)

  def _update_ttc(self, v_ego: float, was_far: bool):
    d = self.dist
    if d <= 0.0 or d >= REAR_SAT_M:
      self.history.clear()
      self.closing, self.ttc, self.ttc_approaching = 0.0, math.inf, False
      self.ttc_hold = max(0, self.ttc_hold - 1)
      return
    if was_far and not self.history:
      # A far car just became measurable: no unguarded frames while the estimator fills.
      self.ttc_hold = max(self.ttc_hold, round(TTC_HANDOFF_S / DT_MDL))
    if self.history and abs(d - self.history[-1]) >= NEAR_JUMP_M:
      self.history.clear()  # another object
    self.history.append(d)
    n = len(self.history)
    if n < TTC_MIN_SAMPLES:
      self.closing, self.ttc, self.ttc_approaching = 0.0, math.inf, False
      self.ttc_hold = max(0, self.ttc_hold - 1)
      return
    k_mean = 0.5 * (n - 1)
    d_mean = sum(self.history) / n
    num = sum((k - k_mean) * (dk - d_mean) for k, dk in enumerate(self.history))
    den = DT_MDL * sum((k - k_mean) ** 2 for k in range(n))
    slope = num / den if den > 0.0 else 0.0
    self.closing = max(0.0, -slope)
    self.ttc = d / self.closing if self.closing > 0.2 else math.inf
    limit = TTC_HIGH_SPEED_S if v_ego >= TTC_HIGH_SPEED_MPS else TTC_BASE_S
    in_band = self.lat <= 0.0 or self.lat <= ADJ_LAT_MAX_M
    if in_band and self.closing >= TTC_MIN_CLOSING_MPS and self.ttc < limit:
      self.ttc_approaching = True
      self.ttc_hold = round(TTC_HOLD_S / DT_MDL)
    else:
      self.ttc_approaching = False
      self.ttc_hold = 0 if slope > 0.5 else max(0, self.ttc_hold - 1)
