"""Bounded longitudinal response to an early CUT-IN risk: a strong one of the corner radar, or a nose about to come in.

Both only take acceleration away, so the response to the leads stays as it is.
"""

from __future__ import annotations

import math
from typing import Any


CUTIN_PREDECEL_MIN_SCORE = 0.15
CUTIN_PREDECEL_MIN_TTC_S = 2.5
CUTIN_PREDECEL_MAX_TTC_S = 8.0
CUTIN_PREDECEL_MIN_ACCEL_LIMIT = -0.65
CUTIN_PREDECEL_MAX_ACCEL_LIMIT = -0.25
CUTIN_PREDECEL_MAX_JERK_STEP = 0.15
NORMAL_MAX_ACCEL_STEP = 0.05

# A car beside us whose nose is about to cross our lane line at low speed (radar_motion/nose_in.py, setting 3).
# It is published as leadCutInRisk with this score; the scores of the controller are probabilities, 0 to 1.
NOSE_IN_SCORE = 2.0
NOSE_IN_MIN_ACCEL_LIMIT = -0.5
# Full easing while the gap is well below this many metres plus seconds, none (only no acceleration) from there on.
NOSE_IN_GAP_M = 5.0
NOSE_IN_GAP_S = 1.0
NOSE_IN_GAP_FADE_M = 2.0
# A car that is this much faster than us opens the gap by itself.
NOSE_IN_FASTER_MPS = 0.5
NOSE_IN_PULLING_AWAY_MPS = 1.5
NOSE_IN_MAX_JERK_MPS3 = 1.5


def get_nose_in_accel_limit(lead: Any) -> float | None:
  """The easing for a car about to come in: gentle while the gap is short, none (zero) when it is long enough."""
  d_rel, v_rel, v_lead = float(lead.dRel), float(lead.vRel), float(lead.vLead)
  if not all(math.isfinite(value) for value in (d_rel, v_rel, v_lead)) or d_rel <= 0.0 or v_rel >= NOSE_IN_PULLING_AWAY_MPS:
    return None
  v_ego = max(v_lead - v_rel, 0.0)
  short_m = NOSE_IN_GAP_M + NOSE_IN_GAP_S * v_ego - d_rel
  gap = min(max(short_m / NOSE_IN_GAP_FADE_M, 0.0), 1.0)
  faster = max(v_rel - NOSE_IN_FASTER_MPS, 0.0) / (NOSE_IN_PULLING_AWAY_MPS - NOSE_IN_FASTER_MPS)
  return NOSE_IN_MIN_ACCEL_LIMIT * gap * (1.0 - faster)


def get_cutin_predecel_accel_limit(radar_state: Any) -> float | None:
  """Return a bounded acceleration ceiling, zero or below, for an early risk."""
  lead = getattr(radar_state, "leadCutInRisk", None)
  score = float(getattr(lead, "score", 0.0))
  if (
    lead is None
    or not bool(getattr(lead, "status", False))
    or not bool(getattr(lead, "radar", False))
    or not math.isfinite(score)
    or score < CUTIN_PREDECEL_MIN_SCORE
  ):
    return None
  d_rel = float(getattr(lead, "dRel", 0.0))
  v_rel = float(getattr(lead, "vRel", 0.0))
  if score >= NOSE_IN_SCORE:
    # Only no acceleration here: NoseInEase takes the plan below zero.
    return None if get_nose_in_accel_limit(lead) is None else 0.0
  if not (
    math.isfinite(d_rel)
    and math.isfinite(v_rel)
    and d_rel > 0.0
    and v_rel < 0.0
  ):
    return None
  ttc_s = min(
    CUTIN_PREDECEL_MAX_TTC_S,
    max(CUTIN_PREDECEL_MIN_TTC_S, d_rel / max(-v_rel, 0.1)),
  )
  fraction = (
    (ttc_s - CUTIN_PREDECEL_MIN_TTC_S)
    / (CUTIN_PREDECEL_MAX_TTC_S - CUTIN_PREDECEL_MIN_TTC_S)
  )
  return (
    CUTIN_PREDECEL_MIN_ACCEL_LIMIT
    + fraction * (
      CUTIN_PREDECEL_MAX_ACCEL_LIMIT
      - CUTIN_PREDECEL_MIN_ACCEL_LIMIT
    )
  )


def apply_cutin_predecel_accel_limit(
  maximum_accel: float,
  a_desired: float,
  predecel_limit: float | None,
) -> float:
  """Apply the risk ceiling with a bounded per-plan acceleration step."""
  requested = (
    float(maximum_accel)
    if predecel_limit is None
    else min(float(maximum_accel), float(predecel_limit))
  )
  maximum_step = (
    NORMAL_MAX_ACCEL_STEP
    if predecel_limit is None
    else CUTIN_PREDECEL_MAX_JERK_STEP
  )
  return max(requested, float(a_desired) - maximum_step)


class NoseInEase:
  """Bring the planned acceleration down to the easing for a nose about to come in.

  A ceiling below zero in the planner does not do this: it limits the cruise speed plan, which hardly
  slows us while a lead is followed and slows us ever more without one.
  """

  def __init__(self) -> None:
    self.cap: float | None = None

  def apply(self, target: float, previous: float, dt: float, radar_state: Any, active: bool) -> float:
    lead = radar_state.leadCutInRisk
    limit = get_nose_in_accel_limit(lead) if active and lead.status and lead.score >= NOSE_IN_SCORE else None
    if limit is None:
      self.cap = None
      return target
    step = NOSE_IN_MAX_JERK_MPS3 * dt
    cap = max(previous, limit) if self.cap is None else self.cap
    self.cap = min(max(limit, cap - step), cap + step)
    return min(target, self.cap)
