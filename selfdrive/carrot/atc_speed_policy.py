"""ATC target speeds for freeway turns/forks and city turns, ported from carrot-wip's update_auto_turn.

Freeway (3-4): carrot-wip lets a fork keep most of the speed the car carried into it (adaptive) or applies a fixed
freeway ATC speed. This fork offers both as a choice (AutoTurnControlHighwayMode); the default keeps the existing
target (road limit for forks, the configured turn speed for turns). Unlike carrot-wip, the freeway speed applies only
to the ATC turns and forks (xTurnInfo 1-4), not to the tollgate or other items, and a ramp-curve speed after the fork
(when one is known) is never exceeded. The adaptive values are carrot-wip's references, not a safety guarantee: the
curve, camera, lead and road-limit sources stay separate and the lowest one wins.

City turns (3-6): atc_city_turn_speed is carrot-wip's angle -> speed table. Without a validated junction angle it
returns the configured turn speed (the existing, conservative target).
"""
import math

import numpy as np

# AutoTurnControlHighwayMode
ATC_HIGHWAY_MODE_EXISTING = 0
ATC_HIGHWAY_MODE_FIXED = 1
ATC_HIGHWAY_MODE_ADAPTIVE = 2

# carrot-wip constants (reference values)
ATC_ADAPTIVE_KEEP_RATIO = 0.8        # keep at least 80% of the approach speed through the maneuver
ATC_ADAPTIVE_MIN_KPH = 50.0          # never target below this on controlled-access roads
ATC_ADAPTIVE_MAIN_LIMIT_RATIO = 0.6  # floor scales with the main road's limit: 110 -> 66, 100 -> 60, <=83 -> 50
ATC_APPROACH_LATCH_DIST_M = 400.0    # approach speed is frozen inside this distance (before ATC braking starts)
ATC_ITEM_MOVE_BACK_M = 50.0          # a guidance point this much farther than before is a new maneuver

ATC_TURN_SHARP_DEG = 70.0
ATC_TURN_MODERATE_DEG = 30.0
ATC_TURN_SHALLOW_DEG = 15.0
ATC_TURN_MODERATE_KPH = 40.0

# A road class older than this is unknown (signal_road_policy.ROAD_TIMEOUT).
ROAD_CATEGORY_TIMEOUT_S = 10.0


def road_class(category, category_valid, category_time_ns, now_s, link_class, link_valid):
  """(highway, controlled_access) from the navigation road class and the car's HDA link class.

  A fresh navigation road class (0/1 freeway) decides first; the car's link class (navLinkClass 1, the auto
  overtake's highway signal) only fills in when navigation has no fresh class. Ramps (navLinkClass 2 IC / 3 JC)
  are controlled access but not freeway mainline. Unknown or stale data is neither.
  """
  navi = None
  try:
    if category_valid and category_time_ns > 0 and 0 <= now_s - category_time_ns * 1e-9 <= ROAD_CATEGORY_TIMEOUT_S:
      navi = int(category) in (0, 1)
  except (TypeError, ValueError, OverflowError):
    navi = None
  link_valid = bool(link_valid)
  try:
    link = int(link_class)
  except (TypeError, ValueError, OverflowError):
    link, link_valid = 0, False
  highway = navi if navi is not None else (link_valid and link == 1)
  controlled_access = highway or (link_valid and link in (2, 3))
  return bool(highway), bool(controlled_access)


class AtcApproach:
  """Speed and main-road limit the car carried into the current maneuver.

  Frozen (never lowered) inside ATC_APPROACH_LATCH_DIST_M, so the target does not chase the car's own ATC
  deceleration down to the floor (no repeated lowering of the target). It still follows acceleration.
  """

  def __init__(self):
    self.reset()

  def reset(self):
    self.item = None  # [turn_info, distance, approach_kph, main_limit_kph]

  def update(self, turn_info, distance, v_ego_kph, road_kph):
    prev = self.item
    if (prev is None or prev[0] != turn_info or not math.isfinite(distance) or distance <= 0
        or distance > prev[1] + ATC_ITEM_MOVE_BACK_M):
      self.item = [turn_info, distance, v_ego_kph, road_kph]
    else:
      prev[1] = distance
      if distance > ATC_APPROACH_LATCH_DIST_M:
        prev[2] = v_ego_kph
      else:
        prev[2] = max(prev[2], v_ego_kph)
      prev[3] = max(prev[3], road_kph)
    return self.item[2], self.item[3]


def highway_maneuver_speed(mode, fixed_kph, *, highway, controlled_access, approach_kph, main_limit_kph, road_kph):
  """ATC target (km/h) for a turn or fork (xTurnInfo 1-4) on a freeway, or None to keep the existing target."""
  if mode == ATC_HIGHWAY_MODE_FIXED and highway and fixed_kph > 0:
    return float(fixed_kph)
  if mode == ATC_HIGHWAY_MODE_ADAPTIVE and controlled_access:
    floor = max(ATC_ADAPTIVE_MIN_KPH, ATC_ADAPTIVE_MAIN_LIMIT_RATIO * main_limit_kph)
    adaptive = max(floor, ATC_ADAPTIVE_KEEP_RATIO * approach_kph)
    return float(max(road_kph, adaptive))
  return None


def atc_city_turn_speed(angle_deg, turn_speed, road_speed, approach_kph):
  """ATC target for a city turn whose junction angle is angle_deg (None = unknown: the configured turn speed)."""
  if angle_deg is None or not math.isfinite(angle_deg) or angle_deg >= ATC_TURN_SHARP_DEG:
    return turn_speed
  if angle_deg >= ATC_TURN_MODERATE_DEG:
    target = float(np.interp(angle_deg, [ATC_TURN_MODERATE_DEG, ATC_TURN_SHARP_DEG], [ATC_TURN_MODERATE_KPH, turn_speed]))
  else:
    near = max(ATC_TURN_MODERATE_KPH, ATC_ADAPTIVE_KEEP_RATIO * approach_kph)
    target = float(np.interp(angle_deg, [ATC_TURN_SHALLOW_DEG, ATC_TURN_MODERATE_DEG], [near, ATC_TURN_MODERATE_KPH]))
  if road_speed > 0:
    target = min(target, road_speed)
  return max(turn_speed, target)
