"""Route-curve speed from the stock navigation's curvature profile (VehicleNaviRouteCurve, a wip setting).

carState carries the curves ahead on the car's selected stock-navigation route (opendbc navi_turn.py: distance,
signed radius; each entry tighter than every nearer one). A curve's target speed is carrot navi's own route table
(radius -> km/h, atc_route_geometry.CURVE_LOOKUP_*) times MapTurnSpeedFactor, never below
AutoCurveSpeedLowerLimit or 20 km/h (route_speed.route_speed_floor). The speed allowed now reaches that target VehicleNaviRouteCurveTime seconds before the
curve at AutoNaviSpeedDecelRate (carrot_serv.calculate_current_speed); the lowest one is the "route" source.
The radius comes from a fit to recorded EV6 drives (log analysis only, not a vehicle test).

VehicleNaviRouteCurveReserve (wip, default off) starts that approach earlier by the time the planner needs to
build its deceleration up (ramp_reserve_s): much earlier for a fast approach to a tight curve, hardly at all for a
small speed gap. All road classes the mode allows use it.

VehicleNaviAtcReserve (wip, default off) does the same for the stock navigation's ATC turns, exits and forks
(AtcReserve, used by carrot_serv.update_auto_turn), with ATC_RESERVE_GAIN times the time.
"""
from dataclasses import dataclass
import math

import numpy as np

from openpilot.selfdrive.carrot.atc_route_geometry import CURVE_LOOKUP_BP, CURVE_LOOKUP_VALS

ROUTE_CURVE_OFF, ROUTE_CURVE_SHADOW, ROUTE_CURVE_HIGHWAY, ROUTE_CURVE_ALL = 0, 1, 2, 3
HIGHWAY_LINK_CLASSES = (1, 2, 3)  # 4A3 LinkClass: motorway, IC link, JC link
TARGET_BUCKET_KPH = 10  # the shadow log changes when the limiting curve's target crosses a bucket

# How fast the longitudinal planner builds deceleration toward a lower desired speed (m/s^3). Fitted to the
# approaches of recorded EV6 drives (log analysis, not a vehicle test): from cruising it took about 3 s to reach
# 1.6 m/s^2, and the car finished the approach braking at about 2 m/s^2.
PLANNER_DECEL_JERK = 0.5
RESERVE_ACCEL_MAX = 1.0  # m/s^2: the current acceleration counted at most (accelerating needs a longer build-up)
# ATC targets are far below the approach speed and leave less room than a curve's arrival time. In a closed-loop
# simulation of the production planner (50-70 km/h to a 20 km/h turn, turn end 4 s, not a vehicle test) the car was
# still 14-22 km/h over the target at the turn end distance without a reserve, 6-13 with 1.0 and 3-10 with 1.5;
# 2.0 gains little more (2-7) and starts 55-68 % farther out than without one.
ATC_RESERVE_GAIN = 1.5


@dataclass(frozen=True)
class RouteCurveLimit:
  speed: float  # km/h allowed now
  target: float  # km/h in the curve
  distance: float  # m to the curve, <= 0 inside it
  radius: float  # m, + right / - left
  reserve: float = 0.0  # m the approach was moved earlier (VehicleNaviRouteCurveReserve)


def curve_target_kph(radius, factor, lower_limit):
  curvature = 1.0 / max(abs(radius), 1.0)
  return max(float(np.interp(curvature, CURVE_LOOKUP_BP, CURVE_LOOKUP_VALS)) * factor, float(lower_limit))


def route_curve_gate(mode, CS, blocker):
  """'' when the stock route's curves may set the speed, otherwise why not (for the log).

  Shadow (1) judges every road, so its log shows both what 2 (motorway, IC, JC) and 3 (all roads) would do.
  Another navigation that owns guidance (CarrotNavi destination guidance, legacy, Waze, navInstruction)
  keeps its own route: the stock route may be a different one.
  """
  if mode == ROUTE_CURVE_OFF:
    return "off"
  if CS is None:
    return "no_car_state"
  if blocker is not None:
    return blocker
  if mode == ROUTE_CURVE_HIGHWAY:
    try:
      highway = bool(CS.navDataValid) and int(CS.navLinkClass) in HIGHWAY_LINK_CLASSES
    except (AttributeError, TypeError, ValueError):
      highway = False
    if not highway:
      return "link"
  return ""


def ramp_reserve_s(v_ego, target_kph, a_ego, decel):
  """Seconds to start the approach to a curve earlier, for the planner's deceleration build-up.

  The approach assumes `decel` (m/s^2) from the moment the allowed speed drops below the car's speed. The planner
  builds deceleration up at about PLANNER_DECEL_JERK, so it falls behind the falling allowed speed and makes up
  for it by braking harder just before the curve. Once the allowed speed has fallen for the whole build-up, the
  car is half the build-up behind: that is the reserve. It is longer while accelerating, shorter while already
  braking, and fades out quadratically for a small gap between the car's speed and the curve's target, whose
  allowed speed stops falling before the build-up matters.
  """
  try:
    v_ego, target_kph, a_ego, decel = float(v_ego), float(target_kph), float(a_ego), float(decel)
  except (TypeError, ValueError):
    return 0.0
  if not all(math.isfinite(x) for x in (v_ego, target_kph, a_ego, decel)) or decel <= 0.0:
    return 0.0
  gap = v_ego - target_kph / 3.6
  build_up = (decel + min(max(a_ego, -decel), RESERVE_ACCEL_MAX)) / PLANNER_DECEL_JERK
  if gap <= 0.0 or build_up <= 0.0:
    return 0.0
  falling = gap / decel
  return 0.5 * build_up * min(1.0, (falling / build_up) ** 2)


class CurveReserve:
  """Keep a bounded release tail only for the same approaching ADASIS curve."""
  RELEASE_TAU_S = 0.6
  MAX_EXTRA_S = 0.2
  MAX_GAP_S = 0.25

  def __init__(self):
    self.reset()

  def reset(self):
    self.key = self.time = None
    self.samples = {}

  def begin_frame(self, now, key, speed):
    dt = now - self.time if self.time is not None else 0.
    previous = self.samples if key == self.key and 0 < dt <= self.MAX_GAP_S else {}
    self.key, self.time, self.samples = key, now, {}
    decay = math.exp(-dt / self.RELEASE_TAU_S) if previous else 0.

    def stabilize(radius, distance, raw):
      # Signed radii are unique in a profile. Check distance too for a repeated radius farther along.
      if raw <= 0. or not math.isfinite(raw):
        return 0.
      old = previous.get(radius)
      reserve = raw
      if old is not None and abs(old[0] - distance - speed * dt) <= 2.:
        reserve += min(speed * self.MAX_EXTRA_S, max(0., old[1] - raw) * decay)
      self.samples[radius] = (distance, reserve)
      return reserve

    return stabilize


class AtcReserve:
  """m the stock navigation's ATC point counts as nearer (VehicleNaviAtcReserve), 0 for no speed gap.

  The recorded aEgo jumps by 0.1 m/s^2 rms (up to 1) every 0.05 s and the larger gain would turn that into jumps of
  several km/h in the ATC speed, so the acceleration is low-pass filtered. In the simulation with the recorded noise
  0.5 s kept the ATC speed as steady as without the reserve and the approach the same.
  """
  ACCEL_TAU_S = 0.5
  MAX_GAP_S = 0.25  # without an update this long (another item, cancel) the next one starts from its own acceleration

  def __init__(self):
    self.time = self.a_ego = None

  def update(self, now, v_ego, target_kph, a_ego, decel):
    try:
      v_ego, a_ego = max(0.0, float(v_ego)), float(a_ego)
    except (TypeError, ValueError):
      v_ego = a_ego = math.nan
    if not (math.isfinite(v_ego) and math.isfinite(a_ego)):
      self.time = self.a_ego = None
      return 0.0
    dt = now - self.time if self.time is not None else -1.0
    if 0.0 <= dt <= self.MAX_GAP_S:
      a_ego = self.a_ego + (a_ego - self.a_ego) * dt / (self.ACCEL_TAU_S + dt)
    self.time, self.a_ego = now, a_ego
    return v_ego * ramp_reserve_s(v_ego, target_kph, a_ego, decel) * ATC_RESERVE_GAIN


def route_curve_limit(CS, factor, lower_limit, approach, reserve_decel=None, *, stabilize=None):
  """The lowest speed the stock route's curves allow now (RouteCurveLimit), or None without a valid curve.

  approach(distance_m, target_kph) is the speed allowed now that still reaches target_kph at the curve.
  With reserve_decel (the approach's m/s^2; None = off) each curve ahead counts as nearer by vEgo times
  ramp_reserve_s.
  """
  try:
    if not CS.vehicleNaviCurveValid:
      return None
    pairs = list(zip(CS.vehicleNaviCurveDistances, CS.vehicleNaviCurveRadii, strict=True))
  except (AttributeError, TypeError, ValueError):
    return None
  v_ego = a_ego = 0.0
  if reserve_decel is not None:
    try:
      v_ego, a_ego = float(CS.vEgo), float(CS.aEgo)
    except (AttributeError, TypeError, ValueError):
      reserve_decel = None
    if not (math.isfinite(v_ego) and v_ego > 0.0):
      reserve_decel = None
  best = None
  for distance, radius in pairs:
    distance, radius = float(distance), float(radius)
    if not (math.isfinite(distance) and math.isfinite(radius)) or radius == 0.0:
      continue
    target = curve_target_kph(radius, factor, lower_limit)
    reserve = 0.0
    if distance <= 0.0:
      speed = target
    else:
      if reserve_decel is not None:
        reserve = v_ego * ramp_reserve_s(v_ego, target, a_ego, reserve_decel)
        if stabilize is not None:
          reserve = stabilize(radius, distance, reserve)
      speed = approach(max(distance - reserve, 0.0), target)
    if best is None or speed < best.speed:
      best = RouteCurveLimit(speed, target, distance, radius, reserve)
  return best


def limiting(limit, reference_kph):
  """True when the limit is below the reference speed (the set cruise speed, or the car's speed)."""
  return limit is not None and limit.speed < reference_kph


def target_bucket(limit, reference_kph):
  """The limiting curve's target rounded down to TARGET_BUCKET_KPH, -1 when nothing limits (log key)."""
  if not limiting(limit, reference_kph):
    return -1
  return int(limit.target // TARGET_BUCKET_KPH * TARGET_BUCKET_KPH)
