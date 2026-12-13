"""Route-curve speed from the stock navigation's curvature profile (VehicleNaviRouteCurve, a wip setting).

carState carries the curves ahead on the car's selected stock-navigation route (opendbc navi_turn.py: distance,
signed radius; each entry tighter than every nearer one). A curve's target speed is carrot navi's own route table
(radius -> km/h, atc_route_geometry.CURVE_LOOKUP_*) times MapTurnSpeedFactor, never below
AutoCurveSpeedLowerLimit. The speed allowed now reaches that target VehicleNaviRouteCurveTime seconds before the
curve at AutoNaviSpeedDecelRate (carrot_serv.calculate_current_speed); the lowest one is the "route" source.
The radius comes from a fit to recorded EV6 drives (log analysis only, not a vehicle test).
"""
from dataclasses import dataclass
import math

import numpy as np

from openpilot.selfdrive.carrot.atc_route_geometry import CURVE_LOOKUP_BP, CURVE_LOOKUP_VALS

ROUTE_CURVE_OFF, ROUTE_CURVE_SHADOW, ROUTE_CURVE_HIGHWAY, ROUTE_CURVE_ALL = 0, 1, 2, 3
HIGHWAY_LINK_CLASSES = (1, 2, 3)  # 4A3 LinkClass: motorway, IC link, JC link
TARGET_BUCKET_KPH = 10  # the shadow log changes when the limiting curve's target crosses a bucket


@dataclass(frozen=True)
class RouteCurveLimit:
  speed: float  # km/h allowed now
  target: float  # km/h in the curve
  distance: float  # m to the curve, <= 0 inside it
  radius: float  # m, + right / - left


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


def route_curve_limit(CS, factor, lower_limit, approach):
  """The lowest speed the stock route's curves allow now (RouteCurveLimit), or None without a valid curve.

  approach(distance_m, target_kph) is the speed allowed now that still reaches target_kph at the curve.
  """
  try:
    if not CS.vehicleNaviCurveValid:
      return None
    pairs = list(zip(CS.vehicleNaviCurveDistances, CS.vehicleNaviCurveRadii, strict=True))
  except (AttributeError, TypeError, ValueError):
    return None
  best = None
  for distance, radius in pairs:
    distance, radius = float(distance), float(radius)
    if not (math.isfinite(distance) and math.isfinite(radius)) or radius == 0.0:
      continue
    target = curve_target_kph(radius, factor, lower_limit)
    speed = target if distance <= 0.0 else approach(distance, target)
    if best is None or speed < best.speed:
      best = RouteCurveLimit(speed, target, distance, radius)
  return best


def limiting(limit, reference_kph):
  """True when the limit is below the reference speed (the set cruise speed, or the car's speed)."""
  return limit is not None and limit.speed < reference_kph


def target_bucket(limit, reference_kph):
  """The limiting curve's target rounded down to TARGET_BUCKET_KPH, -1 when nothing limits (log key)."""
  if not limiting(limit, reference_kph):
    return -1
  return int(limit.target // TARGET_BUCKET_KPH * TARGET_BUCKET_KPH)
