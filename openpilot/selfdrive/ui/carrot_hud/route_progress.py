"""Display-only route progress (ms-xy route_progress.h).

Optional per-section congestion from the patched CarrotNM sender is validated and rendered separately.
If traffic is absent or invalid, the original neutral/cyan progress remains. Nothing here feeds control.
"""
import math
from dataclasses import dataclass

# A navigation SDK can round remaining distance up by a few meters at route start. Tolerate only this small
# overshoot; larger mismatches still clear the HUD marker rather than displaying incorrect position or traffic.
MAX_REMAINING_OVERSHOOT_M = 5


@dataclass(frozen=True)
class Snapshot:
  visible: bool = False
  total_m: int = 0
  traveled_m: int = 0
  remaining_m: int = 0
  fraction: float = 0.0


def calculate(connected: bool, status_present: bool, guidance_active: bool, off_route: bool,
              route_present: bool, route_meta_present: bool, total_m: int, remaining_m: int) -> Snapshot:
  """Live route and guidance status must agree. On disconnect, reroute, off-route or stale/absent data
  the previous progress marker is never retained."""
  if (not connected or not status_present or not guidance_active or off_route or
      not route_present or not route_meta_present or
      total_m <= 0 or total_m > 2000000 or
      remaining_m < 0 or remaining_m > total_m + MAX_REMAINING_OVERSHOOT_M):
    return Snapshot()
  normalized_remaining_m = total_m if remaining_m > total_m else remaining_m
  traveled_m = total_m - normalized_remaining_m
  return Snapshot(True, total_m, traveled_m, normalized_remaining_m, traveled_m / total_m)


# Display-only SafeGuiding horizon. The full route data stays for control. The bar is always a fixed 1 km scale
# starting at the car; road beyond the received preview stays neutral gray, so the "1km" label is always true.
SAFE_PREVIEW_MAX_M = 1000
# Fixed white lines at the Auto Mode trigger distances of selfdrive/carrot/route_congestion_cruise.py
# (slow 100 m, jam 200 m).
SAFE_PREVIEW_MARKS_M = (100, 200)


def safe_preview(route: Snapshot, origin_m: float) -> Snapshot:
  """origin_m is the displayed car position in the received road's own meters."""
  if not route.visible or not math.isfinite(origin_m) or origin_m < 0.0 or origin_m >= route.total_m:
    return Snapshot()
  road_ahead_m = min(route.total_m - origin_m, float(SAFE_PREVIEW_MAX_M))
  ahead = int(math.floor(road_ahead_m))
  if ahead <= 0:
    return Snapshot()
  return Snapshot(True, SAFE_PREVIEW_MAX_M, 0, ahead, 0.0)


@dataclass(frozen=True)
class PreviewSegment:
  start_m: float = 0.0
  length_m: float = 0.0


def clip_safe_segment(origin_m: float, start_m: float, length_m: float) -> PreviewSegment:
  if (not math.isfinite(origin_m) or not math.isfinite(start_m) or not math.isfinite(length_m) or
      origin_m < 0.0 or start_m < 0.0 or length_m <= 0.0):
    return PreviewSegment()
  left = max(start_m, origin_m)
  right = min(start_m + length_m, origin_m + SAFE_PREVIEW_MAX_M)
  if right <= left:
    return PreviewSegment()
  return PreviewSegment(left - origin_m, right - left)


# Display-only motion of the SafeGuiding bar between CarrotNM records, which only arrive with each navigation
# position update. Between records the car position advances by vEgo at the UI frame rate; each record then
# corrects it gently.
SAFE_FLOW_MAX_EXTRAPOLATION_S = 2.0  # stop guessing when records pause
SAFE_FLOW_SNAP_M = 30.0              # a larger correction jumps at once
SAFE_FLOW_TAU_S = 0.3                # smoothing of small corrections
SAFE_FLOW_MAX_GAP_S = 1.0            # bar hidden this long: start afresh
SAFE_FLOW_MAX_SPEED_MS = 70.0


def _clamp(value: float, lo: float, hi: float) -> float:
  return max(lo, min(value, hi))


class SafeFlow:
  def __init__(self):
    self.valid = False
    self.total_m = 0  # identifies the received road; a new road restarts the motion
    self.origin_m = 0.0
    self.last_s = 0.0

  def update(self, route: Snapshot, received_s: float, now_s: float, v_ego: float) -> float:
    """route is the validated snapshot of the latest record (traveled_m = moved)."""
    speed = _clamp(v_ego, 0.0, SAFE_FLOW_MAX_SPEED_MS) if math.isfinite(v_ego) else 0.0
    age = now_s - received_s
    ahead_s = _clamp(age, 0.0, SAFE_FLOW_MAX_EXTRAPOLATION_S) if math.isfinite(age) else 0.0
    target = min(float(route.total_m), route.traveled_m + speed * ahead_s)
    dt = now_s - self.last_s
    if (not self.valid or self.total_m != route.total_m or not math.isfinite(dt) or dt < 0.0 or
        dt > SAFE_FLOW_MAX_GAP_S or abs(target - self.origin_m) > SAFE_FLOW_SNAP_M):
      self.valid, self.total_m, self.origin_m, self.last_s = True, route.total_m, target, now_s
      return target
    # Move with the car, then pull toward the latest record. On the same road the bar never steps backwards;
    # it simply waits for the record to catch up.
    nxt = min(float(route.total_m), self.origin_m + speed * dt)
    nxt += (target - nxt) * (1.0 - math.exp(-dt / SAFE_FLOW_TAU_S))
    self.origin_m = max(self.origin_m, nxt)
    self.last_s = now_s
    return self.origin_m


# Navigational maneuvers handled by CarrotServ's TBT mapping, without consulting AutoTurnControl mode or any
# longitudinal control state. Informational-only notices and tollgates are excluded, as the HUD flag did for
# xTurnInfo=0 and xTurnInfo=6.
_ATC_ROUTE_MANEUVERS = frozenset({
  # Left/right turns, forks, exits, roundabouts, U-turn, destination.
  12, 16, 13, 19,
  102, 105, 112, 115,
  101, 104, 111, 114,
  7, 44, 17, 75, 76, 118,
  6, 43, 73, 74, 123, 124, 117,
  131, 132, 140, 141, 133, 134,
  135, 136, 137, 138, 139, 142,
  14, 201,
})


def atc_route_maneuver(turn_type: int) -> bool:
  return turn_type in _ATC_ROUTE_MANEUVERS


@dataclass(frozen=True)
class AtcMarker:
  visible: bool = False
  fraction: float = 0.0


def atc_marker(route: Snapshot, guidance_present: bool, atc_maneuver: bool, maneuver_distance_m: int) -> AtcMarker:
  """Read-only marker for the current upcoming ATC maneuver on the *same* route. Never inferred from a different
  route, stale guidance, or a turn distance beyond the verified remaining journey."""
  if (not route.visible or not guidance_present or not atc_maneuver or
      maneuver_distance_m <= 0 or maneuver_distance_m > route.remaining_m):
    return AtcMarker()
  atc_position_m = route.traveled_m + maneuver_distance_m
  if atc_position_m > route.total_m:
    return AtcMarker()
  return AtcMarker(True, atc_position_m / route.total_m)


def safe_flow_update(flow: SafeFlow, route: Snapshot, received_s: float, now_s: float, v_ego: float) -> float:
  """Free-function form of SafeFlow.update, as the C++ helper was called."""
  return flow.update(route, received_s, now_s, v_ego)
