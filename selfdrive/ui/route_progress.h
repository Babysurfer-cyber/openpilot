#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// Display-only route progress. Optional per-section congestion from the
// patched CarrotNM sender is validated and rendered separately in carrot.cc.
// If traffic is absent or invalid, the original neutral/cyan progress remains.
namespace route_progress {

// A navigation SDK can round remaining distance up by a few metres at route
// start. Tolerate only this small overshoot; larger mismatches still clear
// the HUD marker rather than displaying incorrect position or traffic.
constexpr int MAX_REMAINING_OVERSHOOT_M = 5;

struct Snapshot {
  bool visible = false;
  int total_m = 0;
  int traveled_m = 0;
  int remaining_m = 0;
  float fraction = 0.0f;
};

// Live route and guidance status must agree. On disconnect, reroute, off-route
// or stale/absent data we never retain the previous progress marker.
inline Snapshot calculate(bool connected, bool status_present,
                          bool guidance_active, bool off_route,
                          bool route_present, bool route_meta_present,
                          int total_m, int remaining_m) {
  if (!connected || !status_present || !guidance_active || off_route ||
      !route_present || !route_meta_present ||
      total_m <= 0 || total_m > 2000000 ||
      remaining_m < 0 || remaining_m > total_m + MAX_REMAINING_OVERSHOOT_M) {
    return {};
  }
  const int normalized_remaining_m = remaining_m > total_m ? total_m : remaining_m;
  const int traveled_m = total_m - normalized_remaining_m;
  return {true, total_m, traveled_m, normalized_remaining_m,
          static_cast<float>(traveled_m) / static_cast<float>(total_m)};
}

// Display-only SafeGuiding horizon. Keep the full route data for control.
// The bar is always a fixed 1 km scale starting at the car; road beyond the
// received preview stays neutral gray, so the "1km" label is always true.
constexpr int SAFE_PREVIEW_MAX_M = 1000;
// Fixed white lines at the Auto Mode trigger distances of
// selfdrive/carrot/route_congestion_cruise.py (slow 100 m, jam 200 m).
constexpr int SAFE_PREVIEW_MARKS_M[] = {100, 200};

// origin_m is the displayed car position in the received road's own meters.
inline Snapshot safe_preview(const Snapshot &route, double origin_m) {
  if (!route.visible || !std::isfinite(origin_m) || origin_m < 0.0 ||
      origin_m >= route.total_m) {
    return {};
  }
  const double road_ahead_m = std::min<double>(route.total_m - origin_m, SAFE_PREVIEW_MAX_M);
  const int ahead = static_cast<int>(std::floor(road_ahead_m));
  if (ahead <= 0) return {};
  return {true, SAFE_PREVIEW_MAX_M, 0, ahead, 0.0f};
}

struct PreviewSegment {
  double start_m = 0.0;
  double length_m = 0.0;
};

inline PreviewSegment clip_safe_segment(double origin_m, double start_m, double length_m) {
  if (!std::isfinite(origin_m) || !std::isfinite(start_m) || !std::isfinite(length_m) ||
      origin_m < 0.0 || start_m < 0.0 || length_m <= 0.0) {
    return {};
  }
  const double left = std::max(start_m, origin_m);
  const double right = std::min(start_m + length_m, origin_m + SAFE_PREVIEW_MAX_M);
  if (right <= left) return {};
  return {left - origin_m, right - left};
}

// Display-only motion of the SafeGuiding bar between CarrotNM records, which
// only arrive with each navigation position update. Between records the car
// position advances by vEgo at the UI frame rate; each record then corrects it
// gently. Nothing here feeds control.
constexpr double SAFE_FLOW_MAX_EXTRAPOLATION_S = 2.0;  // stop guessing when records pause
constexpr double SAFE_FLOW_SNAP_M = 30.0;              // a larger correction jumps at once
constexpr double SAFE_FLOW_TAU_S = 0.3;                // smoothing of small corrections
constexpr double SAFE_FLOW_MAX_GAP_S = 1.0;            // bar hidden this long: start afresh
constexpr double SAFE_FLOW_MAX_SPEED_MS = 70.0;

struct SafeFlow {
  bool valid = false;
  int total_m = 0;  // identifies the received road; a new road restarts the motion
  double origin_m = 0.0;
  double last_s = 0.0;
};

// route is the validated snapshot of the latest record (traveled_m = moved).
inline double safe_flow_update(SafeFlow &flow, const Snapshot &route,
                               double received_s, double now_s, double v_ego) {
  const double speed = std::isfinite(v_ego) ? std::clamp(v_ego, 0.0, SAFE_FLOW_MAX_SPEED_MS) : 0.0;
  const double age = now_s - received_s;
  const double ahead_s = std::isfinite(age) ? std::clamp(age, 0.0, SAFE_FLOW_MAX_EXTRAPOLATION_S) : 0.0;
  const double target = std::min<double>(route.total_m, route.traveled_m + speed * ahead_s);
  const double dt = now_s - flow.last_s;
  if (!flow.valid || flow.total_m != route.total_m || !std::isfinite(dt) || dt < 0.0 ||
      dt > SAFE_FLOW_MAX_GAP_S || std::fabs(target - flow.origin_m) > SAFE_FLOW_SNAP_M) {
    flow = {true, route.total_m, target, now_s};
    return target;
  }
  // Move with the car, then pull toward the latest record. On the same road
  // the bar never steps backwards; it simply waits for the record to catch up.
  double next = std::min<double>(route.total_m, flow.origin_m + speed * dt);
  next += (target - next) * (1.0 - std::exp(-dt / SAFE_FLOW_TAU_S));
  flow.origin_m = std::max(flow.origin_m, next);
  flow.last_s = now_s;
  return flow.origin_m;
}

// Match the navigational maneuvers handled by CarrotServ's TBT mapping,
// without consulting AutoTurnControl mode or any longitudinal control state.
// Exclude informational-only notices and tollgates, just as the existing HUD
// flag did for xTurnInfo=0 and xTurnInfo=6.
inline bool atc_route_maneuver(int turn_type) {
  switch (turn_type) {
    // Left/right turns, forks, exits, roundabouts, U-turn, destination.
    case 12: case 16: case 13: case 19:
    case 102: case 105: case 112: case 115:
    case 101: case 104: case 111: case 114:
    case 7: case 44: case 17: case 75: case 76: case 118:
    case 6: case 43: case 73: case 74: case 123: case 124: case 117:
    case 131: case 132: case 140: case 141: case 133: case 134:
    case 135: case 136: case 137: case 138: case 139: case 142:
    case 14: case 201:
      return true;
    default:
      return false;
  }
}

// Read-only marker for the current upcoming ATC maneuver on the *same* route.
// Never infer its position from a different route, stale guidance, or a turn
// distance beyond the verified remaining journey. No vehicle control changes.
struct AtcMarker {
  bool visible = false;
  float fraction = 0.0f;
};

inline AtcMarker atc_marker(const Snapshot &route, bool guidance_present,
                            bool atc_maneuver, int maneuver_distance_m) {
  if (!route.visible || !guidance_present || !atc_maneuver ||
      maneuver_distance_m <= 0 || maneuver_distance_m > route.remaining_m) {
    return {};
  }
  const int atc_position_m = route.traveled_m + maneuver_distance_m;
  if (atc_position_m > route.total_m) return {};
  return {true, static_cast<float>(atc_position_m) / static_cast<float>(route.total_m)};
}

}  // namespace route_progress
