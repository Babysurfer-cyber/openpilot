#include <cassert>
#include <cmath>
#include "selfdrive/ui/route_progress.h"

int main() {
  using route_progress::calculate;
  auto normal = calculate(true, true, true, false, true, true, 20000, 12600);
  assert(normal.visible && normal.total_m == 20000 && normal.traveled_m == 7400);
  assert(std::fabs(normal.fraction - 0.37f) < 0.0001f);
  // A re-route is a fresh snapshot rather than the old traveled-distance accumulator.
  auto rerouted = calculate(true, true, true, false, true, true, 25000, 18000);
  assert(rerouted.visible && rerouted.traveled_m == 7000);
  assert(std::fabs(rerouted.fraction - 0.28f) < 0.0001f);
  assert(!calculate(true, true, true, true, true, true, 20000, 12000).visible);
  assert(!calculate(true, false, true, false, true, true, 20000, 12000).visible);
  assert(!calculate(true, true, true, false, true, false, 20000, 12000).visible);
  assert(!calculate(false, true, true, false, true, true, 20000, 12000).visible);
  assert(!calculate(true, true, true, false, true, true, 20000, 21000).visible);
  // Regression: CarrotNM can report total=6329m and remaining=6330m at
  // route start. Keep the HUD visible and clamp the marker to 0% traveled.
  auto rounded_start = calculate(true, true, true, false, true, true, 6329, 6330);
  assert(rounded_start.visible && rounded_start.remaining_m == 6329);
  assert(rounded_start.traveled_m == 0 && rounded_start.fraction == 0.0f);
  auto rounding_limit = calculate(true, true, true, false, true, true, 6329, 6334);
  assert(rounding_limit.visible && rounding_limit.fraction == 0.0f);
  // Do not mask an actual route mismatch or loss of navigation validity.
  assert(!calculate(true, true, true, false, true, true, 6329, 6335).visible);
  assert(!calculate(true, true, true, true, true, true, 6329, 6330).visible);
  assert(!calculate(true, true, true, false, true, true, 0, 0).visible);
  assert(calculate(true, true, true, false, true, true, 20000, 20000).fraction == 0.0f);

  // Safe preview is relative to the car, never longer than 1000 m.
  const auto preview = route_progress::safe_preview(normal);
  assert(preview.visible && preview.total_m == 1000 && preview.remaining_m == 1000);
  assert(preview.traveled_m == 0 && preview.fraction == 0.0f);
  auto clip = [&](int start, int length, int expected_start, int expected_length) {
    auto s = route_progress::clip_safe_segment(normal, start, length);
    assert(s.start_m == expected_start && s.length_m == expected_length);
  };
  clip(7000, 300, 0, 0);       // behind
  clip(7300, 200, 0, 100);     // spans current position
  clip(7600, 400, 200, 400);   // wholly visible
  clip(8300, 300, 900, 100);   // spans 1km boundary
  clip(8400, 100, 0, 0);       // starts at boundary
  clip(8500, 100, 0, 0);       // entirely beyond boundary
  clip(7400, 1000, 0, 1000);   // exact horizon
  clip(7400, 0, 0, 0);         // invalid segment
  clip(-1, 100, 0, 0);         // invalid segment
  auto short_route = calculate(true, true, true, false, true, true, 2000, 450);
  assert(route_progress::safe_preview(short_route).total_m == 450);
  auto short_clip = route_progress::clip_safe_segment(short_route, 1900, 200);
  assert(short_clip.start_m == 350 && short_clip.length_m == 100);
  assert(!route_progress::safe_preview({}).visible);
  assert(!route_progress::safe_preview(calculate(true, true, true, false, true, true, 2000, 0)).visible);
  // Verify the underlying destination-route snapshot is unchanged.
  assert(normal.total_m == 20000 && normal.remaining_m == 12600 && normal.traveled_m == 7400);

  // Route guidance classification must not depend on ATC control mode.
  // These are the raw CarrotNavi SDK turn types, not carrotMan's atcType.
  assert(route_progress::atc_route_maneuver(12));   // left turn
  assert(route_progress::atc_route_maneuver(13));   // right turn
  assert(route_progress::atc_route_maneuver(101));  // off-ramp
  assert(route_progress::atc_route_maneuver(131));  // roundabout
  assert(route_progress::atc_route_maneuver(14));   // U-turn
  assert(route_progress::atc_route_maneuver(201));  // destination
  assert(!route_progress::atc_route_maneuver(51));   // notification
  assert(!route_progress::atc_route_maneuver(153));  // tollgate
  assert(!route_progress::atc_route_maneuver(249));  // tollgate
  assert(!route_progress::atc_route_maneuver(-1));   // invalid
  assert(!route_progress::atc_route_maneuver(999));  // unrecognized

  // Current guidance 1000m ahead is at 8400m of the same 20000m route.
  auto atc = route_progress::atc_marker(normal, true, true, 1000);
  assert(atc.visible && std::fabs(atc.fraction - 0.42f) < 0.0001f);
  // Re-route must always use the new route progress, not cached coordinates.
  auto rerouted_atc = route_progress::atc_marker(rerouted, true, true, 1000);
  assert(rerouted_atc.visible && std::fabs(rerouted_atc.fraction - 0.32f) < 0.0001f);
  // Valid far maneuver at the very end of the route is still in-bounds.
  auto atc_at_end = route_progress::atc_marker(normal, true, true, normal.remaining_m);
  assert(atc_at_end.visible && atc_at_end.fraction == 1.0f);
  assert(!route_progress::atc_marker({}, true, true, 1000).visible);
  assert(!route_progress::atc_marker(normal, false, true, 1000).visible);
  assert(!route_progress::atc_marker(normal, true, false, 1000).visible);
  assert(!route_progress::atc_marker(normal, true, true, 0).visible);
  assert(!route_progress::atc_marker(normal, true, true, -100).visible);
  assert(!route_progress::atc_marker(normal, true, true, normal.remaining_m + 1).visible);
  assert(!route_progress::atc_marker(normal, true, true, 2000000).visible);
  assert(!route_progress::atc_marker(rounded_start, true, true, 0).visible);
  return 0;
}
