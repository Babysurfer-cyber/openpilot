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

  // Safe preview is relative to the car and always a fixed 1000 m scale.
  const auto preview = route_progress::safe_preview(normal, normal.traveled_m);
  assert(preview.visible && preview.total_m == 1000 && preview.remaining_m == 1000);
  assert(preview.traveled_m == 0 && preview.fraction == 0.0f);
  auto near = [](double a, double b) { return std::fabs(a - b) < 1e-6; };
  auto clip = [&](double origin, int start, int length, double expected_start, double expected_length) {
    auto s = route_progress::clip_safe_segment(origin, start, length);
    assert(near(s.start_m, expected_start) && near(s.length_m, expected_length));
  };
  clip(7400, 7000, 300, 0, 0);       // behind
  clip(7400, 7300, 200, 0, 100);     // spans current position
  clip(7400, 7600, 400, 200, 400);   // wholly visible
  clip(7400, 8300, 300, 900, 100);   // spans 1km boundary
  clip(7400, 8400, 100, 0, 0);       // starts at boundary
  clip(7400, 8500, 100, 0, 0);       // entirely beyond boundary
  clip(7400, 7400, 1000, 0, 1000);   // exact horizon
  clip(7400, 7400, 0, 0, 0);         // invalid segment
  clip(7400, -1, 100, 0, 0);         // invalid segment
  clip(-1, 7400, 100, 0, 0);         // invalid origin
  clip(NAN, 7400, 100, 0, 0);        // invalid origin
  // A fractional origin moves every boundary by the same sub-metre amount.
  clip(7412.5, 7600, 400, 187.5, 400);
  clip(7412.5, 8300, 300, 887.5, 112.5);
  // Short remaining road: the scale stays 1000 m, the road beyond stays gray.
  auto short_route = calculate(true, true, true, false, true, true, 2000, 450);
  const auto short_preview = route_progress::safe_preview(short_route, short_route.traveled_m);
  assert(short_preview.visible && short_preview.total_m == 1000 && short_preview.remaining_m == 450);
  auto short_clip = route_progress::clip_safe_segment(short_route.traveled_m, 1900, 100);
  assert(near(short_clip.start_m, 350) && near(short_clip.length_m, 100));
  assert(route_progress::safe_preview(short_route, 1999.5).visible == false);  // under 1 m left
  assert(route_progress::safe_preview(short_route, 1990).remaining_m == 10);
  assert(!route_progress::safe_preview(short_route, 2000).visible);
  assert(!route_progress::safe_preview(short_route, -1).visible);
  assert(!route_progress::safe_preview(short_route, NAN).visible);
  assert(!route_progress::safe_preview({}, 0).visible);
  // Verify the underlying destination-route snapshot is unchanged.
  assert(normal.total_m == 20000 && normal.remaining_m == 12600 && normal.traveled_m == 7400);
  // Fixed distance lines sit at 10% and 20% of the 1 km bar.
  static_assert(sizeof(route_progress::SAFE_PREVIEW_MARKS_M) / sizeof(int) == 2);
  static_assert(route_progress::SAFE_PREVIEW_MARKS_M[0] == 100 && route_progress::SAFE_PREVIEW_MARKS_M[1] == 200);
  assert(near(float(route_progress::SAFE_PREVIEW_MARKS_M[0]) / preview.total_m, 0.1));
  assert(near(float(route_progress::SAFE_PREVIEW_MARKS_M[1]) / preview.total_m, 0.2));

  // The bar flows with vEgo between records instead of stepping per record.
  {
    using route_progress::SafeFlow;
    using route_progress::safe_flow_update;
    auto road = [&](int moved) { return calculate(true, true, true, false, true, true, 2400, 2400 - moved); };
    SafeFlow flow;
    const double v = 20.0;  // 72 km/h
    // First record: starts exactly at the reported position.
    assert(near(safe_flow_update(flow, road(100), 10.0, 10.0, v), 100.0));
    // UI frames at 20 Hz between records move smoothly and monotonically.
    double previous = 100.0;
    for (int i = 1; i <= 20; i++) {
      const double now = 10.0 + 0.05 * i;
      const double origin = safe_flow_update(flow, road(100), 10.0, now, v);
      assert(origin > previous && origin - previous < 1.5);  // < 1.5 m per frame, no jump
      assert(std::fabs(origin - (100.0 + v * (now - 10.0))) < 0.5);
      previous = origin;
    }
    // A record that agrees with the motion changes nothing visible.
    double after = safe_flow_update(flow, road(120), 11.0, 11.05, v);
    assert(after > previous && after - previous < 1.5);
    previous = after;
    // A record slightly behind the estimate: the bar never steps backwards.
    after = safe_flow_update(flow, road(115), 11.10, 11.10, v);
    assert(after >= previous);
    previous = after;
    for (int i = 1; i <= 40; i++) {
      after = safe_flow_update(flow, road(115), 11.10, 11.10 + 0.05 * i, v);
      assert(after >= previous && after - previous < 1.5);
      previous = after;
    }
    // ...and converges back onto the record within a second or two.
    assert(std::fabs(after - (115.0 + v * 2.0)) < 3.0);
    // A record well ahead of the estimate is caught up gradually, not jumped.
    SafeFlow lag;
    safe_flow_update(lag, road(300), 20.0, 20.0, v);
    double before = safe_flow_update(lag, road(300), 20.0, 20.5, v);   // ~310
    double caught = safe_flow_update(lag, road(325), 20.55, 20.55, v);  // record 14 m ahead
    assert(caught > before && caught - before < 6.0);
    for (int i = 1; i <= 20; i++) caught = safe_flow_update(lag, road(325), 20.55, 20.55 + 0.05 * i, v);
    assert(std::fabs(caught - (325.0 + v * 1.0)) < 2.0);
    // Stopped: the bar stays still even though time passes.
    SafeFlow stop;
    safe_flow_update(stop, road(500), 30.0, 30.0, 0.0);
    assert(near(safe_flow_update(stop, road(500), 30.0, 30.9, 0.0), 500.0));
    // Reversing or invalid speed is never used to move the bar.
    assert(near(safe_flow_update(stop, road(500), 30.0, 30.95, -3.0), 500.0));
    assert(near(safe_flow_update(stop, road(500), 30.0, 31.0, NAN), 500.0));
    // Records pause: estimate at most 2 s ahead of the last record.
    SafeFlow pause;
    safe_flow_update(pause, road(1000), 40.0, 40.0, v);
    double paused = 1000.0;
    for (int i = 1; i <= 100; i++) paused = safe_flow_update(pause, road(1000), 40.0, 40.0 + 0.05 * i, v);
    assert(paused < 1000.0 + v * route_progress::SAFE_FLOW_MAX_EXTRAPOLATION_S + v * route_progress::SAFE_FLOW_TAU_S + 1.0);
    // Never past the end of the received road.
    SafeFlow end;
    safe_flow_update(end, road(2390), 50.0, 50.0, v);
    for (int i = 1; i <= 20; i++) assert(safe_flow_update(end, road(2390), 50.0, 50.0 + 0.05 * i, v) <= 2400.0);
    // A new road (new request) or a big correction starts afresh at the record.
    SafeFlow fresh;
    safe_flow_update(fresh, road(900), 60.0, 60.0, v);
    safe_flow_update(fresh, road(900), 60.0, 60.5, v);
    auto new_road = calculate(true, true, true, false, true, true, 2150, 2150 - 15);
    assert(near(safe_flow_update(fresh, new_road, 60.55, 60.55, v), 15.0));
    assert(near(safe_flow_update(fresh, road(700), 60.6, 60.6, v), 700.0));  // different total again
    assert(near(safe_flow_update(fresh, road(760), 60.65, 60.65, v), 760.0));  // 60 m jump > 30 m snap
    // After the bar was hidden for over a second, start from the record again.
    SafeFlow gap;
    safe_flow_update(gap, road(100), 70.0, 70.0, v);
    assert(near(safe_flow_update(gap, road(110), 71.5, 71.5, v), 110.0));
    // A clock that went backwards never moves the bar using a negative age.
    SafeFlow skew;
    assert(near(safe_flow_update(skew, road(200), 80.0, 79.0, v), 200.0));
  }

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
