#include "selfdrive/ui/atc_icon_visibility.h"

#include "selfdrive/ui/vehicle_navi_hud.h"

#include <cassert>
#include <initializer_list>
#include <limits>

int main() {
  for (int turn : {1, 2, 3, 4}) {
    for (bool phase : {false, true}) {
      const auto blink = atc_lane_blink(turn, true, phase);
      assert(blink.direction == ((turn == 1 || turn == 3) ? 1 : 2));
      assert(blink.visible == phase);
      assert(atc_lane_blink(turn, false, phase).direction == 0);
    }
  }
  for (int turn : {-1, 0, 5, 6, 7, 8}) assert(atc_lane_blink(turn, true, true).direction == 0);

  const float speed_kph[] = {0, 20, 30, 40, 50, 60, 70, 80, 90, 100, 120};
  const float distance_m[] = {50, 50, 50, 114.285714f, 178.571429f, 242.857143f,
                              307.142857f, 371.428571f, 435.714286f, 500, 500};
  for (int i = 0; i < 11; ++i) {
    const float threshold = atc_icon_display_distance(speed_kph[i] / 3.6f);
    assert(std::abs(threshold - distance_m[i]) < 0.001f);
    const int last_visible = static_cast<int>(std::floor(distance_m[i]));
    assert(!atc_guide_icon_in_range(last_visible + 1, threshold));
    assert(atc_guide_icon_in_range(last_visible, threshold));
  }
  assert(atc_icon_display_distance(30.0f / 3.6f) == 50.0f);
  assert(atc_icon_display_distance(100.0f / 3.6f) == 500.0f);
  assert(atc_icon_display_distance(30.1f / 3.6f) > 50.0f);
  assert(atc_icon_display_distance(99.9f / 3.6f) < 500.0f);
  const float low_speed_range = atc_icon_display_distance(20.0f / 3.6f);
  const float high_speed_range = atc_icon_display_distance(110.0f / 3.6f);
  assert(!atc_display_icon_blink_active(2, 51, low_speed_range, 160.0f, true, false));
  assert(atc_display_icon_blink_active(2, 50, low_speed_range, 160.0f, true, false));
  assert(atc_guide_icon_in_range(500, high_speed_range));
  assert(!atc_display_icon_blink_active(2, 351, high_speed_range, 350.0f, true, false));
  assert(atc_display_icon_blink_active(2, 350, high_speed_range, 350.0f, true, false));
  assert(atc_icon_display_distance(-1.0f) == 0.0f);
  assert(atc_icon_display_distance(std::numeric_limits<float>::quiet_NaN()) == 0.0f);
  assert(atc_icon_display_distance(std::numeric_limits<float>::infinity()) == 0.0f);
  assert(!atc_display_icon_blink_active(2, 220, 350.0f, 200.0f, true, false));
  assert(atc_display_icon_blink_active(2, 200, 350.0f, 200.0f, true, false));
  assert(!atc_display_icon_blink_active(2, 180, 160.0f, 350.0f, true, false));
  assert(atc_display_icon_blink_active(2, 160, 160.0f, 350.0f, true, false));
  assert(!atc_display_icon_blink_active(2, 160, 160.0f, 350.0f, true, true));
  assert(!atc_display_icon_blink_active(2, 160, 160.0f, 350.0f, false, false));

  // The next maneuver stays visible beyond either blink limit, even on the pulse's off phase.
  for (int distance : {51, 160, 501, 2500}) {
    const bool blinking = atc_display_icon_blink_active(2, distance, low_speed_range, 160.0f, true, false);
    assert(!blinking);
    assert(atc_maneuver_icon_visible(distance, blinking, false));
    assert(atc_maneuver_icon_visible(distance, blinking, true));
  }
  const bool at_original_blink_start = atc_display_icon_blink_active(2, 50, low_speed_range, 160.0f, true, false);
  assert(at_original_blink_start);
  assert(!atc_maneuver_icon_visible(50, at_original_blink_start, false));
  assert(atc_maneuver_icon_visible(50, at_original_blink_start, true));
  assert(atc_maneuver_icon_visible(50, false, false));  // no request or canceled
  assert(!atc_maneuver_icon_visible(0, false, true));
  assert(!atc_maneuver_icon_visible(-1, false, true));

  // The shared distance predicate includes the exact blink start boundary.
  for (float threshold : {160.0f, 200.0f, 230.0f, 290.0f, 350.0f}) {
    const int d = static_cast<int>(threshold);
    assert(!atc_guide_icon_in_range(d + 1, threshold));
    assert(atc_guide_icon_in_range(d, threshold));
    assert(atc_guide_icon_in_range(100, threshold));
  }
  assert(!atc_guide_icon_in_range(0, 160.0f));
  assert(!atc_guide_icon_in_range(-1, 160.0f));
  assert(!atc_guide_icon_in_range(30, 0.0f));
  assert(!atc_guide_icon_in_range(30, -10.0f));
  assert(!atc_guide_icon_in_range(30, std::numeric_limits<float>::quiet_NaN()));
  assert(!atc_guide_icon_in_range(30, std::numeric_limits<float>::infinity()));

  // A matching intent alone drives both the CarrotNavi icon and the cluster.
  const char *intents[] = {"turn left", "turn right", "fork left", "fork right"};
  for (int turn : {1, 2, 3, 4}) {
    const bool request = vehicle_navi_hud::atc_intent_active(turn, intents[turn - 1]);
    assert(request);
    assert(!vehicle_navi_hud::atc_intent_active(turn, intents[turn % 4]));
    assert(!vehicle_navi_hud::atc_intent_active(turn, ""));
    // A speed target without directional intent leaves the icon steady.
    const bool idle = atc_display_icon_blink_active(turn, 100, 150, 100,
        vehicle_navi_hud::atc_intent_active(turn, ""), false);
    assert(!idle && atc_maneuver_icon_visible(100, idle, false));
    assert(atc_lane_blink(turn, idle, true).direction == 0);
    const bool active = atc_display_icon_blink_active(turn, 100, 150, 100, request, false);
    assert(active);
    for (bool phase : {false, true}) {
      const auto lane = atc_lane_blink(turn, active, atc_maneuver_icon_visible(100, active, phase));
      assert(lane.direction == (turn % 2 ? 1 : 2) && lane.visible == phase);
    }
    assert(!atc_display_icon_blink_active(turn, 100, 99, 150, request, false));
    assert(!atc_display_icon_blink_active(turn, 100, 150, 99, request, false));
    assert(!atc_display_icon_blink_active(turn, 100, 150, 150, request, true));
  }
  assert(vehicle_navi_hud::atc_intent_active(1, "atc left"));
  assert(vehicle_navi_hud::atc_intent_active(2, "atc right"));
  assert(!vehicle_navi_hud::atc_intent_active(1, "turn left done"));
  assert(!vehicle_navi_hud::atc_intent_active(2, "atc right canceled"));
  for (int turn : {7, 8}) {
    assert(!atc_guide_icon_blink_active(turn, 100, 200.0f, true, false));
  }

  for (int maneuver : {1, 2, 3, 4}) {
    assert(atc_guide_icon_blink_active(maneuver, 100, 200.0f, true, false));
    assert(!atc_guide_icon_blink_active(maneuver, 100, 200.0f, true, true));
    assert(!atc_guide_icon_blink_active(maneuver, 100, 200.0f, false, false));
    assert(!atc_guide_icon_blink_active(maneuver, 201, 200.0f, true, false));
  }
  assert(!atc_guide_icon_blink_active(5, 100, 200.0f, true, false));
  assert(!atc_guide_icon_blink_active(6, 100, 200.0f, true, false));
}
