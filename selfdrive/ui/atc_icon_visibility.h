#pragma once

#include <cmath>
#include <cstdint>

#include "selfdrive/ui/vehicle_navi_hud.h"

// Snapshot of the directional icon actually drawn on this UI frame.
struct AtcLaneBlink {
  uint8_t direction = 0;
  bool visible = false;
};

inline AtcLaneBlink atc_lane_blink(int turn, bool blinking, bool visible) {
  if (!blinking || turn < 1 || turn > 4) return {};
  return {static_cast<uint8_t>((turn == 1 || turn == 3) ? 1 : 2), visible};
}

// The former display window still caps blinking based on actual ego speed (m/s).
inline float atc_icon_display_distance(float ego_speed_mps) {
  if (!std::isfinite(ego_speed_mps) || ego_speed_mps < 0.0f) return 0.0f;
  constexpr float min_speed_mps = 30.0f / 3.6f;
  constexpr float max_speed_mps = 100.0f / 3.6f;
  if (ego_speed_mps <= min_speed_mps) return 50.0f;
  if (ego_speed_mps >= max_speed_mps) return 500.0f;
  return 50.0f + (ego_speed_mps - min_speed_mps) * (450.0f / (max_speed_mps - min_speed_mps));
}

// Shared positive-distance gate. No driving command is changed.
inline bool atc_guide_icon_in_range(int maneuver_distance_m, float prepare_distance_m) {
  return maneuver_distance_m > 0 && std::isfinite(prepare_distance_m) &&
         prepare_distance_m > 0.0f &&
         static_cast<float>(maneuver_distance_m) <= prepare_distance_m;
}

// CarrotNavi can signal a directional maneuver even when another speed limit wins.
inline bool atc_blink_requested(int maneuver, bool decel_active, const std::string &atc_type) {
  return decel_active || vehicle_navi_hud::atc_intent_active(maneuver, atc_type);
}

inline bool atc_guide_icon_blink_active(int maneuver, int distance_m, float guide_start_m,
                                        bool blink_requested, bool canceled) {
  // The TBT HUD draws images for 1-4 (turn/fork), 7 (U-turn) and
  // 8 (destination). Other values have no flashing image to follow.
  const bool has_blinkable_image = (maneuver >= 1 && maneuver <= 4) ||
                                   maneuver == 7 || maneuver == 8;
  return has_blinkable_image && atc_guide_icon_in_range(distance_m, guide_start_m) &&
         blink_requested && !canceled;
}

// Keep the original blink limits even when the steady icon is visible farther away.
inline bool atc_display_icon_blink_active(int maneuver, int distance_m, float display_start_m,
                                         float guide_start_m, bool blink_requested,
                                         bool canceled) {
  return atc_guide_icon_in_range(distance_m, display_start_m) &&
         atc_guide_icon_blink_active(maneuver, distance_m, guide_start_m,
                                   blink_requested, canceled);
}

inline bool atc_maneuver_icon_visible(int distance_m, bool blink_active, bool pulse) {
  return distance_m > 0 && (!blink_active || pulse);
}
