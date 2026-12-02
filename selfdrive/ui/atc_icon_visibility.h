#pragma once

#include <cmath>

// HUD-only display distance from actual ego speed (m/s), not the road limit.
inline float atc_icon_display_distance(float ego_speed_mps) {
  if (!std::isfinite(ego_speed_mps) || ego_speed_mps < 0.0f) return 0.0f;
  const float kph = ego_speed_mps * 3.6f;
  if (kph <= 30.0f) return 160.0f;
  if (kph <= 50.0f) return 160.0f + (kph - 30.0f) * 2.0f;
  if (kph < 100.0f) return 200.0f + (kph - 50.0f) * 3.0f;
  return 350.0f;
}

// Shared positive-distance gate. No driving command is changed.
inline bool atc_guide_icon_in_range(int maneuver_distance_m, float prepare_distance_m) {
  return maneuver_distance_m > 0 && std::isfinite(prepare_distance_m) &&
         prepare_distance_m > 0.0f &&
         static_cast<float>(maneuver_distance_m) <= prepare_distance_m;
}

// Single source of truth for whether the existing TBT icon is blinking.
// The icon is hidden on the pulse's off phase only when current ATC
// actually limits speed. The AUTO/NORM badge must follow this exact gate.
inline bool atc_guide_icon_blink_active(int maneuver, int distance_m, float guide_start_m,
                                        bool current_atc_decel_active, bool canceled) {
  // The TBT HUD draws images for 1-4 (turn/fork), 7 (U-turn) and
  // 8 (destination). Other values have no flashing image to follow.
  const bool has_blinkable_image = (maneuver >= 1 && maneuver <= 4) ||
                                   maneuver == 7 || maneuver == 8;
  return has_blinkable_image && atc_guide_icon_in_range(distance_m, guide_start_m) &&
         current_atc_decel_active && !canceled;
}

// Preserve original ATC blink eligibility; do not blink outside the visible window.
inline bool atc_display_icon_blink_active(int maneuver, int distance_m, float display_start_m,
                                         float guide_start_m, bool current_atc_decel_active,
                                         bool canceled) {
  return atc_guide_icon_in_range(distance_m, display_start_m) &&
         atc_guide_icon_blink_active(maneuver, distance_m, guide_start_m,
                                   current_atc_decel_active, canceled);
}
