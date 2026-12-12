#pragma once

// AUTO and NORM preserve the ATC enabled/disabled indication without
// depending on maneuver-icon visibility, blink phase, or deceleration.
inline bool atc_mode_background_yellow(bool atc_enabled) {
  return atc_enabled;
}
