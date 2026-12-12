#include "selfdrive/ui/atc_icon_visibility.h"
#include "selfdrive/ui/atc_mode_background.h"

#include <cassert>
#include <initializer_list>

int main() {
  const bool blinking_icon = atc_guide_icon_blink_active(2, 140, 200.0f, true, false);
  assert(blinking_icon);
  const bool icon_not_blinking = atc_guide_icon_blink_active(2, 140, 200.0f, false, false);
  assert(!icon_not_blinking);

  // The TBT icon still blinks, while both mode badges use the same steady
  // ATC-enabled color regardless of phase or maneuver eligibility.
  for (int frame = 0; frame < 140; ++frame) {
    const bool pulse = (frame % 14) < 6;
    assert(atc_maneuver_icon_visible(140, blinking_icon, pulse) == pulse);
    assert(atc_maneuver_icon_visible(140, icon_not_blinking, pulse));
    for (bool enabled : {false, true}) {
      assert(atc_mode_background_yellow(enabled) == enabled);
    }
  }

  // Preserve the existing icon visibility window.
  for (bool pulse : {false, true}) {
    const bool blinking = atc_display_icon_blink_active(2, 180, 200.0f, 350.0f, true, false);
    assert(blinking);
    assert(atc_maneuver_icon_visible(180, blinking, pulse) == pulse);
    const bool outside = atc_display_icon_blink_active(2, 180, 160.0f, 350.0f, true, false);
    assert(!outside);
    assert(atc_maneuver_icon_visible(180, outside, pulse));
  }

  // The canceled, outside-window, invalid-distance, invalid-guide and
  // unrendered (straight/tollgate) cases must never blink.
  assert(!atc_guide_icon_blink_active(2, 140, 200.0f, true, true));
  assert(!atc_guide_icon_blink_active(2, 201, 200.0f, true, false));
  assert(!atc_guide_icon_blink_active(2, 0, 200.0f, true, false));
  assert(!atc_guide_icon_blink_active(2, 140, 0.0f, true, false));
  assert(!atc_guide_icon_blink_active(5, 140, 200.0f, true, false));
  assert(!atc_guide_icon_blink_active(6, 140, 200.0f, true, false));
  assert(!atc_guide_icon_blink_active(-1, 140, 200.0f, true, false));
  for (int type : {1, 2, 3, 4, 7, 8}) {
    assert(atc_guide_icon_blink_active(type, 140, 200.0f, true, false));
  }
}
