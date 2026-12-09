// Stock-navigation (vehicle navi) ATC HUD placement: arrow + distance centered as one group, and a
// box position that does not depend on the SafeGuiding route bar. Run from the repository root.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>

#include "selfdrive/ui/vehicle_navi_hud.h"

namespace hud = vehicle_navi_hud;

static bool near(float a, float b, float tol = 0.51f) { return std::fabs(a - b) <= tol; }

static std::string read(const char *path) {
  std::ifstream file(path, std::ios::binary);
  assert(file.good());
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

static int count(const std::string &text, const std::string &needle) {
  int n = 0;
  for (size_t pos = text.find(needle); pos != std::string::npos; pos = text.find(needle, pos + 1)) n++;
  return n;
}

static void png_size(const char *path, unsigned *w, unsigned *h) {
  const std::string png = read(path);
  assert(png.size() > 24 && png.compare(12, 4, "IHDR") == 0);
  auto be32 = [&](size_t at) {
    return (unsigned(uint8_t(png[at])) << 24) | (unsigned(uint8_t(png[at + 1])) << 16) |
           (unsigned(uint8_t(png[at + 2])) << 8) | unsigned(uint8_t(png[at + 3]));
  };
  *w = be32(16);
  *h = be32(20);
}

int main() {
  // Distance text ink widths of KaiGenGothicKR-Bold at 50 px, measured with NanoVG's fontstash
  // (nvgTextBounds): "50 m", "100 m" (= "900 m", digits are tabular), "1.5 km", "0 m", "5279 ft", "1.0 mi".
  const float widths[] = {115.f, 144.f, 161.f, 86.f, 168.f, 146.f};
  const float box_center = hud::BOX_X + hud::BOX_W / 2.0f;

  for (int turn : {1, 2}) {
    const float arrow_left = (turn == 1 ? hud::TURN_L_LEFT : hud::TURN_R_LEFT) * hud::ICON_SIZE;
    const float arrow_right = (turn == 1 ? hud::TURN_L_RIGHT : hud::TURN_R_RIGHT) * hud::ICON_SIZE;
    for (float w : widths) {
      const auto l = hud::layout(turn, w);
      // Visible arrow + gap + text is centered in the box for every distance and unit.
      assert(near((l.group_left + l.group_right) / 2.0f, box_center));
      // The group starts at the visible arrow, not at the transparent image edge.
      assert(near(l.icon_x + arrow_left, l.group_left));
      // The same small gap between the arrow and the text for both directions.
      assert(near(l.text_x - (l.icon_x + arrow_right), hud::ICON_TEXT_GAP));
      assert(near(l.group_right - l.text_x, w));
      // Nothing is drawn outside the box padding.
      assert(l.group_left >= hud::BOX_X + hud::BOX_PAD - 0.01f);
      assert(l.group_right <= hud::BOX_X + hud::BOX_W - hud::BOX_PAD + 0.01f);
    }
  }

  // Changing direction (left <-> right) keeps the group centered: only the image moves to put the
  // visible arrow at the same place.
  for (float w : widths) {
    const auto left = hud::layout(1, w), right = hud::layout(2, w);
    assert(std::fabs((left.group_left + left.group_right) - (right.group_left + right.group_right)) < 1.0f);
    assert(left.icon_x < right.icon_x);  // turn_l's arrow is right of its image center, turn_r's left
  }

  // Before this change the image sat at BOX_X + 16 with the text at +156: the right-turn arrow
  // was ~85 px from its text and the left-turn group sat ~29 px right of center.
  {
    const float old_icon_x = hud::BOX_X + 16, old_text_x = old_icon_x + hud::ICON_SIZE + 12;
    const float old_left_center = (old_icon_x + hud::TURN_L_LEFT * hud::ICON_SIZE + old_text_x + 144.f) / 2.0f;
    const float old_right_gap = old_text_x - (old_icon_x + hud::TURN_R_RIGHT * hud::ICON_SIZE);
    assert(old_left_center - box_center > 25.0f && old_right_gap > 80.0f);
  }

  // The same principle as the CarrotNavi HUD's fixed correction: its 256 px icons move by -60
  // (left) and +60 (right). The measured arrow position reproduces that correction.
  const float carrot_left_shift = ((hud::TURN_L_LEFT + hud::TURN_L_RIGHT) / 2.0f - 0.5f) * 256.0f;
  const float carrot_right_shift = ((hud::TURN_R_LEFT + hud::TURN_R_RIGHT) / 2.0f - 0.5f) * 256.0f;
  assert(std::fabs(carrot_left_shift - 60.0f) < 3.0f && std::fabs(carrot_right_shift + 60.0f) < 3.0f);

  // Degenerate widths never move the group outside the box.
  {
    const auto wide = hud::layout(1, 1000.0f);
    assert(near(wide.group_left, hud::BOX_X + hud::BOX_PAD));
    const auto nan = hud::layout(2, std::nanf(""));
    assert(near(nan.group_right, nan.text_x));
    const auto negative = hud::layout(2, -10.0f);
    assert(near(negative.group_right, negative.text_x));
  }

  // Fixed box: the position below the SafeGuiding route bar (24 + 80 + 12), with or without the bar.
  static_assert(hud::BOX_Y == hud::SAFE_BAR_Y + hud::SAFE_BAR_H + hud::SAFE_BAR_GAP, "box below the bar");
  static_assert(hud::BOX_Y == 116 && hud::BOX_X == 20 && hud::BOX_W == 330 && hud::BOX_H == 150,
                "box position and size as before");
  static_assert(hud::ICON_SIZE == 128, "icon size as before");

  // The arrow fractions are measured on 268 x 268 images.
  for (const char *path : {"selfdrive/assets/images/turn_l.png", "selfdrive/assets/images/turn_r.png"}) {
    unsigned w = 0, h = 0;
    png_size(path, &w, &h);
    assert(w == unsigned(hud::IMAGE_SIZE) && h == unsigned(hud::IMAGE_SIZE));
  }

  // carrot.cc: the stock box takes no caller Y (no bar-dependent move), the route bar uses the shared
  // geometry, and the CarrotNavi icon corrections are unchanged.
  const std::string ui = read("selfdrive/ui/carrot.cc");
  assert(count(ui, "drawVehicleNaviTurn(s, ") == 0);
  assert(count(ui, "drawVehicleNaviTurn(s)") == 5);
  assert(count(ui, "vehicle_navi_hud::layout(turn, ") == 1);
  assert(count(ui, "y = vehicle_navi_hud::SAFE_BAR_Y") == 1);
  assert(count(ui, "off_x = -60; off_y = 0; sz = 256;") == 2);
  assert(count(ui, "off_x = 60; off_y = 0; sz = 256;") == 2);

  printf("vehicle navi HUD layout tests passed\n");
  return 0;
}
