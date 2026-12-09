#pragma once

#include <algorithm>
#include <cmath>

// Layout of the stock-navigation (vehicle navi) ATC HUD: a turn arrow and its distance in one box.
// Pure functions so the placement can be tested without Qt or NanoVG.
namespace vehicle_navi_hud {

// The SafeGuiding 1 km route bar (CarrotNavi safe driving) in carrot.cc.
constexpr int SAFE_BAR_X = 20;
constexpr int SAFE_BAR_Y = 24;
constexpr int SAFE_BAR_H = 80;
constexpr int SAFE_BAR_GAP = 12;  // between the route bar and the stock-navigation box

// The stock-navigation box keeps the position it has below the route bar whether or not the bar is
// drawn, so the bar appearing or disappearing never moves it.
constexpr int BOX_X = SAFE_BAR_X;
constexpr int BOX_Y = SAFE_BAR_Y + SAFE_BAR_H + SAFE_BAR_GAP;
constexpr int BOX_W = 330;
constexpr int BOX_H = 150;
constexpr int BOX_PAD = 16;     // the arrow and the text never get closer than this to the box edge
constexpr int ICON_SIZE = 128;
constexpr int ICON_TEXT_GAP = 12;  // between the visible arrow and the distance text

// Visible arrow inside turn_l.png / turn_r.png (268 x 268, alpha >= 64), as fractions of the image
// width. The arrows sit off-center in their images (left arrow right of center, right arrow left of
// center), which is why the CarrotNavi HUD shifts its 256 px icons by -60 / +60 px.
constexpr int IMAGE_SIZE = 268;
constexpr float TURN_L_LEFT = 152.0f / IMAGE_SIZE, TURN_L_RIGHT = 245.0f / IMAGE_SIZE;
constexpr float TURN_R_LEFT = 24.0f / IMAGE_SIZE, TURN_R_RIGHT = 115.0f / IMAGE_SIZE;

struct Layout {
  float icon_x;      // left edge of the ICON_SIZE image
  float text_x;      // left edge of the distance text (ink)
  float group_left;  // visible arrow + gap + text
  float group_right;
};

// turn: 1 left, 2 right. text_width: the distance text's ink width in pixels.
// The arrow and the text form one group centered in the box; the group follows the text width,
// so changing digits or units keeps it centered.
inline Layout layout(int turn, float text_width) {
  const bool left = turn == 1;
  const float arrow_left = (left ? TURN_L_LEFT : TURN_R_LEFT) * ICON_SIZE;
  const float arrow_right = (left ? TURN_L_RIGHT : TURN_R_RIGHT) * ICON_SIZE;
  const float text_w = std::isfinite(text_width) ? std::max(0.0f, text_width) : 0.0f;
  const float group_w = (arrow_right - arrow_left) + ICON_TEXT_GAP + text_w;
  float group_left = BOX_X + (BOX_W - group_w) / 2.0f;
  // A group wider than the box starts at the padding instead of leaving the box on the left.
  group_left = std::max(group_left, float(BOX_X + BOX_PAD));
  const float icon_x = group_left - arrow_left;
  const float text_x = group_left + (arrow_right - arrow_left) + ICON_TEXT_GAP;
  return {icon_x, text_x, group_left, text_x + text_w};
}

}  // namespace vehicle_navi_hud
