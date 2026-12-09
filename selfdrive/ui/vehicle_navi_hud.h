#pragma once

// Layout of the stock-navigation (vehicle navi) ATC HUD: a turn arrow and its distance in one box.
// Pure constants and functions so the placement can be tested without Qt or NanoVG.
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
constexpr int ICON_SIZE = 128;

// The icon slot and the distance text keep their original places: the slot starts 16 px into the
// box and the text starts 12 px after the slot, left-aligned.
constexpr int ICON_SLOT_X = BOX_X + 16;
constexpr int TEXT_X = ICON_SLOT_X + ICON_SIZE + 12;

// Visible arrow inside turn_l.png / turn_r.png (268 x 268, alpha >= 64), in image pixels. The
// arrows sit off-center in their images (left arrow right of center, right arrow left of center),
// which is why the CarrotNavi HUD shifts its 256 px icons by -60 / +60 px.
constexpr int IMAGE_SIZE = 268;
constexpr float TURN_L_LEFT = 152.0f, TURN_L_RIGHT = 245.0f;
constexpr float TURN_R_LEFT = 24.0f, TURN_R_RIGHT = 115.0f;

// The same correction at this icon size: how far the visible arrow's center is from the image
// center (positive: right of center). turn: 1 left, 2 right.
inline float arrow_offset(int turn) {
  const float center = turn == 1 ? (TURN_L_LEFT + TURN_L_RIGHT) / 2.0f : (TURN_R_LEFT + TURN_R_RIGHT) / 2.0f;
  return (center - IMAGE_SIZE / 2.0f) * ICON_SIZE / IMAGE_SIZE;
}

// Left edge of the image so its visible arrow is centered in the original icon slot, for either
// direction. The distance text does not move.
inline int icon_x(int turn) {
  const float x = ICON_SLOT_X - arrow_offset(turn);
  return int(x + (x >= 0.0f ? 0.5f : -0.5f));
}

}  // namespace vehicle_navi_hud
