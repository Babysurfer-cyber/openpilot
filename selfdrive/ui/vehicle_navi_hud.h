#pragma once

#include <cctype>
#include <string>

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
// lane_change_l.png / lane_change_r.png (268 x 268, alpha >= 64, right edge exclusive as above): the
// same kind of off-center arrow. Its center (199 / 69) is within 0.5 image px of the turn arrow's
// (198.5 / 69.5), so all four icons land on the same visible center of the slot.
constexpr float LANE_L_LEFT = 157.0f, LANE_L_RIGHT = 241.0f;
constexpr float LANE_R_LEFT = 27.0f, LANE_R_RIGHT = 111.0f;

// Which image the box shows: the ATC lane change toward the turn lane ("atc left/right") and a
// highway exit/fork (xTurnInfo 3/4) show the lane change arrow, everything else the turn arrow of
// xTurnInfo.
enum Icon { TURN_L, TURN_R, LANE_CHANGE_L, LANE_CHANGE_R };

// xTurnInfo values the stock-navigation box draws: 1 turn left, 2 turn right, 3 fork left, 4 fork right.
inline bool drawn_turn(int turn) { return turn >= 1 && turn <= 4; }

inline const char *icon_name(Icon icon) {
  switch (icon) {
    case TURN_L: return "ic_turn_l";
    case TURN_R: return "ic_turn_r";
    case LANE_CHANGE_L: return "ic_lane_change_l";
    default: return "ic_lane_change_r";
  }
}

inline std::string normalized_atc_type(const std::string &atc_type) {
  size_t begin = 0, end = atc_type.size();
  while (begin < end && std::isspace(static_cast<unsigned char>(atc_type[begin]))) begin++;
  while (end > begin && std::isspace(static_cast<unsigned char>(atc_type[end - 1]))) end--;
  std::string out = atc_type.substr(begin, end - begin);
  for (char &c : out) c = char(std::tolower(static_cast<unsigned char>(c)));
  return out;
}

inline bool atc_canceled(const std::string &atc_type) {
  const std::string t = normalized_atc_type(atc_type);
  const std::string suffix = " canceled";
  return t.size() >= suffix.size() && t.compare(t.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// A turn the car has already made (AtcTurnBlinkerOff 1): carrot_serv turns the current turn item of that side into
// "turn left/right done" (atc_guidance.atc_turn_done_type). Its guidance is over on screen too: no stock-navigation
// box, no TBT icon or distance and no route bar marker for it, until navigation moves on to the next item.
inline bool atc_turn_done(int turn, const std::string &atc_type) {
  const std::string t = normalized_atc_type(atc_type);
  return (turn == 1 && t == "turn left done") || (turn == 2 && t == "turn right done");
}

// Only an active, direction-matched ATC intent flashes. Preparation, cancellation,
// unknown types and speed-only mode ("none") retain the steady arrow.
inline bool atc_intent_active(int turn, const std::string &atc_type) {
  const std::string t = normalized_atc_type(atc_type);
  return (turn == 1 && (t == "atc left" || t == "turn left")) ||
         (turn == 2 && (t == "atc right" || t == "turn right")) ||
         (turn == 3 && t == "fork left") ||
         (turn == 4 && t == "fork right");
}

// turn: xTurnInfo (1 left, 2 right, 3 fork left, 4 fork right). A fork always shows the lane change
// arrow of its side, as the CarrotNavi HUD does. For a turn, "atc left/right" (also while waiting or
// canceled) shows the lane change arrow of that side; "turn ..." / "... prepare", an unknown type or a
// side that does not match xTurnInfo keeps the turn arrow of xTurnInfo.
inline Icon icon_for(int turn, const std::string &atc_type) {
  if (turn == 3) return LANE_CHANGE_L;
  if (turn == 4) return LANE_CHANGE_R;
  std::string t = normalized_atc_type(atc_type);
  const std::string suffix = " canceled";
  if (atc_canceled(t)) t.resize(t.size() - suffix.size());
  if (turn == 1 && t == "atc left") return LANE_CHANGE_L;
  if (turn == 2 && t == "atc right") return LANE_CHANGE_R;
  return turn == 1 ? TURN_L : TURN_R;
}

inline float arrow_left(Icon icon) {
  return icon == TURN_L ? TURN_L_LEFT : icon == TURN_R ? TURN_R_LEFT : icon == LANE_CHANGE_L ? LANE_L_LEFT : LANE_R_LEFT;
}
inline float arrow_right(Icon icon) {
  return icon == TURN_L ? TURN_L_RIGHT : icon == TURN_R ? TURN_R_RIGHT : icon == LANE_CHANGE_L ? LANE_L_RIGHT : LANE_R_RIGHT;
}

// The same correction at this icon size: how far the visible arrow's center is from the image
// center (positive: right of center). turn: 1 left, 2 right.
inline float arrow_offset(Icon icon) {
  const float center = (arrow_left(icon) + arrow_right(icon)) / 2.0f;
  return (center - IMAGE_SIZE / 2.0f) * ICON_SIZE / IMAGE_SIZE;
}
inline float arrow_offset(int turn) { return arrow_offset(turn == 1 ? TURN_L : TURN_R); }

// Left edge of the image so its visible arrow is centered in the original icon slot, for every
// icon. The distance text does not move.
inline int icon_x(Icon icon) {
  const float x = ICON_SLOT_X - arrow_offset(icon);
  return int(x + (x >= 0.0f ? 0.5f : -0.5f));
}
inline int icon_x(int turn) { return icon_x(turn == 1 ? TURN_L : TURN_R); }

}  // namespace vehicle_navi_hud
