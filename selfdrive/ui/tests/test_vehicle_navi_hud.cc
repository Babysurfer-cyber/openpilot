// Stock-navigation (vehicle navi) ATC HUD placement: the arrow is centered in its icon slot for
// either direction, the distance text keeps its place, and the box position does not depend on the
// SafeGuiding route bar. Run from the repository root.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>

#include "selfdrive/ui/vehicle_navi_hud.h"

namespace hud = vehicle_navi_hud;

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

// Visible arrow on screen for an image drawn at icon_x.
static float arrow_left(int turn) {
  return hud::icon_x(turn) + (turn == 1 ? hud::TURN_L_LEFT : hud::TURN_R_LEFT) * hud::ICON_SIZE / hud::IMAGE_SIZE;
}
static float arrow_right(int turn) {
  return hud::icon_x(turn) + (turn == 1 ? hud::TURN_L_RIGHT : hud::TURN_R_RIGHT) * hud::ICON_SIZE / hud::IMAGE_SIZE;
}

// Visible arrow of any icon on screen.
static float icon_arrow_center(hud::Icon icon) {
  const float scale = float(hud::ICON_SIZE) / hud::IMAGE_SIZE;
  return hud::icon_x(icon) + (hud::arrow_left(icon) + hud::arrow_right(icon)) / 2.0f * scale;
}

static void test_icon_selection() {
  using hud::icon_for;
  // §8: turn / prepare -> turn arrow, "atc left/right" -> lane change arrow (waiting or executing alike).
  assert(icon_for(1, "turn left prepare") == hud::TURN_L);
  assert(icon_for(1, "atc left") == hud::LANE_CHANGE_L);
  assert(icon_for(1, "turn left") == hud::TURN_L);
  assert(icon_for(2, "turn right prepare") == hud::TURN_R);
  assert(icon_for(2, "atc right") == hud::LANE_CHANGE_R);
  assert(icon_for(2, "turn right") == hud::TURN_R);
  // Canceled keeps the lane change side (drawn at 35 %).
  assert(icon_for(1, "atc left canceled") == hud::LANE_CHANGE_L && hud::atc_canceled("atc left canceled"));
  assert(icon_for(2, " ATC Right Canceled ") == hud::LANE_CHANGE_R && hud::atc_canceled(" ATC Right Canceled "));
  assert(!hud::atc_canceled("atc right") && !hud::atc_canceled("turn left prepare"));
  // Unknown types, other maneuvers and a side that disagrees with xTurnInfo: the turn arrow of xTurnInfo.
  for (const char *t : {"", "none", "fork left", "atc left prepare", "atc leftish", "straight"}) {
    assert(icon_for(1, t) == hud::TURN_L);
    assert(icon_for(2, t) == hud::TURN_R);
  }
  assert(icon_for(1, "atc right") == hud::TURN_L && icon_for(2, "atc left") == hud::TURN_R);
  assert(icon_for(1, "turn right") == hud::TURN_L && icon_for(2, "turn left") == hud::TURN_R);
  // A highway exit/fork (xTurnInfo 3/4) always shows the lane change arrow of its side, as the
  // CarrotNavi HUD does: prepared, active, canceled or with an unknown type alike.
  for (const char *t : {"fork left prepare", "fork left", "fork left canceled", "", "none", "fork right", "turn left"}) {
    assert(icon_for(3, t) == hud::LANE_CHANGE_L);
  }
  for (const char *t : {"fork right prepare", "fork right", " FORK RIGHT CANCELED ", "", "none", "fork left", "turn right"}) {
    assert(icon_for(4, t) == hud::LANE_CHANGE_R);
  }
  assert(hud::atc_canceled("fork right canceled") && !hud::atc_canceled("fork right"));
  // The box draws turns and forks only.
  for (int turn : {1, 2, 3, 4}) assert(hud::drawn_turn(turn));
  for (int turn : {-1, 0, 5, 6, 7, 8}) assert(!hud::drawn_turn(turn));
  // The registered image names (carrot.cc image table).
  assert(std::string(hud::icon_name(hud::TURN_L)) == "ic_turn_l" && std::string(hud::icon_name(hud::TURN_R)) == "ic_turn_r");
  assert(std::string(hud::icon_name(hud::LANE_CHANGE_L)) == "ic_lane_change_l");
  assert(std::string(hud::icon_name(hud::LANE_CHANGE_R)) == "ic_lane_change_r");
}

static void test_atc_intent_blink() {
  for (const char *t : {"atc left", "turn left", " ATC LEFT "}) {
    assert(hud::atc_intent_active(1, t));
    assert(!hud::atc_intent_active(2, t));
  }
  for (const char *t : {"atc right", "turn right", " TURN RIGHT "}) {
    assert(hud::atc_intent_active(2, t));
    assert(!hud::atc_intent_active(1, t));
  }
  for (const char *t : {"", "none", "turn left prepare", "turn right prepare",
                        "atc left canceled", "atc right canceled", "turn left canceled",
                        "turn right canceled", "fork left", "straight"}) {
    assert(!hud::atc_intent_active(1, t) && !hud::atc_intent_active(2, t));
  }
  assert(!hud::atc_intent_active(0, "atc left"));
  // A fork flashes only while its own ATC is active (inside the window, not canceled).
  assert(hud::atc_intent_active(3, "fork left") && hud::atc_intent_active(4, " Fork Right "));
  for (const char *t : {"", "none", "fork left prepare", "fork right prepare", "fork left canceled",
                        "fork right canceled", "atc left", "atc right", "turn left", "turn right", "straight"}) {
    assert(!hud::atc_intent_active(3, t) && !hud::atc_intent_active(4, t));
  }
  assert(!hud::atc_intent_active(3, "fork right") && !hud::atc_intent_active(4, "fork left"));
  assert(!hud::atc_intent_active(1, "fork left") && !hud::atc_intent_active(2, "fork right"));
}

static void test_lane_change_icons_centered() {
  const float slot_center = hud::ICON_SLOT_X + hud::ICON_SIZE / 2.0f;
  const float scale = float(hud::ICON_SIZE) / hud::IMAGE_SIZE;
  for (hud::Icon icon : {hud::TURN_L, hud::TURN_R, hud::LANE_CHANGE_L, hud::LANE_CHANGE_R}) {
    // Every icon's visible arrow on the slot center (within rounding), inside the slot, clear of the text.
    assert(std::fabs(icon_arrow_center(icon) - slot_center) <= 0.5f);
    const float left = hud::icon_x(icon) + hud::arrow_left(icon) * scale;
    const float right = hud::icon_x(icon) + hud::arrow_right(icon) * scale;
    assert(left >= hud::ICON_SLOT_X && right <= hud::ICON_SLOT_X + hud::ICON_SIZE);
    assert(hud::TEXT_X - right >= 40.0f);
  }
  // Glow (alpha >= 1, right edge exclusive): lane_change_l 142-254, lane_change_r 14-126 of 268.
  assert(hud::icon_x(hud::LANE_CHANGE_L) + 142.0f * scale >= hud::BOX_X + 16);
  assert(hud::icon_x(hud::LANE_CHANGE_L) + 254.0f * scale <= hud::TEXT_X - 40);
  assert(hud::icon_x(hud::LANE_CHANGE_R) + 14.0f * scale >= hud::BOX_X + 16);
  assert(hud::icon_x(hud::LANE_CHANGE_R) + 126.0f * scale <= hud::TEXT_X - 40);
  // Switching between the turn and the lane change arrow of a side does not move the visible arrow:
  // the image lands on the same pixel column (final x: left 5, right 67).
  assert(hud::icon_x(hud::LANE_CHANGE_L) == hud::icon_x(hud::TURN_L));
  assert(hud::icon_x(hud::LANE_CHANGE_R) == hud::icon_x(hud::TURN_R));
  assert(hud::icon_x(hud::TURN_L) == 5 && hud::icon_x(hud::TURN_R) == 67);
  // All four share one axis (left vs right within 1 px).
  assert(std::fabs(icon_arrow_center(hud::LANE_CHANGE_L) - icon_arrow_center(hud::LANE_CHANGE_R)) <= 1.0f);
  // The CarrotNavi HUD's +-60 px at 256 px is reproduced by the lane change arrows' measured centers too.
  assert(std::fabs(hud::arrow_offset(hud::LANE_CHANGE_L) * 256.0f / hud::ICON_SIZE - 60.0f) < 3.0f);
  assert(std::fabs(hud::arrow_offset(hud::LANE_CHANGE_R) * 256.0f / hud::ICON_SIZE + 60.0f) < 3.0f);
}

// A turn carrot_serv ended ("turn left/right done", AtcTurnBlinkerOff 1) has no screen guidance left. Only the
// current turn item of the same side is ended: a fork, another side, "prepare", "canceled" or a live turn is drawn.
static void test_atc_turn_done() {
  assert(hud::atc_turn_done(1, "turn left done") && hud::atc_turn_done(2, "turn right done"));
  assert(hud::atc_turn_done(1, " Turn Left Done ") && hud::atc_turn_done(2, "TURN RIGHT DONE"));
  assert(!hud::atc_turn_done(2, "turn left done") && !hud::atc_turn_done(1, "turn right done"));
  for (int turn : {0, 3, 4, 5, 6, 7, 8, -1}) {
    assert(!hud::atc_turn_done(turn, "turn left done") && !hud::atc_turn_done(turn, "turn right done"));
  }
  for (const char *t : {"turn left", "atc left", "turn left prepare", "atc left canceled", "fork left", "none", "",
                        "turn left done canceled", "turn left doneX", "done"}) {
    assert(!hud::atc_turn_done(1, t));
  }
  for (const char *t : {"turn right", "atc right", "turn right prepare", "fork right done", "fork right"}) {
    assert(!hud::atc_turn_done(2, t) && !hud::atc_turn_done(4, t));
  }
  // An ended turn is not an active intent (no blinking) either.
  assert(!hud::atc_intent_active(1, "turn left done") && !hud::atc_intent_active(2, "turn right done"));
}

int main() {
  const float slot_center = hud::ICON_SLOT_X + hud::ICON_SIZE / 2.0f;
  test_icon_selection();
  test_atc_intent_blink();
  test_lane_change_icons_centered();
  test_atc_turn_done();

  // The distance text keeps its original place (box x + 16 + icon 128 + 12), for every distance.
  static_assert(hud::TEXT_X == hud::BOX_X + 16 + hud::ICON_SIZE + 12, "distance text position as before");
  static_assert(hud::ICON_SLOT_X == hud::BOX_X + 16, "icon slot as before");

  for (int turn : {1, 2}) {
    // The visible arrow is centered in the original 128 px icon slot (within rounding).
    const float center = (arrow_left(turn) + arrow_right(turn)) / 2.0f;
    assert(std::fabs(center - slot_center) <= 0.5f);
    // ... so it stays inside the slot and clear of the distance text.
    assert(arrow_left(turn) >= hud::ICON_SLOT_X && arrow_right(turn) <= hud::ICON_SLOT_X + hud::ICON_SIZE);
    assert(hud::TEXT_X - arrow_right(turn) >= 40.0f);
    // Every non-transparent pixel, glow included (alpha >= 1: turn_l 147-254, turn_r 13-125 of 268),
    // stays inside the box and left of the text. Only the image's empty margin may pass the box edge.
    const float scale = float(hud::ICON_SIZE) / hud::IMAGE_SIZE;
    const float glow_left = hud::icon_x(turn) + (turn == 1 ? 147.0f : 13.0f) * scale;
    const float glow_right = hud::icon_x(turn) + (turn == 1 ? 254.0f : 125.0f) * scale;
    assert(glow_left >= hud::BOX_X + 16 && glow_right <= hud::TEXT_X - 40);
  }

  // Changing direction moves only the image, so the visible arrow stays in the same place and the
  // gap to the text is the same for left and right (before: 23 px left, 85 px right).
  assert(std::fabs((arrow_left(1) + arrow_right(1)) - (arrow_left(2) + arrow_right(2))) <= 1.0f);
  assert(std::fabs((hud::TEXT_X - arrow_right(1)) - (hud::TEXT_X - arrow_right(2))) <= 2.0f);
  assert(hud::icon_x(1) < hud::ICON_SLOT_X && hud::icon_x(2) > hud::ICON_SLOT_X);

  // The same principle as the CarrotNavi HUD's fixed correction: its 256 px icons move by -60
  // (left) and +60 (right). The measured arrow position reproduces that correction.
  const float carrot_left_shift = hud::arrow_offset(1) * 256.0f / hud::ICON_SIZE;
  const float carrot_right_shift = hud::arrow_offset(2) * 256.0f / hud::ICON_SIZE;
  assert(std::fabs(carrot_left_shift - 60.0f) < 3.0f && std::fabs(carrot_right_shift + 60.0f) < 3.0f);

  // Fixed box: the position below the SafeGuiding route bar (24 + 80 + 12), with or without the bar.
  static_assert(hud::BOX_Y == hud::SAFE_BAR_Y + hud::SAFE_BAR_H + hud::SAFE_BAR_GAP, "box below the bar");
  static_assert(hud::BOX_Y == 116 && hud::BOX_X == 20 && hud::BOX_W == 330 && hud::BOX_H == 150,
                "box position and size as before");
  static_assert(hud::ICON_SIZE == 128, "icon size as before");

  // The arrow extents are measured on 268 x 268 images.
  for (const char *path : {"selfdrive/assets/images/turn_l.png", "selfdrive/assets/images/turn_r.png",
                           "selfdrive/assets/images/lane_change_l.png", "selfdrive/assets/images/lane_change_r.png"}) {
    unsigned w = 0, h = 0;
    png_size(path, &w, &h);
    assert(w == unsigned(hud::IMAGE_SIZE) && h == unsigned(hud::IMAGE_SIZE));
  }

  // carrot.cc: the stock box takes no caller Y (no bar-dependent move), the arrow uses the corrected
  // x, the text its original x, the route bar the shared geometry, and the CarrotNavi icon
  // corrections are unchanged.
  const std::string ui = read("selfdrive/ui/carrot.cc");
  assert(count(ui, "drawVehicleNaviTurn(s, ") == 0);
  assert(count(ui, "drawVehicleNaviTurn(s)") == 5);
  assert(count(ui, "{vehicle_navi_hud::icon_x(icon), y + (h - sz) / 2, sz, sz}") == 1);
  assert(count(ui, "vehicle_navi_hud::icon_name(icon), canceled ? 0.35f : 1.0f);") == 1);
  assert(count(ui, "const auto icon = vehicle_navi_hud::icon_for(turn, vnavi_atc_type);") == 1);
  // Turns and highway exits/forks (xTurnInfo 1-4) are drawn; nothing else.
  assert(count(ui, "if (!carrot_man.getVehicleNaviAtcActive() || !vehicle_navi_hud::drawn_turn(turn)) return -1;") == 1);
  assert(count(ui, "(turn != 1 && turn != 2)") == 0);
  assert(count(ui, "const bool canceled = vehicle_navi_hud::atc_canceled(vnavi_atc_type);") == 1);
  assert(count(ui, "const bool vnavi_blink = vehicle_navi_hud::atc_intent_active(turn, vnavi_atc_type);") == 1);
  assert(count(ui, "const bool vnavi_show_icon = !vnavi_blink || _blinker_pulse;") == 1);
  assert(count(ui, "lane_blink = atc_lane_blink(turn, vnavi_blink, vnavi_show_icon);") == 1);
  assert(count(ui, "lane_blink = atc_lane_blink(xTurnInfo, icon_blink_active, show_maneuver_icon);") == 1);
  assert(count(ui, "lane_blink = {};") == 1);
  assert(count(ui, "if (vnavi_show_icon) {") == 1);
  assert(count(ui, "vnavi_decel_active") == 0);
  // An ended turn: no stock box, no TBT icon or distance, no route bar marker (display only).
  assert(count(ui, "if (vehicle_navi_hud::atc_turn_done(turn, vnavi_atc_type)) return -1;") == 1);
  assert(count(ui, "atc_turn_ended = vehicle_navi_hud::atc_turn_done(xTurnInfo, atc_type.toStdString());") == 1);
  assert(count(ui, "!atc_type.endsWith(\" canceled\", Qt::CaseInsensitive) && !atc_turn_ended;") == 1);
  assert(count(ui, "bool atc_turn_ended = false;") == 1 && count(ui, "atc_turn_ended = false;") == 3);  // + 2 resets
  // TurnInfoDrawer has a QString atc_type member: a local of that name fails the device build (-Wshadow).
  assert(count(ui, "const std::string atc_type") == 0);
  // The images are the registered ones, unchanged.
  assert(count(ui, "{\"ic_lane_change_l\", \"../assets/images/lane_change_l.png\"}") == 1);
  assert(count(ui, "{\"ic_lane_change_r\", \"../assets/images/lane_change_r.png\"}") == 1);
  assert(count(ui, "ui_draw_text(s, vehicle_navi_hud::TEXT_X, y + h / 2, str, 50, COLOR_WHITE, BOLD);") == 1);
  assert(count(ui, "y = vehicle_navi_hud::SAFE_BAR_Y") == 1);
  assert(count(ui, "off_x = -60; off_y = 0; sz = 256;") == 2);
  assert(count(ui, "off_x = 60; off_y = 0; sz = 256;") == 2);

  printf("vehicle navi HUD layout tests passed\n");
  return 0;
}
