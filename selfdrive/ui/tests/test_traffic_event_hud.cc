// Forward traffic event (돌발정보) HUD: placement right of the stock-navigation ATC box (or of the
// CarrotNavi TBT panel), the distance text, the hold / passed / switch rules that keep the box from
// blinking, the icons, and that carrot.cc draws it independently of ATC. Run from the repository root.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <set>
#include <string>

#include "selfdrive/ui/traffic_event_hud.h"

namespace hud = traffic_event_hud;

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

static std::string read(const char *path) {
  std::ifstream file(path, std::ios::binary);
  CHECK(file.good());
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

static bool overlap(const hud::Rect &a, const hud::Rect &b) {
  return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;
}

static hud::Input event(int64_t id, int category, int distance_m, double received_s) {
  hud::Input in;
  in.live = in.fresh = in.valid = in.has_event = true;
  in.id = id;
  in.category = category;
  in.distance_m = distance_m;
  in.received_s = received_s;
  return in;
}

static void test_names_and_colors() {
  CHECK(std::string(hud::name(hud::ACCIDENT, true)) == "사고");
  CHECK(std::string(hud::name(hud::CONSTRUCTION, true)) == "공사");
  CHECK(std::string(hud::name(hud::CEREMONY, true)) == "행사");
  CHECK(std::string(hud::name(hud::CONTROL, true)) == "통제");
  CHECK(std::string(hud::name(hud::DISASTER, true)) == "재난");
  CHECK(std::string(hud::name(hud::OTHER, true)) == "기타");
  CHECK(std::string(hud::name(hud::ACCIDENT, false)) == "Accident");
  const hud::Rgb red = hud::color(hud::ACCIDENT), orange = hud::color(hud::CONSTRUCTION), blue = hud::color(hud::CEREMONY);
  CHECK(red.r == 255 && red.g < 100);                       // 사고 / 통제: red
  CHECK(hud::color(hud::CONTROL).r == red.r && hud::color(hud::CONTROL).g == red.g);
  CHECK(orange.r == 255 && orange.g > 100 && orange.b == 0);  // 공사 / 재난: orange
  CHECK(hud::color(hud::DISASTER).g == orange.g);
  CHECK(blue.b == 255 && blue.r == 0);                       // 행사: blue
  CHECK(!hud::known(hud::NONE) && !hud::known(7) && hud::known(hud::OTHER));
}

static void test_layout() {
  const int fb_w = 2160;
  // SafeGuiding / stock navigation: right of the stock box, same top and height.
  const hud::Rect b = hud::box(hud::STOCK_BOX, fb_w);
  CHECK(b.x == 20 + 330 + 12 && b.y == 116 && b.w == 270 && b.h == 150);
  CHECK(b.x == hud::STOCK_BOX.x + hud::STOCK_BOX.w + hud::GAP && b.y == hud::STOCK_BOX.y && b.h == hud::STOCK_BOX.h);
  CHECK(!overlap(b, hud::STOCK_BOX));
  const hud::Rect safe_bar = {vehicle_navi_hud::SAFE_BAR_X, vehicle_navi_hud::SAFE_BAR_Y, 640, vehicle_navi_hud::SAFE_BAR_H};
  CHECK(!overlap(b, safe_bar));
  CHECK(b.x + b.w <= safe_bar.x + safe_bar.w);  // within the bar's width
  // The three-digit current speed (283 px, centered) keeps clear of the box.
  const hud::Rect speed = {fb_w / 2 - 142, 60, 284, 150};
  CHECK(!overlap(b, speed));
  // Destination guidance: right of the compact TBT panel, narrowed before the speed number.
  const hud::Rect tbt = {20, 24, 640, 253};
  const hud::Rect g = hud::box(tbt, fb_w);
  CHECK(g.x == 20 + 640 + 12 && g.y == 24 && g.w >= hud::MIN_BOX_W && g.w < hud::BOX_W);
  CHECK(!overlap(g, tbt) && !overlap(g, speed));
  // Full-height panel or a narrow / split screen: no room, nothing drawn.
  CHECK(hud::box({20, 5, 790, 1065}, fb_w).w == 0);
  CHECK(hud::box(hud::STOCK_BOX, 1100).w == 0);
  // Contents stay inside the box; the text starts after the icon.
  for (const hud::Rect &r : {b, g}) {
    const hud::Rect icon = hud::icon_rect(r);
    CHECK(icon.x >= r.x && icon.y >= r.y && icon.x + icon.w <= r.x + r.w && icon.y + icon.h <= r.y + r.h);
    CHECK(hud::text_x(r) >= icon.x + icon.w && hud::text_width(r) >= 120);
    CHECK(hud::name_y(r) > r.y && hud::distance_y(r) < r.y + r.h && hud::name_y(r) < hud::distance_y(r));
  }
}

static void test_distance_text_and_fit() {
  CHECK(hud::distance_text(850, true) == "850 m");
  CHECK(hud::distance_text(847, true) == "850 m");
  CHECK(hud::distance_text(994, true) == "990 m");
  CHECK(hud::distance_text(996, true) == "1.0 km");
  CHECK(hud::distance_text(1500, true) == "1.5 km");
  CHECK(hud::distance_text(12500, true) == "12.5 km");
  CHECK(hud::distance_text(3, true) == "0 m");
  CHECK(hud::distance_text(-40, true) == "0 m");
  CHECK(hud::distance_text(300, false) == "980 ft");
  CHECK(hud::distance_text(3218.7f, false) == "2.0 mi");
  CHECK(hud::fit(46, 120, 130) == 46);
  CHECK(hud::fit(46, 179, 130) < 46 && hud::fit(46, 179, 130) * 179 / 46 <= 130.5f);
  CHECK(hud::fit(46, 1000, 100) == hud::MIN_TEXT_SIZE);
}

static void test_tracker() {
  hud::Tracker t;
  // Nothing from the phone: hidden, no change reported.
  hud::Input none;
  CHECK(!t.update(10.0, none, 20.0).visible && t.change() == hud::Change::none);
  // A verified event appears.
  hud::Display d = t.update(10.0, event(7, hud::ACCIDENT, 850, 10.0), 10.0);
  CHECK(d.visible && d.id == 7 && d.category == hud::ACCIDENT && std::fabs(d.distance_m - 850) < 0.01f);
  CHECK(t.change() == hud::Change::shown);
  // Between lists the distance counts down with vEgo.
  d = t.update(10.5, event(7, hud::ACCIDENT, 850, 10.0), 10.0);
  CHECK(std::fabs(d.distance_m - 845) < 0.01f && t.change() == hud::Change::none);
  // A new list a little behind the extrapolation does not make the number rise (no flicker)...
  d = t.update(11.0, event(7, hud::ACCIDENT, 852, 11.0), 10.0);
  CHECK(std::fabs(d.distance_m - 845) < 0.01f);
  // ...a real correction does.
  d = t.update(11.1, event(7, hud::ACCIDENT, 900, 11.1), 10.0);
  CHECK(std::fabs(d.distance_m - 900) < 0.01f);
  // A nearer event replaces it.
  d = t.update(12.0, event(9, hud::CONSTRUCTION, 400, 12.0), 10.0);
  CHECK(d.id == 9 && t.change() == hud::Change::switched && std::string(t.reason()) == "new_event");
  // A short position glitch holds the box up to 2 s, still counting down.
  hud::Input glitch = event(0, hud::NONE, 0, 12.5);
  glitch.has_event = false;
  glitch.valid = false;
  glitch.transient = true;
  d = t.update(13.5, glitch, 10.0);
  CHECK(d.visible && d.id == 9 && std::fabs(d.distance_m - 385) < 0.01f && t.change() == hud::Change::none);
  d = t.update(14.1, glitch, 10.0);
  CHECK(!d.visible && t.change() == hud::Change::hidden && std::string(t.reason()) == "hold_expired");
  // Route off / not guiding ends it at once.
  t.update(20.0, event(11, hud::CONTROL, 1500, 20.0), 0.0);
  hud::Input off = glitch;
  off.transient = false;
  CHECK(!t.update(20.1, off, 0.0).visible && std::string(t.reason()) == "invalid");
  // Naver cleared it: a valid, empty list.
  t.update(21.0, event(12, hud::CEREMONY, 600, 21.0), 0.0);
  hud::Input empty = event(0, hud::NONE, 0, 21.5);
  empty.has_event = false;
  CHECK(!t.update(21.5, empty, 0.0).visible && std::string(t.reason()) == "cleared");
  // Stale record (no list for 3 s) and phone disconnect.
  t.update(30.0, event(13, hud::DISASTER, 600, 30.0), 0.0);
  hud::Input stale = event(13, hud::DISASTER, 600, 30.0);
  stale.fresh = false;
  CHECK(!t.update(33.5, stale, 0.0).visible && std::string(t.reason()) == "timeout");
  t.update(40.0, event(14, hud::OTHER, 600, 40.0), 0.0);
  hud::Input gone = event(14, hud::OTHER, 600, 40.0);
  gone.live = false;
  CHECK(!t.update(40.1, gone, 0.0).visible && std::string(t.reason()) == "disconnect");
  // Unknown category from a newer receiver: not drawn.
  CHECK(!t.update(41.0, event(15, 9, 600, 41.0), 0.0).visible);
}

static void test_passed_event_does_not_come_back() {
  hud::Tracker t;
  CHECK(t.update(0.0, event(5, hud::ACCIDENT, 30, 0.0), 30.0).visible);
  // 1.8 s at 30 m/s with no new list: 24 m past the event.
  CHECK(!t.update(1.8, event(5, hud::ACCIDENT, 30, 0.0), 30.0).visible);
  CHECK(t.change() == hud::Change::hidden && std::string(t.reason()) == "passed");
  // A lagging list still lists it just ahead: stays hidden, no second "hidden" change.
  CHECK(!t.update(1.9, event(5, hud::ACCIDENT, 4, 1.9), 30.0).visible && t.change() == hud::Change::none);
  // The next event shows as soon as the list moves on.
  hud::Display d = t.update(2.5, event(6, hud::CONSTRUCTION, 700, 2.5), 30.0);
  CHECK(d.visible && d.id == 6);
  // The same id far ahead again (a route through it twice) is shown.
  hud::Tracker u;
  u.update(0.0, event(5, hud::ACCIDENT, 10, 0.0), 30.0);
  u.update(1.5, event(5, hud::ACCIDENT, 10, 0.0), 30.0);
  CHECK(u.update(2.0, event(5, hud::ACCIDENT, 2000, 2.0), 30.0).visible);
}

static void test_no_blinking_between_lists() {
  // Lists arrive once a second, the UI draws at 20 Hz: visible on every frame.
  hud::Tracker t;
  float last = 1e9f;
  for (int frame = 0; frame < 200; frame++) {
    const double now = frame * 0.05;
    const double received = std::floor(now);
    const int list_distance = 1500 - int(received * 25.0);  // 25 m/s
    const hud::Display d = t.update(now, event(3, hud::CONSTRUCTION, list_distance, received), 25.0);
    CHECK(d.visible && d.id == 3);
    CHECK(d.distance_m <= last + 0.01f);  // counts down monotonically
    last = d.distance_m;
  }
}

static void test_icons() {
  std::set<std::string> signatures;
  for (int category = hud::ACCIDENT; category <= hud::OTHER; category++) {
    const auto primitives = hud::icon(category);
    CHECK(!primitives.empty());
    std::string signature;
    bool uses_category_color = false;
    for (const auto &p : primitives) {
      signature += std::to_string(int(p.shape)) + ":" + std::to_string(p.v.size()) + ",";
      uses_category_color |= p.paint == hud::Paint::category;
      const float half = p.stroke / 2.0f;
      if (p.shape == hud::Shape::circle) {
        CHECK(p.v.size() == 3 && p.v[0] - p.v[2] >= 0 && p.v[0] + p.v[2] <= 100 && p.v[1] - p.v[2] >= 0 && p.v[1] + p.v[2] <= 100);
      } else if (p.shape == hud::Shape::round_rect) {
        CHECK(p.v.size() == 5 && p.v[0] >= 0 && p.v[1] >= 0 && p.v[0] + p.v[2] <= 100 && p.v[1] + p.v[3] <= 100);
      } else {
        CHECK(p.v.size() >= 4 && p.v.size() % 2 == 0);
        for (size_t i = 0; i < p.v.size(); i++) CHECK(p.v[i] - half >= 0 && p.v[i] + half <= 100);
      }
    }
    CHECK(uses_category_color);
    signatures.insert(signature);
  }
  CHECK(signatures.size() == 6);  // six different icons
}

static void test_carrot_wiring_is_independent_of_atc() {
  const std::string src = read("selfdrive/ui/carrot.cc");
  const size_t turn = src.find("  drawTurnInfo.draw(s);\n");
  const size_t event = src.find("  drawTrafficEvent.draw(s, drawTurnInfo.traffic_event_anchor);\n");
  CHECK(turn != std::string::npos && event != std::string::npos && event > turn);  // drawn last, on top
  const size_t begin = src.find("class TrafficEventDrawer {");
  const size_t end = src.find("};", begin);
  CHECK(begin != std::string::npos && end != std::string::npos);
  const std::string drawer = src.substr(begin, end - begin);
  // Shown whether the ATC HUD is drawn, hidden or ATC is disabled (LFA long press): the drawer
  // reads only carrotNavi.trafficEvents and vEgo, and writes nothing back.
  for (const char *atc : {"AutoTurnControl", "getAtcType", "VehicleNaviAtc", "carrotMan", "params", "pm->send"}) {
    CHECK(drawer.find(atc) == std::string::npos);
  }
  CHECK(drawer.find("getTrafficEvents()") != std::string::npos);
  // Both TBT panels report their rectangle as the anchor; every frame starts at the stock box.
  CHECK(src.find("traffic_event_anchor = {tbt_x, tbt_y - 40, compact_hud_width, 253};") != std::string::npos);
  CHECK(src.find("traffic_event_anchor = {tbt_x, 5, 790, s->fb_h - 15};") != std::string::npos);
  CHECK(src.find("traffic_event_anchor = traffic_event_hud::STOCK_BOX;\n        return drawNavigation(s);") != std::string::npos);
}

int main() {
  test_names_and_colors();
  test_layout();
  test_distance_text_and_fit();
  test_tracker();
  test_passed_event_does_not_come_back();
  test_no_blinking_between_lists();
  test_icons();
  test_carrot_wiring_is_independent_of_atc();
  std::printf("traffic event HUD tests passed\n");
  return 0;
}
