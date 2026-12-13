#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "selfdrive/ui/vehicle_navi_hud.h"

// Forward traffic event (돌발정보) HUD: the nearest verified accident, construction, event, closure,
// disaster or other notice on the guidance / SafeGuiding path, in one box right of the
// stock-navigation ATC box. Pure logic (layout, hold, distance text, icon geometry) so it can be
// tested without Qt or NanoVG. Display only: never an input to ATC, cruise or any control.
namespace traffic_event_hud {

// cereal CarrotNaviState.TrafficEvent.category, set by selfdrive/carrot/navi_traffic_events.py.
enum Category : int { NONE = 0, ACCIDENT = 1, CONSTRUCTION = 2, CEREMONY = 3, CONTROL = 4, DISASTER = 5, OTHER = 6 };

inline bool known(int category) { return category >= ACCIDENT && category <= OTHER; }

inline const char *name(int category, bool korean) {
  switch (category) {
    case ACCIDENT: return korean ? "사고" : "Accident";
    case CONSTRUCTION: return korean ? "공사" : "Roadwork";
    case CEREMONY: return korean ? "행사" : "Event";
    case CONTROL: return korean ? "통제" : "Closure";
    case DISASTER: return korean ? "재난" : "Disaster";
    default: return korean ? "기타" : "Caution";
  }
}

struct Rgb { int r, g, b; };

// The palette carrot.cc already uses (COLOR_RED, COLOR_ORANGE, COLOR_BLUE, COLOR_YELLOW).
inline Rgb color(int category) {
  switch (category) {
    case ACCIDENT: case CONTROL: return {255, 59, 59};
    case CONSTRUCTION: case DISASTER: return {255, 149, 0};
    case CEREMONY: return {0, 122, 255};
    default: return {218, 202, 37};
  }
}

// ---- layout ------------------------------------------------------------------------------------

struct Rect { int x, y, w, h; };

constexpr int GAP = 12;          // from the HUD on its left, as between the route bar and the stock box
constexpr int BOX_W = 270;
constexpr int BOX_H = vehicle_navi_hud::BOX_H;  // the same height as the stock-navigation box
constexpr int MIN_BOX_W = 230;
constexpr int PAD = 14;
constexpr int ICON_SIZE = 84;
constexpr int TEXT_GAP = 12;
constexpr int RIGHT_PAD = 12;
constexpr float NAME_SIZE = 42.0f;
constexpr float DISTANCE_SIZE = 46.0f;
constexpr float MIN_TEXT_SIZE = 30.0f;
// The current-speed number is centered at fb_w / 2 (160 px font, 283 px for three digits).
constexpr int SPEED_HALF_W = 142;
constexpr int SPEED_CLEARANCE = 16;

// The stock-navigation ATC box, whose right side is the box's home. It keeps this place whether or
// not the stock box (or the SafeGuiding bar above it) is drawn, so the event box never jumps.
constexpr Rect STOCK_BOX = {vehicle_navi_hud::BOX_X, vehicle_navi_hud::BOX_Y, vehicle_navi_hud::BOX_W, vehicle_navi_hud::BOX_H};

// anchor: the HUD drawn at the left this frame (the stock box place, or the CarrotNavi TBT panel
// during destination guidance). The box sits right of it, top-aligned, and narrows rather than
// reach the current-speed number. Returns w == 0 when there is no room (narrow or split screens).
inline Rect box(const Rect &anchor, int fb_w) {
  const int x = anchor.x + anchor.w + GAP;
  const int limit = fb_w / 2 - SPEED_HALF_W - SPEED_CLEARANCE;
  const int w = std::min(BOX_W, limit - x);
  if (fb_w < 1200 || w < MIN_BOX_W) return {x, anchor.y, 0, BOX_H};
  return {x, anchor.y, w, BOX_H};
}

inline Rect icon_rect(const Rect &b) { return {b.x + PAD, b.y + (b.h - ICON_SIZE) / 2, ICON_SIZE, ICON_SIZE}; }
inline int text_x(const Rect &b) { return b.x + PAD + ICON_SIZE + TEXT_GAP; }
inline int text_width(const Rect &b) { return b.x + b.w - RIGHT_PAD - text_x(b); }
inline int name_y(const Rect &b) { return b.y + 48; }       // NVG_ALIGN_MIDDLE centers
inline int distance_y(const Rect &b) { return b.y + 102; }

// A font size at which text measured `measured` px wide at `size` fits `available` px.
inline float fit(float size, float measured, float available) {
  if (!(measured > 0.0f) || measured <= available) return size;
  return std::max(MIN_TEXT_SIZE, std::floor(size * available / measured));
}

// "850 m" under 1 km (10 m steps), "1.5 km" from 1 km; feet / miles like the stock-navigation box.
inline std::string distance_text(float meters, bool metric) {
  char buf[32];
  const float m = std::max(0.0f, meters);
  if (metric) {
    const int rounded = int(std::lround(m / 10.0f)) * 10;
    if (rounded < 1000) snprintf(buf, sizeof(buf), "%d m", rounded);
    else snprintf(buf, sizeof(buf), "%.1f km", std::max(1000.0f, m) / 1000.0f);
  } else {
    const float feet = m * 3.28084f;
    if (m < 1609.344f) snprintf(buf, sizeof(buf), "%d ft", int(std::lround(feet / 10.0f)) * 10);
    else snprintf(buf, sizeof(buf), "%.1f mi", m / 1609.344f);
  }
  return buf;
}

// ---- what to show ------------------------------------------------------------------------------

constexpr double FRESH_S = 3.0;          // the navigation_status record, as for the other CarrotNavi items
constexpr double HOLD_S = 2.0;           // a transient invalid list keeps the last event this long
constexpr double MAX_EXTRAPOLATE_S = 3.0;
constexpr float PASSED_MARGIN_M = 20.0f; // extrapolated this far past the event: hide until the next list
constexpr float JITTER_M = 30.0f;        // a smaller increase is a measurement correction, not a new event
constexpr int REAPPEAR_M = 300;          // an event hidden as passed returns only this far ahead (a second pass)

// The nearest event of this frame's carrotNavi.trafficEvents, already validated by the receiver.
struct Input {
  bool live = false;         // carrotNavi alive/valid and connected to the phone
  bool fresh = false;        // trafficEvents.meta present and at most FRESH_S old
  bool valid = false;
  bool transient = false;
  bool has_event = false;
  int64_t id = 0;
  int category = NONE;
  int distance_m = 0;
  double received_s = 0.0;   // monotonic time the record arrived
};

struct Display {
  bool visible = false;
  int64_t id = 0;
  int category = NONE;
  float distance_m = 0.0f;
};

enum class Change { none, shown, switched, hidden };

class Tracker {
public:
  // v_ego (m/s) moves the distance between lists, as the SafeGuiding bar flows between records.
  Display update(double now_s, const Input &in, double v_ego) {
    change_ = Change::none;
    if (!std::isfinite(now_s) || !in.live) return hide("disconnect");
    if (!in.fresh) return hide("timeout");
    if (in.valid) {
      if (!in.has_event || !known(in.category)) return hide("cleared");
      // Hidden as passed: a lagging list that still has it close ahead must not bring it back.
      if (passed_ && in.id == passed_id_ && in.distance_m <= REAPPEAR_M) return hide("passed");
      passed_ = false;
      const bool same = shown_.visible && in.id == shown_.id;
      base_m_ = double(in.distance_m);
      base_s_ = in.received_s;
      last_good_s_ = now_s;
      return show(now_s, in.id, in.category, v_ego, same);
    }
    if (in.transient && shown_.visible && last_good_s_ >= 0.0 && now_s - last_good_s_ <= HOLD_S) {
      return show(now_s, shown_.id, shown_.category, v_ego, true);
    }
    return hide(in.transient ? "hold_expired" : "invalid");
  }

  Change change() const { return change_; }
  const char *reason() const { return reason_; }
  const Display &display() const { return shown_; }

private:
  Display show(double now_s, int64_t id, int category, double v_ego, bool same) {
    const double dt = std::clamp(now_s - base_s_, 0.0, MAX_EXTRAPOLATE_S);
    const double speed = std::isfinite(v_ego) ? std::max(0.0, v_ego) : 0.0;
    float distance = float(base_m_ - speed * dt);
    if (distance < -PASSED_MARGIN_M) {
      passed_ = true;
      passed_id_ = id;
      return hide("passed");
    }
    distance = std::max(0.0f, distance);
    // Counting down: a small rise from a new list (measurement correction) keeps the shown value.
    if (same && distance > shown_.distance_m && distance - shown_.distance_m < JITTER_M) distance = shown_.distance_m;
    change_ = !shown_.visible ? Change::shown : (shown_.id != id ? Change::switched : Change::none);
    reason_ = change_ == Change::switched ? "new_event" : "";
    shown_ = {true, id, category, distance};
    return shown_;
  }

  Display hide(const char *why) {
    if (shown_.visible) {
      change_ = Change::hidden;
      reason_ = why;
    }
    shown_ = {};
    last_good_s_ = -1.0;
    return shown_;
  }

  Display shown_;
  double base_m_ = 0.0, base_s_ = 0.0, last_good_s_ = -1.0;
  bool passed_ = false;
  int64_t passed_id_ = 0;
  Change change_ = Change::none;
  const char *reason_ = "";
};

// ---- icons -------------------------------------------------------------------------------------

// Vector icons in a 100 x 100 box, drawn with NanoVG by traffic_event_hud_draw.h.
enum class Shape { polygon, circle, round_rect, line };
enum class Paint { category, white, dark };

struct Primitive {
  Shape shape;
  Paint paint;
  float stroke;              // 0: filled; > 0: stroked with this width (polygons: rounded joins)
  std::vector<float> v;      // polygon: x0,y0,x1,y1,...  circle: cx,cy,r  round_rect: x,y,w,h,r  line: x0,y0,x1,y1
};

inline std::vector<Primitive> exclamation(float cx, float top, float bottom, Paint paint, float width) {
  const float dot = width * 0.62f;
  return {{Shape::round_rect, paint, 0.0f, {cx - width / 2, top, width, bottom - top - dot * 2.6f, width / 2}},
          {Shape::circle, paint, 0.0f, {cx, bottom - dot, dot}}};
}

inline std::vector<Primitive> icon(int category) {
  std::vector<Primitive> out;
  auto add = [&out](const std::vector<Primitive> &more) { out.insert(out.end(), more.begin(), more.end()); };
  switch (category) {
    case ACCIDENT:  // warning triangle
      out.push_back({Shape::polygon, Paint::category, 0.0f, {50, 10, 92, 86, 8, 86}});
      out.push_back({Shape::polygon, Paint::category, 9.0f, {50, 10, 92, 86, 8, 86}});
      add(exclamation(50, 34, 80, Paint::white, 10));
      break;
    case CONSTRUCTION: {  // traffic cone: body, two white bands, base
      auto left = [](float y) { return 40.0f - (y - 14.0f) * 18.0f / 66.0f; };
      auto right = [](float y) { return 60.0f + (y - 14.0f) * 18.0f / 66.0f; };
      out.push_back({Shape::round_rect, Paint::category, 0.0f, {38, 9, 24, 8, 3}});
      out.push_back({Shape::polygon, Paint::category, 0.0f, {40, 14, 60, 14, 78, 80, 22, 80}});
      for (float y : {31.0f, 53.0f}) {
        out.push_back({Shape::polygon, Paint::white, 0.0f, {left(y), y, right(y), y, right(y + 11), y + 11, left(y + 11), y + 11}});
      }
      out.push_back({Shape::round_rect, Paint::category, 0.0f, {10, 79, 80, 11, 4}});
      break;
    }
    case CEREMONY:  // flag on a pole
      out.push_back({Shape::line, Paint::white, 6.0f, {24, 12, 24, 92}});
      out.push_back({Shape::circle, Paint::white, 0.0f, {24, 10, 5.5f}});
      out.push_back({Shape::polygon, Paint::category, 0.0f, {27, 14, 86, 14, 72, 34, 86, 54, 27, 54}});
      break;
    case CONTROL:  // no entry
      out.push_back({Shape::circle, Paint::category, 0.0f, {50, 50, 44}});
      out.push_back({Shape::round_rect, Paint::white, 0.0f, {20, 41, 60, 18, 4}});
      break;
    case DISASTER:  // disaster warning diamond
      out.push_back({Shape::polygon, Paint::category, 0.0f, {50, 6, 94, 50, 50, 94, 6, 50}});
      out.push_back({Shape::polygon, Paint::category, 8.0f, {50, 6, 94, 50, 50, 94, 6, 50}});
      add(exclamation(50, 26, 76, Paint::white, 10));
      break;
    default:  // general caution
      out.push_back({Shape::circle, Paint::category, 0.0f, {50, 50, 44}});
      add(exclamation(50, 20, 82, Paint::dark, 11));
      break;
  }
  return out;
}

}  // namespace traffic_event_hud
