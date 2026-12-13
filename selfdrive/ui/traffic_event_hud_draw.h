#pragma once

#include <cmath>
#include <string>

#include "nanovg.h"
#include "selfdrive/ui/traffic_event_hud.h"

// NanoVG drawing of the traffic event box. carrot.cc calls draw(); the offscreen screenshot tool
// (selfdrive/ui/tests/render_traffic_event_hud.cc) calls the same function.
namespace traffic_event_hud {

inline NVGcolor nvg_color(int category, Paint paint, unsigned char alpha = 255) {
  if (paint == Paint::white) return nvgRGBA(255, 255, 255, alpha);
  if (paint == Paint::dark) return nvgRGBA(25, 25, 25, alpha);
  const Rgb c = color(category);
  return nvgRGBA((unsigned char)c.r, (unsigned char)c.g, (unsigned char)c.b, alpha);
}

inline void draw_icon(NVGcontext *vg, int category, const Rect &r) {
  const float k = r.w / 100.0f;
  for (const Primitive &p : icon(category)) {
    const NVGcolor c = nvg_color(category, p.paint);
    nvgBeginPath(vg);
    switch (p.shape) {
      case Shape::polygon:
        nvgMoveTo(vg, r.x + p.v[0] * k, r.y + p.v[1] * k);
        for (size_t i = 2; i + 1 < p.v.size(); i += 2) nvgLineTo(vg, r.x + p.v[i] * k, r.y + p.v[i + 1] * k);
        nvgClosePath(vg);
        break;
      case Shape::circle:
        nvgCircle(vg, r.x + p.v[0] * k, r.y + p.v[1] * k, p.v[2] * k);
        break;
      case Shape::round_rect:
        nvgRoundedRect(vg, r.x + p.v[0] * k, r.y + p.v[1] * k, p.v[2] * k, p.v[3] * k, p.v[4] * k);
        break;
      case Shape::line:
        nvgMoveTo(vg, r.x + p.v[0] * k, r.y + p.v[1] * k);
        nvgLineTo(vg, r.x + p.v[2] * k, r.y + p.v[3] * k);
        break;
    }
    if (p.stroke > 0.0f) {
      nvgLineJoin(vg, NVG_ROUND);
      nvgLineCap(vg, NVG_ROUND);
      nvgStrokeWidth(vg, p.stroke * k);
      nvgStrokeColor(vg, c);
      nvgStroke(vg);
    } else {
      nvgFillColor(vg, c);
      nvgFill(vg);
    }
  }
}

// Text with the same 8-direction black border as carrot.cc's ui_draw_text (which also adds 6 px to y).
inline void draw_text(NVGcontext *vg, float x, float y, const char *text, float size, NVGcolor color,
                      const char *font, float border = 3.0f) {
  y += 6;
  nvgFontFace(vg, font);
  nvgFontSize(vg, size);
  nvgFillColor(vg, nvgRGBA(0, 0, 0, 255));
  for (int i = 0; i < 360; i += 45) {
    const float a = i * NVG_PI / 180.0f;
    nvgText(vg, x + border * std::cos(a), y + border * std::sin(a), text, nullptr);
  }
  nvgFillColor(vg, color);
  nvgText(vg, x, y, text, nullptr);
}

inline float text_width_at(NVGcontext *vg, const char *font, float size, const char *text) {
  nvgFontFace(vg, font);
  nvgFontSize(vg, size);
  return nvgTextBounds(vg, 0, 0, text, nullptr, nullptr);
}

// One box: the icon, the type name in its color and the remaining distance in white. The same
// translucent black, 30 px radius and 2 px white edge as the stock-navigation ATC box.
inline void draw(NVGcontext *vg, const char *font, const Rect &b, const Display &d, bool korean, bool metric) {
  if (!d.visible || b.w <= 0 || !known(d.category)) return;
  nvgSave(vg);
  nvgBeginPath(vg);
  nvgRoundedRect(vg, b.x, b.y, b.w, b.h, 30);
  nvgFillColor(vg, nvgRGBA(0, 0, 0, 120));
  nvgFill(vg);
  nvgStrokeWidth(vg, 2);
  nvgStrokeColor(vg, nvgRGBA(255, 255, 255, 255));
  nvgStroke(vg);

  draw_icon(vg, d.category, icon_rect(b));

  const float available = float(text_width(b));
  const char *label = name(d.category, korean);
  const std::string distance = distance_text(d.distance_m, metric);
  const float name_size = fit(NAME_SIZE, text_width_at(vg, font, NAME_SIZE, label), available);
  const float distance_size = fit(DISTANCE_SIZE, text_width_at(vg, font, DISTANCE_SIZE, distance.c_str()), available);
  nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
  draw_text(vg, text_x(b), name_y(b), label, name_size, nvg_color(d.category, Paint::category), font);
  draw_text(vg, text_x(b), distance_y(b), distance.c_str(), distance_size, nvgRGBA(255, 255, 255, 255), font);
  nvgRestore(vg);
}

}  // namespace traffic_event_hud
