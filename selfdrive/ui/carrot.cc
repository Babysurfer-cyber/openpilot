#include "selfdrive/ui/carrot.h"
#include "selfdrive/ui/route_progress.h"
#include "selfdrive/ui/nav_hud_hold.h"
#include "selfdrive/ui/atc_icon_visibility.h"
#include "selfdrive/ui/atc_mode_background.h"
#include "selfdrive/ui/navi_signal_hud.h"
#include "selfdrive/ui/auto_overtake_hud.h"
#include "selfdrive/ui/vehicle_navi_hud.h"
#include "selfdrive/ui/traffic_event_hud.h"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QJsonArray>

#include "selfdrive/ui/qt/offroad/model_manager.h"

//#define __TEST
//#define __UI_TEST

#ifdef __APPLE__
#include <OpenGL/gl3.h>
#define NANOVG_GL3_IMPLEMENTATION
#define nvgCreate nvgCreateGL3
#else
#include <GLES3/gl3.h>
#define NANOVG_GLES3_IMPLEMENTATION
#define nvgCreate nvgCreateGLES3
#endif

#define NANOVG_GLES3_IMPLEMENTATION
#include <nanovg_gl.h>
#include <nanovg_gl_utils.h>
#include "selfdrive/ui/traffic_event_hud_draw.h"
#include "common/swaglog.h"

#define COLOR_BLACK nvgRGBA(0, 0, 0, 255)
#define COLOR_BLACK_ALPHA(x) nvgRGBA(0, 0, 0, x)
#define COLOR_WHITE nvgRGBA(255, 255, 255, 255)
#define COLOR_WHITE_ALPHA(x) nvgRGBA(255, 255, 255, x)
#define COLOR_RED_ALPHA(x) nvgRGBA(255, 59, 59, x)
#define COLOR_YELLOW nvgRGBA(218, 202, 37, 255)
#define COLOR_YELLOW_ALPHA(x) nvgRGBA(218, 202, 37, x)
//#define COLOR_RED nvgRGBA(201, 34, 49, 255)
#define COLOR_RED nvgRGBA(255, 59, 59, 255)
#define COLOR_OCHRE nvgRGBA(218, 111, 37, 255)
#define COLOR_OCHRE_ALPHA(x) nvgRGBA(218, 111, 37, x)
#define COLOR_GREEN nvgRGBA(0, 255, 148, 255)
#define COLOR_GREEN_ALPHA(x) nvgRGBA(0, 255, 148, x)
#define COLOR_BLUE nvgRGBA(0, 122, 255, 255)
#define COLOR_BLUE_ALPHA(x) nvgRGBA(0, 122, 255, x)
#define COLOR_ORANGE nvgRGBA(255, 149, 0, 255)
#define COLOR_ORANGE_ALPHA(x) nvgRGBA(255, 149, 0, x)
#define COLOR_GREY nvgRGBA(191, 191, 191, 255)
#define COLOR_GREY_ALPHA(x) nvgRGBA(191, 191, 191, x)

#define BOLD "KaiGenGothicKR-Bold"//"Inter-Bold"//"sans-bold"


constexpr float MIN_DRAW_DISTANCE = 10.0;
constexpr float MAX_DRAW_DISTANCE = 100.0;

ModelRenderer* _model = NULL;
extern  int get_path_length_idx(const cereal::XYZTData::Reader& line, const float path_height);
int g_fps= 0;

static int ui_signal_assist_mode() {
  static Params params;
  static double next_read = 0.;
  static int mode = 0;
  const double now = double(nanos_monotonic()) / 1e9;
  if (now >= next_read || now < next_read - .5) {
    mode = params.getInt("SignalAssistMode");
    next_read = now + .5;
  }
  return mode;
}

bool ui_signal_display_enabled() {
  const int mode = ui_signal_assist_mode();
  return mode >= 1 && mode <= 3;
}

const signal_display::State &ui_signal_display_state() {
  static SignalDisplayReader reader;
  return reader.read(ui_signal_display_enabled(), double(nanos_monotonic()) / 1e9);
}

static void ui_draw_text(const UIState* s, float x, float y, const char* string, float size, NVGcolor color, const char* font_name, float borderWidth=3.0, float shadowOffset=0.0, NVGcolor borderColor=COLOR_BLACK, NVGcolor shadowColor=COLOR_BLACK) {
    y += 6;
    nvgFontFace(s->vg, font_name);
    nvgFontSize(s->vg, size);
    if (borderWidth > 0.0) {
        //NVGcolor borderColor = COLOR_BLACK;
        nvgFillColor(s->vg, borderColor);
        for (int i = 0; i < 360; i += 45) {
            float angle = i * NVG_PI / 180.0f;
            float offsetX = borderWidth * cos(angle);
            float offsetY = borderWidth * sin(angle);
            nvgText(s->vg, x + offsetX, y + offsetY, string, NULL);
        }
    }
    if (shadowOffset != 0.0) {
        //NVGcolor shadowColor = COLOR_BLACK;
        //nvgFillColor(s->vg, shadowColor);
        //nvgText(s->vg, x + shadowOffset, y + shadowOffset, string, NULL);
    }
    nvgFillColor(s->vg, color);
    nvgText(s->vg, x, y, string, NULL);
}
static void ui_draw_text_vg(NVGcontext* vg, float x, float y, const char* string, float size, NVGcolor color, const char* font_name, float borderWidth = 3.0, float shadowOffset = 0.0, NVGcolor borderColor = COLOR_BLACK, NVGcolor shadowColor = COLOR_BLACK) {
    //y += 6;
    nvgFontFace(vg, font_name);
    nvgFontSize(vg, size);
    if (borderWidth > 0.0) {
        //NVGcolor borderColor = COLOR_BLACK;
        nvgFillColor(vg, borderColor);
        for (int i = 0; i < 360; i += 45) {
            float angle = i * NVG_PI / 180.0f;
            float offsetX = borderWidth * cos(angle);
            float offsetY = borderWidth * sin(angle);
            nvgText(vg, x + offsetX, y + offsetY, string, NULL);
        }
    }
    if (shadowOffset != 0.0) {
        //NVGcolor shadowColor = COLOR_BLACK;
        //nvgFillColor(vg, shadowColor);
        //nvgText(vg, x + shadowOffset, y + shadowOffset, string, NULL);
    }
    nvgFillColor(vg, color);
    nvgText(vg, x, y, string, NULL);
}
static void ui_draw_signal_assist(UIState *s, float cx, float cy) {
  const int assist_mode = ui_signal_assist_mode();
  if (assist_mode < 1 || assist_mode > 4) return;
  const auto &display = ui_signal_display_state();
  const double now = double(nanos_monotonic()) / 1e9;
  const SubMaster &sm = *s->sm;
  const double plan_age = (double(nanos_since_boot()) - double(sm.rcv_time("longitudinalPlan"))) / 1e9;
  const bool plan_valid = sm.valid("longitudinalPlan") && sm.alive("longitudinalPlan") && plan_age >= 0 && plan_age <= .25;
  const auto plan = sm["longitudinalPlan"].getLongitudinalPlan();
  const bool paused = plan_valid && plan.getSignalDetectionSuspended();
  // Mode 4 has no auxiliary camera control. Model correction has no action dot.
  const int action = assist_mode != 4 && plan_valid && !paused ? plan.getSignalAssistAction() : 0;
  const NVGcolor palette[] = {nvgRGBA(160, 165, 170, 255), nvgRGBA(255, 75, 75, 255),
                              nvgRGBA(60, 255, 120, 255), nvgRGBA(255, 185, 40, 255)};
  cx = std::min(cx, float(s->fb_w - 36));
  nvgSave(s->vg);
  nvgBeginPath(s->vg);
  nvgCircle(s->vg, cx, cy, 26);
  nvgFillColor(s->vg, nvgRGBA(20, 25, 30, 200));
  nvgFill(s->vg);
  // Modes 3 and 4 prioritize the selected movement's navigation reference.
  // Mode 4 never falls back to auxiliary camera evidence. The inner ring
  // shows NAV-priority recognition when a confirmed, matched NAV signal exists;
  // the control-state trafficState remains separate and safety-gated.
  const bool use_plan_color = (assist_mode == 3 || assist_mode == 4) && plan_valid;
  const int observed = use_plan_color ? plan.getSignalObservationColor() : int(display.color(now));
  NVGcolor ring = palette[paused || observed < 0 || observed > 3 ? 0 : observed];
  if (!use_plan_color && display.held(now) && !paused) {
    ring.r *= .55f; ring.g *= .55f; ring.b *= .55f;
  }
  nvgStrokeColor(s->vg, ring);
  nvgStrokeWidth(s->vg, 3);
  nvgStroke(s->vg);
  if (paused) {
    nvgStrokeColor(s->vg, palette[0]);
    nvgStrokeWidth(s->vg, 5);
    for (int side : {-1, 1}) {
      nvgBeginPath(s->vg);
      nvgMoveTo(s->vg, cx + side * 7, cy - 12);
      nvgLineTo(s->vg, cx + side * 7, cy + 12);
      nvgStroke(s->vg);
    }
  } else if (assist_mode == 3 || assist_mode == 4) {
    // No distance threshold for recognition. The selected NAV indication
    // takes priority in the *displayed final recognition*, while trafficState
    // continues to represent independently guarded vehicle-control decisions.
    // Outer ring: NAV observation. Inner: NAV-priority final recognition.
    // Neither ring is an acceleration/departure or stopping permission.
    const bool nav_priority = plan_valid && plan.getSignalFusionApplied();
    const int recognized = plan_valid ?
      (nav_priority ? int(plan.getSignalFusionPreferredColor()) : int(plan.getTrafficState())) : 0;
    const int recognized_index = !paused && recognized == 1 ? 1 :
                                 !paused && recognized == 2 ? 2 : 0;
    nvgBeginPath(s->vg);
    nvgCircle(s->vg, cx, cy, 13);
    nvgStrokeColor(s->vg, palette[recognized_index]);
    nvgStrokeWidth(s->vg, 4);
    nvgStroke(s->vg);
    if (assist_mode == 3 && action >= 1 && action <= 3) {
      nvgBeginPath(s->vg);
      nvgCircle(s->vg, cx, cy, 6);
      nvgFillColor(s->vg, palette[action == 1 ? 1 : action == 2 ? 3 : 2]);
      nvgFill(s->vg);
    }
  } else if (action >= 1 && action <= 3) {
    nvgBeginPath(s->vg);
    nvgCircle(s->vg, cx, cy, 7);
    nvgFillColor(s->vg, palette[action == 1 ? 1 : action == 2 ? 3 : 2]);
    nvgFill(s->vg);
  }
  nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_TOP);
  ui_draw_text(s, cx, cy + 27, assist_mode == 4 ? "내비/콤마" : "신호보조",
               19, COLOR_WHITE_ALPHA(200), BOLD, 1.);
  if (assist_mode == 3 || assist_mode == 4) {
    // A fresh, confirmed, direction-matched NAV signal is eligible
    // independent of distance; missing distance does not imply zero meters.
    const bool eligible = plan_valid && plan.getSignalFusionApplied();
    const int distance = eligible ? plan.getSignalFusionDistanceM() : -1;
    const std::string text = eligible ?
      ("7:3 / " + (distance >= 0 ? std::to_string(distance) + "m" : "거리미상")) :
      "내비판단 대기";
    ui_draw_text(s, cx, cy + 48, text.c_str(), 13,
                 eligible ? COLOR_WHITE_ALPHA(230) : COLOR_GREY_ALPHA(170), BOLD, 1.);
  }
  nvgRestore(s->vg);
}


/*
 * Four traffic-indication positions (red / amber / left / straight).
 * Observation only: do NOT connect these values to any vehicle control.
 */
static bool ui_draw_naver_signal_hud(UIState *s, int hud_left, int hud_top) {
  const SubMaster &sm = *s->sm;
  if (!sm.alive("carrotNavi") || !sm.valid("carrotNavi")) return false;
  const auto nav = sm["carrotNavi"].getCarrotNavi();
  const auto hud = nav.getSignalHud();
  const auto meta = hud.getMeta();

  std::vector<navi_signal_hud::Lamp> lamps;
  const auto candidates = hud.getCandidates();
  if (candidates.size() > 4) return false;
  for (const auto candidate : candidates) {
    lamps.push_back({std::string(candidate.getDirection().cStr()),
                     std::string(candidate.getState().cStr()),
                     candidate.getRemainingValid(), candidate.getRemainingSec(),
                     candidate.getGroupIndex(), candidate.getSignalIndex()});
  }
  const uint64_t now_ns = nanos_monotonic();
  // Legacy sinf/ssinf packets can arrive over 7712/7713 with no V2 session.
  // SignalHud is independently validated as read-only; do not spoof the
  // carrotNavi.connected flag, which other navigation controls consume.
  const auto lights = navi_signal_hud::four_lights(
      nav.getConnected() || meta.getPresent(), meta.getPresent(), now_ns,
      meta.getReceivedMonoTimeNanos(), lamps);
  if (!lights.valid) return false;

  // Align the compact bar with the left edge of the existing 475px HUD panel.
  constexpr int width = 475;
  constexpr int height = 68;
  constexpr int gap = 10;
  if (s->fb_w < width + 16 || hud_top < height + gap + 8) return false;
  const int x = std::max(8, std::min(hud_left, s->fb_w - width - 8));
  const int y = hud_top - height - gap;
  const float cy = y + height / 2.0f;

  const bool phase_off = (now_ns / 500000000ULL) % 2 == 0;
  const bool enabled[4] = {lights.red && !(lights.red_blink && phase_off),
                           lights.amber && !(lights.amber_blink && phase_off),
                           lights.left && !(lights.left_blink && phase_off),
                           lights.straight && !(lights.straight_blink && phase_off)};
  const NVGcolor colors[4] = {COLOR_RED, COLOR_ORANGE, COLOR_GREEN, COLOR_GREEN};
  const int cx[4] = {x + 43, x + 111, x + 179, x + 247};

  nvgSave(s->vg);
  NVGcolor border = COLOR_GREY_ALPHA(170);
  ui_fill_rect(s->vg, {x, y, width, height}, COLOR_BLACK_ALPHA(195), height / 2.0f, 2, &border);

  for (int i = 0; i < 4; ++i) {
    if (enabled[i]) {
      nvgBeginPath(s->vg);
      nvgCircle(s->vg, cx[i], cy, 27);
      const NVGcolor glow = nvgRGBAf(colors[i].r, colors[i].g, colors[i].b, 0.28f);
      nvgFillColor(s->vg, glow);
      nvgFill(s->vg);
    }
    nvgBeginPath(s->vg);
    nvgCircle(s->vg, cx[i], cy, 20);
    // Left turn is a green arrow on a dark indicator, like the supplied image.
    const NVGcolor fill = (i == 2 || !enabled[i]) ?
                          nvgRGBA(49, 57, 67, 245) : colors[i];
    nvgFillColor(s->vg, fill);
    nvgFill(s->vg);
    if (i == 2) {
      const NVGcolor arrow_color = enabled[i] ? COLOR_GREEN : nvgRGBA(86, 97, 112, 235);
      nvgBeginPath(s->vg);
      nvgMoveTo(s->vg, cx[i] + 11, cy);
      nvgLineTo(s->vg, cx[i] - 10, cy);
      nvgLineTo(s->vg, cx[i], cy - 9);
      nvgMoveTo(s->vg, cx[i] - 10, cy);
      nvgLineTo(s->vg, cx[i], cy + 9);
      nvgStrokeWidth(s->vg, 5.0f);
      nvgLineCap(s->vg, NVG_ROUND);
      nvgLineJoin(s->vg, NVG_ROUND);
      nvgStrokeColor(s->vg, arrow_color);
      nvgStroke(s->vg);
    }
  }

  const std::string countdown = lights.remaining_valid ?
                                std::to_string(lights.remaining_seconds) : "--";
  const NVGcolor time_color = lights.countdown_shade == navi_signal_hud::Shade::red ? COLOR_RED :
                              lights.countdown_shade == navi_signal_hud::Shade::yellow ? COLOR_ORANGE :
                              lights.countdown_shade == navi_signal_hud::Shade::green ? COLOR_GREEN :
                              COLOR_WHITE;
  nvgTextAlign(s->vg, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
  ui_draw_text(s, x + 305, cy, countdown.c_str(), 44,
               lights.remaining_valid ? time_color : COLOR_WHITE_ALPHA(155), BOLD, 0.0f);
  nvgRestore(s->vg);
  return true;
}

/*
 * Auto overtake state in the same slot as the traffic-signal bar, shown only
 * while that bar has nothing to show. Display only: never feeds control.
 */
static void ui_draw_auto_overtake_hud(UIState *s, int hud_left, int hud_top) {
  const SubMaster &sm = *s->sm;
  if (!sm.alive("modelV2") || !sm.valid("modelV2")) return;
  const int state = sm["modelV2"].getModelV2().getMeta().getAutoOvertakeState();
  const char *label = auto_overtake_hud::label(state);
  if (label == nullptr) return;

  constexpr int width = 475;
  constexpr int height = 68;
  constexpr int gap = 10;
  if (s->fb_w < width + 16 || hud_top < height + gap + 8) return;
  const int x = std::max(8, std::min(hud_left, s->fb_w - width - 8));
  const int y = hud_top - height - gap;
  const float cy = y + height / 2.0f;

  const NVGcolor text_color = (state == auto_overtake_hud::kWaiting || auto_overtake_hud::requests_torque(state))
                              ? nvgRGBA(255, 200, 60, 255) :
                              state == auto_overtake_hud::kOvertaking ? COLOR_GREEN :
                              nvgRGBA(120, 200, 255, 255);
  nvgSave(s->vg);
  NVGcolor border = COLOR_GREY_ALPHA(170);
  ui_fill_rect(s->vg, {x, y, width, height}, COLOR_BLACK_ALPHA(195), height / 2.0f, 2, &border);
  nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_MIDDLE);
  ui_draw_text(s, x + width / 2.0f, cy, label, 42, text_color, BOLD, 0.0f);
  nvgRestore(s->vg);
}

void ui_draw_line_vg(NVGcontext* vg, const QPolygonF& vd, NVGcolor* color, NVGpaint* paint, float stroke = 0.0, NVGcolor strokeColor = COLOR_WHITE) {
    if (vd.size() == 0) return;

    nvgBeginPath(vg);
    nvgMoveTo(vg, vd.at(0).x(), vd.at(0).y());
    for (int i = 1; i < vd.size(); i++) {
        nvgLineTo(vg, vd.at(i).x(), vd.at(i).y());
    }
    nvgClosePath(vg);
    if (color) {
        nvgFillColor(vg, *color);
    }
    else if (paint) {
        nvgFillPaint(vg, *paint);
    }
    nvgFill(vg);
    if (stroke > 0.0) {
        nvgStrokeColor(vg, strokeColor);
        nvgStrokeWidth(vg, stroke);
        nvgStroke(vg);
    }
}
void ui_draw_line2_vg(NVGcontext* vg, float x[], float y[], int size, NVGcolor* color, NVGpaint* paint, float stroke = 0.0, NVGcolor strokeColor = COLOR_WHITE) {

    nvgBeginPath(vg);
    nvgMoveTo(vg, x[0], y[0]);
    for (int i = 1; i < size; i++) {
        nvgLineTo(vg, x[i], y[i]);
    }
    nvgClosePath(vg);
    if (color) {
        nvgFillColor(vg, *color);
    }
    else if (paint) {
        nvgFillPaint(vg, *paint);
    }
    nvgFill(vg);

    if (stroke > 0.0) {
        nvgStrokeColor(vg, strokeColor);
        nvgStrokeWidth(vg, stroke);
        nvgStroke(vg);
    }
}

void ui_draw_image(const UIState* s, const Rect1& r, const char* name, float alpha) {
    nvgBeginPath(s->vg);
    NVGpaint imgPaint = nvgImagePattern(s->vg, r.x, r.y, r.w, r.h, 0, s->images.at(name), alpha);
    nvgRect(s->vg, r.x, r.y, r.w, r.h);
    nvgFillPaint(s->vg, imgPaint);
    nvgFill(s->vg);
}
void ui_draw_line(const UIState* s, const QPolygonF& vd, NVGcolor* color, NVGpaint* paint, float stroke = 0.0, NVGcolor strokeColor = COLOR_WHITE) {
    if (vd.size() == 0) return;

    nvgBeginPath(s->vg);
    nvgMoveTo(s->vg, vd.at(0).x(), vd.at(0).y());
    for (int i = 1; i < vd.size(); i++) {
        nvgLineTo(s->vg, vd.at(i).x(), vd.at(i).y());
    }
    nvgClosePath(s->vg);
    if (color) {
        nvgFillColor(s->vg, *color);
    }
    else if (paint) {
        nvgFillPaint(s->vg, *paint);
    }
    nvgFill(s->vg);
    if (stroke > 0.0) {
        nvgStrokeColor(s->vg, strokeColor);
        nvgStrokeWidth(s->vg, stroke);
        nvgStroke(s->vg);
    }
}
void ui_draw_line2(const UIState* s, float x[], float y[], int size, NVGcolor* color, NVGpaint* paint, float stroke = 0.0, NVGcolor strokeColor = COLOR_WHITE) {

    nvgBeginPath(s->vg);
    nvgMoveTo(s->vg, x[0], y[0]);
    for (int i = 1; i < size; i++) {
        nvgLineTo(s->vg, x[i], y[i]);
    }
    nvgClosePath(s->vg);
    if (color) {
        nvgFillColor(s->vg, *color);
    }
    else if (paint) {
        nvgFillPaint(s->vg, *paint);
    }
    nvgFill(s->vg);

    if (stroke > 0.0) {
        nvgStrokeColor(s->vg, strokeColor);
        nvgStrokeWidth(s->vg, stroke);
        nvgStroke(s->vg);
    }
}
#if 0
void ui_draw_rect(NVGcontext* vg, const Rect1& r, NVGcolor color, int width, float radius) {
    nvgBeginPath(vg);
    radius > 0 ? nvgRoundedRect(vg, r.x, r.y, r.w, r.h, radius) : nvgRect(vg, r.x, r.y, r.w, r.h);
    nvgStrokeColor(vg, color);
    nvgStrokeWidth(vg, width);
    nvgStroke(vg);
}
#endif

static inline void fill_rect(NVGcontext* vg, const Rect1& r, const NVGcolor* color, const NVGpaint* paint,
    float radius, float stroke_width, NVGcolor* stroke_color) {
    nvgBeginPath(vg);

    if (radius > 0) {
        nvgRoundedRect(vg, r.x, r.y, r.w, r.h, radius);
    }
    else {
        nvgRect(vg, r.x, r.y, r.w, r.h);
    }

    if (color) nvgFillColor(vg, *color);
    if (paint) nvgFillPaint(vg, *paint);
    nvgFill(vg);

    if (stroke_width > 0) {
        nvgStrokeWidth(vg, stroke_width);
        if (stroke_color) nvgStrokeColor(vg, *stroke_color);
		else nvgStrokeColor(vg, nvgRGB(0, 0, 0));   
        nvgStroke(vg);                         
    }
}

void ui_fill_rect(NVGcontext* vg, const Rect1& r, const NVGcolor& color, float radius, float stroke_width, NVGcolor* stroke_color) {
    fill_rect(vg, r, &color, nullptr, radius, stroke_width, stroke_color);
}

void ui_fill_rect(NVGcontext* vg, const Rect1& r, const NVGpaint& paint, float radius, float stroke_width, NVGcolor* stroke_color) {
    fill_rect(vg, r, nullptr, &paint, radius, stroke_width, stroke_color);
}


////////////////////  draw_text animated
float a_x = 0.;
float a_y = 0.;
float a_size = 0.;
const int a_max = 100;
char a_font[128] = "";
int a_time = -1;
char a_string[256] = "";
NVGcolor a_color = COLOR_WHITE;
static void ui_draw_text_a2(const UIState* s) {
    if (a_time <= 0) return;
    nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
    a_time -= 10;
    int a_time1 = a_time;
    if (a_time1 > 100) a_time1 = 100;
    int x = (s->fb_w / 2 * a_time1 + a_x * (a_max - a_time1)) / a_max;
    int y = ((s->fb_h - 400) * a_time1 + a_y * (a_max - a_time1)) / a_max;
    int size = (350 * a_time1 + a_size * (a_max - a_time1)) / a_max;
    if (a_time >= 100) ui_draw_text(s, x, y, a_string, size, a_color, a_font, 0.0f, 0.0f, COLOR_BLACK, COLOR_BLACK);
    else ui_draw_text(s, x, y, a_string, size, a_color, a_font, 0.0f);
}
////////////////////  draw_text animated


//##################### drawPlot
#define PLOT_MAX 400 //500
class DrawPlot : public QObject {
    Q_OBJECT
protected:
    int     plotSize = 0;
    int     plotIndex = 0;
    float   plotQueue[3][PLOT_MAX];
    float   plotMin = 0.;
    float   plotMax = 0.;
    float   plotShift = 0.0;
    float   plotX = 350.0;// 30.0;// 300.0;
    float   plotWidth = 1000;
    float   plotY = 40;// 70.0;// 120.0;// 30.0;
    float   plotHeight = 300.0;
    float   plotRatio = 1.0;
    float   plotDx = 2.0;
    int     show_plot_mode = 0;
    int     show_plot_mode_prev = -1;
    void	drawPlotting(const UIState* s, int index, int start, float x, float y[], int size, NVGcolor* color, float stroke = 0.0) {
        nvgBeginPath(s->vg);
        plotRatio = (plotMax - plotMin) < 1.0 ? plotHeight : plotHeight / (plotMax - plotMin);
        float dx = plotDx;
        char str[128];

        for (int i = 0; i < size; i++) {
            float data = y[(start - i + PLOT_MAX) % PLOT_MAX];
            float plot_y = plotY + plotHeight - (data - plotMin) * plotRatio;
            if (i == 0) {
                nvgMoveTo(s->vg, x + (size - i) * dx, plot_y);
                sprintf(str, "%.2f", data);
                ui_draw_text(s, x + (size - i) * dx + 50, plot_y + ((index > 0) ? 40 : 0), str, 40, *color, BOLD);
            }
            else nvgLineTo(s->vg, x + (size - i) * dx, plot_y);
        }
        //nvgClosePath(s->vg);

        if (stroke > 0.0) {
            nvgStrokeColor(s->vg, *color);
            nvgStrokeWidth(s->vg, stroke);
            nvgStroke(s->vg);
        }

    }
    Params  params;
    std::deque<float> minDeque[3];  // 최소값을 유지하는 덱
    std::deque<float> maxDeque[3];  // 최대값을 유지하는 덱
    void	makePlotData(const UIState* s, float data[], char* title) {

        SubMaster& sm = *(s->sm);
        auto    car_state = sm["carState"].getCarState();
        auto    lp = sm["longitudinalPlan"].getLongitudinalPlan();
        auto    car_control = sm["carControl"].getCarControl();
        auto    controls_state = sm["controlsState"].getControlsState();
        auto    torque_state = controls_state.getLateralControlState().getTorqueState();

        float   a_ego = car_state.getAEgo();
        float   v_ego = car_state.getVEgo();

        float   accel = lp.getAccels()[0];
        float   speeds_0 = lp.getSpeeds()[0];

        float   accel_out = car_control.getActuators().getAccel();

        const cereal::ModelDataV2::Reader& model = sm["modelV2"].getModelV2();
        const auto position = model.getPosition();
        const auto velocity = model.getVelocity();

        auto lead_radar = sm["radarState"].getRadarState().getLeadOne();
        auto live_params = sm["liveParameters"].getLiveParameters();

        // 0: yellow, 1: green, 2: orange
        switch (show_plot_mode) {
        case 0:
        case 1:
            data[0] = a_ego;
            data[1] = accel;
            data[2] = accel_out;
            sprintf(title, "1.Accel (Y:a_ego, G:a_target, O:a_out)");
            break;
        case 2:
            data[0] = speeds_0;
            data[1] = v_ego;
            data[2] = a_ego;
            sprintf(title, "2.Speed/Accel(Y:speed_0, G:v_ego, O:a_ego)");
            break;
        case 3:
            data[0] = position.getX()[32];
            data[1] = velocity.getX()[32];
            data[2] = velocity.getX()[0];
            sprintf(title, "3.Model(Y:pos_32, G:vel_32, O:vel_0)");
			      break;
        case 4:
            data[0] = accel;
            data[1] = lead_radar.getALeadK();
            data[2] = lead_radar.getVRel();
            sprintf(title, "4.Lead(Y:accel, G:a_lead, O:v_rel)");
            break;
        case 5:
            data[0] = a_ego;
            data[1] = lead_radar.getALead();
            data[2] = lead_radar.getJLead();
            sprintf(title, "5.Lead(Y:a_ego, G:a_lead, O:j_lead)");
            break;
        case 6:
            data[0] = torque_state.getActualLateralAccel() * 10.0;
            data[1] = torque_state.getDesiredLateralAccel() * 10.0;
            data[2] = torque_state.getOutput() * 10.0;
            sprintf(title, "6.Steer(Y:actual, G:desire, O:output)");
            break;
        case 7:
            data[0] = car_state.getSteeringAngleDeg();
            data[1] = car_control.getActuators().getSteeringAngleDeg();
            data[2] = live_params.getAngleOffsetDeg() * 10.0;
            sprintf(title, "7.SteerA (Y:Actual, G:Target, O:Offset*10)");
            break;
        case 8:
            data[0] = car_control.getActuators().getCurvature()*10000;
            data[1] = car_control.getActuators().getCurvature()*10000;
            data[2] = car_control.getActuators().getCurvature()*10000;
            sprintf(title, "8.SteerA (Y:Actual, G:Target, O:Offset*10)");
            break;
        default:
            data[0] = data[1] = data[2] = 0;
            sprintf(title, "no data");
            break;
        }
        if (show_plot_mode != show_plot_mode_prev) {
            plotSize = 0;
            plotIndex = 0;
            plotMin = 0.;
            plotMax = 0.;
            for (int i = 0; i < 3; i++) {
              minDeque[i].clear();
              maxDeque[i].clear();
            }
            show_plot_mode_prev = show_plot_mode;
        }
    }

    void updatePlotQueue(float plot_data[3]) {
        // plotIndex 업데이트
        plotIndex = (plotIndex + 1) % PLOT_MAX;

        for (int i = 0; i < 3; i++) {
            // 오래된 값이 덱의 최솟값/최댓값에 해당하면 제거
            if (plotSize == PLOT_MAX) {
                if (!minDeque[i].empty() && minDeque[i].front() == plotQueue[i][plotIndex]) {
                    minDeque[i].pop_front();
                }
                if (!maxDeque[i].empty() && maxDeque[i].front() == plotQueue[i][plotIndex]) {
                    maxDeque[i].pop_front();
                }
            }

            // 새 값을 큐에 추가
            plotQueue[i][plotIndex] = plot_data[i];

            // minDeque 업데이트
            while (!minDeque[i].empty() && minDeque[i].back() > plot_data[i]) {
                minDeque[i].pop_back();
            }
            minDeque[i].push_back(plot_data[i]);

            // maxDeque 업데이트
            while (!maxDeque[i].empty() && maxDeque[i].back() < plot_data[i]) {
                maxDeque[i].pop_back();
            }
            maxDeque[i].push_back(plot_data[i]);
        }

        // 큐 크기 증가
        if (plotSize < PLOT_MAX) {
            plotSize++;
        }

        // 전체 최소값 및 최대값 계산
        plotMin = std::numeric_limits<double>::max();
        plotMax = std::numeric_limits<double>::lowest();
        for (int i = 0; i < 3; i++) {
            plotMin = std::min(plotMin, minDeque[i].front());
            plotMax = std::max(plotMax, maxDeque[i].front());
        }

        // plotMin 및 plotMax 범위 제한
        if (plotMin > -2.0) plotMin = -2.0;
        if (plotMax < 2.0) plotMax = 2.0;
    }
public:
    void	draw(const UIState* s) {
        show_plot_mode = params.getInt("ShowPlotMode");
        if (show_plot_mode == 0) return;
        SubMaster& sm = *(s->sm);
        if (sm.alive("carState") && sm.alive("longitudinalPlan"));
        else return;

        //ui_fill_rect(s->vg, { (int)plotX - 10, (int)plotY - 50, (int)(PLOT_MAX * plotDx) + 150, (int)plotHeight + 100}, COLOR_BLACK_ALPHA(90), 30);


        float plot_data[3] =  {0., 0., 0. };
        char title[128] = "";

        makePlotData(s, plot_data, title);

        updatePlotQueue(plot_data);

        /*
        for (int i = 0; i < 3; i++) {
            if (plotMin > plot_data[i]) plotMin = plot_data[i];
            if (plotMax < plot_data[i]) plotMax = plot_data[i];
        }
        if (plotMin > -2.) plotMin = -2.0;
        if (plotMax < 2.0) plotMax = 2.0;

        plotIndex = (plotIndex + 1) % PLOT_MAX;
        for(int i=0;i<3;i++) plotQueue[i][plotIndex] = plot_data[i];
        if (plotSize < PLOT_MAX - 1) plotSize++;
        */
        if (s->fb_w < 1200) return;

        NVGcolor color[3] = { COLOR_YELLOW, COLOR_GREEN, COLOR_ORANGE };
        for (int i = 0; i < 3; i++) {
            drawPlotting(s, i, plotIndex, plotX, plotQueue[i], plotSize, &color[i], 3.0f);
        }
        ui_draw_text(s, plotX + 400, plotY - 20, title, 25, COLOR_WHITE, BOLD);
    }
};

class ModelDrawer : public QObject{
      Q_OBJECT
protected:
    template <class T>
    float interp(float x, std::initializer_list<T> x_list, std::initializer_list<T> y_list, bool extrapolate)
    {
        std::vector<T> xData(x_list);
        std::vector<T> yData(y_list);
        int size = xData.size();

        int i = 0;
        if (x >= xData[size - 2]) {
            i = size - 2;
        }
        else {
            while (x > xData[i + 1]) i++;
        }
        T xL = xData[i], yL = yData[i], xR = xData[i + 1], yR = yData[i + 1];
        if (!extrapolate) {
            if (x < xL) yR = yL;
            if (x > xR) yL = yR;
        }

        T dydx = (yR - yL) / (xR - xL);
        return yL + dydx * (x - xL);
    }
    template <class T>
    float interp(float x, const T* x_list, const T* y_list, size_t size, bool extrapolate)
    {
        int i = 0;
        if (x >= x_list[size - 2]) {
            i = size - 2;
        }
        else {
            while (x > x_list[i + 1]) i++;
        }
        T xL = x_list[i], yL = y_list[i], xR = x_list[i + 1], yR = y_list[i + 1];
        if (!extrapolate) {
            if (x < xL) yR = yL;
            if (x > xR) yL = yR;
        }

        T dydx = (yR - yL) / (xR - xL);
        return yL + dydx * (x - xL);
    }
    void update_line_data(const UIState* s, const cereal::XYZTData::Reader& line,
        float y_off, float z_off_left, float z_off_right, QPolygonF* pvd, int max_idx, bool allow_invert = true, float y_shift = 0.0, int start_idx = 0) {
        const auto line_x = line.getX(), line_y = line.getY(), line_z = line.getZ();
        QPolygonF left_points, right_points;
        left_points.reserve(max_idx + 1);
        right_points.reserve(max_idx + 1);

        for (int i = start_idx; i <= max_idx; i++) {
            // highly negative x positions  are drawn above the frame and cause flickering, clip to zy plane of camera
            if (line_x[i] < 0) continue;
            QPointF left, right;
            bool l = _model->mapToScreen(line_x[i], line_y[i] - y_off + y_shift, line_z[i] + z_off_left, &left);
            bool r = _model->mapToScreen(line_x[i], line_y[i] + y_off + y_shift, line_z[i] + z_off_right, &right);
            if (l && r) {
                // For wider lines the drawn polygon will "invert" when going over a hill and cause artifacts
                if (!allow_invert && left_points.size() && left.y() > left_points.back().y()) {
                    continue;
                }
                left_points.push_back(left);
                right_points.push_front(right);
            }
        }
        *pvd = left_points + right_points;
    }
};
class PathEndDrawer : ModelDrawer {
private:
    QPointF path_end_left_vertex;
    QPointF path_end_right_vertex;
    int     radarTrackId = -1;
    float   alpha = 0.85;
    float   path_fx = 0.0;
    float   path_fy = 0.0;
    float   path_fwidth = 0.0;

    int     path_x = 0;
    int     path_y = 0;
    int     path_width = 0;
    bool    lead_status = false;
    float   radarDist = 0.0;
    float   visionDist = 0.0;
    int     xState = 0;
    int     trafficState = 0;

    float   v_ego = 0.0;
    bool    brakeHoldActive = false;
    int    softHoldActive = 0;
    int    carrotCruise = 0;
    bool    longActive = false;

    float   t_follow = 0.0;
    float   tf_distance = 0.0;
    QPointF tf_vertex_left;
    QPointF tf_vertex_right;

    QPointF lead_two_left;
    QPointF lead_two_right;
    float   lead_two_xl = 0.0;
    float   lead_two_xr = 0.0;
    float   lead_two_y = 0.0;
    int     lead_two_status = 0;
    bool    is_corner_radar = false; // 💡 [추가] 코너 레이더 감지 여부

protected:
    bool make_data(const UIState* s) {
		SubMaster& sm = *(s->sm);
		if (!sm.alive("modelV2")) return false;

        v_ego = sm["carState"].getCarState().getVEgo();
        brakeHoldActive = sm["carState"].getCarState().getBrakeHoldActive();
        softHoldActive = sm["carState"].getCarState().getSoftHoldActive();
        carrotCruise = sm["carState"].getCarState().getCarrotCruise();
        auto selfdrive_state = sm["selfdriveState"].getSelfdriveState();
        longActive = selfdrive_state.getEnabled();
        //longActive = sm["carControl"].getCarControl().getLongActive();
        //longActive = sm["carControl"].getCarControl().getEnabled();
        auto lp = sm["longitudinalPlan"].getLongitudinalPlan();
        xState = lp.getXState();
        trafficState = lp.getTrafficState();
        const cereal::ModelDataV2::Reader& model = sm["modelV2"].getModelV2();
        auto line = model.getPosition();
        float max_distance = s->max_distance;
        int idx = get_path_length_idx(line, max_distance);
        float y = line.getY()[idx];
        float z = line.getZ()[idx];

        auto leadsV3 = model.getLeadsV3()[0];
        visionDist = leadsV3.getProb() > .5 ? leadsV3.getX()[0] - 1.52 : 0.0;

        auto lead_one = sm["radarState"].getRadarState().getLeadOne();
        lead_status = lead_one.getStatus();
        if (lead_status) {
            z = line.getZ()[get_path_length_idx(line, lead_one.getDRel())];
            max_distance = lead_one.getDRel();
            y = -lead_one.getYRel();
            radarTrackId = lead_one.getRadarTrackId();
            radarDist = (lead_one.getRadar()) ? lead_one.getDRel() : 0;
            
            // 💡 [핵심] 레이더 True & TrackId -1 이면 코너 레이더(끼어들기)로 간주!
            is_corner_radar = (lead_one.getRadar() && radarTrackId == -1);
        }
        else {
            radarTrackId = -1;
            radarDist = 0;
            is_corner_radar = false;
		}
        _model->mapToScreen(max_distance, y - 1.2, z + 1.22, &path_end_left_vertex);
        _model->mapToScreen(max_distance, y + 1.2, z + 1.22, &path_end_right_vertex);

        auto lead_two = sm["radarState"].getRadarState().getLeadTwo();
        if (lead_two.getRadar() && lead_two.getDRel() > lead_one.getDRel() + 3.0) {
          z = line.getZ()[get_path_length_idx(line, lead_two.getDRel())];
          y = -lead_two.getYRel();

          _model->mapToScreen(lead_two.getDRel(), y - 1.2, z + 1.22, &lead_two_left);
          _model->mapToScreen(lead_two.getDRel(), y + 1.2, z + 1.22, &lead_two_right);
          if (lead_two_status > 0) {
            lead_two_xl = lead_two_xl * 0.8 + lead_two_left.x() * 0.2;
            lead_two_xr = lead_two_xr * 0.8 + lead_two_right.x() * 0.2;
            lead_two_y = lead_two_y * 0.8 + lead_two_left.y() * 0.2;
          }
          else {
            lead_two_xl = lead_two_left.x();
            lead_two_xr = lead_two_right.x();
            lead_two_y = lead_two_left.y();
          }
          if(lp.getLongitudinalPlanSource() == cereal::LongitudinalPlan::LongitudinalPlanSource::LEAD1) {
            lead_two_status = 2;
          }
          else {
            lead_two_status = 1;
          }
        }
        else {
          lead_two_status = 0;
        }

        float lex = path_end_left_vertex.x();
        float ley = path_end_left_vertex.y();
        float rex = path_end_right_vertex.x();
        float rey = path_end_right_vertex.y();

        float _path_width = rex - lex;
        float _path_x = (lex + rex) / 2;
        float _path_y = (ley + rey) / 2;

        // 🚨 1. 값이 꼬였을 때를 가장 먼저 확인 (NaN 에러 방지)
        if (isnan(_path_x) || isnan(_path_y) || isnan(_path_width)) {
            // 값이 없으면 아무것도 하지 않고 부드럽게 넘어감
        } else {
            // 🚨 2. 화면이 미친듯이 좁아져도 에러를 뿜지 않는 강철 방어 로직 (std::clamp 삭제)
            float min_x = 350.f;
            float max_x = s->fb_w - 350.f;
            if (max_x < min_x) max_x = min_x; // 화면 축소 시 최대/최소 모순 해결!

            float min_y = 200.f;
            float max_y = s->fb_h - 80.f;
            if (max_y < min_y) max_y = min_y;

            if (_path_x < min_x) _path_x = min_x;
            else if (_path_x > max_x) _path_x = max_x;

            if (_path_y < min_y) _path_y = min_y;
            else if (_path_y > max_y) _path_y = max_y;

            // 정상적으로 좌표 부드럽게 이동 (Alpha 적용)
            path_fx = path_fx * alpha + _path_x * (1. - alpha);
            path_fy = path_fy * alpha + _path_y * (1. - alpha);

            if (_path_width < 120.f) _path_width = 120.f;
            else if (_path_width > 800.f) _path_width = 800.f;
            path_fwidth = path_fwidth * alpha + _path_width * (1. - alpha);
        }
        
        path_x = (int)path_fx;
        path_y = (int)path_fy;
        path_width = (int)path_fwidth;


        t_follow = lp.getTFollow();
        tf_distance = lp.getDesiredDistance(); // t_follow* v_ego + 6;
        int tf_idx = get_path_length_idx(line, tf_distance);
        float tf_y = line.getY()[tf_idx];
        float tf_z = line.getZ()[tf_idx];
        _model->mapToScreen(tf_distance, tf_y - 1.0, tf_z + 1.22, &tf_vertex_left);
        _model->mapToScreen(tf_distance, tf_y + 1.0, tf_z + 1.22, &tf_vertex_right);

        return true;
	};
    bool isLeadSCC() {
        return radarTrackId < 1;
    }
    bool isRadarDetected() {
        return radarTrackId >= 0;
    }
    bool isLeadDetected() {
        return lead_status;
    }
public:
    int getPathX() { return path_x; }
    int getPathY() { return path_y; }

    void draw(const UIState* s) {
		if (!make_data(s)) return;
        nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
        int x = path_x;
        int y = path_y - 135;
        char str[128];
        int disp_y = y + 195;// 175;
        bool draw_dist = false;
        float disp_size = 50;
        if (softHoldActive || brakeHoldActive || (carrotCruise && longActive)) {
            sprintf(str, "%s", (brakeHoldActive) ? "AUTOHOLD" : (softHoldActive) ? "SOFTHOLD": "CARROT");
            ui_draw_text(s, x, disp_y, str, disp_size, COLOR_WHITE, BOLD);
        }
        else if (longActive) {
            if (xState == 3 || xState == 5) {      //XState.e2eStop, XState.e2eStopped
                if (v_ego < 1.0) {
                    sprintf(str, "%s", (trafficState >= 1000) ? tr("Signal Error").toStdString().c_str(): tr("Signal Ready").toStdString().c_str());
                    ui_draw_text(s, x, disp_y, str, disp_size, COLOR_WHITE, BOLD);
                }
                else {
                    ui_draw_text(s, x, disp_y, tr("Signal slowing").toStdString().c_str(), disp_size, COLOR_WHITE, BOLD);
                }
#if 0
                else if (getStopDist() > 0.5) {
                    float dist = getStopDist() * (s->scene.is_metric ? 1 : METER_TO_FOOT);
                    if (dist < 10.0) sprintf(str, "%.1fM", dist);
                    else sprintf(str, "%.0fM", dist);
                    ui_draw_text(s, x, disp_y, str, disp_size, COLOR_WHITE, BOLD);
                }
#endif
            }
            else if (xState == 4) {     //XState.e2ePrepare
				      ui_draw_text(s, x, disp_y, "E2E주행중", disp_size, COLOR_WHITE, BOLD);
			      }
            else if (xState == 0 || xState == 1 || xState == 2) {     //XState.lead
                draw_dist = true;
            }
        }
        else draw_dist = true;

        if (draw_dist) {
            int wStr = 0, w = 80;
            float dist = radarDist * (s->scene.is_metric ? 1 : METER_TO_FOOT);
            NVGcolor text_color = (xState==0) ? COLOR_WHITE : (xState==1) ? COLOR_GREY : COLOR_GREEN;
            if (dist > 0.0) {
                sprintf(str, "%.1f", dist);
                wStr = 32 * (strlen(str) + 0);
                
                // 하단 거리 박스는 코너 레이더 감지 여부와 상관없이 원래 색상 유지 (SCC=빨강, 그 외=주황)
                NVGcolor dist_bg_color = (radarTrackId == 0) ? COLOR_RED : COLOR_ORANGE;

                ui_fill_rect(s->vg, { (int)(x - w - wStr / 2), (int)(disp_y - 35), wStr, 42 }, dist_bg_color, 15);
                ui_draw_text(s, x - w, disp_y, str, 40, text_color, BOLD);
            }

            dist = visionDist * (s->scene.is_metric ? 1 : METER_TO_FOOT);
            if (dist > 0.0) {
                sprintf(str, "%.1f", dist);
                wStr = 32 * (strlen(str) + 0);
                ui_fill_rect(s->vg, { (int)(x + w - wStr / 2), (int)(disp_y - 35), wStr, 42 }, COLOR_BLUE, 15);
                ui_draw_text(s, x + w, disp_y, str, 40, text_color, BOLD);
            }
        }
        QPolygonF tf_vertext;
        // 👇 목표 차간거리 실선 및 숫자(t_follow) 화면 표시 비활성화
        if (false && tf_distance > 0) {
          tf_vertext.push_back(tf_vertex_left);
          tf_vertext.push_back(tf_vertex_right);
          ui_draw_line(s, tf_vertext, nullptr, nullptr, 3.0, COLOR_WHITE);
          sprintf(str, "%.1f(%.2f)", tf_distance, t_follow);
          ui_draw_text(s, tf_vertex_right.x(), tf_vertex_right.y(), str, 25, COLOR_WHITE, BOLD);
        }

        float px[7], py[7];
        NVGcolor rcolor = isLeadSCC() ? COLOR_RED : COLOR_ORANGE;
        NVGcolor  pcolor = !isRadarDetected() ? ((trafficState == 1) ? rcolor : COLOR_GREEN) : isRadarDetected() ? rcolor : COLOR_BLUE;
        bool show_path_end = true;
        if (false && show_path_end && !isLeadDetected()) {
            px[0] = path_x - path_width / 2;
            px[1] = path_x + path_width / 2;
            px[2] = path_x + path_width / 2;
            px[3] = path_x + 20;
            px[4] = path_x;
            px[5] = path_x - 20;
            px[6] = path_x - path_width / 2;
            py[0] = path_y;
            py[1] = path_y;
            py[2] = path_y - 7;
            py[3] = path_y - 17;
            py[4] = path_y - 0;
            py[5] = path_y - 17;
            py[6] = path_y - 7;
            ui_draw_line2(s, px, py, 7, &pcolor, nullptr, 3.0f);
        }
        if (isLeadDetected()) {
            NVGcolor radar_stroke = COLOR_BLUE;            
            if (lead_two_status > 0) {
              radar_stroke = COLOR_OCHRE;
              int path_width2 = lead_two_xr - lead_two_xl;
              ui_fill_rect(
                s->vg,
                { (int)(lead_two_xl - 10), (int)(lead_two_y - path_width2 * 0.8), (int)(path_width2 + 20), (int)(path_width2 * 0.8) },
                (lead_two_status == 2) ? COLOR_RED_ALPHA(50) : COLOR_BLACK_ALPHA(20),
                30, 10, &radar_stroke
              );
            }
            
            // 💡 [네모 박스 테두리 색상 완벽 분리]
            if (is_corner_radar) {
                radar_stroke = COLOR_GREY;       // 1. 코너 레이더 (끼어들기) -> 회색
            } else if (radarTrackId == 0) {
                radar_stroke = COLOR_RED;        // 2. SCC -> 빨간색
            } else if (radarTrackId > 0) {
                radar_stroke = COLOR_ORANGE;     // 3. 전방 레이더 트랙 -> 주황색
            } else {
                radar_stroke = COLOR_BLUE;       // 4. 비전 감지 -> 파란색
            }

            ui_fill_rect(s->vg, { (int)(path_x - path_width / 2 - 10), (int)(path_y - path_width * 0.8), (int)(path_width + 20), (int)(path_width * 0.8) }, COLOR_BLACK_ALPHA(20), 30, 10, &radar_stroke);
#if 0
            px[0] = path_x - path_width / 2 - 10;
            px[1] = px[0] + path_width + 20;
            px[2] = px[1];
            px[3] = px[0];
            py[0] = path_y + 20;// 5;
            py[1] = py[0];
            py[2] = py[1] - path_width * 0.8;
            py[3] = py[2];
            NVGcolor color2 = COLOR_BLACK_ALPHA(20);
            ui_draw_line2(s, px, py, 4, &color2, nullptr, 3.0f, isRadarDetected() ? rcolor : COLOR_BLUE);
#endif

#if 0
            auto lead_radar = sm["radarState"].getRadarState().getLeadOne();
            float h = path_width * 0.8 / 2.;
            float ax[4], ay[4], vx[4], vy[4];
            vx[0] = px[0];
            vx[1] = vx[0] + 20;
            vx[2] = vx[1];
            vx[3] = vx[0];
            vy[0] = py[0] - h;
            vy[1] = vy[0];
            float v = lead_radar.getVRel() / 5.0 * h;
            if (v < -h) v = -h;
            if (v > h) v = h;
            vy[2] = vy[1] - v;
            vy[3] = vy[2];
            NVGcolor vcolor = isLeadSCC() ? COLOR_RED : COLOR_ORANGE;
            ui_draw_line2(s, vx, vy, 4, &vcolor, nullptr, 0.0f);

            ax[0] = px[1];
            ax[1] = px[1] - 20;
            ax[2] = ax[1];
            ax[3] = ax[0];
            ay[0] = py[0] - h;
            ay[1] = ay[0];
            float a = lead_radar.getALeadK() / 2.0 * h;
            if (a < -h) a = -h;
            if (a > h) a = h;
            ay[2] = ay[1] - a;
            ay[3] = ay[2];
            NVGcolor acolor = isLeadSCC() ? COLOR_RED : COLOR_ORANGE;
            ui_draw_line2(s, ax, ay, 4, &acolor, nullptr, 0.0f);
#endif
        }

	}
};

class LaneLineDrawer : ModelDrawer {
private:
    float lane_line_probs[4];
    float road_edge_stds[2];
    QPolygonF lane_line_vertices[4];
    QPolygonF lane_line_vertices_for_double;
    QPolygonF road_edge_vertices[2];
    int  left_lane_line = 0;
    int  right_lane_line = 0;

protected:
    bool make_data(const UIState* s) {
        SubMaster& sm = *(s->sm);
        if (!sm.alive("modelV2")) return false;
        if (!sm.alive("carState")) return false;
        const cereal::ModelDataV2::Reader& model = sm["modelV2"].getModelV2();
        const auto model_lane_lines = model.getLaneLines();
        const auto model_lane_line_probs = model.getLaneLineProbs();
        int max_idx = get_path_length_idx(model_lane_lines[0], s->max_distance);
        left_lane_line = sm["carState"].getCarState().getLeftLaneLine();
        right_lane_line = sm["carState"].getCarState().getRightLaneLine();
        for (int i = 0; i < std::size(lane_line_vertices); i++) {
            lane_line_probs[i] = model_lane_line_probs[i];
            float line_width = 0.06; 
            if (i == 1 && left_lane_line >= 20) line_width = 0.06;
            update_line_data(s, model_lane_lines[i], line_width, 0.0, 0.0, &lane_line_vertices[i], max_idx);
            if (i == 1) {
              update_line_data(s, model_lane_lines[i], line_width, 0.0, 0.0, &lane_line_vertices_for_double, max_idx, true, -0.3);
            }
            //update_line_data(s, model_lane_lines[i], line_width * lane_line_probs[i], 0.0, 0.0, &lane_line_vertices[i], max_idx);
            //if (i == 1) {
            //  update_line_data(s, model_lane_lines[i], line_width * lane_line_probs[i], 0.0, 0.0, &lane_line_vertices_for_double, max_idx, true, -0.3);
            //}
        }

        // roadedges
        const auto model_road_edges = model.getRoadEdges();
        const auto model_road_edge_stds = model.getRoadEdgeStds();
        int max_idx_road_edge = get_path_length_idx(model_lane_lines[0], 100);
        for (int i = 0; i < std::size(road_edge_vertices); i++) {
            road_edge_stds[i] = model_road_edge_stds[i];
            update_line_data(s, model_road_edges[i], 0.08, 0.0, 0.0, &road_edge_vertices[i], max_idx_road_edge);
        }
        return true;
    }
    void drawRoadEdge(const UIState* s) {
        NVGcolor color;
        for (int i = 0; i < std::size(road_edge_vertices); ++i) {
            float temp_f = std::clamp<float>(road_edge_stds[i] / 2.0, 0.0, 1.0);
            color = nvgRGBAf(1.0 - temp_f, 0.0, temp_f, 1.0);
            ui_draw_line(s, road_edge_vertices[i], &color, nullptr);
        }
    }

public:
    void draw(const UIState* s, int show_lane_info) {
        if (show_lane_info < 1) return;
        if(!make_data(s)) return;
        NVGcolor color;
        for (int i = 0; i < std::size(lane_line_vertices); ++i) {
          int alpha = (lane_line_probs[i] > 0.3) ? 220 : 0;
          int stroke = 0.0;
          if (i == 1) {
            color = (left_lane_line >= 20) ? COLOR_YELLOW_ALPHA(alpha) : COLOR_WHITE_ALPHA(alpha);
            stroke = (left_lane_line >= 20) ? 1.0 : 0.0;
          }
          else if (i == 2) color = (right_lane_line >= 20) ? COLOR_YELLOW_ALPHA(alpha) : COLOR_WHITE_ALPHA(alpha);
          else color = COLOR_WHITE_ALPHA(alpha);
          ui_draw_line(s, lane_line_vertices[i], &color, nullptr, stroke);
          if ((i == 1) && (left_lane_line%10 == 4)) {
            ui_draw_line(s, lane_line_vertices_for_double, &color, nullptr, stroke);
          }
        }
        if(show_lane_info > 1) drawRoadEdge(s);
    }
};
extern bool _blinker_pulse;
class TurnInfoDrawer : ModelDrawer {
private:
    int icon_size = 256;
    int xSpdLimit = 0;
    int xSpdDist = 0;
    int xSignType = -1;
    int xTurnInfo = -1;
    int xDistToTurn = 0;
    int nRoadLimitSpeed = 20;
    int active_carrot = 0;

    int nGoPosDist = 0;
    int nGoPosTime = 0;
    nav_hud_hold::State hud_hold;
    QString hud_nav_session;
    int hud_nav_route_total_m = 0;
    route_progress::Snapshot route_state;
    bool route_atc_guidance_present = false;
    bool route_atc_maneuver = false;
    int route_atc_distance_m = 0;
    // carrot_serv ended the current turn ("turn left/right done"): no maneuver icon, distance or route marker.
    bool atc_turn_ended = false;
    // Meters along the bar's route; fractional only for the SafeGuiding preview.
    struct CongestionSegment { double start_m; double length_m; int code; };
    std::vector<CongestionSegment> route_traffic_segments;
    bool route_traffic_valid = false;
    route_progress::SafeFlow safe_flow;

    QString szSdiDescr = "";
    QString atc_type;
    bool atc_decel_active = false;
    float atc_guide_start_distance_m = 0.0f;
    float atc_icon_display_distance_m = 0.0f;
    QString szPosRoadName = "";
    QString szTBTMainText = "";

protected:
    QPointF navi_turn_point[2];
    float navi_turn_point_x[2] = { 0.0, };
    float navi_turn_point_y[2] = { 0.0, };
    bool navi_turn_point_flag = true;
    void drawTurnInfo(const UIState* s) {
        nvgTextAlign(s->vg, NVG_ALIGN_LEFT | NVG_ALIGN_BOTTOM);
        if (xDistToTurn < 1500 && xDistToTurn > 0) {
            SubMaster& sm = *(s->sm);

            // 👇 이 줄을 추가해 주세요! 👇
            const cereal::ModelDataV2::Reader& model = sm["modelV2"].getModelV2();

            const auto road_edges = model.getRoadEdges();
            // 도로 엣지 데이터가 정상적으로 존재하는지 먼저 확인
            if (road_edges.size() > 1 && road_edges[0].getX().size() > 0 && road_edges[1].getX().size() > 0) {
                int idx = get_path_length_idx(road_edges[0], xDistToTurn);
                int max_idx = road_edges[0].getX().size() - 1;
                if (idx > max_idx) idx = max_idx; // 인덱스 초과 방지

                int m_idx[2] = { 0, 1 };
                for (int i = 0; i < 2; i++) {
                    int m = m_idx[i];
                    _model->mapToScreen(road_edges[m].getX()[idx], road_edges[m].getY()[idx], road_edges[m].getZ()[idx], &navi_turn_point[i]);
                }
            } else {
                navi_turn_point_flag = true;
                return; // 데이터가 없을 때는 그리지 않고 스킵
            }

            float scale = 0.2;
            if (xDistToTurn < 200) scale = 1.0 - (0.8 * xDistToTurn / 200.);
            scale *= 0.5;
            int size_x = 348 * scale;
            int size_y = 540 * scale;
            int img_x = 0;
            int img_y = 0;
            float alpha = (navi_turn_point_flag) ? 1.0 : 0.1;

            for (int i = 0; i < 2; i++) {
                navi_turn_point_x[i] = navi_turn_point_x[i] * (1.0 - alpha) + navi_turn_point[i].x() * alpha;
                navi_turn_point_y[i] = navi_turn_point_y[i] * (1.0 - alpha) + navi_turn_point[i].y() * alpha;
            }
            navi_turn_point_flag = false;

            switch (xTurnInfo) {
            case 1: case 3: case 5:
                img_x = (int)navi_turn_point_x[0] - size_x / 2;
                img_y = (int)navi_turn_point_y[0] - size_y;
                ui_draw_image(s, { img_x, img_y, size_x, size_y }, "ic_navi_point", 1.0f);
                nvgTextAlign(s->vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BOTTOM);
                break;
            case 2: case 4:
                img_x = (int)navi_turn_point_x[1] - size_x / 2;
                img_y = (int)navi_turn_point_y[1] - size_y;
                ui_draw_image(s, { img_x, img_y, size_x, size_y }, "ic_navi_point", 1.0f);
                nvgTextAlign(s->vg, NVG_ALIGN_LEFT | NVG_ALIGN_BOTTOM);
                break;
            }
            char str[128] = "";
            sprintf(str, "%s", szTBTMainText.toStdString().c_str());
            float text_scale = (scale>0.5)?scale:0.5;
            ui_draw_text(s, img_x + size_x / 2, img_y + size_y + 100 * text_scale, str, 100 * text_scale, COLOR_WHITE, BOLD);
        }
        else navi_turn_point_flag = true;
    }
    QPointF left_dist_point;
    float left_dist_x = 0.0;
    float left_dist_y = 0.0;
    bool left_dist_flag = true;

    void drawSpeedLimit(const UIState* s) {
        // 전방 과속카메라 속도표지판을 화면에 표시하지 않습니다.
        // (UI를 깔끔하게 유지하기 위해 그리기 로직을 모두 삭제함)
    }

    // Optional route congestion from CarrotNM (display only).
    // Clear on every update, including disconnect, reroute and stale route/status.
    void updateRouteProgress(const SubMaster &sm) {
        route_state = {};
        route_atc_guidance_present = false;
        route_atc_maneuver = false;
        route_atc_distance_m = 0;
        route_traffic_valid = false;
        route_traffic_segments.clear();
        if (!sm.alive("carrotNavi") || !sm.valid("carrotNavi")) return;
        const auto nav = sm["carrotNavi"].getCarrotNavi();
        const auto status = nav.getNavigationStatus();
        const auto route = nav.getRoute();
        const bool safe_ahead = route.getSafeGuidanceAhead();
        route_state = route_progress::calculate(
            nav.getConnected(), status.getMeta().getPresent(),
            status.getGuidanceActive(), status.getOffRoute(),
            status.getRoutePresent() || safe_ahead, route.getMeta().getPresent(),
            route.getTotalDistanceM(), route.getRemainingDistanceM());
        // Route-marker guidance comes directly from the *same CarrotNavi*
        // session as this progress bar. Do not source it from carrotMan's
        // atcType/xTurnInfo, which are gated by the ATC control-mode setting.
        const auto guidance = nav.getGuidanceCurrent();
        route_atc_guidance_present = !safe_ahead && route_state.visible &&
                                     guidance.getMeta().getPresent();
        if (route_atc_guidance_present) {
            route_atc_maneuver = route_progress::atc_route_maneuver(guidance.getTurnType());
            route_atc_distance_m = guidance.getDistanceM();
        }

        // Never draw guessed congestion from distance or speed. Both route and
        // navigation status must be current; gaps remain neutral gray.
        if (!route_state.visible || !route.getTrafficPresent()) return;
        const auto sections = route.getTrafficSections();
        if (sections.size() == 0 || sections.size() > 128) return;
        int previous_end = 0;
        for (const auto section : sections) {
            const int start_m = section.getStartDistanceM();
            const int length_m = section.getLengthM();
            const int code = section.getCongestionCode();
            if (start_m < previous_end || length_m <= 0 || start_m > route_state.total_m ||
                length_m > route_state.total_m - start_m || code < 0 || code > 3) {
                route_traffic_segments.clear();
                return;
            }
            route_traffic_segments.push_back({static_cast<double>(start_m), static_cast<double>(length_m), code});
            previous_end = start_m + length_m;
        }
        route_traffic_valid = true;
    }

    // Solid white vertical line: the ATC route marker, also used for the fixed
    // SafeGuiding distance lines. Its upper end aligns with the inverted
    // position triangle (y - 25) and it crosses the full traffic bar.
    static void drawRouteMarkerLine(const UIState* s, int x, int y, int width, int height, float fraction) {
        const int line_x = x + static_cast<int>(std::lround(width * fraction));
        nvgBeginPath(s->vg);
        nvgMoveTo(s->vg, line_x, y - 25);
        nvgLineTo(s->vg, line_x, y + height + 2);
        nvgStrokeColor(s->vg, COLOR_WHITE);
        nvgStrokeWidth(s->vg, 3);
        nvgStroke(s->vg);
    }

    // Existing HUD bar dimensions and white position marker are unchanged.
    void drawRouteProgress(const UIState* s, int x, int y, int width, bool safe_preview_marks = false) {
        nvgSave(s->vg);
        constexpr int height = 20;
        ui_fill_rect(s->vg, {x, y, width, height}, COLOR_GREY_ALPHA(130), 8);
        if (route_state.visible) {
            const int traveled_width = static_cast<int>(std::lround(width * route_state.fraction));
            if (route_traffic_valid) {
                for (const auto &segment : route_traffic_segments) {
                    if (segment.code == 0) continue;
                    const NVGcolor color = segment.code == 1 ? nvgRGBA(0, 169, 104, 245) :
                                           segment.code == 2 ? nvgRGBA(247, 184, 58, 245) :
                                                               nvgRGBA(235, 80, 75, 245);
                    const int sx = x + static_cast<int>(std::lround(
                        double(width) * segment.start_m / route_state.total_m));
                    const int ex = x + static_cast<int>(std::lround(
                        double(width) * (segment.start_m + segment.length_m) / route_state.total_m));
                    if (ex > sx) ui_fill_rect(s->vg, {sx, y, ex - sx, height}, color);
                }
            } else if (traveled_width > 0) {
                // Original cyan progress when no actual traffic data was received.
                ui_fill_rect(s->vg, {x, y, traveled_width, height}, nvgRGBA(55, 174, 193, 235), 8);
            }
            if (traveled_width > 0) {
                // Gray out only the already-traveled route, irrespective of
                // congestion color. Clip the original rounded bar shape so
                // the moving boundary is straight and the left end stays rounded.
                nvgSave(s->vg);
                nvgScissor(s->vg, x, y, traveled_width, height);
                ui_fill_rect(s->vg, {x, y, width, height}, nvgRGBA(65, 70, 75, 255), 8);
                nvgRestore(s->vg);
            }
            // Display-only ATC route marker: a solid white vertical line,
            // without a pennant or label. Its upper end aligns with the
            // existing inverted position triangle (y - 25), and it crosses
            // the full traffic bar. Never modify ATC steering or braking.
            const bool has_atc_maneuver = route_atc_maneuver &&
                !atc_type.endsWith(" canceled", Qt::CaseInsensitive) && !atc_turn_ended;
            const auto atc = route_progress::atc_marker(
                route_state, route_atc_guidance_present, has_atc_maneuver,
                route_atc_distance_m);
            if (atc.visible) drawRouteMarkerLine(s, x, y, width, height, atc.fraction);
            // SafeGuiding: the bar is a fixed 1 km from the car, so the Auto
            // Mode trigger distances (100 m, 200 m) are fixed lines on it.
            if (safe_preview_marks) {
                for (const int mark_m : route_progress::SAFE_PREVIEW_MARKS_M) {
                    drawRouteMarkerLine(s, x, y, width, height, float(mark_m) / route_state.total_m);
                }
            }

            // The original white inverted triangle remains on top and legible.
            const int marker_x = x + traveled_width;
            nvgBeginPath(s->vg);
            nvgMoveTo(s->vg, marker_x, y - 9);
            nvgLineTo(s->vg, marker_x - 11, y - 25);
            nvgLineTo(s->vg, marker_x + 11, y - 25);
            nvgClosePath(s->vg);
            nvgFillColor(s->vg, COLOR_WHITE);
            nvgFill(s->vg);
        }
        nvgRestore(s->vg);
    }

    // Stock-navigation (vNAVI) ATC: the car's selected route gives only the
    // next city turn or highway exit/fork and its distance. Draw the existing
    // turn or lane change arrow and the distance; no ETA, remaining distance or
    // route bar was received, so none is drawn.
    // The stock-navigation turn box stays at vehicle_navi_hud::BOX_Y (below the SafeGuiding route
    // bar) whether or not the bar is drawn. The arrow is centered in its icon slot for either
    // direction (as the CarrotNavi HUD corrects its icons); the distance text keeps its place.
    int drawVehicleNaviTurn(const UIState* s) {
        if (s->fb_w < 1200) return -1;
        SubMaster& sm = *(s->sm);
        if (!sm.alive("carrotMan")) return -1;
        const auto carrot_man = sm["carrotMan"].getCarrotMan();
        const int turn = carrot_man.getXTurnInfo();
        if (!carrot_man.getVehicleNaviAtcActive() || !vehicle_navi_hud::drawn_turn(turn)) return -1;
        const int dist = std::max(0, carrot_man.getXDistToTurn());
        // "atc left/right" (lane change toward the turn lane) and a fork show the lane change arrow, "turn ..." the turn arrow.
        // (a local name distinct from the TurnInfoDrawer::atc_type member: the device build uses -Werror -Wshadow)
        const std::string vnavi_atc_type = carrot_man.getAtcType();
        // A turn the car has already made ends its guidance on screen as well (vehicle_navi_hud::atc_turn_done).
        if (vehicle_navi_hud::atc_turn_done(turn, vnavi_atc_type)) return -1;
        const bool canceled = vehicle_navi_hud::atc_canceled(vnavi_atc_type);
        const auto icon = vehicle_navi_hud::icon_for(turn, vnavi_atc_type);

        // Blink for an active ATC intent, independently of speed control or actual lamps.
        const bool vnavi_show_icon = !vehicle_navi_hud::atc_intent_active(turn, vnavi_atc_type) || _blinker_pulse;

        constexpr int x = vehicle_navi_hud::BOX_X, y = vehicle_navi_hud::BOX_Y;
        constexpr int w = vehicle_navi_hud::BOX_W, h = vehicle_navi_hud::BOX_H, sz = vehicle_navi_hud::ICON_SIZE;
        NVGcolor stroke_color = COLOR_WHITE;
        ui_fill_rect(s->vg, {x, y, w, h}, COLOR_BLACK_ALPHA(120), 30, 2, &stroke_color);
        if (vnavi_show_icon) {
            ui_draw_image(s, {vehicle_navi_hud::icon_x(icon), y + (h - sz) / 2, sz, sz},
                          vehicle_navi_hud::icon_name(icon), canceled ? 0.35f : 1.0f);
        }
        char str[64];
        if (s->scene.is_metric) {
            if (dist < 1000) snprintf(str, sizeof(str), "%d m", dist);
            else snprintf(str, sizeof(str), "%.1f km", dist / 1000.f);
        } else {
            if (dist < 1609) snprintf(str, sizeof(str), "%d ft", (int)(dist * 3.28084));
            else snprintf(str, sizeof(str), "%.1f mi", dist / 1609.344f);
        }
        nvgTextAlign(s->vg, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
        ui_draw_text(s, vehicle_navi_hud::TEXT_X, y + h / 2, str, 50, COLOR_WHITE, BOLD);
        nvgTextAlign(s->vg, NVG_ALIGN_LEFT | NVG_ALIGN_BOTTOM);
        return 0;
    }

    int  drawTurnInfoHud(const UIState* s) {
      if (s->fb_w < 1200) return -1;
#ifdef __UI_TEST
        active_carrot = 2;
        nGoPosDist = 500000;
        nGoPosTime = 4 * 60 * 60;
        szSdiDescr = "어린이 보호구역(스쿨존 시작 구간)";
        xTurnInfo = 1;
        xDistToTurn = 1000;
        szPosRoadName = "구문천 1길 17";
#endif

        //if (active_carrot <= 1) return;
        //printf("nGoPosDist=%d, nGoPosTime=%d\n", nGoPosDist, nGoPosTime);

        //if (xDistToTurn <= 0 || nGoPosDist <= 0) return;
        char str[128] = "";

        int tbt_x = 20;
        // Keep the full-height HUD unchanged. Raise only the compact navigation
        // HUD and tighten the unused space above its content.
        const bool compact_hud = s->scene._current_carrot_display != 3;
        const int tbt_y = compact_hud ? 64 : 80;
        const int compact_content_lift = compact_hud ? 22 : 0;
        // Keep equal horizontal margins around the progress bar in compact HUD.
        constexpr int compact_hud_width = 640;
        constexpr int compact_bar_side_margin = 37;
        NVGcolor stroke_color = COLOR_WHITE;
        // Height is shortened only for the compact HUD mode (not full-height mode).
        // Check first, before drawing the background: a missing route should
        // not leave an empty HUD rectangle on screen.
        if (nGoPosDist <= 0 || nGoPosTime <= 0) return -1;
        if (s->scene._current_carrot_display == 3) {
          ui_fill_rect(s->vg, { tbt_x, 5, 790, s->fb_h - 15 }, COLOR_BLACK_ALPHA(120), 30, 2, &stroke_color);
          traffic_event_anchor = {tbt_x, 5, 790, s->fb_h - 15};
        }
        if (s->scene._current_carrot_display == 3);
        else {
          ui_fill_rect(s->vg, { tbt_x, tbt_y - 40, compact_hud_width, 253 }, COLOR_BLACK_ALPHA(120), 30, 2, &stroke_color);
          traffic_event_anchor = {tbt_x, tbt_y - 40, compact_hud_width, 253};
        }
        // Upper guidance title intentionally hidden for a cleaner, more compact
        // navigation HUD. Keep turn direction, distance, ETA and route progress only.

        if(xTurnInfo > 0) {
            nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
            int bx = tbt_x + 100;
            int by = tbt_y + 67 - compact_content_lift;

            // Show the next maneuver steadily until it reaches the original blink window.
            const bool icon_blink_active = atc_display_icon_blink_active(
                xTurnInfo, xDistToTurn, atc_icon_display_distance_m, atc_guide_start_distance_m,
                atc_decel_active, atc_type.endsWith(" canceled", Qt::CaseInsensitive));
            const bool show_maneuver_icon =
                atc_maneuver_icon_visible(xDistToTurn, icon_blink_active, _blinker_pulse);
            {
              int off_x = 0;
              int off_y = 0;
              int sz = icon_size; // 256 유지


              switch (xTurnInfo) {
              case 1: // 좌회전 (turn_l.png) - 우측 치우침 보정 (-60)
                  off_x = -60; off_y = 0; sz = 256;
                  if (show_maneuver_icon) {
                      ui_draw_image(s, { bx - sz / 2 + off_x, by - sz / 2 + off_y, sz, sz }, "ic_turn_l", 1.0f);
                  }
                  break;
              case 2: // 우회전 (turn_r.png) - 좌측 치우침 보정 (+60)
                  off_x = 60; off_y = 0; sz = 256;
                  if (show_maneuver_icon) {
                      ui_draw_image(s, { bx - sz / 2 + off_x, by - sz / 2 + off_y, sz, sz }, "ic_turn_r", 1.0f);
                  }
                  break;
              case 3: // 좌측 분기 / 차선 변경 (lane_change_l.png)
                  off_x = -60; off_y = 0; sz = 256;
                  if (show_maneuver_icon) {
                      ui_draw_image(s, { bx - sz / 2 + off_x, by - sz / 2 + off_y, sz, sz }, "ic_lane_change_l", 1.0f);
                  }
                  break;
              case 4: // 우측 분기 / 차선 변경 (lane_change_r.png)
                  off_x = 60; off_y = 0; sz = 256;
                  if (show_maneuver_icon) {
                      ui_draw_image(s, { bx - sz / 2 + off_x, by - sz / 2 + off_y, sz, sz }, "ic_lane_change_r", 1.0f);
                  }
                  break;
              case 7: // 유턴 (turn_u.png) - 보정 제외
                  if (show_maneuver_icon) {
                      ui_draw_image(s, { bx - icon_size / 2, by - icon_size / 2, icon_size, icon_size }, "ic_turn_u", 1.0f);
                  }
                  break;
              case 6:
                  if (show_maneuver_icon) {
                      ui_draw_text(s, bx, by + 20, "TG", 60, COLOR_WHITE, BOLD);
                  }
                  break;
              case 8: { // 목적지: original navi_point.png is 348x540 (tall).
                  // Fit within the compact HUD's maneuver area without
                  // distorting the aspect ratio or overlapping the distance.
                  constexpr int pin_height = 145;
                  constexpr int pin_width = 93; // 348 / 540 * 145, rounded
                  constexpr int pin_y_offset = -105;
                  if (show_maneuver_icon) {
                      ui_draw_image(s, { bx - pin_width / 2, by + pin_y_offset,
                                         pin_width, pin_height }, "ic_navi_point", 1.0f);
                  }
                  break;
              }
              default:
                  // Unknown maneuver types must not add diagnostic text to the HUD.
                  // Keep TG (case 6); the destination (case 8) uses an icon.
                  break;
              }
            }

            if (s->scene.is_metric) {
              if (xDistToTurn < 1000) sprintf(str, "%d m", xDistToTurn);
              else  sprintf(str, "%.1f km", xDistToTurn / 1000.f);
            }
            else {
              if (xDistToTurn < 1609) sprintf(str, "%d ft", (int)(xDistToTurn * 3.28084));
              else sprintf(str, "%.1f mi", xDistToTurn / 1609.344f);
            }
            // Distance text stays fully legible regardless of icon visibility.
            ui_draw_text(s, bx, by + 95, str, 40, COLOR_WHITE, BOLD);
        }
        nvgTextAlign(s->vg, NVG_ALIGN_LEFT | NVG_ALIGN_BOTTOM);
        // Do not render any description below the remaining-distance text.
        // SDI/camera data remain available to navigation control and other UI areas.

        if (nGoPosDist > 0 && nGoPosTime > 0) {
            bool is_kor = s->language == "main_ko";
            // Align both information rows at the same left edge.
            constexpr int info_x_offset = 190;
            const int info_x = tbt_x + info_x_offset;
            // Arrival clock time: local device time plus remaining route seconds.
            const time_t arrival_time = time(nullptr) + static_cast<time_t>(nGoPosTime);
            struct tm arrival_local = {};
            if (localtime_r(&arrival_time, &arrival_local) != nullptr) {
                const int hour12 = (arrival_local.tm_hour % 12 == 0) ? 12 : arrival_local.tm_hour % 12;
                // Lowercase am/pm, without a leading zero on the 12-hour clock.
                snprintf(str, sizeof(str), "%s  %d:%02d %s",
                         is_kor ? "도착시간" : "Arrival",
                         hour12, arrival_local.tm_min,
                         arrival_local.tm_hour < 12 ? "am" : "pm");
                ui_draw_text(s, info_x, tbt_y + 70 - compact_content_lift, str, 50, COLOR_WHITE, BOLD);
            }
            sprintf(str, "%s  %.1f%s", is_kor ? "남은거리" : "Remaining",
                    nGoPosDist / 1000. * ((s->scene.is_metric)?1:KM_TO_MILE),
                    (s->scene.is_metric) ? "km" : "mile");
            ui_draw_text(s, info_x, tbt_y + 145 - compact_content_lift, str, 50, COLOR_WHITE, BOLD);
        }
        drawRouteProgress(s, tbt_x + compact_bar_side_margin, tbt_y + 205 - compact_content_lift,
                          compact_hud_width - 2 * compact_bar_side_margin);
        return 0;
    }
public:
    // The HUD at the left that the traffic event box sits right of: the stock-navigation box place
    // unless the CarrotNavi TBT panel was drawn this frame.
    traffic_event_hud::Rect traffic_event_anchor = traffic_event_hud::STOCK_BOX;

    int draw(const UIState* s) {
        traffic_event_anchor = traffic_event_hud::STOCK_BOX;
        const int nav_result = drawNavigation(s);
        if (s->fb_w >= 1200 && s->sm->alive("carState") && s->sm->valid("carState")) {
            const auto city_state = (*s->sm)["carState"].getCarState();
            const int city_side = city_state.getVehicleNaviCityForkInfo();
            const float city_m = city_state.getVehicleNaviCityForkDistance();
            if ((city_side == 3 || city_side == 4) && city_m > 0 && city_m <= 1000 &&
                city_state.getVehicleNaviRouteActive() && city_state.getNavDataValid() &&
                city_state.getNavFrwinfo() != 3 && traffic_event_anchor.x == traffic_event_hud::STOCK_BOX.x &&
                traffic_event_anchor.y == traffic_event_hud::STOCK_BOX.y) {
                static Params city_params;
                static double city_next_read = 0.;
                static bool city_enabled = false;
                const double city_now = double(nanos_monotonic()) / 1e9;
                if (city_now >= city_next_read) {
                    city_enabled = city_params.getInt("VehicleNaviCityForkHud") == 1;
                    city_next_read = city_now + 0.5;
                }
                if (city_enabled) {
                    constexpr int city_x = vehicle_navi_hud::BOX_X;
                    constexpr int city_y = vehicle_navi_hud::BOX_Y + vehicle_navi_hud::BOX_H + 8;
                    char city_label[80];
                    snprintf(city_label, sizeof(city_label), "%s %.0f %s", city_side == 3 ? "좌분기 후보" : "우분기 후보",
                             s->scene.is_metric ? city_m : city_m * 3.28084f, s->scene.is_metric ? "m" : "ft");
                    ui_fill_rect(s->vg, {city_x, city_y, vehicle_navi_hud::BOX_W, 50}, COLOR_BLACK_ALPHA(160), 12);
                    nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_MIDDLE);
                    ui_draw_text(s, city_x + vehicle_navi_hud::BOX_W / 2, city_y + 25, city_label, 28, COLOR_WHITE, BOLD);
                    nvgTextAlign(s->vg, NVG_ALIGN_LEFT | NVG_ALIGN_BOTTOM);
                }
            }
        }
        return nav_result;
    }

private:
    int drawNavigation(const UIState* s) {
        nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
        SubMaster& sm = *(s->sm);
        const double now_s = double(nanos_monotonic()) / 1e9;

        // Safety driving has no destination/ETA. Bypass the destination HUD
        // hold, and only draw a fresh, validated forward-road traffic bar.
        if (sm.alive("carrotNavi") && sm.valid("carrotNavi")) {
            const auto nav = sm["carrotNavi"].getCarrotNavi();
            const auto route = nav.getRoute();
            if (route.getSafeGuidanceAhead()) {
                hud_hold.update(now_s, false, true, false);
                nGoPosDist = nGoPosTime = 0;
                xTurnInfo = -1;
                xDistToTurn = 0;
                atc_decel_active = false;
                atc_turn_ended = false;
                const auto status = nav.getNavigationStatus();
                const auto vehicle = nav.getVehicle();
                const auto fresh = [now_s](const auto &meta) {
                    const double age = now_s - double(meta.getReceivedMonoTimeNanos()) / 1e9;
                    return meta.getPresent() && meta.getReceivedMonoTimeNanos() > 0 && age >= 0.0 && age <= 3.0;
                };
                if (!fresh(route.getMeta()) || !fresh(status.getMeta()) ||
                    !fresh(vehicle.getMeta()) || vehicle.getVirtualGps()) return drawVehicleNaviTurn(s);
                updateRouteProgress(sm);
                if (s->fb_w < 1200 || !route_traffic_valid || route_state.remaining_m <= 0) return drawVehicleNaviTurn(s);
                // Display the next 1000 m on a fixed scale; never rescale the
                // complete route into the preview or alter the control-side
                // traffic data. Between records the bar flows with vEgo.
                const double v_ego = sm.alive("carState") ? sm["carState"].getCarState().getVEgo() : 0.0;
                const double origin_m = route_progress::safe_flow_update(
                    safe_flow, route_state, double(route.getMeta().getReceivedMonoTimeNanos()) / 1e9, now_s, v_ego);
                const auto preview = route_progress::safe_preview(route_state, origin_m);
                if (!preview.visible) return drawVehicleNaviTurn(s);
                for (auto &segment : route_traffic_segments) {
                    const auto clipped = route_progress::clip_safe_segment(origin_m, segment.start_m, segment.length_m);
                    segment.start_m = clipped.start_m;
                    segment.length_m = clipped.length_m;
                }
                route_state = preview;
                constexpr int x = vehicle_navi_hud::SAFE_BAR_X, y = vehicle_navi_hud::SAFE_BAR_Y, width = 640, margin = 37;
                constexpr int bar_x = x + margin, bar_y = y + 43, bar_width = width - 2 * margin;
                NVGcolor stroke_color = COLOR_WHITE;
                ui_fill_rect(s->vg, {x, y, width, vehicle_navi_hud::SAFE_BAR_H}, COLOR_BLACK_ALPHA(120), 30, 2, &stroke_color);
                drawRouteProgress(s, bar_x, bar_y, bar_width, true);
                // Small scale label just above the right end of the bar.
                nvgSave(s->vg);
                nvgTextAlign(s->vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BASELINE);
                ui_draw_text(s, bar_x + bar_width, bar_y - 11, s->scene.is_metric ? "1km" : "0.6mi",
                             22, COLOR_WHITE, BOLD, 2.0f);
                nvgRestore(s->vg);
                // A stock-navigation turn, if any, sits below the unchanged SafeGuiding bar, at the
                // same position it keeps when the bar is not drawn.
                drawVehicleNaviTurn(s);
                return 0;
            }
        }

        // Determine explicit route termination separately from transient IPC
        // loss. A session or route switch must not retain the old HUD values.
        const bool nav_live = sm.alive("carrotNavi") && sm.valid("carrotNavi");
        bool explicit_end = false;
        bool route_changed = false;
        bool nav_route_current = false;
        if (nav_live) {
            const auto nav = sm["carrotNavi"].getCarrotNavi();
            const auto status = nav.getNavigationStatus();
            const auto route = nav.getRoute();
            if (!nav.getConnected()) {
                explicit_end = true;
            } else {
                const QString session = QString::fromUtf8(nav.getSessionId().cStr());
                if (!session.isEmpty()) {
                    route_changed = !hud_nav_session.isEmpty() && session != hud_nav_session;
                    hud_nav_session = session;
                }
                const bool status_present = status.getMeta().getPresent();
                if (status_present && (!status.getGuidanceActive() ||
                                       status.getOffRoute() || !status.getRoutePresent())) {
                    explicit_end = true;
                }
                if (status_present && status.getGuidanceActive() && !status.getOffRoute() &&
                    status.getRoutePresent() && route.getMeta().getPresent()) {
                    const int total_m = route.getTotalDistanceM();
                    const int remain_m = route.getRemainingDistanceM();
                    if (total_m <= 0 || remain_m <= 0 ||
                        (remain_m > total_m &&
                         remain_m - total_m > route_progress::MAX_REMAINING_OVERSHOOT_M)) {
                        explicit_end = true;
                    } else {
                        if (hud_nav_route_total_m > 0 && hud_nav_route_total_m != total_m) {
                            route_changed = true;
                        }
                        hud_nav_route_total_m = total_m;
                        nav_route_current = true;
                    }
                }
            }
        }

        // Valid carrotMan navigation counters are accepted only while the
        // active CarrotNavi route is live. An unrelated stock-nav source may
        // still display through carrotMan if no CarrotNavi session was seen.
        const bool man_live = sm.alive("carrotMan");
        int live_distance_m = 0;
        int live_time_s = 0;
        if (man_live) {
            const auto carrot_man = sm["carrotMan"].getCarrotMan();
            live_distance_m = carrot_man.getNGoPosDist();
            live_time_s = carrot_man.getNGoPosTime();
        }
        const bool can_refresh = hud_nav_session.isEmpty() ? man_live :
                                 (man_live && nav_live && nav_route_current);
        const bool usable_sample = can_refresh && live_distance_m > 0 && live_time_s > 0;
        const auto decision = hud_hold.update(now_s, usable_sample, explicit_end, route_changed);

        if (decision == nav_hud_hold::Decision::hidden) {
            nGoPosDist = nGoPosTime = 0;
            xTurnInfo = -1;
            xDistToTurn = 0;
            atc_icon_display_distance_m = 0.0f;
            atc_type = "";
            atc_decel_active = false;
            atc_turn_ended = false;
            route_state = {};
            route_traffic_valid = false;
            route_traffic_segments.clear();
            route_atc_guidance_present = false;
            route_atc_maneuver = false;
            route_atc_distance_m = 0;
            if (explicit_end) {
                hud_nav_route_total_m = 0;
            }
            return drawVehicleNaviTurn(s);
        }

        if (decision == nav_hud_hold::Decision::fresh) {
            updateRouteProgress(sm);
            const auto carrot_man = sm["carrotMan"].getCarrotMan();
            active_carrot = carrot_man.getActiveCarrot();
            if (active_carrot > 1) {
                xSpdLimit = carrot_man.getXSpdLimit();
                xSpdDist = carrot_man.getXSpdDist();
                xSignType = carrot_man.getXSpdType();
            } else {
                xSpdLimit = xSpdDist = xSignType = 0;
            }
            xTurnInfo = carrot_man.getXTurnInfo();
            xDistToTurn = carrot_man.getXDistToTurn();
            atc_guide_start_distance_m = carrot_man.getAtcGuideStartDistanceM();
            nRoadLimitSpeed = carrot_man.getNRoadLimitSpeed();
            atc_type = QString::fromStdString(carrot_man.getAtcType()).trimmed();
            if (atc_type.compare("none", Qt::CaseInsensitive) == 0 ||
                atc_type.compare("null", Qt::CaseInsensitive) == 0 || atc_type == "0") {
                atc_type = "";
            }
            // A turn the car has already made (carrot_serv "turn left/right done", AtcTurnBlinkerOff 1): its
            // maneuver icon, distance and route marker end here, until navigation moves on to the next item.
            atc_turn_ended = vehicle_navi_hud::atc_turn_done(xTurnInfo, atc_type.toStdString());
            if (atc_turn_ended) {
                xTurnInfo = -1;
                xDistToTurn = 0;
            }
            const QString desired_src = QString::fromStdString(carrot_man.getDesiredSource()).trimmed();
            const bool car_state_live = sm.alive("carState") && sm.valid("carState");
            atc_icon_display_distance_m = car_state_live ?
                atc_icon_display_distance(sm["carState"].getCarState().getVEgo()) : 0.0f;
            atc_decel_active = car_state_live &&
                desired_src.compare("atc", Qt::CaseInsensitive) == 0 &&
                carrot_man.getDesiredSpeed() < sm["carState"].getCarState().getVCruiseCluster();

            nGoPosDist = live_distance_m;
            nGoPosTime = live_time_s;
            szSdiDescr = QString::fromStdString(carrot_man.getSzSdiDescr());
            szPosRoadName = QString::fromStdString(carrot_man.getSzPosRoadName());
            szTBTMainText = QString::fromStdString(carrot_man.getSzTBTMainText());
        } else {
            // Hold only the *picture* for <=2 seconds. Do not repeat a stale
            // ATC deceleration indication while the navigation source is lost.
            atc_decel_active = false;
        }

        // modelV2 is needed for AR/model rendering, not this navigation HUD.
        // Its one-frame timeout must not suppress arrival time or route bar.
        drawSpeedLimit(s);
        return drawTurnInfoHud(s);
    }
};

// Forward traffic events (돌발정보) from CarrotNavi: the nearest verified accident, construction,
// event, closure or disaster on the guidance / SafeGuiding path, right of the stock-navigation ATC
// box (or of the TBT panel during destination guidance). Independent of ATC: shown whether the ATC
// HUD is drawn, hidden or ATC is turned off. Display only; reads nothing back into control.
class TrafficEventDrawer {
public:
    void draw(const UIState* s, const traffic_event_hud::Rect &anchor) {
        SubMaster& sm = *(s->sm);
        const double now_s = double(nanos_monotonic()) / 1e9;
        traffic_event_hud::Input in;
        const char *path = "";
        if (sm.alive("carrotNavi") && sm.valid("carrotNavi")) {
            const auto nav = sm["carrotNavi"].getCarrotNavi();
            const auto events = nav.getTrafficEvents();
            const auto meta = events.getMeta();
            const double received_s = double(meta.getReceivedMonoTimeNanos()) / 1e9;
            const double age = now_s - received_s;
            in.live = nav.getConnected();
            in.fresh = meta.getPresent() && meta.getReceivedMonoTimeNanos() > 0 &&
                       age >= 0.0 && age <= traffic_event_hud::FRESH_S;
            in.valid = events.getValid();
            in.transient = events.getTransient();
            in.received_s = received_s;
            const auto list = events.getEvents();
            if (list.size() > 0) {
                in.has_event = true;
                in.id = list[0].getEventId();
                in.category = list[0].getCategory();
                in.distance_m = list[0].getDistanceM();
            }
            path = events.getPath().cStr();
        }
        const bool car_state_live = sm.alive("carState") && sm.valid("carState");
        const double v_ego = car_state_live ? sm["carState"].getCarState().getVEgo() : 0.0;
        const auto shown = tracker.update(now_s, in, v_ego);
        // HUD state changes only (shown / switched / hidden), so the log stays small.
        switch (tracker.change()) {
            case traffic_event_hud::Change::shown:
            case traffic_event_hud::Change::switched:
                LOGW("traffic_event_hud %s id=%lld category=%d distance_m=%d path=%s",
                     tracker.change() == traffic_event_hud::Change::shown ? "shown" : "switched",
                     (long long)shown.id, shown.category, int(shown.distance_m), path);
                break;
            case traffic_event_hud::Change::hidden:
                LOGW("traffic_event_hud hidden reason=%s path=%s", tracker.reason(), path);
                break;
            default:
                break;
        }
        if (!shown.visible) return;
        traffic_event_hud::draw(s->vg, BOLD, traffic_event_hud::box(anchor, s->fb_w), shown,
                                s->language == "main_ko", s->scene.is_metric);
    }

private:
    traffic_event_hud::Tracker tracker;
};
bool _blinker_pulse = false;

class DesireDrawer : ModelDrawer {
protected:
    int icon_size = 400; 
    int blinker_timer = 0;
    int lc_blinker_timer = 0; 
public:
    void draw(const UIState* s, int x, int y) {
        blinker_timer = (blinker_timer + 1) % 14;
        lc_blinker_timer = (lc_blinker_timer + 1) % 14;
        bool lc_blink_state = (lc_blinker_timer < 6);
        _blinker_pulse = (blinker_timer < 6);

        nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
        SubMaster& sm = *(s->sm);
        
        if (!sm.alive("modelV2") || !sm.alive("carrotMan") || !sm.alive("carState")) return;
        
        auto meta = sm["modelV2"].getModelV2().getMeta();
        auto laneChangeDirection = meta.getLaneChangeDirection();
        auto laneChangeState = meta.getLaneChangeState();
        // AutoOvertake mode 2 waiting for the driver's torque (autoOvertakeState 4/5): the FSM and the turn signal stay
        // off until the approval, but the steer prompt is drawn as for a pending lane change in that direction.
        const int overtake_steer = auto_overtake_hud::waiting_steer_direction(meta.getAutoOvertakeState(),
                                                                              static_cast<int>(laneChangeState));
        if (overtake_steer != 0) {
            laneChangeState = cereal::LaneChangeState::PRE_LANE_CHANGE;
            laneChangeDirection = overtake_steer == 1 ? cereal::LaneChangeDirection::LEFT : cereal::LaneChangeDirection::RIGHT;
        }

        const auto car_state = sm["carState"].getCarState();
        bool left_blindspot = car_state.getLeftBlindspot();
        bool right_blindspot = car_state.getRightBlindspot();
        
        // laneChangeWaitReason follows the start gate: 1 = BSD or its hold blocks the start (torque cannot override),
        // 2 = the blind-spot sensors of that side cannot report a clear lane, 3 = ATC turn signal not confirmed yet,
        // 4 = another start condition refuses torque (LaneChangeDelay, no target lane, side object, overtake not ready).
        const int wait_reason = meta.getLaneChangeWaitReason();
        bool left_unsafe = left_blindspot || (laneChangeDirection == cereal::LaneChangeDirection::LEFT && wait_reason == 1);
        bool right_unsafe = right_blindspot || (laneChangeDirection == cereal::LaneChangeDirection::RIGHT && wait_reason == 1);

        int cx = s->fb_w / 2;
        int cy = s->fb_h / 2;

        int offset_ready = 400; 
        int offset_moving = 500;

        bool is_pre_lc = (laneChangeState == cereal::LaneChangeState::PRE_LANE_CHANGE); 
        bool is_in_lc = (laneChangeState == cereal::LaneChangeState::LANE_CHANGE_STARTING); 

        // ▼▼▼ [핵심 아이디어 추가!] 실제 차량의 깜빡이가 켜져 있는지 확인 ▼▼▼
        bool actual_left_blinker = car_state.getLeftBlinker();
        bool actual_right_blinker = car_state.getRightBlinker();
        
        bool is_blinker_on = overtake_steer != 0;   // the waiting overtake request keeps its turn signal off on purpose
        if (laneChangeDirection == cereal::LaneChangeDirection::LEFT && actual_left_blinker) {
            is_blinker_on = true;
        } else if (laneChangeDirection == cereal::LaneChangeDirection::RIGHT && actual_right_blinker) {
            is_blinker_on = true;
        }

        // 만약 계기판 깜빡이가 꺼졌다면? -> 슬라이딩 애니메이션 강제 종료!
        if (!is_blinker_on) {
            is_pre_lc = false;
            is_in_lc = false;
        }
        // 2-4: torque would not start the change, so no steer prompt (blinker icon only).
        bool selected_unsafe = (laneChangeDirection == cereal::LaneChangeDirection::LEFT) ? left_unsafe : right_unsafe;
        if (is_pre_lc && wait_reason >= 2 && !selected_unsafe) {
            is_pre_lc = false;
        }
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

        if (is_pre_lc || is_in_lc) {
            int current_offset = offset_ready;
            
            if (is_in_lc && lc_blink_state) {
                float progress = (float)lc_blinker_timer / 5.0f;
                current_offset = offset_ready + (int)((offset_moving - offset_ready) * progress);
            }

            // [왼쪽 차선 변경]
            if (laneChangeDirection == cereal::LaneChangeDirection::LEFT) {
                if (is_pre_lc) {
                    if (left_unsafe) {
                        ui_draw_image(s, { cx - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_lane_change_inhibit", 1.0f);
                    } else {
                        ui_draw_image(s, { cx - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_lane_change_steer", 1.0f);
                        if (lc_blink_state) {
                            ui_draw_image(s, { cx - current_offset - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_lane_change_l", 1.0f);
                        }
                    }
                } 
                else if (is_in_lc) {
                    if (lc_blink_state) {
                        ui_draw_image(s, { cx - current_offset - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_lane_change_l", 1.0f);
                    }
                }
            }
            // [오른쪽 차선 변경]
            else if (laneChangeDirection == cereal::LaneChangeDirection::RIGHT) {
                if (is_pre_lc) {
                    if (right_unsafe) {
                        ui_draw_image(s, { cx - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_lane_change_inhibit", 1.0f);
                    } else {
                        ui_draw_image(s, { cx - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_lane_change_steer", 1.0f);
                        if (lc_blink_state) {
                            ui_draw_image(s, { cx + current_offset - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_lane_change_r", 1.0f);
                        }
                    }
                } 
                else if (is_in_lc) {
                    if (lc_blink_state) {
                        ui_draw_image(s, { cx + current_offset - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_lane_change_r", 1.0f);
                    }
                }
            }
        } 
        else {
            const auto carrot_man = sm["carrotMan"].getCarrotMan();
            QString atc_type = QString::fromStdString(carrot_man.getAtcType());

            bool left_blinker = car_state.getLeftBlinker() || atc_type=="fork left" || atc_type =="turn left" || atc_type == "atc left";
            bool right_blinker = car_state.getRightBlinker() || atc_type=="fork right" || atc_type =="turn right" || atc_type == "atc right";

            if (blinker_timer < 6) {
                if (right_blinker) {
                    ui_draw_image(s, { cx - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_blinker_r", 1.0f);
                }
                if (left_blinker) {
                    ui_draw_image(s, { cx - icon_size / 2, cy - icon_size / 2, icon_size, icon_size }, "ic_blinker_l", 1.0f);
                }
            }
        }
    }
};

class BlindSpotDrawer : ModelDrawer{
protected:
    QPolygonF lane_barrier_vertices[2];

protected:
    void ui_draw_bsd(const UIState* s, const QPolygonF& vd, NVGcolor* color, bool right) {
        int index = vd.length();

        float x[4], y[4];
        for (int i = 0; i < index / 2 - 2; i += 2) {

            if (right) {
                x[0] = vd[i + 0].x();
                y[0] = vd[i + 0].y();
                x[1] = vd[i + 1].x();
                y[1] = vd[i + 1].y();
                x[2] = vd[index - i - 3].x();
                y[2] = vd[index - i - 3].y();
                x[3] = vd[index - i - 2].x();
                y[3] = vd[index - i - 2].y();
            }
            else {
                x[0] = vd[i + 0].x();
                y[0] = vd[i + 0].y();
                x[1] = vd[i + 1].x();
                y[1] = vd[i + 1].y();
                x[2] = vd[index - i - 3].x();
                y[2] = vd[index - i - 3].y();
                x[3] = vd[index - i - 2].x();
                y[3] = vd[index - i - 2].y();
            }
            ui_draw_line2(s, x, y, 4, color, nullptr, 0.0f);
        }
    }
    bool make_data(const UIState* s) {
        SubMaster& sm = *(s->sm);
        if (!sm.alive("modelV2")) return false;
        const cereal::ModelDataV2::Reader& model = sm["modelV2"].getModelV2();
        auto model_position = model.getPosition();
        int max_idx_barrier_l = get_path_length_idx(model_position, 40.0);
        int max_idx_barrier_r = get_path_length_idx(model_position, 40.0);
        update_line_data(s, model_position, 0, 1.2 - 0.05, 1.2 - 0.6, &lane_barrier_vertices[0], max_idx_barrier_l, false, -1.7); // 차선폭을 알면 좋겠지만...
        update_line_data(s, model_position, 0, 1.2 - 0.05, 1.2 - 0.6, &lane_barrier_vertices[1], max_idx_barrier_r, false, 1.7);
        return true;
    }
public:
    void draw(const UIState* s) {
        if (!make_data(s)) return;

        NVGcolor color = nvgRGBA(255, 59, 59, 120);
        NVGcolor color2 = nvgRGBA(255, 149, 0, 0);

        SubMaster& sm = *(s->sm);
        auto car_state = sm["carState"].getCarState();
        bool left_blindspot = car_state.getLeftBlindspot();
        bool right_blindspot = car_state.getRightBlindspot();

        // ▼▼▼ 깜빡이 상태와 차선 실선(20 이상) 여부 확인 ▼▼▼
        bool left_blinker = car_state.getLeftBlinker();
        bool right_blinker = car_state.getRightBlinker();
		
        int left_line = car_state.getLeftLaneLine();
        int right_line = car_state.getRightLaneLine();
        // 10으로 나눈 나머지가 0이나 5가 아니면 실선으로 판단 (흰색 실선, 주황색 실선 모두 포함)
        bool left_solid = (left_line % 10 != 0 && left_line % 10 != 5);
        bool right_solid = (right_line % 10 != 0 && right_line % 10 != 5);

        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

        if (left_blindspot) {
            ui_draw_bsd(s, lane_barrier_vertices[0], &color, false);
        }
        // ▼ 왼쪽 깜빡이를 켰는데 왼쪽 차선이 실선일 때 주황색 벽 띄움
        else if (left_blinker && left_solid) {
            ui_draw_bsd(s, lane_barrier_vertices[0], &color2, false);
        }

        if (right_blindspot) {
            ui_draw_bsd(s, lane_barrier_vertices[1], &color, true);
        }
        // ▼ 오른쪽 깜빡이를 켰는데 오른쪽 차선이 실선일 때 주황색 벽 띄움
        else if (right_blinker && right_solid) {
            ui_draw_bsd(s, lane_barrier_vertices[1], &color2, true);
        }
    }

};


class PathDrawer : ModelDrawer {
private:
    QPolygonF track_vertices;
    int     show_path_mode = 13;
    int     show_path_color = 14;
    int     show_path_mode_normal = 13;
    int     show_path_color_normal = 14;
    int     show_path_color_cruise_off = 14;
    float   show_path_width = 1.05; // 👈 1.05로 변경 (1.9m 폭으로 확장)
    Params  params;
    int     params_count = 0;

protected:
    void update_line_data2(const UIState* s, const cereal::XYZTData::Reader& line,
        float width_apply, float z_off_start, float z_off_end, QPolygonF* pvd, int max_idx, bool allow_invert = true) {
        const auto line_x = line.getX(), line_y = line.getY(), line_z = line.getZ();
        QPolygonF left_points, right_points;
        left_points.reserve(max_idx + 1);
        right_points.reserve(max_idx + 1);

        for (int i = 0; i <= max_idx; i++) {
            // highly negative x positions  are drawn above the frame and cause flickering, clip to zy plane of camera
            if (line_x[i] < 0) continue;
            float z_off = interp<float>((float)line_x[i], { 0.0f, 100.0 }, { z_off_start, z_off_end }, false);
            float y_off = interp<float>(z_off, { -3.0f, 0.0f, 3.0f }, { 1.5f, 0.5f, 1.5f }, false);
            y_off *= width_apply;

            QPointF left, right;
            bool l = _model->mapToScreen(line_x[i], line_y[i] - y_off, line_z[i] + z_off, &left);
            bool r = _model->mapToScreen(line_x[i], line_y[i] + y_off, line_z[i] + z_off, &right);
            if (l && r) {
                // For wider lines the drawn polygon will "invert" when going over a hill and cause artifacts
                if (!allow_invert && left_points.size() && left.y() > left_points.back().y()) {
                    continue;
                }
                left_points.push_back(left);
                right_points.push_front(right);
            }
        }
        *pvd = left_points + right_points;
    }
    void update_line_data_dist(const UIState* s, const cereal::XYZTData::Reader& line,
        float width_apply, float z_off_start, float z_off_end, QPolygonF* pvd, float max_dist, bool allow_invert = true) {
        const auto line_x = line.getX(), line_y = line.getY(), line_z = line.getZ();
        QPolygonF left_points, right_points;
        left_points.reserve(40 + 1);
        right_points.reserve(40 + 1);
        float idxs[line_x.size()], line_xs[line_x.size()], line_ys[line_x.size()], line_zs[line_x.size()];
        float   x_prev = 0;
        for (int i = 0; i < line_x.size(); i++) {
            idxs[i] = (float)i;
            if (i > 0 && line_x[i] < x_prev) {
                //printf("plan data error.\n");
                line_xs[i] = x_prev;
            }
            else line_xs[i] = line_x[i];
            x_prev = line_xs[i];
            line_ys[i] = line_y[i];
            line_zs[i] = line_z[i];
        }

        float   dist = 2.0;// , dist_dt = 1.;
        bool    exit = false;
        //printf("\ndist = ");
        for (; !exit; dist = dist + dist * 0.15) {
            //dist_dt += (i*0.05);
            if (dist >= max_dist) {
                dist = max_dist;
                exit = true;
            }
            //printf("%.0f ", dist);
            float z_off = interp<float>(dist, { 0.0f, 100.0 }, { z_off_start, z_off_end }, false);
            float y_off = interp<float>(z_off, { -3.0f, 0.0f, 3.0f }, { 1.5f, 0.5f, 1.5f }, false);
            y_off *= width_apply;
            float  idx = interp<float>(dist, line_xs, idxs, line_x.size(), false);
            if (idx >= line_x.size()) break;
            float line_y1 = interp<float>(idx, idxs, line_ys, line_x.size(), false);
            float line_z1 = interp<float>(idx, idxs, line_zs, line_x.size(), false);

            QPointF left, right;
            bool l = _model->mapToScreen(dist, line_y1 - y_off, line_z1 + z_off, &left);
            bool r = _model->mapToScreen(dist, line_y1 + y_off, line_z1 + z_off, &right);
            if (l && r) {
                // For wider lines the drawn polygon will "invert" when going over a hill and cause artifacts
                if (!allow_invert && left_points.size() && left.y() > left_points.back().y()) {
                    //printf("invert...\n");
                    continue;
                }
                left_points.push_back(left);
                right_points.push_front(right);
            }
            //else printf("range out..\n");
        }
        *pvd = left_points + right_points;
    }
    float dist_function(float t, float max_dist) {
        float dist = 3.0 * pow(1.2, t);
        return (dist >= max_dist) ? max_dist : dist;
    }
    float pos_t = 0.0f;
    void update_line_data_dist3(const UIState* s, const cereal::XYZTData::Reader& line,
        float width_apply, float z_off_start, float z_off_end, QPolygonF* pvd, float max_dist, bool allow_invert = true) {

        const auto line_x = line.getX(), line_y = line.getY(), line_z = line.getZ();
        QPolygonF left_points, right_points;
        left_points.reserve(41);
        right_points.reserve(41);

        // Prepare line data (correcting x-axis if needed)
        std::vector<float> idxs(line_x.size()), line_xs(line_x.size()), line_ys(line_x.size()), line_zs(line_x.size());
        float x_prev = 0;
        for (int i = 0; i < line_x.size(); i++) {
            idxs[i] = static_cast<float>(i);
            line_xs[i] = (i > 0 && line_x[i] < x_prev) ? x_prev : line_x[i];
            x_prev = line_xs[i];
            line_ys[i] = line_y[i];
            line_zs[i] = line_z[i];
        }

        // Get simulation state
        SubMaster& sm = *(s->sm);
        //auto controls_state = sm["controlsState"].getControlsState();
        auto car_state = sm["carState"].getCarState();
        float v_ego_kph = car_state.getVEgoCluster() * MS_TO_KPH;


        // Calculate time step and position
        //float pos_t = 0.0f;
        float dt = std::min(v_ego_kph * 0.01f, (show_path_mode >= 10) ? 0.6f : 1.0f);
        if (v_ego_kph < 1) pos_t = 4.0f;
        else if (dt < 0.2f) dt = 0.2f;
        pos_t += dt;
        if (pos_t > 24.0f) pos_t = pos_t - 24.0f;

        // Add time points based on path mode
        std::vector<float> draw_t;
        draw_t.reserve(50);
        draw_t.push_back(pos_t);

        auto add_time_points = [&](int count, float interval) {
            for (int i = 0; i < count; i++) {
                float t = draw_t.back();
                draw_t.push_back((t + interval > 24.0f) ? t + interval - 24.0f : t + interval);
            }
            };

        switch (show_path_mode) {
        case 9:
            add_time_points(1, 3.0f);
            add_time_points(1, 10.0f);
            add_time_points(1, 3.0f);
            break;
        case 10:
            add_time_points(7, 3.0f);
            break;
        case 11:
            add_time_points(5, 3.0f);
            break;
        case 12: {
            int n = std::clamp(static_cast<int>(v_ego_kph * 0.058f - 0.5f), 0, 7);
            add_time_points(n, 3.0f);
            break;
        }
        }

        // Find the smallest time value
        auto min_elem = std::min_element(draw_t.begin(), draw_t.end());
        int draw_t_idx = std::distance(draw_t.begin(), min_elem);

        // Process each time point and calculate points
        bool exit = false;
        for (int i = 0; i <= draw_t.size() && !exit; i++) {
            float t = draw_t[draw_t_idx];
            draw_t_idx = (draw_t_idx + 1) % draw_t.size();
            if (t < 3.0f) continue;

            float dist = dist_function(t, max_dist);
            if (dist == max_dist) exit = true;

            for (int j = 2; j >= 0; j--) {
                dist = exit ? dist_function(100, max_dist) : dist_function(t - j * 1.0f, max_dist);
                float z_off = interp<float>(dist, { 0.0f, 100.0f }, { z_off_start, z_off_end }, false);
                float y_off = interp<float>(z_off, { -3.0f, 0.0f, 3.0f }, { 1.5f, 0.5f, 1.5f }, false) * width_apply;
                float idx = interp<float>(dist, line_xs.data(), idxs.data(), line_x.size(), false);

                if (idx >= line_x.size()) {
                    printf("index... %.1f\n", idx);
                    break;
                }

                float line_y1 = interp<float>(idx, idxs.data(), line_ys.data(), line_x.size(), false);
                float line_z1 = interp<float>(idx, idxs.data(), line_zs.data(), line_x.size(), false);

                QPointF left, right;
                bool l = _model->mapToScreen(dist, line_y1 - y_off, line_z1 + z_off, &left);
                bool r = _model->mapToScreen(dist, line_y1 + y_off, line_z1 + z_off, &right);
                if (l && r) {
                    left_points.push_back(left);
                    right_points.push_front(right);
                }

                if (exit) break;
            }
        }

        // Combine left and right points into the polygon
        *pvd = left_points + right_points;
    }
protected:
    bool longActive = false;
    bool make_data(const UIState* s) {
		  SubMaster& sm = *(s->sm);
		  if (!sm.alive("modelV2") || !sm.alive("carState")) return false;
        const cereal::ModelDataV2::Reader& model = sm["modelV2"].getModelV2();
        auto model_position = model.getPosition();
        float max_distance = s->max_distance;
        max_distance -= 2.0;
        int max_idx = get_path_length_idx(model_position, max_distance);

        auto selfdrive_state = sm["selfdriveState"].getSelfdriveState();
        longActive = selfdrive_state.getEnabled();
        show_path_mode = show_path_mode_normal;
        show_path_color = show_path_color_normal;
        if (longActive == false) {
            show_path_color = show_path_color_cruise_off;
        }

        if (show_path_mode == 0) {
            update_line_data2(s, model_position, show_path_width, 1.22, 1.22, &track_vertices, max_idx);
        }
        else if (show_path_mode < 9 || show_path_mode == 13 || show_path_mode == 14 || show_path_mode == 15) {
            update_line_data_dist(s, model_position, show_path_width, 1.22, 1.22, &track_vertices, max_distance, false);
        }
        else
            update_line_data_dist3(s, model_position, show_path_width, 1.22, 1.22, &track_vertices, max_distance, false);

        return true;
    }
public:
    void draw(const UIState* s, float& pathDrawSeq) {
        SubMaster& sm = *(s->sm);
        auto car_state = sm["carState"].getCarState();
        params_count = (params_count + 1) % 20;
        if (params_count == 0) {
            show_path_mode_normal = params.getInt("ShowPathMode");
            show_path_color_normal = params.getInt("ShowPathColor");
            show_path_color_cruise_off = params.getInt("ShowPathColorCruiseOff");
        }
        if (!make_data(s)) return;
        static bool forward = true;
        int alpha = 90;
        NVGcolor colors[10] = {
            COLOR_RED_ALPHA(alpha),           nvgRGBA(255, 153, 0, alpha),
            COLOR_YELLOW_ALPHA(alpha),        COLOR_GREEN_ALPHA(alpha),
            COLOR_BLUE_ALPHA(alpha),          nvgRGBA(0, 0, 128, alpha),
            nvgRGBA(0x8b, 0, 0xff, alpha),    COLOR_OCHRE_ALPHA(alpha),
            COLOR_WHITE_ALPHA(alpha),         COLOR_BLACK_ALPHA(alpha),
        };

        bool brake_valid = false; // car_state.getBrakeLights(); 
        const auto radar_state = sm["radarState"].getRadarState();
        auto lead_one = radar_state.getLeadOne();
        auto lp = sm["longitudinalPlan"].getLongitudinalPlan();
        //float desired_distance = lp.getDesiredDistance();
        float accel = lp.getAccels()[0];

        if (show_path_color >= 20) {
          if (longActive) {
            show_path_color = 3;// green
            if (lead_one.getStatus()) {
              if (abs(accel) < 0.5f) show_path_color = 2; // yellow
              else if (accel >= 0.5f) show_path_color = 2; // yellow로 수정
              else show_path_color = 0; // red
            }
          }
          else {
            show_path_color = 9; // black
          }
        }

        if (show_path_mode == 0) {
            ui_draw_line(s, track_vertices, &colors[show_path_color % 10], nullptr,
                (show_path_color >= 10 || brake_valid) ? 2.0 : 0.0,
                brake_valid ? COLOR_RED : COLOR_WHITE);
        }
        else if (show_path_mode >= 13 && show_path_mode <= 15) {
            drawSpecialModes(s, show_path_mode, show_path_color, brake_valid, colors);
        }
        else if (show_path_mode >= 9) {
            drawComplexPath(s, show_path_color, brake_valid, colors);
        }
        else {
            drawAnimatedPath(s, car_state, pathDrawSeq, forward, show_path_mode, show_path_color, brake_valid, colors);
        }
    }

private:
    void drawSpecialModes(const UIState* s, int mode, int color_idx,
        bool brake_valid, NVGcolor* colors) {
        int track_vertices_len = track_vertices.length();
        float xp[3][128], yp[3][128];
        float g = 0.05f, gc = 0.4f;

        if (mode == 13) {
            g = 0.2f;
            gc = 0.10f;
        }
        else if (mode == 14) {
            g = 0.45f;
            gc = 0.05f;
        }
        else if (mode == 15) {
            gc = g;
        }

        int glen = track_vertices_len / 2 - 1;
        for (int i = 0; i < glen; i++) {
            int e = track_vertices_len - i - 1;
            int ge = glen * 2 - 1 - i;
            float x1 = track_vertices[i].x();
            float y1 = track_vertices[i].y();
            float x2 = track_vertices[e].x();
            float y2 = track_vertices[e].y();
            xp[0][i] = x1;
            yp[0][i] = y1;
            xp[0][ge] = x1 + (x2 - x1) * g;
            yp[0][ge] = y1 + (y2 - y1) * g;
            xp[1][i] = x1 + (x2 - x1) * (0.5f - gc);
            yp[1][i] = y1 + (y2 - y1) * (0.5f - gc);
            xp[1][ge] = x1 + (x2 - x1) * (0.5f + gc);
            yp[1][ge] = y1 + (y2 - y1) * (0.5f + gc);
            xp[2][i] = x1 + (x2 - x1) * (1.0f - g);
            yp[2][i] = y1 + (y2 - y1) * (1.0f - g);
            xp[2][ge] = x2;
            yp[2][ge] = y2;
        }
        if (mode == 13 || mode == 14) {
            ui_draw_line2(s, xp[0], yp[0], glen * 2, &colors[color_idx % 10], nullptr,
                (color_idx >= 10 || brake_valid) ? 2.0 : 0.0,
                brake_valid ? COLOR_RED : COLOR_WHITE);
        }
        if (mode == 13 || mode == 15) {
            ui_draw_line2(s, xp[1], yp[1], glen * 2, &colors[color_idx % 10], nullptr,
                (color_idx >= 10 || brake_valid) ? 2.0 : 0.0,
                brake_valid ? COLOR_RED : COLOR_WHITE);
        }
        if (mode == 13 || mode == 14) {
            ui_draw_line2(s, xp[2], yp[2], glen * 2, &colors[color_idx % 10], nullptr,
                (color_idx >= 10 || brake_valid) ? 2.0 : 0.0,
                brake_valid ? COLOR_RED : COLOR_WHITE);
        }
    }

    void drawComplexPath(const UIState* s, int color_idx, bool brake_valid,
        NVGcolor* colors) {
        int track_vertices_len = track_vertices.length();
        float x[6], y[6];
        int color_n = 0;
        for (int i = 0; i < track_vertices_len / 2 - 1; i += 3) {
            int e = track_vertices_len - i - 1;
            x[0] = track_vertices[i].x();
            y[0] = track_vertices[i].y();
            x[1] = track_vertices[i + 1].x();
            y[1] = track_vertices[i + 1].y();
            x[2] = (track_vertices[i + 2].x() + track_vertices[e - 2].x()) / 2;
            y[2] = (track_vertices[i + 2].y() + track_vertices[e - 2].y()) / 2;
            x[3] = track_vertices[e - 1].x();
            y[3] = track_vertices[e - 1].y();
            x[4] = track_vertices[e].x();
            y[4] = track_vertices[e].y();
            x[5] = (x[1] + x[3]) / 2;
            y[5] = (y[1] + y[3]) / 2;
            ui_draw_line2(s, x, y, 6, &colors[color_idx % 10], nullptr,
                (color_idx >= 10 || brake_valid) ? 2.0 : 0.0,
                brake_valid ? COLOR_RED : COLOR_WHITE);
            if (++color_n > 6) color_n = 0;
        }
    }

    void drawAnimatedPath(const UIState* s, const cereal::CarState::Reader& car_state,
        float& pathDrawSeq, bool& forward, int mode, int color_idx, bool brake_valid,
        NVGcolor* colors) {
        int track_vertices_len = track_vertices.length();
        float accel = car_state.getAEgo();
        float v_ego_kph = car_state.getVEgo() * MS_TO_KPH;

#ifdef __TEST
        v_ego_kph = 20.0f;
        accel = -1.2f;
#endif

        float seq = std::max(0.3f, v_ego_kph / 100.0f);
        if (accel < -1.0f) forward = false;
        if (accel > -0.5f) forward = true;
        int max_seq = std::min(track_vertices_len / 4 + 3, 16);

        static int pathDrawSeq2 = -1;

        if (forward) {
            pathDrawSeq += seq;
            if (pathDrawSeq > max_seq) {
                pathDrawSeq = (pathDrawSeq2 >= 0) ? pathDrawSeq2 : 0;
            }
        }
        else {
            pathDrawSeq -= seq;
            if (pathDrawSeq < 0) {
                pathDrawSeq = (pathDrawSeq2 >= 0) ? pathDrawSeq2 : max_seq;
            }
        }
        pathDrawSeq2 = (max_seq > 15) ? ((int)pathDrawSeq - max_seq / 2 + max_seq) % max_seq : -5;

        //float x[6], y[6];
        switch (mode) {
        case 1:
        case 2:
        case 5:
        case 6:
            drawMode1To6(s, pathDrawSeq, pathDrawSeq2, mode, color_idx, brake_valid, colors);
            break;
        case 3:
        case 4:
        case 7:
        case 8:
            drawMode3To8(s, pathDrawSeq, pathDrawSeq2, mode, color_idx, brake_valid, colors);
            break;
        }
    }

    void drawMode1To6(const UIState* s, float pathDrawSeq, int pathDrawSeq2, int mode,
        int color_idx, bool brake_valid, NVGcolor* colors) {
        int track_vertices_len = track_vertices.length();
        float x[4], y[4];
        for (int i = 0, color_n = 0; i < track_vertices_len / 2 - 4; i += 2) {
            x[0] = track_vertices[i].x();
            y[0] = track_vertices[i].y();
            x[1] = track_vertices[i + 2].x();
            y[1] = track_vertices[i + 2].y();
            x[2] = track_vertices[track_vertices_len - i - 3].x();
            y[2] = track_vertices[track_vertices_len - i - 3].y();
            x[3] = track_vertices[track_vertices_len - i - 1].x();
            y[3] = track_vertices[track_vertices_len - i - 1].y();

            bool draw = ((int)pathDrawSeq == i / 2 || (int)pathDrawSeq == i / 2 - 2 ||
                pathDrawSeq2 == i / 2 || pathDrawSeq2 == i / 2 - 2);
            if (track_vertices_len / 2 < 8 || mode == 5 || mode == 6) draw = true;

            if (draw) {
                int idx = (mode == 2 || mode == 6) ? color_n : color_idx % 10;
                ui_draw_line2(s, x, y, 4, &colors[idx], nullptr,
                    (color_idx >= 10 || brake_valid) ? 2.0 : 0.0,
                    brake_valid ? COLOR_RED : COLOR_WHITE);
            }

            if (i > 1) color_n = (color_n + 1) % 7;
        }
    }

    void drawMode3To8(const UIState* s, float pathDrawSeq, int pathDrawSeq2, int mode,
        int color_idx, bool brake_valid, NVGcolor* colors) {
        int track_vertices_len = track_vertices.length();
        float x[6], y[6];
        for (int i = 0, color_n = 0; i < track_vertices_len / 2 - 4; i += 2) {
            x[0] = track_vertices[i].x();
            y[0] = track_vertices[i].y();
            x[1] = track_vertices[i + 2].x();
            y[1] = track_vertices[i + 2].y();
            x[2] = (track_vertices[i + 4].x() + track_vertices[track_vertices_len - i - 5].x()) / 2;
            y[2] = (track_vertices[i + 4].y() + track_vertices[track_vertices_len - i - 5].y()) / 2;
            x[3] = track_vertices[track_vertices_len - i - 3].x();
            y[3] = track_vertices[track_vertices_len - i - 3].y();
            x[4] = track_vertices[track_vertices_len - i - 1].x();
            y[4] = track_vertices[track_vertices_len - i - 1].y();
            x[5] = (x[1] + x[3]) / 2;
            y[5] = (y[1] + y[3]) / 2;

            bool draw = ((int)pathDrawSeq == i / 2 || (int)pathDrawSeq == i / 2 - 2 ||
                pathDrawSeq2 == i / 2 || pathDrawSeq2 == i / 2 - 2);
            if (track_vertices_len / 2 < 8 || mode == 7 || mode == 8) draw = true;

            if (draw) {
                int idx = (mode == 4 || mode == 8) ? color_n : color_idx % 10;
                ui_draw_line2(s, x, y, 6, &colors[idx], nullptr,
                    (color_idx >= 10 || brake_valid) ? 2.0 : 0.0,
                    brake_valid ? COLOR_RED : COLOR_WHITE);
            }

            if (i > 1) color_n = (color_n + 1) % 7;
        }
    }
};

#if 0
typedef struct {
    float x, y, d, v, y_rel, v_lat, radar, model_prob, score;
} lead_vertex_data;
#endif

char    carrot_man_debug[256] = "";
class DrawCarrot : public QObject {
    Q_OBJECT

protected:
    Params	params;
    Params	params_memory{ "/dev/shm/params" };
    int     icon_size = 256;
public:
    DrawCarrot() {
    }
    float   v_cruise = 0.0;
    float   v_ego = 0.0;
    float   apply_speed = 250.0;
    QString apply_source = "";
    bool    latActive = false;
    bool    longActive = false;
    int     xState = 0;
    int     trafficState = 0;
    int     trafficState_carrot = 0;
    int     active_carrot = 0;
    float   cruiseTarget = 0.0;
    int     myDrivingMode = 1;
    bool    atc_enabled = false;
    bool    vehicle_navi_atc_active = false;  // carrotMan: stock-navigation route drives ATC
    int     atc_params_count = 0;

    QString szPosRoadName = "";
    QString szPosRoadName_last = ""; // 💡 [추가] 이전 안내 텍스트 기억용
    QString auto_mode_log_last = ""; // 내비 문구가 덮여도 자동 속도 변경 표시 유지
    int     nRoadLimitSpeed = 30;
    int     auto_blink_timer = 0;      // ⬅️ [추가] 3초 깜빡임 타이머
    int     myDrivingMode_last = 1;    // 💡 [핵심 추가] 이전 드라이빙 모드 기억용
    int     nGoPosDist = 0;
    int     xSpdLimit = 0;
    int     xSignType = -1;
    QPointF nav_path_vertex[150];
    QPointF nav_path_vertex_xy[150];
    int     nav_path_vertex_count = 0;
    bool    nav_path_display = false;

    //std::vector<lead_vertex_data> lead_vertices_side;

    bool updateState(UIState *s) {
        if (atc_params_count++ % 20 == 0) {
            atc_enabled = params.getBool("AutoTurnControlEnabled") &&
                          (params.getInt("AutoTurnControl") > 0 ||
                           (params.getBool("VehicleNaviAtcSeparateSettings") && params.getInt("VehicleNaviAtcMode") > 0 &&
                            vehicle_navi_atc_active));
        }
        const SubMaster& sm = *(s->sm);
        const bool cs_alive = sm.alive("carState");
        const bool car_state_alive = sm.alive("carState");
        const bool car_control_alive = sm.alive("carControl");
        const bool carrot_man_alive = sm.alive("carrotMan");
        const bool lp_alive = sm.alive("longitudinalPlan");
        //const auto cs = sm["controlsState"].getControlsState();
        const auto car_state = sm["carState"].getCarState();
        const auto car_control = sm["carControl"].getCarControl();
        const auto lp = sm["longitudinalPlan"].getLongitudinalPlan();
        const auto carrot_man = sm["carrotMan"].getCarrotMan();
        const cereal::ModelDataV2::Reader& model = sm["modelV2"].getModelV2();
        const auto radar_state = sm["radarState"].getRadarState();
        auto lead_one = radar_state.getLeadOne();
        auto model_position = model.getPosition();
        const auto lane_lines = model.getLaneLines();
        nav_path_display = params.getInt("ShowRouteInfo");

        if (!cs_alive || !car_control_alive || !car_state_alive || !lp_alive) return false;
        auto selfdrive_state = sm["selfdriveState"].getSelfdriveState();
        longActive = selfdrive_state.getEnabled();
        latActive = car_control.getLatActive();

        v_cruise = car_state.getVCruiseCluster();
        v_ego = car_state.getVEgoCluster();
        if (carrot_man_alive) {
            active_carrot = carrot_man.getActiveCarrot();
            apply_speed = carrot_man.getDesiredSpeed();
            apply_source = QString::fromStdString(carrot_man.getDesiredSource());
            if (apply_speed >= v_cruise) apply_source = "";
            szPosRoadName = QString::fromStdString(carrot_man.getSzPosRoadName());
            nRoadLimitSpeed = carrot_man.getNRoadLimitSpeed();
            xSpdLimit = carrot_man.getXSpdLimit();
            xSignType = carrot_man.getXSpdType();
            nGoPosDist = carrot_man.getNGoPosDist();
            vehicle_navi_atc_active = carrot_man.getVehicleNaviAtcActive();
            QString atcType = QString::fromStdString(carrot_man.getAtcType());
            trafficState_carrot = carrot_man.getTrafficState();
            const auto velocity = model.getVelocity();

            if (nav_path_display) {
              QString naviPaths = QString::fromStdString(carrot_man.getNaviPaths());
              QStringList pairs = naviPaths.split(";");
              nav_path_vertex_count = 0;
              int max_z = lane_lines[2].getZ().size();
              float z_offset = 0.0;
              foreach(const QString & pair, pairs) {
                QStringList xy = pair.split(",");  // ","로 x와 y 구분                
                if (xy.size() == 3) {
                  float x = xy[0].toFloat();
                  float y = xy[1].toFloat();
                  float d = xy[2].toFloat();

                  // 🚨 차선 데이터가 1개라도 있을 때만 그리도록 방어막 추가!
                  if (max_z > 0) {
                      int idx = get_path_length_idx(lane_lines[2], d); // ✅ 방어막 내부로 이동
                      
                      if (idx >= max_z) {
                          idx = max_z - 1; 
                          z_offset -= 0.05;
                      }
                      nav_path_vertex_xy[nav_path_vertex_count] = QPointF(y, -x);
                      _model->mapToScreen((x < 3.0) ? 5.0 : x, y, lane_lines[2].getZ()[idx] + z_offset, &nav_path_vertex[nav_path_vertex_count++]);
                  }
                  if (nav_path_vertex_count >= 150) break;
                }
              }
            }
            auto meta = sm["modelV2"].getModelV2().getMeta();
            QString desireLog = QString::fromStdString(meta.getDesireLog());
            sprintf(carrot_man_debug, "%s, m_kph= %d, %dkm/h TBT(%d): %dm, CAM(%d): %dkm/h, %dm, ATC(%s), T(%d)",
                desireLog.toStdString().c_str(),
                (int)(velocity.getX()[32] * 3.6),
                carrot_man.getDesiredSpeed(),
                carrot_man.getXTurnInfo(),
                carrot_man.getXDistToTurn(),
                carrot_man.getXSpdType(),
                carrot_man.getXSpdLimit(),
                carrot_man.getXSpdDist(),
                atcType.toStdString().c_str(),
                carrot_man.getTrafficState());
        }
		    else {
          active_carrot = 0;
			    apply_speed = 250.0;
          apply_source = "";
          carrot_man_debug[0] = 0;
          szPosRoadName = "";
          nRoadLimitSpeed = 30;
          nGoPosDist = 0;
          vehicle_navi_atc_active = false;
		    }

        xState = lp.getXState();
        trafficState = lp.getTrafficState();
        cruiseTarget = lp.getCruiseTarget();
        myDrivingMode = lp.getMyDrivingMode();

        // ▼▼▼ [수정] 오토모드(5번) 깜빡임 로직을 '안내음(🔔) 송출 시점'과 100% 완벽 동기화 ▼▼▼
        bool trigger_blink = false;

        // 1. 오토모드(5번) 최초 진입 시
        if (myDrivingMode == 5 && myDrivingMode_last != 5) {
            trigger_blink = true;
        }

        // 2. 파이썬(cruise.py)에서 보류(Pending)가 끝나고, 실제 오프셋 계산 후 🔔 텍스트가 날아올 때!
        if (myDrivingMode == 5) {
            if (szPosRoadName != szPosRoadName_last && szPosRoadName.contains("🔔")) {
                trigger_blink = true;
            }
            // The navigation road name can replace transient bell text.
            // For events with no new text (e.g. toll exit, route congestion),
            // use the speed-change log to blink AUTO on the same audio10 event.
            const QString auto_mode_log = QString::fromStdString(car_state.getLogCarrot());
            if (auto_mode_log != auto_mode_log_last &&
                (auto_mode_log.startsWith("Auto congestion cap:") ||
                 auto_mode_log.startsWith("Auto target change:") ||
                 auto_mode_log.startsWith("Auto speed:") ||
                 auto_mode_log.startsWith("Tollgate IN:"))) {
                trigger_blink = true;
            }
            auto_mode_log_last = auto_mode_log;
        } else {
            auto_mode_log_last = "";
        }

        if (trigger_blink) {
            auto_blink_timer = 60; // 3초간 깜빡임 타이머 장전! (60프레임)
        }

        // 상태값 갱신 (다음 프레임 비교용)
        myDrivingMode_last = myDrivingMode;
        szPosRoadName_last = szPosRoadName;
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

        s->max_distance = std::clamp(*(model_position.getX().end() - 1),
            MIN_DRAW_DISTANCE, MAX_DRAW_DISTANCE);

        if (lead_one.getStatus()) {
            const float lead_d = lead_one.getDRel();
            s->max_distance = std::clamp((float)lead_d, 0.0f, s->max_distance);
        }

#if 0
        lead_vertices_side.clear();
        for (auto const& rs : { radar_state.getLeadsLeft(), radar_state.getLeadsRight(), radar_state.getLeadsCenter() }) {
            for (auto const& l : rs) {
                lead_vertex_data vd;
                QPointF vtmp;
                float z = lane_lines[2].getZ()[get_path_length_idx(lane_lines[2], l.getDRel())];
                if (_model->mapToScreen(l.getDRel(), -l.getYRel(), z - 0.61, &vtmp)) {
                    vd.x = vtmp.x();
                    vd.y = vtmp.y();
                    //printf("(%.1f,%.1f,%.1f) -> (%.1f, %.1f)\n", l.getDRel(), -l.getYRel(), z, vd.x, vd.y);
                    vd.d = l.getDRel();
                    vd.v = l.getVLeadK();
                    vd.y_rel = l.getDPath();// l.getYRel();
                    vd.v_lat = l.getVLat();
                    vd.radar = l.getRadar();
                    vd.model_prob = l.getModelProb();
                    vd.score = l.getScore();
                    lead_vertices_side.push_back(vd);
                }
            }
        }
#endif
        return true;
	  }
    void drawRadarInfo(UIState* s) {
      char str[128];
      int show_radar_info = params.getInt("ShowRadarInfo");
      float radar_lat_factor = params.getFloat("RadarLatFactor") / 100;
      if (show_radar_info > 0) {
        const SubMaster& sm = *(s->sm);
        const auto radar_state = sm["radarState"].getRadarState();
        const cereal::ModelDataV2::Reader& model = sm["modelV2"].getModelV2();
        const auto lane_lines = model.getLaneLines();
        int wStr = 40;

        for (auto const& rs : { radar_state.getLeadsLeft(), radar_state.getLeadsRight(), radar_state.getLeadsCenter() }) {
          for (auto const& l : rs) {
            QPointF side, a_side;
            float x, y, z, ax, ay;
            float v, v_lat, y_rel;
            float t = radar_lat_factor;   // 예측 시간
            float model_prob = 0.0f;
            //float score = 0.0f;
            float dRel = l.getDRel();

            // 현재점 투영
            z = lane_lines[2].getZ()[get_path_length_idx(lane_lines[2], l.getDRel())] - 0.61f;
            if (dRel > 2.5 && _model->mapToScreen(dRel, -l.getYRel(), z, &side)) {
              x = side.x();
              y = side.y();

              v = l.getVLeadK();
              v_lat = l.getVLat();
              y_rel = l.getYRel();

              bool radar = l.getRadar();
              const auto source = l.getRadarSource();
              const bool corner = source == cereal::RadarData::RadarPoint::RadarSource::CORNER180 ||
                                  source == cereal::RadarData::RadarPoint::RadarSource::CORNER235;
              model_prob = l.getModelProb();
              //score = l.getScore();

              // 속도 크기/표시값 (v_ego 없이 간단 처리)
              float v_abs = std::sqrt(v * v + v_lat * v_lat);
              float v_sum = (v >= 0.f) ? v_abs : -v_abs;

              if (v_abs > 3.0f) {
                // 미래점(월드) 계산
                float a_dRel = dRel + v * t;
                if (a_dRel < 2.0f) a_dRel = 2.0f;
                float a_yRel = y_rel + v_lat * t;

                // 미래점 투영 (y는 기존과 동일하게 부호 반전)
                if (std::fabs(v) > 3.0f && _model->mapToScreen(a_dRel, -a_yRel, z, &a_side)) {  // (필요시 z를 a_dRel로 재계산 권장)
                  ax = a_side.x();
                  ay = a_side.y();

                  QPolygonF vertext;
                  vertext.push_back(side);
                  vertext.push_back(a_side);
                  ui_draw_line(s, vertext, nullptr, nullptr, 3.0, (v_sum > 0.f)? COLOR_GREEN: COLOR_RED);
                  nvgBeginPath(s->vg);
                  nvgCircle(s->vg, ax, ay, 10);
                  nvgFillColor(s->vg, (v_sum > 0.f) ? COLOR_GREEN : COLOR_RED);
                  nvgFill(s->vg);
                }

                // 속도 텍스트/박스
                sprintf(str, corner ? "C %.0f" : "%.0f", (s->scene.is_metric) ? v_sum * MS_TO_KPH : v_sum * MS_TO_MPH);
                wStr = 35 * (int)strlen(str);
                ui_fill_rect(s->vg,
                  { (int)(x - wStr / 2), (int)(y - 35), wStr, 42 },
                  corner ? nvgRGBA(180, 90, 255, 255) : (!radar) ? COLOR_BLUE : (model_prob == 0.01f) ? COLOR_GREEN : (v_sum > 0.f) ? COLOR_ORANGE : COLOR_RED,
                  15);
                ui_draw_text(s, x, y, str, 40, COLOR_WHITE, BOLD);

                if (show_radar_info >= 2) {
                  sprintf(str, "%.1f", y_rel);
                  ui_draw_text(s, x, y - 40, str, 30, COLOR_WHITE, BOLD);

                  sprintf(str, "%.1f", (s->scene.is_metric)? dRel : dRel * KM_TO_MILE);
                  ui_draw_text(s, x, y + 30, str, 30, COLOR_WHITE, BOLD);
                }
              }
              else if (show_radar_info >= 3) {
                strcpy(str, corner ? "C*" : "*");
                ui_draw_text(s, x, y, str, 40, COLOR_WHITE, BOLD);
              }
            }
          }
        }
      }
    }
#if 0
    void drawRadarInfo_old(UIState* s) {
        char str[128];
        int show_radar_info = params.getInt("ShowRadarInfo");
        if (show_radar_info > 0) {
            int wStr = 40;
            for (auto const& vrd : lead_vertices_side) {
                auto [rx, ry, rd, rv, ry_rel, v_lat, radar, model_prob, score] = vrd;
                float v_abs = 0.0;
                float v_sum = 0.0;
                if (v_ego > 1.0) v_sum = v_abs = rv;
                else {
                  v_abs = sqrtf(rv * rv + v_lat * v_lat);
                  v_sum = (rv >= 0) ? v_abs : -v_abs;
                }

                if (v_sum < -1.0 || v_sum > 1.0) {
                    sprintf(str, "%.0f", (s->scene.is_metric)? v_sum * MS_TO_KPH : v_sum * MS_TO_MPH);
                    wStr = 35 * (strlen(str) + 0);
                    ui_fill_rect(s->vg, { (int)(rx - wStr / 2), (int)(ry - 35), wStr, 42 }, (!radar) ? COLOR_BLUE : (model_prob==0.01f) ? COLOR_ORANGE : (v_sum > 0.) ? COLOR_GREEN : COLOR_RED, 15);
                    ui_draw_text(s, rx, ry, str, 40, COLOR_WHITE, BOLD);
                    if (show_radar_info >= 2) {
                        sprintf(str, "%.1f", ry_rel);
                        ui_draw_text(s, rx, ry - 40, str, 30, COLOR_WHITE, BOLD);
                        sprintf(str, "%.3f", score);
                        //sprintf(str, "%.2f", rd);
                        ui_draw_text(s, rx, ry + 30, str, 30, COLOR_WHITE, BOLD);
                    }
                }
                else if (show_radar_info >= 3) {
                    strcpy(str, "*");
                    ui_draw_text(s, rx, ry, str, 40, COLOR_WHITE, BOLD);
                }
            }
        }

    }
#endif
    void drawDebug(UIState* s) {
        if (params.getInt("ShowDebugUI") > 1) {
            nvgTextAlign(s->vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BOTTOM);
            ui_draw_text(s, s->fb_w, s->fb_h - 10, carrot_man_debug, 25, COLOR_WHITE, BOLD, 1.0f, 1.0f);
        }
    }
    void drawNaviPath(UIState* s) {
      if (!nav_path_display) return;
#if 0
        if (nav_path_vertex_count > 0) {
			nvgBeginPath(s->vg);
			nvgMoveTo(s->vg, nav_path_vertex[0].x(), nav_path_vertex[0].y());
			for (int i = 1; i < nav_path_vertex_count; i++) {
                float x = nav_path_vertex[i].x();
                float y = nav_path_vertex[i].y();
                if (isnan(x) || isnan(y)) continue;
                nvgLineTo(s->vg, x, y);
			}
			nvgStrokeColor(s->vg, COLOR_GREEN);
			nvgStrokeWidth(s->vg, 20.0f);
			nvgStroke(s->vg);
		}
#elif 1
        if (nav_path_vertex_count > 1) {
            for(int i = 1; i < nav_path_vertex_count; i++) {
                float x = nav_path_vertex[i].x();
                float y = nav_path_vertex[i].y();
                if(isnan(x) || isnan(y)) continue;
				nvgBeginPath(s->vg);
                nvgCircle(s->vg, x, y, 10);
                nvgFillColor(s->vg, COLOR_GREEN);
                nvgFill(s->vg);
			}
        }

#else
        if (nav_path_vertex_count) {
            nvgBeginPath(s->vg);
            int bx = s->fb_w - 400;
            int by = s->fb_h - 400;
            float scale = 1.0;
            nvgSave(s->vg);
            nvgScissor(s->vg, bx - 350, by - 250, 700, 300);
            nvgMoveTo(s->vg, bx + nav_path_vertex_xy[0].x() * scale, by + nav_path_vertex_xy[0].y() * scale);
            for (int i = 1; i < nav_path_vertex_count; i++) {
                float x = nav_path_vertex_xy[i].x();
                float y = nav_path_vertex_xy[i].y();
                if (isnan(x) || isnan(y)) continue;
                nvgLineTo(s->vg, bx + x * scale, by + y * scale);
            }
            nvgStrokeColor(s->vg, COLOR_GREEN);
            nvgStrokeWidth(s->vg, 10.0f);
            nvgStroke(s->vg);

            nvgRestore(s->vg);
        }
#endif
    }
    char    cruise_speed_last[32] = "";
    char    driving_mode_str_last[32] = "";
    int     gap_last = 0;
    char    gear_str_last[32] = "";
    int     blink_timer = 0;
    int     disp_timer = 0;
    float cpuTemp = 0.0f;
    float cpuUsage = 0.0f;
    int   memoryUsage = 0;
    float freeSpace = 0.0f;
    float voltage = 0.0f;
    void drawHud(UIState* s) {
        int show_device_state = params.getInt("ShowDeviceState");
        blink_timer = (blink_timer + 1) % 16;
        disp_timer = (disp_timer + 1) % 64; 
        nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);

        int x = 140;// 120;
        int y = s->fb_h - 500;// 300;// 410;

        int bx = x;
        int by = y + 270;
#ifdef __UI_TEST
        xSpdLimit = 50;
        xSignType = 1;
#endif
        // ▼▼▼ [추가] carstate.py가 4A3/4BE를 섞어 만든 순정 CAN 정보 가져오기 ▼▼▼
        auto car_state_hud = (*(s->sm))["carState"].getCarState();
        float cs_limit = car_state_hud.getSpeedLimit();
        // Display-only road limit (camera, else 4A3, else the last 4BE zone), independent of
        // VehicleNaviCanControl and auto mode. cs_limit stays the speed-control limit.
        float display_limit = car_state_hud.getSpeedLimitDisplay();

        bool cam_detected = false;
        // 1. 스마트폰 앱에서 과속카메라로 판정한 경우
        if (xSpdLimit > 0 && xSignType != 22 && xSignType != 4) cam_detected = true;
        
        // 2. 차량 내비(4BE 카메라, 4A3 카메라/구간단속)에서 과속카메라로 판정한 경우
        if (display_limit > 0 && car_state_hud.getSpeedLimitDisplayCamera()) cam_detected = true;
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
        
        // ▼ [추가] 앞차 인식(Lead Vehicle) 및 크루즈 활성화 상태 확인
        bool has_lead = (*(s->sm))["radarState"].getRadarState().getLeadOne().getStatus();

        // 🎯 [수정] 크루즈가 켜져 있고(longActive) + 앞차를 인식했을 때만 녹색 테두리!
        NVGcolor stroke_color = (has_lead && longActive) ? COLOR_GREY : COLOR_GREY;
        NVGcolor bg_color;
        
        // 1. 기본 배경색 설정
        bg_color = COLOR_BLACK_ALPHA(90);
        
        // 2. 과속카메라 감지 시 빨간색 고정
        if (cam_detected) {
            bg_color = COLOR_BLACK_ALPHA(90);
        }
        
        // 👇 좌측 하단 HUD 배경 그리기 (위아래 5px씩 다시 늘림!)
        ui_fill_rect(s->vg, { bx - 120, by - 85, 475, 295 }, bg_color, 30, 5, &stroke_color);
        // Show read-only Naver signal candidates immediately above this HUD box.
        // With no signal information (highways), the same slot shows the auto overtake state.
        if (!ui_draw_naver_signal_hud(s, bx - 120, by - 85)) {
          ui_draw_auto_overtake_hud(s, bx - 120, by - 85);
        }

        // draw speed
        char speed[32];
        // 1. 현재 속도 계산 (0 미만으로 내려가면 0으로 고정)
        float display_speed = s->scene.is_metric ? v_ego * MS_TO_KPH : v_ego * MS_TO_MPH;
        if (display_speed < 0.0f) display_speed = 0.0f; 
        
        // 화면에 표시될 '정수' 속도값 (소수점 반올림)
        int current_speed_int = (int)(display_speed + 0.5f);
        sprintf(speed, "%d", current_speed_int);
        
        // 2. 화면 정중앙 상단 좌표 설정
        int center_x = s->fb_w / 2;
        int top_y = 200; // 숫자의 기준 Y 좌표
        
        // ▼▼▼ [수정] 과속카메라 앞 제한속도 110% 기준 색상 변경 ▼▼▼
        NVGcolor speed_color = COLOR_WHITE; // 기본은 항상 흰색
        float active_cam_limit = (xSpdLimit > 0) ? xSpdLimit : display_limit;
        
        if (cam_detected && active_cam_limit > 0) {
            // 카메라 제한 속도를 미터/야드법에 맞게 변환
            float limit_speed_converted = active_cam_limit * (s->scene.is_metric ? 1.0f : KM_TO_MILE);
            
            // 제한속도 정수값과 110% 정수값 계산 (반올림 처리)
            int limit_int = (int)(limit_speed_converted + 0.5f);
            int limit_110_int = (int)(limit_speed_converted * 1.1f + 0.5f);
            
            // 🎯 1단계: 110% 이상 -> 빨간색 고정
            if (current_speed_int >= limit_110_int) {
                speed_color = COLOR_RED;   
            } 
            // 🎯 2단계: 제한속도 초과 ~ 110% 미만 -> 주황색 고정
            else if (current_speed_int > limit_int) {
                speed_color = COLOR_ORANGE;
            }
            // 그 이하(제한속도 준수)는 기본값인 COLOR_WHITE 유지
        }
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
        
        // 3. 속도 숫자 그리기 (결정된 speed_color 적용)
        ui_draw_text(s, center_x, top_y, speed, 160, speed_color, BOLD, 0.0f, 0.0f);
        
        // 4. 속도 단위 (km/h 또는 mph) 추가 그리기
        const char* speed_unit = s->scene.is_metric ? "km/h" : "mph";
        ui_draw_text(s, center_x, top_y + 45, speed_unit, 40, speed_color, BOLD, 0.0f, 0.0f);

        // draw cruise speed
        char cruise_speed[32];
        int cruise_x = bx;       // 이동하신 x좌표
        int cruise_y = by + 50;  // 이동하신 y좌표   
		ui_draw_image(s, { bx - 100, by - 60, 350, 150 }, "ic_speed_bg", 1.0f);
        
        // 펌핑 애니메이션을 위한 타이머 (정적 변수로 선언)
        static int cruise_pump_timer = 0; 
        
        // ▼▼▼ [수정] 당근크루즈 작동 시 설정 속도를 "CC"로 표시 ▼▼▼
        if (longActive) {
            bool is_carrot_cruise = (*(s->sm))["carState"].getCarState().getCarrotCruise() > 0;
            if (is_carrot_cruise) {
                sprintf(cruise_speed, "CC");
            } else {
                sprintf(cruise_speed, "%d", (int)((s->scene.is_metric) ? v_cruise : v_cruise * KM_TO_MILE + 0.5));
            }
        } else {
            sprintf(cruise_speed, "--");        
        }
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
        
        if (strcmp(cruise_speed_last, cruise_speed) != 0) {
            strcpy(cruise_speed_last, cruise_speed);
            if(strcmp(cruise_speed, "--") != 0) {
                // 속도가 바뀌면 중앙 팝업 대신 펌핑 타이머 시작 (15프레임 동안 커짐)
                cruise_pump_timer = 5; 
            }
        }        
        // 펌핑 크기 계산 (기본 110, 타이머가 켜지면 최대 125까지 펌핑)
        float current_size = 110.0f;
        if (cruise_pump_timer > 0) {
            current_size += (cruise_pump_timer * 7.0f); // 타이머 * 6 만큼 커짐
            cruise_pump_timer--; // 매 프레임마다 줄어듦
        }

        // ▼▼▼ [수정] 크루즈 상태에서 엑셀(가스) 밟을 때 깜빡임 로직 ▼▼▼
        NVGcolor cruise_color = COLOR_WHITE; // 기본은 항상 흰색
        bool gas_pressed = (*(s->sm))["carState"].getCarState().getGasPressed();
        
        // 크루즈가 켜져 있고(longActive) + 엑셀을 밟고 있을 때(gas_pressed)
        if (longActive && gas_pressed) {
            // 다른 UI에서 쓰는 blink_timer(0~15)를 똑같이 써서 완벽한 동기화!
            if (blink_timer > 7) {
                cruise_color = COLOR_WHITE_ALPHA(0); // 투명하게 숨겨서 깜빡임 효과!
            }
        }
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

        // 테두리와 그림자(0.0f) 없이, 계산된 current_size와 cruise_color를 적용해 그리기
        ui_draw_text(s, cruise_x, cruise_y, cruise_speed, current_size, cruise_color, BOLD, 0.0f, 0.0f);

        // draw apply speed
        NVGcolor textColor = COLOR_GREEN;
        //NVGcolor white_color = COLOR_WHITE;
        char apply_speed_str[32];
        int apply_x = bx + 190;
        int apply_y = by + 30;

        if (apply_source.length()) {
            sprintf(apply_speed_str, "%d", (int)((s->scene.is_metric)?apply_speed:apply_speed * KM_TO_MILE + 0.5));
            textColor = COLOR_GREY;    // apply speed가 작동되면... 색을 바꾸자.
            ui_draw_text(s, apply_x, apply_y, apply_speed_str, 60, textColor, BOLD, 0.0, 0.0, COLOR_BLACK, COLOR_BLACK);
            ui_draw_text(s, apply_x, apply_y - 60, apply_source.toStdString().c_str(), 35, textColor, BOLD, 0.0, 0.0, COLOR_BLACK, COLOR_BLACK);
        }
		    else if(abs(cruiseTarget - v_cruise) > 0.5) {
            sprintf(apply_speed_str, "%d", (int)((s->scene.is_metric)?cruiseTarget: cruiseTarget * KM_TO_MILE + 0.5));
			ui_draw_text(s, apply_x, apply_y, apply_speed_str, 0, textColor, BOLD, 0.0, 0.0, COLOR_BLACK, COLOR_BLACK);
            ui_draw_text(s, apply_x, apply_y - 60, "eco", 0, textColor, BOLD, 0.0, 0.0, COLOR_BLACK, COLOR_BLACK);
		    }
        const SubMaster& sm = *(s->sm);

        // draw gap info
        char driving_mode_str[32] = "-";
        int driving_mode = myDrivingMode;// params.getInt("MyDrivingMode");
        NVGcolor mode_color = COLOR_BLUE_ALPHA(210);
        NVGcolor text_color = COLOR_WHITE;
        // Both AUTO and NORM use a steady ATC-enabled color.
        const bool atc_warning_color = atc_mode_background_yellow(atc_enabled);
        switch (driving_mode) {
        case 1: strcpy(driving_mode_str, tr("ECO").toStdString().c_str()); mode_color = COLOR_GREEN_ALPHA(210);  break;
        case 2: strcpy(driving_mode_str, tr("SAFE").toStdString().c_str()); mode_color = COLOR_ORANGE_ALPHA(210);  text_color = COLOR_WHITE;  break;
        case 3: strcpy(driving_mode_str, tr("NORM").toStdString().c_str());
                // Steady light yellow with ATC enabled, white otherwise.
                mode_color = atc_warning_color ? nvgRGBA(255, 228, 158, 210) : COLOR_WHITE_ALPHA(210);
                text_color = COLOR_BLACK; break;
        case 4: strcpy(driving_mode_str, tr("FAST").toStdString().c_str()); mode_color = COLOR_RED_ALPHA(210);  break;
        
        // AUTO background is steady: dark yellow with ATC enabled, green otherwise.
        // The three-second speed-change text pulse is unchanged.
        case 5:
            strcpy(driving_mode_str, tr("AUTO").toStdString().c_str());
            mode_color = atc_warning_color ? nvgRGBA(169, 118, 0, 210) : COLOR_GREEN_ALPHA(210);
            
            if (auto_blink_timer > 0) {
                auto_blink_timer--; // 매 프레임마다 숫자 1씩 감소
                if (auto_blink_timer % 10 < 5) {
                    text_color = COLOR_WHITE_ALPHA(0); // 글씨 투명도 0 (투명해짐 = 사라짐)
                } else {
                    text_color = COLOR_WHITE;          // 글씨 불투명 (다시 나타남)
                }
            } else {
                text_color = COLOR_WHITE;  // 평상시 글씨
            }
            break; 
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
            
        default: strcpy(driving_mode_str, tr("ERRM").toStdString().c_str()); break;
        }

        int dx = bx - 50;
        int dy = by + 175;
        ui_fill_rect(s->vg, { dx - 55, dy - 38, 110, 48 }, mode_color, 15, 2);
        ui_draw_text(s, dx, dy - 2, driving_mode_str, 32, text_color, BOLD);
        //if (strcmp(driving_mode_str, driving_mode_str_last)) ui_draw_text_a(s, dx, dy, driving_mode_str, 30, COLOR_WHITE, BOLD);
        strcpy(driving_mode_str_last, driving_mode_str);

        auto gps = (s->ublox_avaliable) ? sm["gpsLocationExternal"].getGpsLocationExternal() : sm["gpsLocation"].getGpsLocation();
        if (gps.getHasFix()) {
          ui_draw_text(s, dx, dy - 45, "GPS", 30, COLOR_WHITE, BOLD);
        }

        // 1. 기존 차간거리 팝업 애니메이션 처리 준비
        // =======================================================
        int gap = params.getInt("LongitudinalPersonality") + 1;
        dx = bx + 220;
        dy = by + 77;

        // =======================================================
        // 3. 차간거리 조절 시 팝업 애니메이션 (숫자 1~4)
        // =======================================================
        if (gap_last != gap) {
            //char anim_gap_str[32];
            //sprintf(anim_gap_str, "%d", gap);
            // 팝업 숫자도 일체감 있게 폰트 크기 60 적용
            //ui_draw_text_a(s, dx, dy, anim_gap_str, 60, COLOR_WHITE, BOLD);
        }
        gap_last = gap;

        // =======================================================
        // 4. 우측 차간거리 1~4단계 녹색 막대 표시 (기존 유지)
        // =======================================================
        dx = bx + 300 - 30;
        dy = by + 175 + 10;
        float ddy = 80 / 4.;
#ifdef __UI_TEST
        gap = 3;
#endif
        for (int i = 0; i < gap; i++) {
            ui_fill_rect(s->vg, { (int)(dx), (int)(dy - ddy*(i+1) + 2), (int)70, (int)ddy-2}, COLOR_WHITE_ALPHA(190), 4, 3, 0);
        }

        // =======================================================
        // 5. 기어박스 자리에 신호등 표시 (항상 표시, 미감지 시 투명)
        // =======================================================
        bool red_light = trafficState == 1;
        bool green_light = trafficState == 2;
        
        int tl_size_red = 270;
        int tl_size_green = 270;

        if(trafficState_carrot == 1) {
            red_light = true;
            tl_size_red *= 1.4; // 신호 감지 시 펌핑
        }
        else if(trafficState_carrot == 2) {
            green_light = true;
            tl_size_green *= 1.4;
        }

        int tl_x_red   = bx + 335; 
        int tl_y_red   = by + 67;  

        int tl_x_green = bx + 261; 
        int tl_y_green = by + 146; 

        // ▼ [수정] if 조건문을 삭제하여 신호등 아이콘이 '항상' 그려지도록 변경!
        // 켜진 불은 1.0f(100%), 꺼지거나 감지 안 된 상태는 0.1f(10%) 투명도로 적용
        float red_alpha = red_light ? 1.0f : 0.1f;
        float green_alpha = green_light ? 1.0f : 0.1f;

        ui_draw_image(s, { tl_x_red - tl_size_red / 2, tl_y_red - tl_size_red / 2, tl_size_red, tl_size_red }, "ic_traffic_red", red_alpha);
        ui_draw_image(s, { tl_x_green - tl_size_green / 2, tl_y_green - tl_size_green / 2, tl_size_green, tl_size_green }, "ic_traffic_green", green_alpha);

        // Independent observer evidence/action; keep the existing model icons.
        ui_draw_signal_assist(s, bx + 390, by + 146);
	
        dx = bx + 200;
        dy = by + 175;

#ifdef __UI_TEST
        active_carrot = 2;
#endif
        // ▼▼▼ [수정] 제한속도, 카메라, 방지턱, 턴 정보가 있을 때 파란색 APN 표시! ▼▼▼
        int xTurnInfo = 0;
        if ((*(s->sm)).alive("carrotMan")) {
            xTurnInfo = (*(s->sm))["carrotMan"].getCarrotMan().getXTurnInfo();
        }
        bool has_navi_decel = (nRoadLimitSpeed > 0 || xSpdLimit > 0 || cs_limit > 0 || xTurnInfo > 0);

        if (has_navi_decel) {
            ui_fill_rect(s->vg, { dx - 55, dy - 38, 110, 48 }, COLOR_BLUE_ALPHA(210), 15, 2);
            ui_draw_text(s, dx, dy, "APN", 35, COLOR_WHITE, BOLD);
        }
        else if (active_carrot >= 2) {
            ui_fill_rect(s->vg, { dx - 55, dy - 38, 110, 48 }, COLOR_WHITE_ALPHA(190), 15, 2);
            ui_draw_text(s, dx, dy, "APN", 35, COLOR_WHITE, BOLD);
        }
        else if (active_carrot >= 1) {
            ui_fill_rect(s->vg, { dx - 55, dy - 38, 110, 48 }, COLOR_WHITE_ALPHA(190), 15, 2);
            ui_draw_text(s, dx, dy, "APM", 35, COLOR_WHITE, BOLD);
        }
        
        // ▼▼▼ [수정] ROUTE 대신 Wi-Fi 연결 상태 표기 ▼▼▼
        bool is_wifi_connected = false;
        if (sm.alive("deviceState")) {
            auto network_type = sm["deviceState"].getDeviceState().getNetworkType();
            if (network_type == cereal::DeviceState::NetworkType::WIFI) {
                is_wifi_connected = true;
            }
        }

        if (is_wifi_connected) {
            ui_draw_text(s, dx, dy - 45, "Wi-Fi", 30, COLOR_WHITE, BOLD);
        }
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

#ifdef __UI_TEST
        active_carrot = 2;
        nRoadLimitSpeed = 30;
        xSpdLimit = 50;
        xSignType = 1;
#endif

        //if (active_carrot >= 2 || nGoPosDist > 0) {
        if (true) {
            dx = bx + 75;
            dy = by + 175;
            int disp_speed = 0;
            NVGcolor limit_color = COLOR_GREEN_ALPHA(210);
            
            // ▼▼▼ [수정] 4A3/4BE (CAN) 및 외부앱(App) 신호 종합하여 CAM/LIMIT 출력 ▼▼▼
            if (cam_detected) {
                float target_speed = (xSpdLimit > 0) ? xSpdLimit : display_limit;
                disp_speed = (int)(target_speed * ((s->scene.is_metric)?1:KM_TO_MILE) + 0.5);
                
                limit_color = COLOR_RED_ALPHA(190);
                ui_draw_text(s, dx, dy-45, "CAM", 30, COLOR_RED, BOLD);
            }
            else {
                // ▼▼▼ [수정] 차량 내비 화면 표시용 제한속도(4A3, 없으면 마지막 4BE 구역값)를 최우선 반영 ▼▼▼
                // 오토모드 실제 제어에는 영향을 주지 않으며 화면의 LIMIT 숫자만 바뀝니다. 없으면 앱 값.
                float target_speed = (display_limit > 0) ? display_limit : nRoadLimitSpeed;
                disp_speed = (int)(target_speed * ((s->scene.is_metric)?1.0:KM_TO_MILE) + 0.5);
                
                limit_color = COLOR_WHITE_ALPHA(190);
                ui_draw_text(s, dx, dy - 45, "LIMIT", 30, COLOR_WHITE, BOLD);
            }
            // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

            // 👇 지난번에 실수로 날아갔던 "박스 그리기"와 "숫자/- 출력" 코드 복구!
            ui_fill_rect(s->vg, { dx - 55, dy - 38, 110, 48 }, limit_color, 15, 2);
            
            if (disp_speed > 0) {
                ui_draw_text(s, dx, dy, QString::number(disp_speed).toStdString().c_str(), 40, COLOR_WHITE, BOLD);
            } else {
                ui_draw_text(s, dx, dy, "-", 40, COLOR_WHITE, BOLD);
            }
        }

        if (show_device_state) {
            char str[128];
            
            // 텍스트 정렬을 가로 중앙, 세로 아래로 설정 (우측 열 맞춤)
            nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
            
            // 레이아웃 위치 및 간격 설정
            dx = s->fb_w - 120;       
            dy = 340;                
            int label_y_gap = 65;    // 항목 이름(DISK)과 숫자(50%) 사이의 상하 간격
            int step_y = 130;        // 각 항목 그룹 사이의 간격

            // 1. CPU (온도) - 젤 위로 이동!
            NVGcolor cpu_color = (cpuTemp > 80) ? COLOR_RED : COLOR_WHITE; // 위험 시 깜빡임 없이 빨간색 고정
            ui_draw_text(s, dx, dy - label_y_gap, "CPU", 40, COLOR_WHITE, BOLD, 0.0f, 0.0f);
            sprintf(str, "%.0f\u00B0C", cpuTemp);
            ui_draw_text(s, dx, dy, str, 60, cpu_color, BOLD, 0.0f, 0.0f);

            // 2. DISK (디스크 사용량)
            dy += step_y;
            ui_draw_text(s, dx, dy - label_y_gap, "DISK", 40, COLOR_WHITE, BOLD, 0.0f, 0.0f);
            sprintf(str, "%.0f%%", 100 - freeSpace);
            ui_draw_text(s, dx, dy, str, 60, COLOR_WHITE, BOLD, 0.0f, 0.0f); 

            // 3. MEM (메모리 사용량)
            dy += step_y;
            NVGcolor mem_color = (memoryUsage > 85) ? COLOR_RED : COLOR_WHITE; // 위험 시 깜빡임 없이 빨간색 고정
            ui_draw_text(s, dx, dy - label_y_gap, "MEM", 40, COLOR_WHITE, BOLD, 0.0f, 0.0f); 
            sprintf(str, "%d%%", memoryUsage);
            ui_draw_text(s, dx, dy, str, 60, mem_color, BOLD, 0.0f, 0.0f);

            // 4. VOLT (차량 전압)
            dy += step_y;
            ui_draw_text(s, dx, dy - label_y_gap, "VOLT", 40, COLOR_WHITE, BOLD, 0.0f, 0.0f);
            sprintf(str, "%.1fV", voltage);
            ui_draw_text(s, dx, dy, str, 60, COLOR_WHITE, BOLD, 0.0f, 0.0f);
        }

        // ▼▼▼ 여기에 새 코드를 복사해서 붙여넣으세요 ▼▼▼
        bool lat_active = (*(s->sm))["carControl"].getCarControl().getLatActive();
        bool lat_enabled = (*(s->sm))["carState"].getCarState().getLatEnabled(); // ⬅️ 핸들 대기/활성 상태 가져오기!

        int steer_icon_size = 128;
        int steer_icon_x = s->fb_w - 120 - (steer_icon_size / 2); 
        int steer_icon_y = 45; 
        
        // 🎯 lat_active (조향 중) 이거나(||) lat_enabled (조향 대기) 일 때 아이콘 띄우기!
        if (lat_active || lat_enabled || longActive) {
            ui_draw_image(s, { steer_icon_x, steer_icon_y, steer_icon_size, steer_icon_size }, "ic_lfa_engaged", 1.0f);
        }
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
    }
    void drawDateTime(const UIState* s) {
        char str[128];
        // 시간표시 (목적지 안내 중에는 좌측 상단 내비 HUD와 겹치지 않도록 숨김)
        int show_datetime = params.getInt("ShowDateTime");
        if (show_datetime && nGoPosDist <= 0) {
            time_t now = time(nullptr);
            struct tm* local = localtime(&now);

            int x = 170;// s->fb_w - 300;
            int y = 120;// 150;
            int nav_y = y + 50;

            nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
            if (show_datetime == 1 || show_datetime == 2) {
                strftime(str, sizeof(str), "%H:%M", local);
                ui_draw_text(s, x, y, str, 100, COLOR_WHITE, BOLD, 3.0f, 8.0f);

            }
            if (show_datetime == 1 || show_datetime == 3) {
                //strftime(str, sizeof(str), "%m-%d-%a", local);
                const char* weekdays_ko[] = { "일", "월", "화", "수", "목", "금", "토" };
                strftime(str, sizeof(str), "%m-%d", local); // 날짜만 가져옴
                int weekday_index = local->tm_wday; // tm_wday: 0=일, 1=월, ..., 6=토
                snprintf(str + strlen(str), sizeof(str) - strlen(str), "(%s)", weekdays_ko[weekday_index]);

                ui_draw_text(s, x, y + 70, str, 60, COLOR_WHITE, BOLD, 3.0f, 8.0f);
                nav_y += 70;
            }
            if (false && szPosRoadName.size() > 0) {
                nvgTextAlign(s->vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BOTTOM);
                ui_draw_text(s, x, nav_y, szPosRoadName.toStdString().c_str(), 35, COLOR_WHITE, BOLD, 3.0f, 8.0f);
            }
        }
    }
    void drawConnInfo(const UIState* s) {
        int y = 10;
        int x = 30;
        if (false) {
            ui_draw_image(s, { x, y, 120, 54 }, "ic_scc2", 1.0f);
            x += 135;
        }
        if (active_carrot >= 2) {
            ui_draw_image(s, { x, y, 120, 54 }, "ic_apn", 1.0f);
            x += 135;
        }
        //else if (hda_speedLimit > 0 && hda_speedLimitDistance > 0) {
        //    ui_draw_image(s, { x, y, 120, 54 }, "ic_hda", 1.0f);
        //    x += 135;
        //}
        else if (active_carrot >= 1) {
            ui_draw_image(s, { x, y, 120, 54 }, "ic_apm", 1.0f);
            x += 135;
        }
        else if (false) {
            ui_draw_image(s, { x, y, 120, 54 }, "ic_hda", 1.0f);
            x += 135;
        }
        if (false) {
            ui_draw_image(s, { x, y, 240, 54 }, "ic_radartracks", 1.0f);
            x += (120 + 135);
        }
    }
    NVGcolor get_tpms_color(float tpms) {
        if (tpms < 5 || tpms > 60) // N/A
            return nvgRGBA(255, 255, 255, 220);
        if (tpms < 31)
            return nvgRGBA(255, 90, 90, 220);
        return nvgRGBA(255, 255, 255, 220);
    }

    const char* get_tpms_text(float tpms) {
        if (tpms < 5 || tpms > 60) return "  -";
        static char str[32];
        snprintf(str, sizeof(str), "%.0f", round(tpms));
        return str;
    }
    void drawTpms(const UIState* s) {
        nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
        SubMaster& sm = *(s->sm);
        auto car_state = sm["carState"].getCarState();

        int bx = (192 - 24) / 2 + UI_BORDER_SIZE + 10;
        int by = s->fb_h - 280 / 2 + 10;
        auto tpms = car_state.getTpms();
        float fl = tpms.getFl();
        float fr = tpms.getFr();
        float rl = tpms.getRl();
        float rr = tpms.getRr();
        ui_draw_text(s, bx - 90, by - 55, get_tpms_text(fl), 38, get_tpms_color(fl), BOLD);
        ui_draw_text(s, bx + 90, by - 55, get_tpms_text(fr), 38, get_tpms_color(fr), BOLD);
        ui_draw_text(s, bx - 90, by + 80, get_tpms_text(rl), 38, get_tpms_color(rl), BOLD);
        ui_draw_text(s, bx + 90, by + 80, get_tpms_text(rr), 38, get_tpms_color(rr), BOLD);
    }
    void drawTpms2(const UIState* s) {
        nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
        SubMaster& sm = *(s->sm);
        auto car_state = sm["carState"].getCarState();

        int bx = s->fb_w - 125;
        int by = 130;
        auto tpms = car_state.getTpms();
        float fl = tpms.getFl();
        float fr = tpms.getFr();
        float rl = tpms.getRl();
        float rr = tpms.getRr();
#ifdef __UI_TEST
        fl = fr = rl = rr = 29;
#endif
        int dw = 80;
        ui_draw_text(s, bx - dw, by - 55, get_tpms_text(fl), 40, get_tpms_color(fl), BOLD);
        ui_draw_text(s, bx + dw, by - 55, get_tpms_text(fr), 40, get_tpms_color(fr), BOLD);
        ui_draw_text(s, bx - dw, by + 70, get_tpms_text(rl), 40, get_tpms_color(rl), BOLD);
        ui_draw_text(s, bx + dw, by + 70, get_tpms_text(rr), 40, get_tpms_color(rr), BOLD);
    }
    void drawTpms3(const UIState* s) {
      nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
      SubMaster& sm = *(s->sm);
      auto car_state = sm["carState"].getCarState();

      int bx = s->fb_w - 125;
      int by = s->fb_h - 280 / 2 + 15;

      // ▼▼▼ [추가] TPMS 중앙에 자동차 아이콘 그리기 ▼▼▼
      int car_size = 180; 
      
      // bx, by를 중심으로 이미지가 오도록 좌표 계산
      int car_x = bx - (car_size / 2);
      int car_y = by - (car_size / 2) - 5; 
      
      // Independent door-open warning: red 0.5s, white 0.5s.
      // Keep PR #34's four-door detection; restart the blink in red each time a door opens.
      const bool door_open_any = car_state.getDoorOpenAny();
      static bool was_door_open = false;
      static double door_open_start_s = 0.0;
      const double now_s = double(nanos_monotonic()) / 1e9;
      if (door_open_any && !was_door_open) {
        door_open_start_s = now_s;
      }
      was_door_open = door_open_any;
      const bool show_red_door_icon = door_open_any &&
                                      (std::fmod(now_s - door_open_start_s, 1.0) < 0.5);
      ui_draw_image(s, { car_x, car_y, car_size, car_size },
                    show_red_door_icon ? "ic_car_door_open" : "ic_car", 1.0f);
      // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

      auto tpms = car_state.getTpms();
      float fl = tpms.getFl();
      float fr = tpms.getFr();
      float rl = tpms.getRl();
      float rr = tpms.getRr();
#ifdef __UI_TEST
      fl = fr = rl = rr = 29;
#endif
      int dw = 80;
      ui_draw_text(s, bx - dw, by - 55, get_tpms_text(fl), 40, get_tpms_color(fl), BOLD);
      ui_draw_text(s, bx + dw, by - 55, get_tpms_text(fr), 40, get_tpms_color(fr), BOLD);
      ui_draw_text(s, bx - dw, by + 70, get_tpms_text(rl), 40, get_tpms_color(rl), BOLD);
      ui_draw_text(s, bx + dw, by + 70, get_tpms_text(rr), 40, get_tpms_color(rr), BOLD);
    }

    void makeDeviceInfo(const UIState* s) {
#ifdef WSL2
        return;
#endif
        SubMaster& sm = *(s->sm);
        
        // 1. deviceState가 없으면 그냥 종료 (안전장치)
        if (!sm.alive("deviceState")) return;

        auto deviceState = sm["deviceState"].getDeviceState();
        freeSpace = deviceState.getFreeSpacePercent();
        memoryUsage = deviceState.getMemoryUsagePercent();
        
        const auto cpuTempC = deviceState.getCpuTempC();
        const auto cpuUsagePercent = deviceState.getCpuUsagePercent();
        
        // 2. sizeof 대신 .size() 사용 & 누적 변수 매번 0으로 초기화 필수!
        int size = cpuTempC.size();
        cpuTemp = 0.0f; // 초기화 안 하면 온도가 무한대로 더해집니다!
        if (size > 0) {
            for (int i = 0; i < size; i++) {
                cpuTemp += cpuTempC[i];
            }
            cpuTemp /= static_cast<float>(size);
        }
        
        size = cpuUsagePercent.size();
        cpuUsage = 0.0f; // 초기화
        if (size > 0) {
            int cpu_size = 0;
            for (cpu_size = 0; cpu_size < size; cpu_size++) {
                if (cpuUsagePercent[cpu_size] <= 0) break;
                cpuUsage += cpuUsagePercent[cpu_size];
            }
            if (cpu_size > 0) cpuUsage /= cpu_size;
        }

        // 3. peripheralState 안전장치
        if (sm.alive("peripheralState")) {
            auto peripheralState = sm["peripheralState"].getPeripheralState();
            voltage = peripheralState.getVoltage() / 1000.0;
        }
    }

    void drawDeviceInfo(const UIState* s) {
#ifdef WSL2
        return;
#endif
        makeDeviceInfo(s);
        if (params.getInt("ShowDebugUI") == 0) return;

        nvgTextAlign(s->vg, NVG_ALIGN_RIGHT | NVG_ALIGN_TOP);
        QString str = "";
        str.sprintf("MEM:%d%% DISK:%.0f%% CPU:%.0f%%,%.0f\u00B0C", memoryUsage, freeSpace, cpuUsage, cpuTemp);
        NVGcolor top_right_color = (cpuTemp > 85.0 || memoryUsage > 85.0) ? COLOR_ORANGE : COLOR_WHITE;
		ui_draw_text(s, s->fb_w - 10, 2, str.toStdString().c_str(), 30, top_right_color, BOLD, 3.0f, 1.0f);
    }

};
#if 0
#include "msgq/visionipc/visionipc_server.h"
#include <QImage>
#include <QPainter>
#include <QPainterPath> // 추가

class MapRenderer {
public:
    MapRenderer() : image_data(WIDTH* HEIGHT * 4) { initialize(); }

    void initialize() {
        const int NUM_VIPC_BUFFERS = 4;

        vipc_server = std::make_unique<VisionIpcServer>("navd");
        vipc_server->create_buffers(VisionStreamType::VISION_STREAM_MAP, NUM_VIPC_BUFFERS, WIDTH, HEIGHT);
        vipc_server->start_listener();
    }

    void render(QPointF nav_path_vertex_xy[], int vertex_count) {
        // QImage 생성 및 초기화
        QImage image(WIDTH, HEIGHT, QImage::Format_RGBA8888); // RGBA 형식
        image.fill(Qt::black); // 검정 배경

        QPainter painter(&image);
        painter.setPen(QPen(Qt::white, 15)); // 경로 색상 및 두께 설정
        painter.setRenderHint(QPainter::Antialiasing, true);

        // 경로 그리기
        if (vertex_count > 2) {
            QPainterPath path;
            path.moveTo(nav_path_vertex_xy[0].x() * pixels_per_meter + WIDTH / 2.0,
                nav_path_vertex_xy[0].y() * pixels_per_meter + HEIGHT / 2.0);
            for (int i = 1; i < vertex_count; ++i) {
                path.lineTo(nav_path_vertex_xy[i].x() * pixels_per_meter + WIDTH / 2.0,
                    nav_path_vertex_xy[i].y() * pixels_per_meter + HEIGHT / 2.0);
            }
            painter.drawPath(path);
        }
        painter.end();

        // QImage 데이터를 NanoVG에 전달
        memcpy(image_data.data(), image.bits(), WIDTH * HEIGHT * 4); // RGBA 크기
    }

    bool publish() {
        double cur_t = millis_since_boot();
        if (cur_t > vipc_sent_t + 500) {
            vipc_sent_t = cur_t;

            // Vision IPC 버퍼에 데이터 전송
            VisionBuf* buf = vipc_server->get_buffer(VisionStreamType::VISION_STREAM_MAP);

            uint8_t* dst = (uint8_t*)buf->addr;
            memset(dst, 128, buf->len); // 초기화

            for (int i = 0; i < WIDTH * HEIGHT; i++) {
                dst[i] = image_data[i * 4]; // R 값을 사용하여 grayscale 변환
            }

            VisionIpcBufExtra extra = {
                .frame_id = frame_id,
                .timestamp_sof = nanos_since_boot(),
                .timestamp_eof = nanos_since_boot(),
                .valid = true
            };
            vipc_server->send(buf, &extra);
            frame_id++;
            return true;
        }
        return false;
    }

    void test_draw(NVGcontext* vg) {
        static int tex_id = -1; // 텍스처 ID 저장
        if (tex_id == -1) {
            tex_id = nvgCreateImageRGBA(vg, WIDTH, HEIGHT, 0, image_data.data());
        }
        else {
            // 텍스처 업데이트
            nvgUpdateImage(vg, tex_id, image_data.data());
        }

        // 텍스처를 화면에 그리기
        float x_offset = 200;
        float y_offset = 200;
        NVGpaint img_paint = nvgImagePattern(vg, x_offset, y_offset, WIDTH, HEIGHT, 0, tex_id, 1.0f);
        nvgBeginPath(vg);
        nvgRect(vg, x_offset, y_offset, WIDTH, HEIGHT); // 텍스처를 그릴 영역
        nvgFillPaint(vg, img_paint);
        nvgFill(vg);
    }

private:
    std::unique_ptr<VisionIpcServer> vipc_server;
    uint32_t frame_id = 0;
    double vipc_sent_t = 0.0;
    float pixels_per_meter = 0.5f; // 픽셀 단위 조정
    const int HEIGHT = 256, WIDTH = 256;
    std::vector<unsigned char> image_data;
};
#endif

DrawPlot drawPlot;
DrawCarrot drawCarrot;
BlindSpotDrawer drawBlindSpot;
PathDrawer drawPath;
LaneLineDrawer drawLaneLine;
PathEndDrawer drawPathEnd;
DesireDrawer drawDesire;
TurnInfoDrawer drawTurnInfo;
TrafficEventDrawer drawTrafficEvent;

OnroadAlerts::Alert alert;
NVGcolor alert_color;

//MapRenderer mapRenderer;

void ui_draw(UIState *s, ModelRenderer* model_renderer, int w, int h) {
  _model = model_renderer;
  if (s->fb_w != w || s->fb_h != h) {
    ui_resize(s, w, h);
  }
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  nvgBeginFrame(s->vg, s->fb_w, s->fb_h, 1.0f);
  nvgScissor(s->vg, 0, 0, s->fb_w, s->fb_h);

  //nvgFontSize(s->vg, 170);
  //nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_MIDDLE);
  //ui_draw_text(s, 500, 500, "Carrot", 100, COLOR_GREEN, BOLD);
  Params params;
  bool draw_carrot = drawCarrot.updateState(s);
  drawCarrot.drawNaviPath(s);
  static float pathDrawSeq = 0.0;
  int show_lane_info = params.getInt("ShowLaneInfo");
  if(show_lane_info >= 0) drawPath.draw(s, pathDrawSeq);
  drawLaneLine.draw(s, show_lane_info);
  if (params.getInt("ShowPathEnd") > 0) drawPathEnd.draw(s);

  int path_x = drawPathEnd.getPathX();
  int path_y = drawPathEnd.getPathY();
  drawDesire.draw(s, path_x, path_y - 135);
  

  drawPlot.draw(s);

  drawBlindSpot.draw(s);

  if(draw_carrot)
    drawCarrot.drawRadarInfo(s);

  drawCarrot.drawHud(s);

  drawCarrot.drawDebug(s);
  drawCarrot.drawDateTime(s);
  //drawCarrot.drawConnInfo(s);
  drawCarrot.drawDeviceInfo(s);
  int show_tpms = params.getInt("ShowTpms");
  switch (show_tpms) {
  case 0: break;
  case 1:
    drawCarrot.drawTpms2(s);
    break;
  case 2:
    drawCarrot.drawTpms3(s);
    break;
  case 3:
    drawCarrot.drawTpms2(s);
    drawCarrot.drawTpms3(s);
    break;
  }

  drawTurnInfo.draw(s);
  drawTrafficEvent.draw(s, drawTurnInfo.traffic_event_anchor);

  // ==========================================================
  // ▼ [후진 변속 시 전체 화면 블랙아웃(음영) 처리] (유저님 오리지널 안전 버전!)
  // ==========================================================
  SubMaster& sm = *(s->sm);
  if (sm.alive("carState")) {
      auto gear = sm["carState"].getCarState().getGearShifter();
      
      // 기어가 후진(R)일 경우
      if (gear == cereal::CarState::GearShifter::REVERSE) {
          nvgBeginPath(s->vg);
          nvgRect(s->vg, 0, 0, s->fb_w, s->fb_h); 
          nvgFillColor(s->vg, nvgRGBA(0, 0, 0, 180)); 
          nvgFill(s->vg);
      }
  }
  // ==========================================================
	
  ui_draw_text_a2(s);
  ui_draw_alert(s);

#if 0
  if (drawCarrot.nav_path_vertex_count > 1) {
      mapRenderer.render(drawCarrot.nav_path_vertex_xy, drawCarrot.nav_path_vertex_count);
      mapRenderer.publish();
      mapRenderer.test_draw(s->vg);
  }
#endif
  nvgResetScissor(s->vg);
  nvgEndFrame(s->vg);
  glDisable(GL_BLEND);
}

class BorderDrawer {
protected:
    float   a_ego_width = 0.0;
    float steering_angle_pos = 0.0;
    NVGcolor get_tpms_color(float tpms) {
        if (tpms < 5 || tpms > 60) // N/A
            return COLOR_GREEN;
        if (tpms < 31)
            return COLOR_RED;
        return COLOR_GREEN;
    }

    const char* get_tpms_text(float tpms) {
        if (tpms < 5 || tpms > 60) return "-";
        static char str[32];
        snprintf(str, sizeof(str), "%.0f", round(tpms));
        return str;
    }
public:
    void drawTpms(UIState* s, int w, int h) {
        NVGcontext* vg = s->vg_border;
        nvgTextAlign(vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
        SubMaster& sm = *(s->sm);
        if (!sm.alive("carState")) return;
        auto car_state = sm["carState"].getCarState();

        auto tpms = car_state.getTpms();
        float fl = tpms.getFl();
        float fr = tpms.getFr();
        float rl = tpms.getRl();
        float rr = tpms.getRr();

        //fl = fr = rl = rr = 29;
        //fl = fr = 40;
        ui_draw_text_vg(vg, 25, 30, get_tpms_text(fl), 30, get_tpms_color(fl), BOLD, 3);
        ui_draw_text_vg(vg, w - 25, 30, get_tpms_text(fr), 30, get_tpms_color(fr), BOLD, 3);
        ui_draw_text_vg(vg, 25, h, get_tpms_text(rl), 30, get_tpms_color(rl), BOLD, 3);
        ui_draw_text_vg(vg, w - 25, h, get_tpms_text(rr), 30, get_tpms_color(rr), BOLD, 3);
    }
    void draw(UIState *s, int w, int h, NVGcolor bg, NVGcolor bg_long) {
        NVGcontext* vg = s->vg_border;

        ui_fill_rect(vg, { 0,0, w, h / 2  - 100}, bg, 15);
        ui_fill_rect(vg, { 0, h / 2 + 100, w, h }, bg_long, 15);

        const SubMaster& sm = *(s->sm);
        auto car_state = sm["carState"].getCarState();

        // Border indicators represent vehicle lamps, never navigation/ATC intent.
        // On CAN-FD cars with raw feedback, mirror the actual lamp phase.
        // If that feedback is invalid, do not synthesize a lamp indication.
        bool left_lamp_on = false;
        bool right_lamp_on = false;
        if (sm.alive("carState") && sm.valid("carState")) {
            if (car_state.getBlinkerLampMonitorAvailable()) {
                if (car_state.getBlinkerLampFeedbackValid()) {
                    left_lamp_on = car_state.getLeftBlinkerLampRaw();
                    right_lamp_on = car_state.getRightBlinkerLampRaw();
                }
            } else {
                // Legacy vehicles only expose the held lamp-derived state.
                left_lamp_on = car_state.getLeftBlinker() && _blinker_pulse;
                right_lamp_on = car_state.getRightBlinker() && _blinker_pulse;
            }
        }
        ui_fill_rect(vg, {w - 50, h/2 - 95, 50, 190}, right_lamp_on ? COLOR_ORANGE : COLOR_BLACK, 15);
        ui_fill_rect(vg, {0, h/2 - 95, 50, 190}, left_lamp_on ? COLOR_ORANGE : COLOR_BLACK, 15);
        float a_ego = car_state.getAEgo();

        // ▼▼▼ [수정 전 원래 코드 - 지워주세요] ▼▼▼
        // a_ego_width = a_ego_width * 0.5 + (w * std::abs(a_ego) / 4.0) * 0.5;
        // ui_fill_rect(vg, { w/2 - (int)(a_ego_width / 2), h - 30, (int)a_ego_width, 30 }, (a_ego >= 0)? COLOR_YELLOW : COLOR_RED, 15);

        // ▼▼▼ [수정 후 새 코드] 감속(음수) 시에만 막대가 커지고, 빨간색 고정! ▼▼▼
        float target_width = (a_ego < 0) ? (w * std::abs(a_ego) / 4.0f) : 0.0f;
        a_ego_width = a_ego_width * 0.5f + target_width * 0.5f;

        if (a_ego_width > 1.0f) {
            ui_fill_rect(vg, { w/2 - (int)(a_ego_width / 2), h - 30, (int)a_ego_width, 30 }, COLOR_RED_ALPHA(190), 15);
        }
        // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
		
        steering_angle_pos = steering_angle_pos * 0.5 + (w / 2. - w / 2. * car_state.getSteeringAngleDeg() / 90) * 0.5;
        int x_st = (int)steering_angle_pos - 50;
        int x_ed = (int)steering_angle_pos + 50;
        if (x_st < 0) x_st = 0;
        if (x_ed < 50) x_ed = 50;
        if (x_st > w - 50) x_st = w - 50;
        if (x_ed > w) x_ed = w;
        ui_fill_rect(vg, { x_st, 0, x_ed - x_st, 30 }, COLOR_ORANGE, 15);


        char top[256] = "", top_left[256] = "", top_right[256] = "";
        char bottom[256] = "", bottom_left[256] = "", bottom_right[256] = "";

        Params params = Params();
        QString str;

        // top
        str = QString::fromStdString(car_state.getLogCarrot());
        sprintf(top, "%s", str.toStdString().c_str());
        // top_right
        const auto live_delay = sm["liveDelay"].getLiveDelay();
        const auto live_torque_params = sm["liveTorqueParameters"].getLiveTorqueParameters();
        const auto live_params = sm["liveParameters"].getLiveParameters();
        str.sprintf("LD[%.0f%%,%.2f],LT[%.0f%%,%s](%.2f/%.2f), SR(%.1f,%.1f)",
            (float)live_delay.getCalPerc(), live_delay.getLateralDelay(),
            (float)live_torque_params.getCalPerc(), live_torque_params.getLiveValid() ? "ON" : "OFF",
            live_torque_params.getLatAccelFactorFiltered(), live_torque_params.getFrictionCoefficientFiltered(),
            live_params.getSteerRatio(), params.getFloat("CustomSR")/10.0);
        sprintf(top_right, "%s", str.toStdString().c_str());

        //top_left
        QString carName = QString::fromStdString(params.get("CarName"));
        bool longitudinal_control = sm["carParams"].getCarParams().getOpenpilotLongitudinalControl();
        if (params.getInt("HyundaiCameraSCC") > 0) {
            carName += "(CAMERA SCC)";
        }
        else if (longitudinal_control) {
            carName += " - OP Long";
        }
        QString NNFFModelName = QString::fromStdString(params.get("NNFFModelName"));
        if (NNFFModelName.length() > 0) {
            carName += ",NNFF";
        }
        sprintf(top_left, "%s", carName.toStdString().c_str());

        // bottom
        const auto lat_plan = sm["lateralPlan"].getLateralPlan();
        str = lat_plan.getLatDebugText().cStr();
        strcpy(bottom, str.toStdString().c_str());

        // bottom_left
        QString gitBranch = QString::fromStdString(params.get("GitBranch"));
        QString drivingModelName = QString::fromStdString(params.get("DrivingModelName"));

        // 👇 [이 부분 추가!] 화면에 그리기 전에 (Installing...) 꼬리표가 있으면 잘라냅니다.
        if (drivingModelName.endsWith(" (Installing...)")) {
            drivingModelName.chop(16);
        }

        if (drivingModelName.isEmpty()) {
            drivingModelName = DEFAULT_MODEL_NAME;
        }
        sprintf(bottom_left, "%s (%s)", gitBranch.toStdString().c_str(), drivingModelName.toStdString().c_str());

        // bottom_right
        Params params_memory = Params("/dev/shm/params");
        if (false && carrot_man_debug[0] != 0 && params.getInt("ShowDebugUI") > 0) {
            strcpy(bottom_right, carrot_man_debug);
        }
        else {
            QString ipAddress = QString::fromStdString(params_memory.get("NetworkAddress"));
            //extern QString gitBranch;
            sprintf(bottom_right, "%s", ipAddress.toStdString().c_str());
        }

        int text_margin = 30;
        // top
        nvgTextAlign(vg, NVG_ALIGN_CENTER | NVG_ALIGN_TOP);
        ui_draw_text_vg(vg, w / 2, 0, top, 30, COLOR_WHITE, BOLD);
        // top left
        nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_TOP);
        ui_draw_text_vg(vg, text_margin, 0, top_left, 30, COLOR_WHITE, BOLD);
        // top right
        nvgTextAlign(vg, NVG_ALIGN_RIGHT | NVG_ALIGN_TOP);
        ui_draw_text_vg(vg, w - text_margin, 0, top_right, 30, COLOR_WHITE, BOLD);
        // bottom
        //nvgTextAlign(vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
        //ui_draw_text_vg(vg, w / 2, h, bottom, 30, COLOR_WHITE, BOLD);
        // bottom left
        nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_BOTTOM);
        ui_draw_text_vg(vg, text_margin, h, bottom_left, 30, COLOR_WHITE, BOLD);
        // bottom right
        nvgTextAlign(vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BOTTOM);
        ui_draw_text_vg(vg, w- text_margin, h, bottom_right, 30, COLOR_WHITE, BOLD);

        //drawTpms(s, w, h);
    }
};
NVGcolor QColorToNVGcolor(const QColor& color) {
    return nvgRGBAf(color.redF(), color.greenF(), color.blueF(), color.alphaF());
}
BorderDrawer borderDrawer;
void ui_draw_border(UIState* s, int w, int h, QColor bg, QColor bg_long) {

    if (s->vg_border == nullptr) {
        s->vg_border = nvgCreate(NVG_ANTIALIAS | NVG_STENCIL_STROKES | NVG_DEBUG);
        std::pair<const char*, const char*> fonts[] = {
            {"KaiGenGothicKR-Bold", "../assets/addon/font/KaiGenGothicKR-Bold.ttf"},
        };
        for (auto [name, file] : fonts) {
            int font_id = nvgCreateFont(s->vg_border, name, file);
            assert(font_id >= 0);
        }
    }
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glViewport(0, 0, w, h);
    nvgBeginFrame(s->vg_border, w, h, 1.0f);
	nvgScissor(s->vg_border, 0, 0, w, h);

    borderDrawer.draw(s, w, h, QColorToNVGcolor(bg), QColorToNVGcolor(bg_long));

    nvgResetScissor(s->vg_border);
    nvgEndFrame(s->vg_border);
    glDisable(GL_BLEND);
}
void ui_draw_alert(UIState* s) {
    if (alert.size != cereal::SelfdriveState::AlertSize::NONE) {
        alert_color = COLOR_ORANGE;
        nvgTextAlign(s->vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
        ui_draw_text(s, s->fb_w / 2, s->fb_h - 300, alert.text1.toStdString().c_str(), 100, alert_color, BOLD, 3.0f, 8.0f);
        ui_draw_text(s, s->fb_w / 2, s->fb_h - 200, alert.text2.toStdString().c_str(), 70, alert_color, BOLD, 3.0f, 8.0f);
    }
}
void ui_update_alert(const OnroadAlerts::Alert& a) {
    //alert_color = nvgRGBA(color.red(), color.green(), color.blue(), color.alpha());
    //printf("r=%d, g=%d, b=%d\n", color.red(), color.green(), color.blue());
    alert = a;
}

void ui_nvg_init(UIState *s) {
  // on EON, we enable MSAA
  //s->vg = Hardware::EON() ? nvgCreate(0) : nvgCreate(NVG_ANTIALIAS | NVG_STENCIL_STROKES | NVG_DEBUG);
  s->vg = nvgCreate(NVG_ANTIALIAS | NVG_STENCIL_STROKES | NVG_DEBUG);
  assert(s->vg);

  // init fonts
  std::pair<const char *, const char *> fonts[] = {
      //{"sans-regular", "../assets/fonts/opensans_regular.ttf"},
      //{"sans-semibold", "../assets/fonts/opensans_semibold.ttf"},
      //{"sans-bold", "../assets/fonts/opensans_bold.ttf"},
      //{"KaiGenGothicKR-Normal", "../assets/addon/font/KaiGenGothicKR-Normal.ttf"},
      //{"KaiGenGothicKR-Medium", "../assets/addon/font/KaiGenGothicKR-Medium.ttf"},
      {"KaiGenGothicKR-Bold", "../assets/addon/font/KaiGenGothicKR-Bold.ttf"},
      //{"Inter-Bold", "../assets/fonts/Inter-Bold.ttf"},
  };
  for (auto [name, file] : fonts) {
    int font_id = nvgCreateFont(s->vg, name, file);
    assert(font_id >= 0);
  }
  // init images
  std::vector<std::pair<const char *, const char *>> images = {
  {"ic_lane_change_l", "../assets/images/lane_change_l.png"},
  {"ic_lane_change_r", "../assets/images/lane_change_r.png"},
  {"ic_lane_change_inhibit", "../assets/images/lane_change_inhibit.png"},
  {"ic_lane_change_steer", "../assets/images/lane_change_steer.png"},
  {"ic_bsd_l", "../assets/images/bsd_l.png"},
  {"ic_bsd_r", "../assets/images/bsd_r.png"},
  {"ic_turn_l", "../assets/images/turn_l.png"},
  {"ic_turn_r", "../assets/images/turn_r.png"},
  {"ic_turn_u", "../assets/images/turn_u.png"},
  {"ic_blinker_l", "../assets/images/blink_l.png"},
  {"ic_blinker_r", "../assets/images/blink_r.png"},
  {"ic_speed_bg", "../assets/images/speed_bg.png"},
  {"ic_traffic_green", "../assets/images/traffic_green.png"},
  {"ic_traffic_red", "../assets/images/traffic_red.png"},
  {"ic_tire", "../assets/images/img_tire.png"},
  {"ic_road_speed", "../assets/images/road_speed.png"},
  {"ic_speed_bump", "../assets/images/speed_bump.png"},
  {"ic_nda", "../assets/images/img_nda.png"},
  {"ic_navi","../assets/images/img_navi.png"},
  {"ic_scc2", "../assets/images/img_scc2.png"},
  {"ic_radartracks", "../assets/images/img_radartracks.png"},
  {"ic_apm", "../assets/images/img_apm.png"},
  {"ic_apn", "../assets/images/img_apn.png"},
  {"ic_hda", "../assets/images/img_hda.png"},
  {"ic_navi_point", "../assets/images/navi_point.png"},
  {"ic_lfa_engaged", "../assets/images/LFA_Engaged.png"},
  {"ic_car", "../assets/images/car.png"}, // 자동차 아이콘 등록
  {"ic_car_door_open", "../assets/images/car_door_open.png"}, // 도어 열림 시 빨간색 아이콘
  {"ic_speed_cam", "../assets/images/speed_cam.png"}, // 과속카메라 아이콘 등록

  };
  for (auto [name, file] : images) {
    s->images[name] = nvgCreateImage(s->vg, file, 1);
    assert(s->images[name] != 0);
  }
}
void ui_resize(UIState *s, int width, int height) {
  s->fb_w = width;
  s->fb_h = height;
}

#include "selfdrive/ui/carrot.moc"
