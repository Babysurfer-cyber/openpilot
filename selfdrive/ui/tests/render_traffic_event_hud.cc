// Offscreen screenshots of the traffic event (돌발정보) HUD, drawn by the same
// traffic_event_hud::draw() that carrot.cc calls, through NanoVG on EGL/GLES3 (Mesa works).
// The neighboring HUDs (SafeGuiding bar, stock-navigation ATC box, TBT panel) are redrawn here
// from their layout constants in a simplified form, only to show the placement.
//
// Build and run from the repository root (writes PPM files into the given folder):
//   gcc -c -O1 -Ithird_party/nanovg third_party/nanovg/nanovg.c -o /tmp/nanovg.o
//   g++ -std=c++17 -I. -Ithird_party/nanovg selfdrive/ui/tests/render_traffic_event_hud.cc /tmp/nanovg.o \
//       -lEGL -lGLESv2 -lm -o /tmp/render_traffic_event_hud
//   EGL_PLATFORM=surfaceless /tmp/render_traffic_event_hud /tmp/out
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "nanovg.h"
#define NANOVG_GLES3_IMPLEMENTATION
#include "nanovg_gl.h"
#include "nanovg_gl_utils.h"

#include "selfdrive/ui/traffic_event_hud_draw.h"
#include "selfdrive/ui/vehicle_navi_hud.h"

namespace hud = traffic_event_hud;

static const char *FONT = "KaiGenGothicKR-Bold";
static const int W = 1260, H = 320;  // top-left part of the 2160 x 1080 onroad frame

static void die(const char *what) {
  std::fprintf(stderr, "%s failed\n", what);
  std::exit(1);
}

static void box(NVGcontext *vg, const hud::Rect &r) {
  nvgBeginPath(vg);
  nvgRoundedRect(vg, r.x, r.y, r.w, r.h, 30);
  nvgFillColor(vg, nvgRGBA(0, 0, 0, 120));
  nvgFill(vg);
  nvgStrokeWidth(vg, 2);
  nvgStrokeColor(vg, nvgRGBA(255, 255, 255, 255));
  nvgStroke(vg);
}

static void background(NVGcontext *vg) {
  nvgBeginPath(vg);
  nvgRect(vg, 0, 0, W, H);
  nvgFillPaint(vg, nvgLinearGradient(vg, 0, 0, 0, H, nvgRGB(96, 116, 140), nvgRGB(70, 74, 78)));
  nvgFill(vg);
  // The current-speed number at fb_w / 2 = 1080 (160 px), as in drawHud.
  nvgTextAlign(vg, NVG_ALIGN_CENTER | NVG_ALIGN_BOTTOM);
  nvgFontFace(vg, FONT);
  nvgFontSize(vg, 160);
  nvgFillColor(vg, nvgRGBA(255, 255, 255, 255));
  nvgText(vg, 1080, 206, "100", nullptr);
  nvgFontSize(vg, 40);
  nvgText(vg, 1080, 251, "km/h", nullptr);
}

// SafeGuiding bar (route_progress / carrot.cc geometry), simplified congestion colors.
static void safe_bar(NVGcontext *vg) {
  box(vg, {vehicle_navi_hud::SAFE_BAR_X, vehicle_navi_hud::SAFE_BAR_Y, 640, vehicle_navi_hud::SAFE_BAR_H});
  const float bx = 57, by = 67, bw = 566, bh = 20;
  nvgBeginPath(vg);
  nvgRoundedRect(vg, bx, by, bw, bh, 8);
  nvgFillColor(vg, nvgRGBA(191, 191, 191, 130));
  nvgFill(vg);
  const struct { float a, b; NVGcolor c; } segs[] = {
    {0, 300, nvgRGB(0, 169, 104)}, {300, 520, nvgRGB(247, 184, 58)}, {520, 700, nvgRGB(235, 80, 75)}, {700, 1000, nvgRGB(0, 169, 104)}};
  for (const auto &s : segs) {
    nvgBeginPath(vg);
    nvgRect(vg, bx + bw * s.a / 1000, by, bw * (s.b - s.a) / 1000, bh);
    nvgFillColor(vg, s.c);
    nvgFill(vg);
  }
  for (float m : {100.0f, 200.0f}) {
    nvgBeginPath(vg);
    nvgRect(vg, bx + bw * m / 1000 - 1.5f, by - 25, 3, bh + 27);
    nvgFillColor(vg, nvgRGBA(255, 255, 255, 255));
    nvgFill(vg);
  }
  nvgTextAlign(vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BASELINE);
  hud::draw_text(vg, bx + bw, by - 11, "1km", 22, nvgRGBA(255, 255, 255, 255), FONT, 2.0f);
}

// Stock-navigation ATC box (vehicle_navi_hud geometry): left turn arrow and its distance.
static void stock_box(NVGcontext *vg, int turn_image) {
  using namespace vehicle_navi_hud;
  box(vg, {BOX_X, BOX_Y, BOX_W, BOX_H});
  const int x = icon_x(TURN_L), y = BOX_Y + (BOX_H - ICON_SIZE) / 2;
  nvgBeginPath(vg);
  nvgRect(vg, x, y, ICON_SIZE, ICON_SIZE);
  nvgFillPaint(vg, nvgImagePattern(vg, x, y, ICON_SIZE, ICON_SIZE, 0, turn_image, 1.0f));
  nvgFill(vg);
  nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
  hud::draw_text(vg, TEXT_X, BOX_Y + BOX_H / 2, "350 m", 50, nvgRGBA(255, 255, 255, 255), FONT);
}

// CarrotNavi compact TBT panel during destination guidance (only its outline and a turn).
static void tbt_panel(NVGcontext *vg, int turn_image) {
  box(vg, {20, 24, 640, 253});
  nvgBeginPath(vg);
  nvgRect(vg, 60, 40, 128, 128);
  nvgFillPaint(vg, nvgImagePattern(vg, 60, 40, 128, 128, 0, turn_image, 1.0f));
  nvgFill(vg);
  nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
  hud::draw_text(vg, 220, 80, "350m", 70, nvgRGBA(255, 255, 255, 255), FONT);
  hud::draw_text(vg, 220, 150, "도착시간  14:25", 40, nvgRGBA(255, 255, 255, 255), FONT);
  nvgBeginPath(vg);
  nvgRoundedRect(vg, 57, 200, 566, 20, 8);
  nvgFillColor(vg, nvgRGBA(191, 191, 191, 130));
  nvgFill(vg);
}

static void write_ppm(const std::string &path, const std::vector<unsigned char> &rgba) {
  FILE *f = std::fopen(path.c_str(), "wb");
  if (!f) die("fopen");
  std::fprintf(f, "P6\n%d %d\n255\n", W, H);
  for (int y = H - 1; y >= 0; y--) {  // GL rows are bottom-up
    for (int x = 0; x < W; x++) std::fwrite(&rgba[(size_t(y) * W + x) * 4], 1, 3, f);
  }
  std::fclose(f);
}

int main(int argc, char **argv) {
  const std::string out = argc > 1 ? argv[1] : ".";
  EGLDisplay dpy = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  if (dpy == EGL_NO_DISPLAY || !eglInitialize(dpy, nullptr, nullptr)) die("eglInitialize");
  const EGLint config_attrs[] = {EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
                                 EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
                                 EGL_STENCIL_SIZE, 8, EGL_NONE};
  EGLConfig config;
  EGLint n = 0;
  if (!eglChooseConfig(dpy, config_attrs, &config, 1, &n) || n < 1) die("eglChooseConfig");
  const EGLint surface_attrs[] = {EGL_WIDTH, W, EGL_HEIGHT, H, EGL_NONE};
  EGLSurface surface = eglCreatePbufferSurface(dpy, config, surface_attrs);
  eglBindAPI(EGL_OPENGL_ES_API);
  const EGLint context_attrs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
  EGLContext ctx = eglCreateContext(dpy, config, EGL_NO_CONTEXT, context_attrs);
  if (ctx == EGL_NO_CONTEXT || !eglMakeCurrent(dpy, surface, surface, ctx)) die("eglMakeCurrent");

  // The UI's flags (ui_nvg_init).
  NVGcontext *vg = nvgCreateGLES3(NVG_ANTIALIAS | NVG_STENCIL_STROKES | NVG_DEBUG);
  if (!vg) die("nvgCreateGLES3");
  if (nvgCreateFont(vg, FONT, "selfdrive/assets/addon/font/KaiGenGothicKR-Bold.ttf") < 0) die("font");
  const int turn_l = nvgCreateImage(vg, "selfdrive/assets/images/turn_l.png", 0);
  if (turn_l <= 0) die("turn_l.png");

  struct Scene { const char *file; int layout; int category; float distance; bool korean, metric; };
  // layout 0: SafeGuiding bar + stock box, 1: stock box hidden (event box alone),
  //        2: destination guidance (TBT panel), 3: no event (nothing extra drawn)
  const Scene scenes[] = {
    {"safe_accident", 0, hud::ACCIDENT, 850, true, true},
    {"safe_construction", 0, hud::CONSTRUCTION, 1500, true, true},
    {"safe_event", 0, hud::CEREMONY, 420, true, true},
    {"safe_control", 0, hud::CONTROL, 2300, true, true},
    {"safe_disaster", 0, hud::DISASTER, 990, true, true},
    {"safe_other", 0, hud::OTHER, 12500, true, true},
    {"atc_hidden_accident", 1, hud::ACCIDENT, 640, true, true},
    {"route_guidance_control", 2, hud::CONTROL, 1200, true, true},
    {"route_guidance_far", 2, hud::CONSTRUCTION, 12500, true, true},
    {"no_event", 0, hud::NONE, 0, true, true},
    {"english_imperial", 0, hud::CONSTRUCTION, 700, false, false},
  };
  std::vector<unsigned char> pixels(size_t(W) * H * 4);
  for (const Scene &sc : scenes) {
    glViewport(0, 0, W, H);
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    nvgBeginFrame(vg, W, H, 1.0f);
    background(vg);
    hud::Rect anchor = hud::STOCK_BOX;
    if (sc.layout == 0) {
      safe_bar(vg);
      stock_box(vg, turn_l);
    } else if (sc.layout == 2) {
      tbt_panel(vg, turn_l);
      anchor = {20, 24, 640, 253};
    }
    hud::Display d;
    d.visible = sc.category != hud::NONE;
    d.id = 1;
    d.category = sc.category;
    d.distance_m = sc.distance;
    hud::draw(vg, FONT, hud::box(anchor, 2160), d, sc.korean, sc.metric);
    nvgEndFrame(vg);
    glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    write_ppm(out + "/" + sc.file + ".ppm", pixels);
    std::printf("%s\n", sc.file);
  }
  nvgDeleteGLES3(vg);
  eglTerminate(dpy);
  return 0;
}
