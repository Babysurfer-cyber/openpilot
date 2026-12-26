"""ms-xy TurnInfoDrawer (carrot.cc): the compact CarrotNavi HUD at the top left (maneuver icon, distance, arrival
time, remaining distance, route bar), the SafeGuiding 1 km traffic bar and the stock-navigation ATC box. While
CarrotNavi gives no congestion, the stock navigation's own traffic (2 km) is drawn in the place of its bar.

update() runs on every UI frame, so the cluster lane blink (uiDebug.atcLaneDirection/atcIconVisible) follows the
icon even on frames that reuse the HUD layer; draw() only paints the state of the last update. Display only.
"""
import math
import time
from dataclasses import dataclass, field

import pyray as rl

from openpilot.selfdrive.ui.carrot_hud import atc_icon, nav_hud_hold, route_progress, traffic_event_hud, vehicle_navi_hud
from openpilot.selfdrive.ui.carrot_hud.atc_icon import AtcLaneBlink

KM_TO_MILE = 0.621371
MIN_WIDTH = 1200

# Compact CarrotNavi HUD (ms-xy drawTurnInfoHud with _current_carrot_display != 3; this UI has no map mode)
TBT_X = 20
TBT_Y = 64
CONTENT_LIFT = 22
PANEL_Y = TBT_Y - 40
PANEL_W = 640
PANEL_H = 253
BAR_SIDE_MARGIN = 37
BAR_H = 20
ICON_SIZE = 256
ICON_X = TBT_X + 100
ICON_Y = TBT_Y + 67 - CONTENT_LIFT
INFO_X = TBT_X + 190
ARRIVAL_Y = TBT_Y + 70 - CONTENT_LIFT
REMAINING_Y = TBT_Y + 145 - CONTENT_LIFT
BAR_Y = TBT_Y + 205 - CONTENT_LIFT
# navi_point.png is 348x540: the destination pin fits the maneuver area without distortion.
PIN_W, PIN_H, PIN_Y_OFFSET = 93, 145, -105
# The turn arrows sit off-center in their 268 px images; ms-xy shifts them 60 px toward the arrow.
ICON_OFFSET_X = {1: -60, 2: 60, 3: -60, 4: 60}
ICON_TEXTURES = {1: "_ic_turn_l", 2: "_ic_turn_r", 3: "_ic_lane_change_l", 4: "_ic_lane_change_r", 7: "_ic_turn_u"}
VNAVI_TEXTURES = {vehicle_navi_hud.Icon.TURN_L: "_ic_turn_l", vehicle_navi_hud.Icon.TURN_R: "_ic_turn_r",
                  vehicle_navi_hud.Icon.LANE_CHANGE_L: "_ic_lane_change_l",
                  vehicle_navi_hud.Icon.LANE_CHANGE_R: "_ic_lane_change_r",
                  vehicle_navi_hud.Icon.ROUNDABOUT: "_ic_roundabout"}

SAFE_W = 640
SAFE_BAR_X = vehicle_navi_hud.SAFE_BAR_X + BAR_SIDE_MARGIN
SAFE_BAR_Y_POS = vehicle_navi_hud.SAFE_BAR_Y + 43
SAFE_FRESH_S = 3.0
# SafeGuiding often pauses for a second or two (72 % of its pauses in the recorded drives were shorter than this).
STOCK_TRAFFIC_DELAY_S = 3.0

BOX_FILL = rl.Color(0, 0, 0, 120)
BAR_BASE = rl.Color(191, 191, 191, 130)
BAR_PROGRESS = rl.Color(55, 174, 193, 235)
BAR_TRAVELED = rl.Color(65, 70, 75, 255)
CONGESTION_COLORS = {1: rl.Color(0, 169, 104, 245), 2: rl.Color(247, 184, 58, 245), 3: rl.Color(235, 80, 75, 245)}


@dataclass
class Segment:
  start_m: float
  length_m: float
  code: int


@dataclass
class RouteBar:
  state: route_progress.Snapshot
  segments: list[Segment] | None  # None: no valid traffic; the original progress is drawn
  atc_fraction: float | None = None
  safe_marks: bool = False
  stock: bool = False  # the stock navigation's traffic, 2 km from the car


@dataclass
class CompactPanel:
  turn: int = -1
  show_icon: bool = False
  turn_distance_m: int = 0
  go_pos_dist_m: int = 0
  go_pos_time_s: int = 0
  bar: RouteBar | None = None


@dataclass
class VehicleNaviBox:
  icon: vehicle_navi_hud.Icon
  show_icon: bool
  alpha: float
  distance_m: int


@dataclass
class Frame:
  panel: CompactPanel | None = None
  safe_bar: RouteBar | None = None  # SafeGuiding's 1 km bar, or the stock navigation's in its place
  vnavi: VehicleNaviBox | None = None
  lane_blink: AtcLaneBlink = field(default_factory=AtcLaneBlink)
  traffic_event_anchor: traffic_event_hud.Rect = traffic_event_hud.STOCK_BOX
  pulse: bool = False

  def key(self) -> tuple:
    p, s, v = self.panel, self.safe_bar, self.vnavi
    return (None if p is None else (p.turn, p.show_icon, p.turn_distance_m, p.go_pos_dist_m, p.go_pos_time_s // 60,
                                    _bar_key(p.bar)),
            _bar_key(s),
            None if v is None else (int(v.icon), v.show_icon, v.alpha, v.distance_m))


def _bar_key(bar: RouteBar | None):
  if bar is None:
    return None
  segments = None if bar.segments is None else tuple((_lround(s.start_m), _lround(s.length_m), s.code) for s in bar.segments)
  return (bar.state, segments, bar.atc_fraction, bar.safe_marks, bar.stock)


def _shows_congestion(bar: RouteBar | None) -> bool:
  """True while the bar has a known level (free, slow or jam) on the road ahead of the car."""
  return bar is not None and bar.segments is not None and any(
    s.code != 0 and s.start_m + s.length_m > bar.state.traveled_m for s in bar.segments)


def _lround(value: float) -> int:
  """std::lround: halves away from zero (Python's round() rounds halves to even)."""
  return int(math.floor(value + 0.5)) if value >= 0 else -int(math.floor(-value + 0.5))


def _alive_valid(sm, service: str) -> bool:
  try:
    return bool(sm.alive[service] and sm.valid[service])
  except Exception:
    return False


def _alive(sm, service: str) -> bool:
  try:
    return bool(sm.alive[service])
  except Exception:
    return False


def _fresh(meta, now_s: float) -> bool:
  received = int(meta.receivedMonoTimeNanos)
  age = now_s - received / 1e9
  return bool(meta.present) and received > 0 and 0.0 <= age <= SAFE_FRESH_S


def _clean_atc_type(value) -> str:
  text = str(value or "").strip()
  return "" if text.lower() in ("none", "null") or text == "0" else text


def format_distance(dist_m: int, is_metric: bool) -> str:
  if is_metric:
    return f"{dist_m} m" if dist_m < 1000 else f"{dist_m / 1000.0:.1f} km"
  return f"{int(dist_m * 3.28084)} ft" if dist_m < 1609 else f"{dist_m / 1609.344:.1f} mi"


def arrival_text(remaining_s: int, korean: bool, wall_now: float) -> str:
  """Arrival clock time: local device time plus the remaining route seconds, 12 h clock, lowercase am/pm."""
  local = time.localtime(wall_now + remaining_s)
  hour12 = 12 if local.tm_hour % 12 == 0 else local.tm_hour % 12
  return f"{'도착시간' if korean else 'Arrival'}  {hour12}:{local.tm_min:02d} {'am' if local.tm_hour < 12 else 'pm'}"


def remaining_text(dist_m: int, korean: bool, is_metric: bool) -> str:
  value = dist_m / 1000.0 * (1.0 if is_metric else KM_TO_MILE)
  return f"{'남은거리' if korean else 'Remaining'}  {value:.1f}{'km' if is_metric else 'mile'}"


class TurnInfoHud:
  def __init__(self):
    self.frame = Frame()
    self._hold = nav_hud_hold.NavHudHold()
    self._session = ""
    self._route_total_m = 0
    self._safe_flow = route_progress.SafeFlow()
    self._carrot_traffic_s: float | None = None  # last time CarrotNavi's congestion was drawn
    self._clear_route()
    self._clear_guidance()

  # ---- state ----------------------------------------------------------------------------------------------------

  def _clear_route(self) -> None:
    self._route_state = route_progress.Snapshot()
    self._route_atc_guidance_present = False
    self._route_atc_maneuver = False
    self._route_atc_distance_m = 0
    self._traffic_valid = False
    self._segments: list[Segment] = []

  def _clear_guidance(self) -> None:
    self._n_go_pos_dist = 0
    self._n_go_pos_time = 0
    self._x_turn_info = -1
    self._x_dist_to_turn = 0
    self._atc_type = ""
    self._atc_blink_request = False
    self._atc_turn_ended = False
    self._atc_guide_start_m = 0.0
    self._atc_icon_display_m = 0.0

  def update(self, sm, now_s: float, width: float) -> Frame:
    self.frame = Frame(pulse=atc_icon.blinker_pulse(now_s))
    try:
      self._navigation(sm, now_s, width)
    except Exception:
      self.frame = Frame(pulse=self.frame.pulse)
    try:
      self._stock_traffic_fallback(sm, now_s, width)
    except Exception:
      pass  # the CarrotNavi HUD stays as it is
    return self.frame

  def _stock_traffic_fallback(self, sm, now_s: float, width: float) -> None:
    """Without any congestion from CarrotNavi (not connected, neither SafeGuiding nor a destination, or a route
    without known levels) the stock navigation's traffic is drawn in the place of its bar."""
    frame = self.frame
    if _shows_congestion(frame.panel.bar if frame.panel is not None else frame.safe_bar):
      self._carrot_traffic_s = now_s
      return
    if self._carrot_traffic_s is not None and 0.0 <= now_s - self._carrot_traffic_s < STOCK_TRAFFIC_DELAY_S:
      return
    bar = self._stock_traffic(sm, width)
    # An own bar of CarrotNavi (route progress) only gives way to known levels.
    if bar is None or ((frame.panel is not None or frame.safe_bar is not None) and not bar.segments):
      return
    if frame.panel is not None:
      frame.panel.bar = bar
    else:
      frame.safe_bar = bar

  @staticmethod
  def _stock_traffic(sm, width: float) -> RouteBar | None:
    """The stock navigation's traffic ahead (carState, 0x4BA); it needs no destination. Unknown road is gray, and the
    bar stays while the stock navigation is live, so a horizon rebuild does not blink it."""
    if width < MIN_WIDTH or not _alive_valid(sm, "carState"):
      return None
    cs = sm["carState"]
    if not bool(cs.vehicleNaviTrafficValid):
      return None
    sections = vehicle_navi_hud.traffic_sections(int(cs.vehicleNaviTrafficLevel), float(cs.vehicleNaviTrafficLevelEnd),
                                                 int(cs.vehicleNaviTrafficNextLevel), float(cs.vehicleNaviTrafficNextEnd))
    scale = vehicle_navi_hud.TRAFFIC_BAR_SCALE_M
    return RouteBar(route_progress.Snapshot(True, scale, 0, scale, 0.0),
                    [Segment(float(start), float(length), level) for start, length, level in sections], stock=True)

  def _update_route_progress(self, sm) -> None:
    """Optional CarrotNM route congestion (display only), cleared on every update."""
    self._clear_route()
    if not _alive_valid(sm, "carrotNavi"):
      return
    nav = sm["carrotNavi"]
    status = nav.navigationStatus
    route = nav.route
    safe_ahead = bool(route.safeGuidanceAhead)
    self._route_state = route_progress.calculate(
      bool(nav.connected), bool(status.meta.present), bool(status.guidanceActive), bool(status.offRoute),
      bool(status.routePresent) or safe_ahead, bool(route.meta.present),
      int(route.totalDistanceM), int(route.remainingDistanceM))
    # The route marker comes from the same CarrotNavi session as the bar, never from carrotMan's ATC fields.
    guidance = nav.guidanceCurrent
    self._route_atc_guidance_present = (not safe_ahead and self._route_state.visible and
                                        bool(guidance.meta.present))
    if self._route_atc_guidance_present:
      self._route_atc_maneuver = route_progress.atc_route_maneuver(int(guidance.turnType))
      self._route_atc_distance_m = int(guidance.distanceM)
    # Never guess congestion; gaps stay neutral gray.
    if not self._route_state.visible or not bool(route.trafficPresent):
      return
    sections = list(route.trafficSections)
    if not sections or len(sections) > 128:
      return
    previous_end = 0
    total = self._route_state.total_m
    for section in sections:
      start_m, length_m, code = int(section.startDistanceM), int(section.lengthM), int(section.congestionCode)
      if (start_m < previous_end or length_m <= 0 or start_m > total or length_m > total - start_m or
          not 0 <= code <= 3):
        self._segments = []
        return
      self._segments.append(Segment(float(start_m), float(length_m), code))
      previous_end = start_m + length_m
    self._traffic_valid = True

  def _route_bar(self, safe_marks: bool) -> RouteBar:
    state = self._route_state
    atc_fraction = None
    if state.visible:
      has_atc_maneuver = (self._route_atc_maneuver and not self._atc_type.lower().endswith(" canceled") and
                          not self._atc_turn_ended)
      marker = route_progress.atc_marker(state, self._route_atc_guidance_present, has_atc_maneuver,
                                         self._route_atc_distance_m)
      atc_fraction = marker.fraction if marker.visible else None
    segments = [Segment(s.start_m, s.length_m, s.code) for s in self._segments] if self._traffic_valid else None
    return RouteBar(state, segments, atc_fraction, safe_marks)

  def _vehicle_navi_turn(self, sm, width: float) -> None:
    """Stock navigation (vNAVI) ATC: only the next turn, roundabout or exit/fork and its distance; no ETA or route bar."""
    if width < MIN_WIDTH or not _alive(sm, "carrotMan"):
      return
    cm = sm["carrotMan"]
    turn = int(cm.xTurnInfo)
    if not bool(cm.vehicleNaviAtcActive) or not vehicle_navi_hud.drawn_turn(turn):
      return
    distance = max(0, int(cm.xDistToTurn))
    atc_type = str(cm.atcType or "")
    if vehicle_navi_hud.atc_turn_done(turn, atc_type):
      return
    blink = vehicle_navi_hud.atc_intent_active(turn, atc_type)
    show = not blink or self.frame.pulse
    self.frame.lane_blink = atc_icon.atc_lane_blink(turn, blink, show)
    self.frame.vnavi = VehicleNaviBox(vehicle_navi_hud.icon_for(turn, atc_type), show,
                                      0.35 if vehicle_navi_hud.atc_canceled(atc_type) else 1.0, distance)

  def _navigation(self, sm, now_s: float, width: float) -> None:
    nav_live = _alive_valid(sm, "carrotNavi")
    if nav_live and bool(sm["carrotNavi"].route.safeGuidanceAhead):
      self._safe_guiding(sm, now_s, width)
      return

    # Explicit route end is separate from a transient IPC loss; a session or route switch drops the old HUD.
    explicit_end = route_changed = nav_route_current = False
    if nav_live:
      nav = sm["carrotNavi"]
      status, route = nav.navigationStatus, nav.route
      if not bool(nav.connected):
        explicit_end = True
      else:
        session = str(nav.sessionId or "")
        if session:
          route_changed = bool(self._session) and session != self._session
          self._session = session
        status_present = bool(status.meta.present)
        guidance_ok = bool(status.guidanceActive) and not bool(status.offRoute) and bool(status.routePresent)
        if status_present and not guidance_ok:
          explicit_end = True
        if status_present and guidance_ok and bool(route.meta.present):
          total_m, remain_m = int(route.totalDistanceM), int(route.remainingDistanceM)
          if (total_m <= 0 or remain_m <= 0 or
              (remain_m > total_m and remain_m - total_m > route_progress.MAX_REMAINING_OVERSHOOT_M)):
            explicit_end = True
          else:
            if self._route_total_m > 0 and self._route_total_m != total_m:
              route_changed = True
            self._route_total_m = total_m
            nav_route_current = True

    # carrotMan counters refresh the HUD only while the CarrotNavi route is live; with no CarrotNavi session seen,
    # another navigation source may still drive it through carrotMan.
    man_live = _alive(sm, "carrotMan")
    live_distance = live_time = 0
    if man_live:
      cm = sm["carrotMan"]
      live_distance, live_time = int(cm.nGoPosDist), int(cm.nGoPosTime)
    can_refresh = man_live if not self._session else (man_live and nav_live and nav_route_current)
    usable = can_refresh and live_distance > 0 and live_time > 0
    decision = self._hold.update(now_s, usable, explicit_end, route_changed)

    if decision == nav_hud_hold.Decision.hidden:
      self._clear_guidance()
      self._clear_route()
      if explicit_end:
        self._route_total_m = 0
      self._vehicle_navi_turn(sm, width)
      return

    if decision == nav_hud_hold.Decision.fresh:
      self._update_route_progress(sm)
      cm = sm["carrotMan"]
      self._x_turn_info = int(cm.xTurnInfo)
      self._x_dist_to_turn = int(cm.xDistToTurn)
      self._atc_guide_start_m = float(cm.atcGuideStartDistanceM)
      self._atc_type = _clean_atc_type(cm.atcType)
      # A turn the car has made ends its icon, distance and route marker until navigation moves on.
      self._atc_turn_ended = vehicle_navi_hud.atc_turn_done(self._x_turn_info, self._atc_type)
      if self._atc_turn_ended:
        self._x_turn_info = -1
        self._x_dist_to_turn = 0
      car_live = _alive_valid(sm, "carState")
      v_ego = float(sm["carState"].vEgo) if car_live else 0.0
      self._atc_icon_display_m = atc_icon.atc_icon_display_distance(v_ego) if car_live else 0.0
      # As stock navigation: speed control alone never requests a blink.
      self._atc_blink_request = car_live and vehicle_navi_hud.atc_intent_active(self._x_turn_info, self._atc_type)
      self._n_go_pos_dist, self._n_go_pos_time = live_distance, live_time
    else:
      # Hold only the picture (<= 2 s); never repeat a stale blink request.
      self._atc_blink_request = False
    self._compact(width)

  def _compact(self, width: float) -> None:
    if width < MIN_WIDTH or self._n_go_pos_dist <= 0 or self._n_go_pos_time <= 0:
      return
    panel = CompactPanel(go_pos_dist_m=self._n_go_pos_dist, go_pos_time_s=self._n_go_pos_time)
    self.frame.traffic_event_anchor = traffic_event_hud.Rect(TBT_X, PANEL_Y, PANEL_W, PANEL_H)
    turn, distance = self._x_turn_info, self._x_dist_to_turn
    if turn > 0:
      blink_active = atc_icon.atc_display_icon_blink_active(
        turn, distance, self._atc_icon_display_m, self._atc_guide_start_m, self._atc_blink_request,
        self._atc_type.lower().endswith(" canceled"))
      panel.show_icon = atc_icon.atc_maneuver_icon_visible(distance, blink_active, self.frame.pulse)
      self.frame.lane_blink = atc_icon.atc_lane_blink(turn, blink_active, panel.show_icon)
      panel.turn, panel.turn_distance_m = turn, distance
    panel.bar = self._route_bar(False)
    self.frame.panel = panel

  def _safe_guiding(self, sm, now_s: float, width: float) -> None:
    """SafeGuiding has no destination: bypass the hold and draw only a fresh, validated 1 km traffic bar."""
    self._hold.update(now_s, False, True, False)
    self._n_go_pos_dist = self._n_go_pos_time = 0
    self._x_turn_info = -1
    self._x_dist_to_turn = 0
    self._atc_blink_request = False
    self._atc_turn_ended = False
    nav = sm["carrotNavi"]
    route, status, vehicle = nav.route, nav.navigationStatus, nav.vehicle
    if (not _fresh(route.meta, now_s) or not _fresh(status.meta, now_s) or not _fresh(vehicle.meta, now_s) or
        bool(vehicle.virtualGps)):
      self._vehicle_navi_turn(sm, width)
      return
    self._update_route_progress(sm)
    if width < MIN_WIDTH or not self._traffic_valid or self._route_state.remaining_m <= 0:
      self._vehicle_navi_turn(sm, width)
      return
    # A fixed 1 km scale from the car; between records the bar flows with vEgo.
    v_ego = float(sm["carState"].vEgo) if _alive(sm, "carState") else 0.0
    origin_m = self._safe_flow.update(self._route_state, int(route.meta.receivedMonoTimeNanos) / 1e9, now_s, v_ego)
    preview = route_progress.safe_preview(self._route_state, origin_m)
    if not preview.visible:
      self._vehicle_navi_turn(sm, width)
      return
    for segment in self._segments:
      clipped = route_progress.clip_safe_segment(origin_m, segment.start_m, segment.length_m)
      segment.start_m, segment.length_m = clipped.start_m, clipped.length_m
    self._route_state = preview
    self.frame.safe_bar = self._route_bar(True)
    # A stock-navigation turn sits below the bar, where it also is without the bar.
    self._vehicle_navi_turn(sm, width)

  # ---- paint ----------------------------------------------------------------------------------------------------

  def draw(self, painter, rect, is_metric: bool, korean: bool) -> None:
    """Coordinates are ms-xy's, relative to the camera view inside the border (the HUD rect)."""
    frame = self.frame
    ox, oy = int(rect.x), int(rect.y)
    if frame.safe_bar is not None:
      x, y = ox + vehicle_navi_hud.SAFE_BAR_X, oy + vehicle_navi_hud.SAFE_BAR_Y
      bar_x, bar_y, bar_w = ox + SAFE_BAR_X, oy + SAFE_BAR_Y_POS, SAFE_W - 2 * BAR_SIDE_MARGIN
      painter._rbox(x, y, SAFE_W, vehicle_navi_hud.SAFE_BAR_H, BOX_FILL, 30, 2, rl.WHITE)
      self._draw_route_bar(painter, frame.safe_bar, bar_x, bar_y, bar_w)
      if frame.safe_bar.stock:
        self._draw_stock_label(painter, bar_x + bar_w, bar_y, is_metric, korean)
      else:
        painter._text("1km" if is_metric else "0.6mi", bar_x + bar_w, bar_y - 11, 22, rl.WHITE, border=2.0,
                      align="right_bottom")
    if frame.panel is not None:
      self._draw_panel(painter, frame.panel, ox, oy, is_metric, korean)
    if frame.vnavi is not None:
      self._draw_vehicle_navi(painter, frame.vnavi, ox, oy, is_metric)

  def _draw_panel(self, painter, panel: CompactPanel, ox: int, oy: int, is_metric: bool, korean: bool) -> None:
    painter._rbox(ox + TBT_X, oy + PANEL_Y, PANEL_W, PANEL_H, BOX_FILL, 30, 2, rl.WHITE)
    if panel.turn > 0:
      bx, by = ox + ICON_X, oy + ICON_Y
      if panel.show_icon:
        texture = ICON_TEXTURES.get(panel.turn)
        if texture is not None:
          off_x = ICON_OFFSET_X.get(panel.turn, 0)
          painter._draw_texture_rect(getattr(painter, texture), bx - ICON_SIZE // 2 + off_x, by - ICON_SIZE // 2,
                                     ICON_SIZE, ICON_SIZE)
        elif panel.turn == 6:
          painter._text("TG", bx, by + 20, 60, rl.WHITE)
        elif panel.turn == 8:
          painter._draw_texture_rect(painter._ic_navi_point, bx - PIN_W // 2, by + PIN_Y_OFFSET, PIN_W, PIN_H)
        # Unknown maneuver types add no diagnostic text.
      # The distance stays legible whatever the icon phase.
      painter._text(format_distance(panel.turn_distance_m, is_metric), bx, by + 95, 40, rl.WHITE)
    wall_now = time.time()  # noqa: TID251 - arrival is a wall-clock time
    painter._text(arrival_text(panel.go_pos_time_s, korean, wall_now), ox + INFO_X, oy + ARRIVAL_Y, 50, rl.WHITE,
                  align="left_bottom")
    painter._text(remaining_text(panel.go_pos_dist_m, korean, is_metric), ox + INFO_X, oy + REMAINING_Y, 50,
                  rl.WHITE, align="left_bottom")
    if panel.bar is not None:
      bar_x, bar_w = ox + TBT_X + BAR_SIDE_MARGIN, PANEL_W - 2 * BAR_SIDE_MARGIN
      self._draw_route_bar(painter, panel.bar, bar_x, oy + BAR_Y, bar_w)
      if panel.bar.stock:
        self._draw_stock_label(painter, bar_x + bar_w, oy + BAR_Y, is_metric, korean)

  @staticmethod
  def _draw_stock_label(painter, right: int, bar_y: int, is_metric: bool, korean: bool) -> None:
    painter._text(f"{'순정' if korean else 'OEM'} {'2km' if is_metric else '1.2mi'}", right, bar_y - 11, 22, rl.WHITE,
                  border=2.0, align="right_bottom")

  def _draw_vehicle_navi(self, painter, box: VehicleNaviBox, ox: int, oy: int, is_metric: bool) -> None:
    x, y = ox + vehicle_navi_hud.BOX_X, oy + vehicle_navi_hud.BOX_Y
    w, h, sz = vehicle_navi_hud.BOX_W, vehicle_navi_hud.BOX_H, vehicle_navi_hud.ICON_SIZE
    painter._rbox(x, y, w, h, BOX_FILL, 30, 2, rl.WHITE)
    if box.show_icon:
      painter._draw_texture_rect(getattr(painter, VNAVI_TEXTURES[box.icon]), ox + vehicle_navi_hud.icon_x(box.icon),
                                 y + (h - sz) // 2, sz, sz, rl.Color(255, 255, 255, _lround(255 * box.alpha)))
    painter._text(format_distance(box.distance_m, is_metric), ox + vehicle_navi_hud.TEXT_X, y + h // 2, 50, rl.WHITE,
                  align="left_center")

  @staticmethod
  def _draw_route_bar(painter, bar: RouteBar, x: int, y: int, width: int) -> None:
    painter._rbox(x, y, width, BAR_H, BAR_BASE, 8)
    state = bar.state
    if not state.visible:
      return
    traveled = _lround(width * state.fraction)
    if bar.segments is not None:
      for segment in bar.segments:
        if segment.code == 0:
          continue
        sx = x + _lround(width * segment.start_m / state.total_m)
        ex = x + _lround(width * (segment.start_m + segment.length_m) / state.total_m)
        if ex > sx:
          rl.draw_rectangle(sx, y, ex - sx, BAR_H, CONGESTION_COLORS[segment.code])
    elif traveled > 0:
      painter._rbox(x, y, traveled, BAR_H, BAR_PROGRESS, 8)
    if traveled > 0:
      # Gray out the traveled part with a straight moving edge and the bar's rounded left end.
      if traveled >= width:
        painter._rbox(x, y, width, BAR_H, BAR_TRAVELED, 8)
      elif traveled > 16:
        painter._rbox(x, y, traveled, BAR_H, BAR_TRAVELED, 8)
        rl.draw_rectangle(x + traveled - 8, y, 8, BAR_H, BAR_TRAVELED)
      else:
        rl.draw_rectangle(x, y, traveled, BAR_H, BAR_TRAVELED)
    marks = []
    if bar.atc_fraction is not None:
      marks.append(bar.atc_fraction)
    if bar.safe_marks:
      marks.extend(mark_m / state.total_m for mark_m in route_progress.SAFE_PREVIEW_MARKS_M)
    if bar.stock:
      marks.extend(mark_m / state.total_m for mark_m in vehicle_navi_hud.TRAFFIC_BAR_MARKS_M)
    for fraction in marks:
      # Solid white line from the triangle's top (y - 25) across the bar.
      line_x = x + _lround(width * fraction)
      rl.draw_line_ex(rl.Vector2(line_x, y - 25), rl.Vector2(line_x, y + BAR_H + 2), 3.0, rl.WHITE)
    # The white inverted position triangle stays on top (counter-clockwise on screen).
    marker_x = x + traveled
    rl.draw_triangle(rl.Vector2(marker_x, y - 9), rl.Vector2(marker_x + 11, y - 25), rl.Vector2(marker_x - 11, y - 25),
                     rl.WHITE)


def korean_ui() -> bool:
  try:
    from openpilot.system.ui.lib.multilang import multilang
    return str(multilang.language) == "ko"
  except Exception:
    return True

