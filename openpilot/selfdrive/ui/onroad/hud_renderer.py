import math
import time
import pyray as rl
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.carrot_hud import auto_overtake_hud, navi_signal_hud
from openpilot.selfdrive.ui.carrot_hud.atc_icon import atc_mode_background_yellow
from openpilot.selfdrive.ui.carrot_hud.signal_display import SignalDisplayReader
from openpilot.selfdrive.ui.onroad.exp_button import ExpButton
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.text_draw import draw_text_ui_style
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.lib.overlay_cache import OverlayLayer, DisplayClock

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'
HUD_PARAM_REFRESH_INTERVAL = 1.0
WEEKDAYS_KO = ("일", "월", "화", "수", "목", "금", "토")


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  border_size: int = 30
  button_size: int = 192
  set_speed_width_metric: int = 200
  set_speed_width_imperial: int = 172
  set_speed_height: int = 204
  wheel_icon_size: int = 144


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 40
  set_speed: int = 90


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  DISENGAGED = rl.Color(145, 155, 149, 255)
  OVERRIDE = rl.Color(145, 155, 149, 255)  # Added
  ENGAGED = rl.Color(128, 216, 166, 255)
  DISENGAGED_BG = rl.Color(0, 0, 0, 153)
  OVERRIDE_BG = rl.Color(145, 155, 149, 204)
  ENGAGED_BG = rl.Color(128, 216, 166, 204)
  GREY = rl.Color(166, 166, 166, 255)
  DARK_GREY = rl.Color(114, 114, 114, 255)
  BLACK_TRANSLUCENT = rl.Color(0, 0, 0, 166)
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)
  BORDER_TRANSLUCENT = rl.Color(255, 255, 255, 75)
  HEADER_GRADIENT_START = rl.Color(0, 0, 0, 114)
  HEADER_GRADIENT_END = rl.BLANK
  CARROT_GREEN = rl.Color(0, 203, 0, 255)
  BLACK_90 = rl.Color(0, 0, 0, 90)
  RED_180 = rl.Color(255, 0, 0, 180)
  GREEN_190 = rl.Color(0, 255, 0, 190)
  GREEN_200 = rl.Color(0, 255, 0, 200)
  GREEN_210 = rl.Color(0, 255, 0, 210)
  BLUE_210 = rl.Color(0, 120, 255, 210)
  VEHICLE_NAVI_LAVENDER = rl.Color(199, 125, 255, 230)
  RED_200 = rl.Color(255, 0, 0, 200)
  RED_210 = rl.Color(255, 0, 0, 210)
  YELLOW_210 = rl.Color(255, 255, 0, 210)
  WHITE_210 = rl.Color(255, 255, 255, 210)
  WHITE_220 = rl.Color(255, 255, 255, 220)
  TPMS_LOW = rl.Color(255, 90, 90, 220)
  ORANGE_200 = rl.Color(255, 165, 0, 200)
  ORANGE_230 = rl.Color(255, 165, 0, 230)
  EXTERNAL_NAVI_ORANGE = rl.Color(244, 172, 54, 230)
  RED_SOLID = rl.Color(255, 0, 0, 255)


UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
COLORS = Colors()

class MSXY:
  """ms-xy carrot.cc palette (COLOR_RED/GREEN/BLUE/ORANGE/GREY)."""
  RED = rl.Color(255, 59, 59, 255)
  GREEN = rl.Color(0, 255, 148, 255)
  BLUE = rl.Color(0, 122, 255, 255)
  ORANGE = rl.Color(255, 149, 0, 255)
  GREY = rl.Color(191, 191, 191, 255)


def _alpha(color: rl.Color, alpha: int) -> rl.Color:
  return rl.Color(color.r, color.g, color.b, alpha)


AUTO_MODE_LOG_PREFIXES = ("Auto congestion cap:", "Auto target change:", "Auto speed:", "Tollgate IN:")
AUTO_BLINK_FRAMES = 60
CRUISE_PUMP_FRAMES = 5


@dataclass
class PanelSnapshot:
  long_active: bool = False
  lat_active: bool = False
  lat_enabled: bool = False
  carrot_cruise: bool = False
  gas_pressed: bool = False
  v_cruise: float = 0.0
  apply_speed: float = 250.0
  apply_source: str = ""
  cruise_target: float = 0.0
  driving_mode: int = 1
  active_carrot: int = 0
  n_road_limit: int = 30
  n_go_pos_dist: int = 0
  x_spd_limit: int = 0
  x_spd_type: int = -1
  x_turn_info: int = 0
  cs_limit: float = 0.0
  display_limit: float = 0.0
  display_limit_camera: bool = False
  traffic_state: int = 0
  traffic_state_carrot: int = 0
  wifi: bool = False
  door_open: bool = False


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._overlay = OverlayLayer(1)
    self._overlay_state = None
    self._display_clock = DisplayClock()
    self._blink_phase = 0.0
    self.is_cruise_set = False
    self.is_cruise_available = True
    self.set_speed = SET_SPEED_NA
    self.speed = 0.0
    self.v_ego_cluster_seen = False

    self._font_semi_bold = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_medium = gui_app.font(FontWeight.MEDIUM)
    self._font_display = gui_app.font(FontWeight.DISPLAY)

    self._exp_button = ExpButton(UI_CONFIG.button_size, UI_CONFIG.wheel_icon_size)

    # ms-xy HUD images; the USB cluster keeps the carrot-wip speed_bg/traffic images and their geometry.
    self._txt_speed_bg = gui_app.texture('images/hud_speed_bg.png')
    self._traffic_red_icon = gui_app.texture('images/hud_traffic_red.png')
    self._traffic_green_icon = gui_app.texture('images/hud_traffic_green.png')
    self._ic_lfa_engaged = gui_app.texture('images/LFA_Engaged.png')
    self._ic_car = gui_app.texture('images/car.png')
    self._ic_car_door_open = gui_app.texture('images/car_door_open.png')

    self._ic_turn_l = gui_app.texture('images/turn_l.png')
    self._ic_turn_r = gui_app.texture('images/turn_r.png')
    self._ic_lane_change_l = gui_app.texture('images/lane_change_l.png')
    self._ic_lane_change_r = gui_app.texture('images/lane_change_r.png')
    self._ic_turn_u = gui_app.texture('images/turn_u.png')

    self._engaged = False

    # ms-xy: the cruise number pumps where it is drawn instead of a center popup.
    self._cruise_text = "--"
    self._cruise_size = 110.0
    self._cruise_pump = 0.0
    # ms-xy AUTO badge: 3 s text pulse on entering AUTO and on an auto speed change.
    self._driving_mode_last = 1
    self._road_name_last = ""
    self._auto_mode_log_last = ""
    self._auto_blink = 0.0
    self._auto_text_hidden = False
    self._door_open_last = False
    self._door_open_start = 0.0
    self._n_go_pos_dist = 0
    self._panel_max_x = 2160.0
    self._signal_display_reader = SignalDisplayReader()
    self._atc_enabled = False
    self._signal_assist_mode = 0

    self._blink_timer = 0
    self._disp_timer = 0

    self._cpu_temp = 0.0
    self._cpu_usage = 0.0
    self._memory_usage = 0
    self._free_space = 0.0
    self._voltage = 0.0
    self._device_info_loaded = False
    self._device_info_recv_frames = (-1, -1)
    self._cpu_temp_text = "0°C"
    self._memory_usage_text = "0%"
    self._disk_usage_text = "100%"
    self._voltage_text = "0.0V"
    self._plot_renderer = PlotRenderer()
    self._round_box_rect = rl.Rectangle(0.0, 0.0, 0.0, 0.0)

    self._hud_params_next_refresh_time = 0.0
    self._show_device_state = 0
    self._show_date_time = 0
    self._show_tpms = 1
    self._show_plot_mode = 0
    self._longitudinal_personality = 7

    self._date_time_minute_key: tuple[int, int, int, int, int] | None = None
    self._date_time_text = ""
    self._date_text = ""

  def _refresh_hud_params(self, now: float) -> None:
    if now < self._hud_params_next_refresh_time:
      return

    try:
      show_device_state = ui_state.params.get_int("ShowDeviceState")
      show_date_time = ui_state.params.get_int("ShowDateTime")
      show_tpms = ui_state.params.get_int("ShowTpms")
      show_plot_mode = ui_state.params.get_int("ShowPlotMode")
    except Exception:
      # Keep the last complete snapshot and retry on the next frame.
      return

    personality_read_failed = False
    try:
      longitudinal_personality = ui_state.params.get_int("LongitudinalPersonality")
    except Exception:
      # Preserve the legacy fallback (gap 8) and retry on the next frame.
      longitudinal_personality = 7
      personality_read_failed = True

    self._show_device_state = show_device_state
    self._show_date_time = show_date_time
    self._show_tpms = show_tpms
    self._show_plot_mode = show_plot_mode
    self._longitudinal_personality = longitudinal_personality
    self._hud_params_next_refresh_time = now if personality_read_failed else now + HUD_PARAM_REFRESH_INTERVAL

    # ms-xy reads these about once a second (ATC every 20 frames, signal mode every 0.5 s); a failed read keeps
    # the last values and never touches the snapshot above.
    try:
      separate_atc = ui_state.params.get_bool("VehicleNaviAtcSeparateSettings")
      atc_enabled = ui_state.params.get_bool("AutoTurnControlEnabled") and (
        ui_state.params.get_int("AutoTurnControl") > 0 or
        (separate_atc and ui_state.params.get_int("VehicleNaviAtcMode") > 0 and self._vehicle_navi_atc_active()))
      signal_assist_mode = ui_state.params.get_int("SignalAssistMode")
    except Exception:
      return
    self._atc_enabled = bool(atc_enabled)
    self._signal_assist_mode = signal_assist_mode

  def _vehicle_navi_atc_active(self) -> bool:
    try:
      return bool(ui_state.sm.alive["carrotMan"] and ui_state.sm["carrotMan"].vehicleNaviAtcActive)
    except Exception:
      return False

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    ticks = self._display_clock.tick()
    self._blink_phase = (self._blink_phase + ticks) % 64
    self._blink_timer = int(self._blink_phase) % 16
    self._disp_timer = int(self._blink_phase)
    sm = ui_state.sm
    device_info_recv_frames = (sm.recv_frame["deviceState"], sm.recv_frame["peripheralState"])
    if not self._device_info_loaded or device_info_recv_frames != self._device_info_recv_frames:
      self._update_device_info()
      if self._device_info_loaded:
        self._device_info_recv_frames = device_info_recv_frames

    if sm.recv_frame["carState"] < ui_state.started_frame:
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    controls_state = sm['controlsState']
    car_state = sm['carState']

    v_cruise_cluster = car_state.vCruiseCluster
    self.set_speed = (
      controls_state.deprecated.vCruise if v_cruise_cluster == 0.0 else v_cruise_cluster
    )
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    #if self.is_cruise_set and not ui_state.is_metric:
    #  self.set_speed *= KM_TO_MILE

    self._engaged = sm['selfdriveState'].enabled
    self._update_msxy_panel_state(sm, car_state, ticks)

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

  def _update_msxy_panel_state(self, sm, car_state, ticks: float) -> None:
    # Cruise number: "CC" for Carrot Cruise, "--" when not engaged; pump 5 frames when it changes.
    if self._engaged:
      if int(car_state.carrotCruise) > 0:
        cruise_text = "CC"
      else:
        cruise_text = str(int(self.set_speed if ui_state.is_metric else self.set_speed * KM_TO_MILE + 0.5))
    else:
      cruise_text = "--"
    if cruise_text != self._cruise_text:
      self._cruise_text = cruise_text
      if cruise_text != "--":
        self._cruise_pump = CRUISE_PUMP_FRAMES
    self._cruise_size = 110.0 + 7.0 * math.ceil(max(0.0, self._cruise_pump))
    self._cruise_pump = max(0.0, self._cruise_pump - ticks)

    try:
      mode = int(sm['longitudinalPlan'].myDrivingMode)
    except Exception:
      mode = self._driving_mode_last
    try:
      road_name = str(sm['carrotMan'].szPosRoadName or "") if sm.alive['carrotMan'] else ""
      self._n_go_pos_dist = int(sm['carrotMan'].nGoPosDist) if sm.alive['carrotMan'] else 0
    except Exception:
      road_name = ""
      self._n_go_pos_dist = 0
    trigger = mode == 5 and self._driving_mode_last != 5
    if mode == 5:
      # The bell marks the cruise speed-change announcement; the log covers events with no new text.
      if road_name != self._road_name_last and "🔔" in road_name:
        trigger = True
      auto_mode_log = str(car_state.logCarrot or "")
      if auto_mode_log != self._auto_mode_log_last and auto_mode_log.startswith(AUTO_MODE_LOG_PREFIXES):
        trigger = True
      self._auto_mode_log_last = auto_mode_log
    else:
      self._auto_mode_log_last = ""
    if trigger:
      self._auto_blink = AUTO_BLINK_FRAMES
    self._auto_text_hidden = False
    if mode == 5 and self._auto_blink > 0:
      self._auto_blink = max(0.0, self._auto_blink - ticks)
      self._auto_text_hidden = int(self._auto_blink) % 10 < 5
    self._driving_mode_last = mode
    self._road_name_last = road_name

    door_open = bool(car_state.doorOpenAny)
    if door_open and not self._door_open_last:
      self._door_open_start = time.monotonic()
    self._door_open_last = door_open

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    self._refresh_hud_params(time.monotonic())
    self._plot_renderer.update(self._show_plot_mode)
    state = self._overlay_state
    key = (state.key if state else None, self._blink_timer <= 8, self._disp_timer < 32, self._show_plot_mode,
           self._cruise_size, self._auto_text_hidden)
    self._overlay.draw(rect, self._paint, key, enabled=state is not None and state.enabled,
                       urgent=state is not None and state.urgent)

    # Input handling and the short speed-change popup remain at camera cadence.
    button_x = rect.x + rect.width - UI_CONFIG.border_size - UI_CONFIG.button_size
    button_y = rect.y + UI_CONFIG.border_size
    self._exp_button.render(rl.Rectangle(button_x, button_y, UI_CONFIG.button_size, UI_CONFIG.button_size))
    from openpilot.common.indicator_display import draw as draw_indicator
    badge_width = min(500, rect.width * .62)
    draw_indicator(rect.x + (rect.width-badge_width)/2, rect.y+rect.height*.16,
                   badge_width, self._font_display, 26 if rect.width > 1200 else 19)

  def _paint(self, rect: rl.Rectangle) -> None:

    # Draw the header background
    rl.draw_rectangle_gradient_v(
      int(rect.x),
      int(rect.y),
      int(rect.width),
      UI_CONFIG.header_height,
      COLORS.HEADER_GRADIENT_START,
      COLORS.HEADER_GRADIENT_END,
    )

    if self.is_cruise_available:
      self._draw_set_speed_carrot(rect)

    #self._draw_current_speed(rect)

    self._plot_renderer.paint(rect, self._font_display)

    self._draw_date_time(rect)
    self._draw_tpms(rect)
    self._draw_reverse_dim(rect)

  def user_interacting(self) -> bool:
    return self._exp_button.is_pressed

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    set_speed_width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - set_speed_width) // 2
    y = rect.y + 45

    set_speed_rect = rl.Rectangle(x, y, set_speed_width, UI_CONFIG.set_speed_height)
    rl.draw_rectangle_rounded(set_speed_rect, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(set_speed_rect, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)

    max_color = COLORS.GREY
    set_speed_color = COLORS.DARK_GREY
    if self.is_cruise_set:
      set_speed_color = COLORS.WHITE
      if ui_state.status == UIStatus.ENGAGED:
        max_color = COLORS.ENGAGED
      elif ui_state.status == UIStatus.DISENGAGED:
        max_color = COLORS.DISENGAGED
      elif ui_state.status == UIStatus.OVERRIDE:
        max_color = COLORS.OVERRIDE

    max_text = tr("MAX")
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, FONT_SIZES.max_speed).x
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 27),
      FONT_SIZES.max_speed,
      0,
      max_color,
    )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, FONT_SIZES.set_speed).x
    rl.draw_text_ex(
      self._font_bold,
      set_speed_text,
      rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + 77),
      FONT_SIZES.set_speed,
      0,
      set_speed_color,
    )

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)

  def _draw_round_box(self, x, y, w, h, fill_color,
                      line_color=None,
                      roundness=0.25,
                      segments=8,
                      line_thickness=2):
    rect = self._round_box_rect
    rect.x = float(x)
    rect.y = float(y)
    rect.width = float(w)
    rect.height = float(h)
    rl.draw_rectangle_rounded(rect, roundness, segments, fill_color)
    if line_color is not None and line_thickness > 0:
      rl.draw_rectangle_rounded_lines_ex(rect, roundness, segments, float(line_thickness), line_color)


  def _draw_texture_rect(self, tex, x, y, w, h, tint=rl.WHITE):
    if tex is None:
      return
    rl.draw_texture_pro(
      tex,
      rl.Rectangle(0, 0, float(tex.width), float(tex.height)),
      rl.Rectangle(float(x), float(y), float(w), float(h)),
      rl.Vector2(0, 0),
      0.0,
      tint,
    )

  def _get_cruise_gap(self) -> int:
    return int(self._longitudinal_personality) + 1

  def _update_device_info(self):
    sm = ui_state.sm
    loaded = True

    self._cpu_temp = 0.0
    self._cpu_usage = 0.0
    self._memory_usage = 0
    self._free_space = 0.0
    self._voltage = 0.0
    #self._plot_renderer = None

    try:
      device_state = sm["deviceState"]
      self._free_space = float(device_state.freeSpacePercent)
      self._memory_usage = int(device_state.memoryUsagePercent)

      try:
        cpu_temps = list(device_state.cpuTempC)
        if len(cpu_temps) > 0:
          self._cpu_temp = sum(cpu_temps) / len(cpu_temps)
      except Exception:
        loaded = False

      try:
        cpu_usages = [float(v) for v in device_state.cpuUsagePercent if float(v) > 0]
        if len(cpu_usages) > 0:
          self._cpu_usage = sum(cpu_usages) / len(cpu_usages)
      except Exception:
        loaded = False
    except Exception:
      loaded = False

    try:
      peripheral_state = sm["peripheralState"]
      self._voltage = float(peripheral_state.voltage) / 1000.0
    except Exception:
      loaded = False

    self._cpu_temp_text = f"{self._cpu_temp:.0f}°C"
    self._memory_usage_text = f"{self._memory_usage}%"
    self._disk_usage_text = f"{100 - self._free_space:.0f}%"
    self._voltage_text = f"{self._voltage:.1f}V"
    self._device_info_loaded = loaded

  def _gps_has_fix(self) -> bool:
    sm = ui_state.sm

    try:
      return bool(sm["gpsLocationExternal"].hasFix)
    except Exception:
      pass

    try:
      return bool(sm["gpsLocation"].hasFix)
    except Exception:
      pass

    return False

  def _read_panel_snapshot(self) -> PanelSnapshot:
    """One read of every message the ms-xy drawHud panel uses (DrawCarrot::updateState/drawHud)."""
    sm = ui_state.sm
    snap = PanelSnapshot(v_cruise=float(self.set_speed))
    try:
      cs = sm["carState"]
      snap.carrot_cruise = int(cs.carrotCruise) > 0
      snap.gas_pressed = bool(cs.gasPressed)
      snap.lat_enabled = bool(cs.latEnabled)
      snap.cs_limit = float(cs.speedLimit)
      snap.display_limit = float(cs.speedLimitDisplay)
      snap.display_limit_camera = bool(cs.speedLimitDisplayCamera)
      snap.door_open = bool(cs.doorOpenAny)
    except Exception:
      pass
    try:
      snap.long_active = bool(sm["selfdriveState"].enabled)
    except Exception:
      pass
    try:
      snap.lat_active = bool(sm["carControl"].latActive)
    except Exception:
      pass
    try:
      lp = sm["longitudinalPlan"]
      snap.traffic_state = int(lp.trafficState)
      snap.cruise_target = float(lp.cruiseTarget)
      snap.driving_mode = int(lp.myDrivingMode)
    except Exception:
      pass
    try:
      carrot_man_alive = bool(sm.alive["carrotMan"])
    except Exception:
      carrot_man_alive = False
    try:
      cm = sm["carrotMan"]
      snap.x_spd_limit = int(cm.xSpdLimit)
      snap.x_spd_type = int(cm.xSpdType)
      if carrot_man_alive:
        snap.active_carrot = int(cm.activeCarrot)
        snap.apply_speed = float(cm.desiredSpeed)
        snap.apply_source = str(cm.desiredSource or "")
        snap.n_road_limit = int(cm.nRoadLimitSpeed)
        snap.n_go_pos_dist = int(cm.nGoPosDist)
        snap.traffic_state_carrot = int(cm.trafficState)
        snap.x_turn_info = int(cm.xTurnInfo)
      if snap.apply_speed >= snap.v_cruise:
        snap.apply_source = ""
    except Exception:
      pass
    try:
      device_state = sm["deviceState"]
      snap.wifi = bool(sm.alive["deviceState"]) and str(device_state.networkType) == "wifi"
    except Exception:
      pass
    return snap

  def _rbox(self, x, y, w, h, fill_color, radius: float, stroke_width: float = 0.0, stroke_color=rl.BLACK):
    """nanovg rounded rect (radius in px) with an optional stroke, as ms-xy ui_fill_rect."""
    short = max(1.0, min(float(w), float(h)))
    self._draw_round_box(x, y, w, h, fill_color, line_color=stroke_color if stroke_width > 0 else None,
                         roundness=min(1.0, 2.0 * radius / short), segments=12, line_thickness=stroke_width)

  def _text(self, text: str, x: float, y: float, size: float, color, border: float = 3.0, align: str = "center_bottom"):
    """ms-xy ui_draw_text: black outline (default 3 px), no shadow."""
    if not text or size <= 0:
      return
    draw_text_ui_style(text, x, y, int(size), color, font=self._font_display, border_width=border,
                       shadow_offset=0.0, align=align)

  def _cam_detected(self, snap: PanelSnapshot) -> bool:
    # 1. phone app speed camera, 2. vehicle navigation (4BE camera, 4A3 camera/section) display limit
    return ((snap.x_spd_limit > 0 and snap.x_spd_type not in (22, 4)) or
            (snap.display_limit > 0 and snap.display_limit_camera))

  def _draw_carrot_main_background(self, bx: int, by: int):
    self._rbox(bx - 120, by - 85, 475, 295, COLORS.BLACK_90, 30, 5, MSXY.GREY)

  def _draw_current_speed_center(self, rect: rl.Rectangle, snap: PanelSnapshot) -> None:
    current_speed_int = int(self.speed + 0.5)
    speed_color = rl.WHITE
    active_cam_limit = snap.x_spd_limit if snap.x_spd_limit > 0 else snap.display_limit
    if self._cam_detected(snap) and active_cam_limit > 0:
      limit_converted = active_cam_limit * (1.0 if ui_state.is_metric else KM_TO_MILE)
      limit_int = int(limit_converted + 0.5)
      limit_110_int = int(limit_converted * 1.1 + 0.5)
      if current_speed_int >= limit_110_int:
        speed_color = MSXY.RED
      elif current_speed_int > limit_int:
        speed_color = MSXY.ORANGE
    center_x = rect.x + rect.width / 2
    top_y = rect.y + 200
    self._text(str(current_speed_int), center_x, top_y, 160, speed_color, border=0.0)
    self._text("km/h" if ui_state.is_metric else "mph", center_x, top_y + 45, 40, speed_color, border=0.0)

  def _draw_carrot_speed_panel(self, bx: int, by: int, snap: PanelSnapshot):
    self._draw_texture_rect(self._txt_speed_bg, bx - 100, by - 60, 350, 150)

    cruise_color = rl.WHITE
    if snap.long_active and snap.gas_pressed and self._blink_timer > 7:
      cruise_color = rl.Color(255, 255, 255, 0)
    self._text(self._cruise_text, bx, by + 50, self._cruise_size, cruise_color, border=0.0)

    # apply speed: grey value and its source while the navigation/limit decides the speed; eco is not drawn.
    if snap.apply_source:
      apply_speed = snap.apply_speed if ui_state.is_metric else snap.apply_speed * KM_TO_MILE + 0.5
      self._text(str(int(apply_speed)), bx + 190, by + 30, 60, MSXY.GREY, border=0.0)
      self._text(snap.apply_source, bx + 190, by + 30 - 60, 35, MSXY.GREY, border=0.0)

  def _driving_mode_badge(self, mode: int) -> tuple[str, rl.Color, rl.Color]:
    atc_warning_color = atc_mode_background_yellow(self._atc_enabled)
    text_color = rl.WHITE
    if mode == 1:
      return tr("ECO"), _alpha(MSXY.GREEN, 210), text_color
    if mode == 2:
      return tr("SAFE"), _alpha(MSXY.ORANGE, 210), text_color
    if mode == 3:
      # Steady light yellow with ATC enabled, white otherwise.
      return tr("NORM"), rl.Color(255, 228, 158, 210) if atc_warning_color else rl.Color(255, 255, 255, 210), rl.BLACK
    if mode == 4:
      return tr("FAST"), _alpha(MSXY.RED, 210), text_color
    if mode == 5:
      # Steady dark yellow with ATC enabled, green otherwise; the text pulses for 3 s on an auto speed change.
      fill = rl.Color(169, 118, 0, 210) if atc_warning_color else _alpha(MSXY.GREEN, 210)
      return tr("AUTO"), fill, rl.Color(255, 255, 255, 0) if self._auto_text_hidden else text_color
    return tr("ERRM"), _alpha(MSXY.BLUE, 210), text_color

  def _draw_carrot_lower_status(self, bx: int, by: int, snap: PanelSnapshot):
    # driving mode
    mode_text, mode_color, text_color = self._driving_mode_badge(snap.driving_mode)
    dx = bx - 50
    dy = by + 175
    self._rbox(dx - 55, dy - 38, 110, 48, mode_color, 15, 2)
    self._text(mode_text, dx, dy - 2, 32, text_color)
    if self._gps_has_fix():
      self._text("GPS", dx, dy - 45, 30, rl.WHITE)

    # gap bars (no gap number, as ms-xy)
    gap = self._get_cruise_gap()
    dx = bx + 300 - 30
    dy = by + 175 + 10
    ddy = 80.0 / 4.0
    for i in range(max(0, min(gap, 4))):
      self._rbox(int(dx), int(dy - ddy * (i + 1) + 2), 70, int(ddy) - 2, rl.Color(255, 255, 255, 190), 4, 3)

    # traffic lights in the old gear box slot: always drawn, 10% when off, 1.4x when the app reports the light
    self._draw_carrot_traffic_light(bx, by, snap)

    # APN: blue while a limit, camera, bump or turn can slow the car
    dx = bx + 200
    dy = by + 175
    has_navi_decel = snap.n_road_limit > 0 or snap.x_spd_limit > 0 or snap.cs_limit > 0 or snap.x_turn_info > 0
    if has_navi_decel:
      self._rbox(dx - 55, dy - 38, 110, 48, _alpha(MSXY.BLUE, 210), 15, 2)
      self._text("APN", dx, dy, 35, rl.WHITE)
    elif snap.active_carrot >= 2:
      self._rbox(dx - 55, dy - 38, 110, 48, rl.Color(255, 255, 255, 190), 15, 2)
      self._text("APN", dx, dy, 35, rl.WHITE)
    elif snap.active_carrot >= 1:
      self._rbox(dx - 55, dy - 38, 110, 48, rl.Color(255, 255, 255, 190), 15, 2)
      self._text("APM", dx, dy, 35, rl.WHITE)
    if snap.wifi:
      self._text("Wi-Fi", dx, dy - 45, 30, rl.WHITE)

  def _draw_carrot_traffic_light(self, bx: int, by: int, snap: PanelSnapshot):
    red_light = snap.traffic_state == 1
    green_light = snap.traffic_state == 2
    size_red = size_green = 270
    if snap.traffic_state_carrot == 1:
      red_light = True
      size_red = int(size_red * 1.4)
    elif snap.traffic_state_carrot == 2:
      green_light = True
      size_green = int(size_green * 1.4)
    x_red, y_red = bx + 335, by + 67
    x_green, y_green = bx + 261, by + 146
    self._draw_texture_rect(self._traffic_red_icon, x_red - size_red // 2, y_red - size_red // 2, size_red, size_red,
                            rl.Color(255, 255, 255, 255 if red_light else 26))
    self._draw_texture_rect(self._traffic_green_icon, x_green - size_green // 2, y_green - size_green // 2,
                            size_green, size_green, rl.Color(255, 255, 255, 255 if green_light else 26))
    # Independent observer evidence/action next to the model lights.
    self._draw_signal_assist(bx + 390, by + 146, self._panel_max_x)

  def _draw_signal_assist(self, cx: float, cy: float, max_x: float) -> None:
    """ms-xy ui_draw_signal_assist: outer ring observation, inner ring NAV-priority recognition, action dot."""
    assist_mode = self._signal_assist_mode
    if not 1 <= assist_mode <= 4:
      return
    sm = ui_state.sm
    now = time.monotonic()
    display = self._signal_display_reader.read(1 <= assist_mode <= 3, now)
    try:
      plan_age = now - float(sm.recv_time["longitudinalPlan"])
      plan_valid = bool(sm.valid["longitudinalPlan"] and sm.alive["longitudinalPlan"]) and 0 <= plan_age <= .25
      plan = sm["longitudinalPlan"]
    except Exception:
      plan_valid = False
      plan = None
    paused = plan_valid and bool(plan.signalDetectionSuspended)
    # Mode 4 has no auxiliary camera control. Model correction has no action dot.
    action = int(plan.signalAssistAction) if assist_mode != 4 and plan_valid and not paused else 0
    palette = (rl.Color(160, 165, 170, 255), rl.Color(255, 75, 75, 255),
               rl.Color(60, 255, 120, 255), rl.Color(255, 185, 40, 255))
    cx = min(cx, max_x - 36)
    rl.draw_circle(int(cx), int(cy), 26, rl.Color(20, 25, 30, 200))
    use_plan_color = assist_mode in (3, 4) and plan_valid
    observed = int(plan.signalObservationColor) if use_plan_color else int(display.color(now))
    ring = palette[0 if paused or not 0 <= observed <= 3 else observed]
    if not use_plan_color and display.held(now) and not paused:
      ring = rl.Color(int(ring.r * .55), int(ring.g * .55), int(ring.b * .55), 255)
    rl.draw_ring(rl.Vector2(cx, cy), 24.5, 27.5, 0, 360, 48, ring)
    if paused:
      for side in (-1, 1):
        rl.draw_line_ex(rl.Vector2(cx + side * 7, cy - 12), rl.Vector2(cx + side * 7, cy + 12), 5, palette[0])
    elif assist_mode in (3, 4):
      nav_priority = plan_valid and bool(plan.signalFusionApplied)
      recognized = (int(plan.signalFusionPreferredColor) if nav_priority else int(plan.trafficState)) if plan_valid else 0
      recognized_index = recognized if not paused and recognized in (1, 2) else 0
      rl.draw_ring(rl.Vector2(cx, cy), 11, 15, 0, 360, 36, palette[recognized_index])
      if assist_mode == 3 and 1 <= action <= 3:
        rl.draw_circle(int(cx), int(cy), 6, palette[1 if action == 1 else 3 if action == 2 else 2])
    elif 1 <= action <= 3:
      rl.draw_circle(int(cx), int(cy), 7, palette[1 if action == 1 else 3 if action == 2 else 2])
    self._text("내비/콤마" if assist_mode == 4 else "신호보조", cx, cy + 27, 19, rl.Color(255, 255, 255, 200),
               border=1.0, align="center_top")
    if assist_mode in (3, 4):
      eligible = plan_valid and bool(plan.signalFusionApplied)
      distance = int(plan.signalFusionDistanceM) if eligible else -1
      text = (f"7:3 / {distance}m" if distance >= 0 else "7:3 / 거리미상") if eligible else "내비판단 대기"
      self._text(text, cx, cy + 48, 13, rl.Color(255, 255, 255, 230) if eligible else _alpha(MSXY.GREY, 170),
                 border=1.0, align="center_top")

  def _draw_carrot_speed_limit_box(self, bx: int, by: int, snap: PanelSnapshot):
    dx = bx + 75
    dy = by + 175
    conv = 1.0 if ui_state.is_metric else KM_TO_MILE
    if self._cam_detected(snap):
      target_speed = snap.x_spd_limit if snap.x_spd_limit > 0 else snap.display_limit
      limit_color = _alpha(MSXY.RED, 190)
      self._text("CAM", dx, dy - 45, 30, MSXY.RED)
    else:
      # Display-only vehicle navigation limit (4A3, else the last 4BE zone) first, else the app's road limit.
      target_speed = snap.display_limit if snap.display_limit > 0 else snap.n_road_limit
      limit_color = rl.Color(255, 255, 255, 190)
      self._text("LIMIT", dx, dy - 45, 30, rl.WHITE)
    disp_speed = int(target_speed * conv + 0.5)
    self._rbox(dx - 55, dy - 38, 110, 48, limit_color, 15, 2)
    self._text(str(disp_speed) if disp_speed > 0 else "-", dx, dy, 40, rl.WHITE)

  def _draw_carrot_device_state(self, rect: rl.Rectangle):
    if self._show_device_state <= 0:
      return
    dx = rect.x + rect.width - 120
    dy = rect.y + 340
    label_y_gap = 65
    step_y = 130
    rows = (
      ("CPU", self._cpu_temp_text, MSXY.RED if self._cpu_temp > 80 else rl.WHITE),
      ("DISK", self._disk_usage_text, rl.WHITE),
      ("MEM", self._memory_usage_text, MSXY.RED if self._memory_usage > 85 else rl.WHITE),
      ("VOLT", self._voltage_text, rl.WHITE),
    )
    for label, value, color in rows:
      self._text(label, dx, dy - label_y_gap, 40, rl.WHITE, border=0.0)
      self._text(value, dx, dy, 60, color, border=0.0)
      dy += step_y

  def _draw_lfa_icon(self, rect: rl.Rectangle, snap: PanelSnapshot) -> None:
    if snap.lat_active or snap.lat_enabled or snap.long_active:
      size = 128
      self._draw_texture_rect(self._ic_lfa_engaged, rect.x + rect.width - 120 - size // 2, rect.y + 45, size, size)

  def _draw_naver_signal_hud(self, rect: rl.Rectangle, hud_left: int, hud_top: int) -> bool:
    """Four read-only traffic-indication positions (red / amber / left / straight) above the panel."""
    sm = ui_state.sm
    try:
      if not sm.alive["carrotNavi"] or not sm.valid["carrotNavi"]:
        return False
      nav = sm["carrotNavi"]
      hud = nav.signalHud
      meta = hud.meta
      candidates = hud.candidates
      if len(candidates) > 4:
        return False
      lamps = [navi_signal_hud.Lamp(str(c.direction), str(c.state), bool(c.remainingValid), int(c.remainingSec),
                                    int(c.groupIndex), int(c.signalIndex)) for c in candidates]
      connected = bool(nav.connected) or bool(meta.present)
      lights = navi_signal_hud.four_lights(connected, bool(meta.present), int(time.monotonic() * 1e9),
                                           int(meta.receivedMonoTimeNanos), lamps)
    except Exception:
      return False
    if not lights.valid:
      return False

    width, height, gap = 475, 68, 10
    if rect.width < width + 16 or hud_top < height + gap + 8:
      return False
    x = max(8, min(hud_left, int(rect.width) - width - 8))
    y = hud_top - height - gap
    cy = y + height / 2.0
    phase_off = (int(time.monotonic() * 1e9) // 500_000_000) % 2 == 0
    enabled = (lights.red and not (lights.red_blink and phase_off),
               lights.amber and not (lights.amber_blink and phase_off),
               lights.left and not (lights.left_blink and phase_off),
               lights.straight and not (lights.straight_blink and phase_off))
    colors = (MSXY.RED, MSXY.ORANGE, MSXY.GREEN, MSXY.GREEN)
    self._rbox(x, y, width, height, rl.Color(0, 0, 0, 195), height / 2.0, 2, _alpha(MSXY.GREY, 170))
    for i, cx in enumerate((x + 43, x + 111, x + 179, x + 247)):
      if enabled[i]:
        rl.draw_circle(cx, int(cy), 27, _alpha(colors[i], 71))
      fill = rl.Color(49, 57, 67, 245) if i == 2 or not enabled[i] else colors[i]
      rl.draw_circle(cx, int(cy), 20, fill)
      if i == 2:
        arrow_color = MSXY.GREEN if enabled[i] else rl.Color(86, 97, 112, 235)
        for a, b in (((cx + 11, cy), (cx - 10, cy)), ((cx - 10, cy), (cx, cy - 9)), ((cx - 10, cy), (cx, cy + 9))):
          rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 5.0, arrow_color)
          rl.draw_circle_v(rl.Vector2(*b), 2.5, arrow_color)
    countdown = str(lights.remaining_seconds) if lights.remaining_valid else "--"
    shade = lights.countdown_shade
    time_color = (MSXY.RED if shade == navi_signal_hud.Shade.red else
                  MSXY.ORANGE if shade == navi_signal_hud.Shade.yellow else
                  MSXY.GREEN if shade == navi_signal_hud.Shade.green else rl.WHITE)
    self._text(countdown, x + 305, cy, 44, time_color if lights.remaining_valid else rl.Color(255, 255, 255, 155),
               border=0.0, align="left_center")
    return True

  def _draw_auto_overtake_hud(self, rect: rl.Rectangle, hud_left: int, hud_top: int) -> None:
    """Auto overtake state in the signal-bar slot while that bar has nothing to show. Display only."""
    sm = ui_state.sm
    try:
      if not sm.alive["modelV2"] or not sm.valid["modelV2"]:
        return
      state = int(sm["modelV2"].meta.autoOvertakeState)
    except Exception:
      return
    label = auto_overtake_hud.label(state)
    if label is None:
      return
    width, height, gap = 475, 68, 10
    if rect.width < width + 16 or hud_top < height + gap + 8:
      return
    x = max(8, min(hud_left, int(rect.width) - width - 8))
    y = hud_top - height - gap
    if state == auto_overtake_hud.WAITING or auto_overtake_hud.requests_torque(state):
      text_color = rl.Color(255, 200, 60, 255)
    elif state == auto_overtake_hud.OVERTAKING:
      text_color = MSXY.GREEN
    else:
      text_color = rl.Color(120, 200, 255, 255)
    self._rbox(x, y, width, height, rl.Color(0, 0, 0, 195), height / 2.0, 2, _alpha(MSXY.GREY, 170))
    self._text(label, x + width / 2.0, y + height / 2.0, 42, text_color, border=0.0, align="center")

  def _draw_date_time(self, rect: rl.Rectangle) -> None:
    show_datetime = self._show_date_time
    # Hidden during destination guidance so it never overlaps the top-left navigation HUD.
    if show_datetime <= 0 or self._n_go_pos_dist > 0:
      return

    self._refresh_date_time_text(time.localtime())

    x = int(rect.x + 170)
    y = int(rect.y + 120)

    if show_datetime in (1, 2):
      self._text(self._date_time_text, x, y, 100, rl.WHITE)
    if show_datetime in (1, 3):
      self._text(self._date_text, x, y + 70, 60, rl.WHITE)

  def _refresh_date_time_text(self, now: time.struct_time) -> None:
    minute_key = (now.tm_year, now.tm_yday, now.tm_hour, now.tm_min, now.tm_isdst)
    if minute_key == self._date_time_minute_key:
      return

    weekday = WEEKDAYS_KO[(now.tm_wday + 1) % 7]
    self._date_time_text = time.strftime("%H:%M", now)
    self._date_text = f"{time.strftime('%m-%d', now)}({weekday})"
    self._date_time_minute_key = minute_key

  def _get_tpms_color(self, tpms: float) -> rl.Color:
    if tpms < 5 or tpms > 60:
      return COLORS.WHITE_220
    if tpms < 31:
      return COLORS.TPMS_LOW
    return COLORS.WHITE_220

  def _get_tpms_text(self, tpms: float) -> str:
    if tpms < 5 or tpms > 60:
      return '  -'
    return f'{round(tpms):.0f}'

  def _draw_tpms(self, rect: rl.Rectangle) -> None:
    if self._show_tpms not in (1, 2, 3):
      return

    try:
      car_state = ui_state.sm['carState']
      tpms = car_state.tpms
      fl = float(tpms.fl)
      fr = float(tpms.fr)
      rl_v = float(tpms.rl)
      rr = float(tpms.rr)
      door_open = bool(car_state.doorOpenAny)
    except Exception:
      return

    bx = rect.x + rect.width - 125
    dw = 80

    if self._show_tpms in (1, 3):
      self._draw_tpms_values(bx, rect.y + 130, dw, fl, fr, rl_v, rr)
    if self._show_tpms in (2, 3):
      by = rect.y + rect.height - 280 / 2 + 15
      # ms-xy: car icon in the middle of the lower TPMS; a door-open icon blinks red 0.5 s / white 0.5 s,
      # restarting in red each time a door opens.
      car_size = 180
      show_red_door_icon = door_open and math.fmod(time.monotonic() - self._door_open_start, 1.0) < 0.5
      self._draw_texture_rect(self._ic_car_door_open if show_red_door_icon else self._ic_car,
                              bx - car_size // 2, by - car_size // 2 - 5, car_size, car_size)
      self._draw_tpms_values(bx, by, dw, fl, fr, rl_v, rr)

  def _draw_tpms_values(
    self, bx: float, by: float, dw: float,
    fl: float, fr: float, rl_v: float, rr: float,
  ) -> None:
    self._text(self._get_tpms_text(fl), bx - dw, by - 55, 40, self._get_tpms_color(fl))
    self._text(self._get_tpms_text(fr), bx + dw, by - 55, 40, self._get_tpms_color(fr))
    self._text(self._get_tpms_text(rl_v), bx - dw, by + 70, 40, self._get_tpms_color(rl_v))
    self._text(self._get_tpms_text(rr), bx + dw, by + 70, 40, self._get_tpms_color(rr))

  def _get_turn_info_hud_data(self) -> dict:
    try:
      cm = ui_state.sm["carrotMan"]
    except Exception:
      return {
        "active_carrot": 0,
        "x_turn_info": 0,
        "x_dist_to_turn": 0,
        "n_go_pos_dist": 0,
        "n_go_pos_time": 0,
        "atc_type": "",
        "sdi_descr": "",
        "road_name": "",
        "tbt_main_text": "",
      }

    try:
      active_carrot = int(cm.activeCarrot)
    except Exception:
      active_carrot = 0

    try:
      x_turn_info = int(cm.xTurnInfo)
    except Exception:
      x_turn_info = 0

    try:
      x_dist_to_turn = int(cm.xDistToTurn)
    except Exception:
      x_dist_to_turn = 0

    try:
      n_go_pos_dist = int(cm.nGoPosDist)
    except Exception:
      n_go_pos_dist = 0

    try:
      n_go_pos_time = int(cm.nGoPosTime)
    except Exception:
      n_go_pos_time = 0

    try:
      atc_type = str(cm.atcType or "")
    except Exception:
      atc_type = ""

    try:
      sdi_descr = str(cm.szSdiDescr or "")
    except Exception:
      sdi_descr = ""

    try:
      road_name = str(cm.szPosRoadName or "")
    except Exception:
      road_name = ""

    try:
      tbt_main_text = str(cm.szTBTMainText or "")
    except Exception:
      tbt_main_text = ""

    return {
      "active_carrot": active_carrot,
      "x_turn_info": x_turn_info,
      "x_dist_to_turn": x_dist_to_turn,
      "n_go_pos_dist": n_go_pos_dist,
      "n_go_pos_time": n_go_pos_time,
      "atc_type": atc_type,
      "sdi_descr": sdi_descr,
      "road_name": road_name,
      "tbt_main_text": tbt_main_text,
    }

  def _format_turn_distance_text(self, dist_m: int) -> str:
    if dist_m <= 0:
      return ""

    if ui_state.is_metric:
      if dist_m < 1000:
        return f"{dist_m} m"
      return f"{dist_m / 1000.0:.1f} km"
    else:
      if dist_m < 1609:
        return f"{int(dist_m * 3.28084)} ft"
      return f"{dist_m / 1609.344:.1f} mi"

  def _format_eta_text(self, remain_sec: int) -> str:
    if remain_sec <= 0:
      return ""

    # Arrival time is wall-clock based; monotonic time cannot be converted to local time.
    eta_tm = time.localtime(time.time() + remain_sec)  # noqa: TID251
    remain_min = remain_sec / 60.0
    return f"도착: {remain_min:.1f}분({eta_tm.tm_hour:02d}:{eta_tm.tm_min:02d})"

  def _format_go_pos_distance_text(self, dist_m: int) -> str:
    if dist_m <= 0:
      return ""

    if ui_state.is_metric:
      return f"{dist_m / 1000.0:.1f}km"
    else:
      return f"{dist_m / 1000.0 * KM_TO_MILE:.1f}mile"

  def _draw_text_left_bottom(self, text: str, x: float, y: float, size: int, color, font=None, border_width: float = 2.0, shadow_offset: float = 4.0):
    if not text:
      return

    draw_text_ui_style(
      text, x, y, size, color,
      font=font or self._font_display,
      border_width=border_width,
      shadow_offset=shadow_offset,
      align="left_bottom",
    )

  def _draw_turn_icon(self, turn_info: int, bx: int, by: int, icon_size: int = 140):
    if turn_info == 1:
      self._draw_texture_rect(self._ic_turn_l, bx - icon_size / 2, by - icon_size / 2, icon_size, icon_size)
    elif turn_info == 2:
      self._draw_texture_rect(self._ic_turn_r, bx - icon_size / 2, by - icon_size / 2, icon_size, icon_size)
    elif turn_info == 3:
      self._draw_texture_rect(self._ic_lane_change_l, bx - icon_size / 2, by - icon_size / 2, icon_size, icon_size)
    elif turn_info == 4:
      self._draw_texture_rect(self._ic_lane_change_r, bx - icon_size / 2, by - icon_size / 2, icon_size, icon_size)
    elif turn_info == 7:
      self._draw_texture_rect(self._ic_turn_u, bx - icon_size / 2, by - icon_size / 2, icon_size, icon_size)
    elif turn_info == 6:
      draw_text_ui_style(
        "TG", bx, by + 20, 35, rl.WHITE,
        font=self._font_display,
        border_width=2.0,
        shadow_offset=4.0,
        align="center_bottom",
      )
    elif turn_info == 8:
      draw_text_ui_style(
        "목적지", bx, by + 20, 35, rl.WHITE,
        font=self._font_display,
        border_width=2.0,
        shadow_offset=4.0,
        align="center_bottom",
      )
    else:
      draw_text_ui_style(
        f"감속:{turn_info}", bx, by + 20, 35, rl.WHITE,
        font=self._font_display,
        border_width=2.0,
        shadow_offset=4.0,
        align="center_bottom",
      )

  def _get_lane_info_hud_data(self) -> dict | None:
    try:
      sm = ui_state.sm
      navi = sm["carrotNavi"]
      if not bool(navi.connected):
        return None
      lane = navi.laneCurrent
      if not bool(lane.meta.present) or not bool(lane.visible):
        return None
      # Item timestamps need not advance for on-change delivery. Check the
      # publisher heartbeat instead, and honor explicit clears/disconnects.
      recv_time = float(sm.recv_time["carrotNavi"])
      age = time.monotonic() - recv_time
      if not math.isfinite(recv_time) or recv_time <= 0 or not 0 <= age <= 5.0:
        return None
      if hasattr(sm, "valid") and not sm.valid.get("carrotNavi", False):
        return None

      count = int(lane.count)
      if not 1 <= count <= 16 or any(len(values) > count for values in (lane.turnInfo, lane.available, lane.etcInfo)):
        return None
      turn_info = [int(v) for v in lane.turnInfo]
      available = [int(v) for v in lane.available]
      etc_info = [int(v) for v in lane.etcInfo]
    except Exception:
      return None

    return {
      "count": count,
      "turn_info": turn_info,
      "available": available,
      "etc_info": etc_info,
    }

  def _draw_lane_arrow(self, turn_code: int | None, cx: float, cy: float, size: float, color: rl.Color) -> None:
    # TMAP laneTurnInfo flags, not nTBTTurnType maneuver codes:
    # https://tmapapi.tmapmobility.com/main.html#androidEDCSDK/docs/androidDoc.RGData_laneInfo
    half = size * 0.34
    stroke = max(2.5, size * 0.10)
    head = max(5.0, size * 0.24)
    if turn_code is None or not 0 < turn_code <= 0x3f:
      rl.draw_line_ex(rl.Vector2(cx - half * 0.55, cy), rl.Vector2(cx + half * 0.55, cy), stroke, color)
      return

    paths = (
      (0x01, ((.45, 1), (.45, -.45), (-.45, -.45), (-.45, .55))),  # U-turn
      (0x02, ((0, 1), (0, -.15), (-1, -.15))),  # Left turn
      (0x04, ((0, 1), (0, 0), (-1, -1))),  # Toward left
      (0x08, ((0, 1), (0, -1))),  # Straight
      (0x10, ((0, 1), (0, 0), (1, -1))),  # Toward right
      (0x20, ((0, 1), (0, -.15), (1, -.15))),  # Right turn
    )
    for bit, points in paths:
      if not turn_code & bit:
        continue
      vertices = [rl.Vector2(cx + x * half, cy + y * half) for x, y in points]
      previous, tip = vertices[-2:]
      dx, dy = tip.x - previous.x, tip.y - previous.y
      length = math.hypot(dx, dy)
      ux, uy = dx / length, dy / length
      base = rl.Vector2(tip.x - ux * head, tip.y - uy * head)
      vertices[-1] = base
      for a, b in zip(vertices, vertices[1:]):
        rl.draw_line_ex(a, b, stroke, color)
      # Counter-clockwise in screen coordinates, including the down-facing U-turn.
      rl.draw_triangle(tip,
                       rl.Vector2(base.x + uy * head * .55, base.y - ux * head * .55),
                       rl.Vector2(base.x - uy * head * .55, base.y + ux * head * .55), color)

  def _draw_lane_info_hud(self, rect: rl.Rectangle) -> None:
    if rect.width < 1200:
      return

    lane_info = self._get_lane_info_hud_data()
    if lane_info is None:
      return

    tbt_info = self._get_turn_info_hud_data()
    tbt_visible = tbt_info["n_go_pos_dist"] > 0 and tbt_info["n_go_pos_time"] > 0

    panel_w = min(790, rect.width - 515)
    panel_h = 104
    panel_x = int(rect.x + rect.width - panel_w - 10)
    # Reserve the lower HUD/TPMS band even when no TBT card is visible.
    lower_top = rect.y + rect.height - (310 if tbt_visible else 230)
    panel_y = int(lower_top - 12 - panel_h)
    if panel_y < rect.y + UI_CONFIG.header_height:
      return

    self._draw_round_box(
      panel_x,
      panel_y,
      panel_w,
      panel_h,
      rl.Color(0, 0, 0, 120),
      line_color=rl.WHITE,
      roundness=20.0 / panel_h,
      segments=10,
      line_thickness=2,
    )

    count = lane_info["count"]
    turn_info = lane_info["turn_info"]
    available = lane_info["available"]
    etc_info = lane_info["etc_info"]

    lanes_area_x = panel_x + 16
    lanes_area_w = panel_w - 150
    gap = 8.0
    cell_w = min(68.0, (lanes_area_w - gap * (count - 1)) / count)
    cell_h = 78.0
    total_w = cell_w * count + gap * (count - 1)
    start_x = lanes_area_x + (lanes_area_w - total_w) * 0.5
    cell_y = panel_y + (panel_h - cell_h) * 0.5

    for idx in range(count):
      avail_val = available[idx] if idx < len(available) else 0
      turn_code = turn_info[idx] if idx < len(turn_info) else None
      etc_val = etc_info[idx] if idx < len(etc_info) else 0
      # Availability carries direction bits; recommendation is a separate flag.
      is_available = (turn_code is not None and 0 < turn_code <= 0x3f and
                      0 < avail_val <= 0x3f and not avail_val & ~turn_code)
      if is_available and 0 <= etc_val <= 0xff and etc_val & 0x80:
        fill = rl.Color(125, 225, 145, 195)  # Recommended lane
        outline = rl.Color(90, 230, 120, 240)
        arrow_color = rl.WHITE
      elif is_available:
        fill = rl.Color(95, 185, 255, 185)  # Available lane
        outline = rl.Color(135, 210, 255, 240)
        arrow_color = rl.WHITE
      else:
        fill = rl.Color(105, 112, 125, 165)  # Unavailable or unknown
        outline = rl.Color(150, 158, 170, 200)
        arrow_color = rl.Color(210, 215, 225, 180)

      cell_x = start_x + idx * (cell_w + gap)
      self._draw_round_box(
        cell_x,
        cell_y,
        cell_w,
        cell_h,
        fill,
        line_color=outline,
        roundness=12.0 / cell_h,
        segments=8,
        line_thickness=2,
      )

      if turn_code is None:
        arrow_color = rl.Color(arrow_color.r, arrow_color.g, arrow_color.b, min(arrow_color.a, 140))
      self._draw_lane_arrow(turn_code, cell_x + cell_w * 0.5, cell_y + cell_h * 0.5, min(cell_w, cell_h) * 0.65, arrow_color)

    # currentLane is copied without a documented index base. Do not guess an
    # ego-lane highlight or turn a route recommendation into vehicle localization.
    lane_num_text = f"-/{count}"
    draw_text_ui_style(
      lane_num_text,
      panel_x + panel_w - 74,
      panel_y + panel_h * 0.5 + 22,
      42,
      rl.WHITE,
      font=self._font_display,
      border_width=2.0,
      shadow_offset=4.0,
      align="center_bottom",
    )

  def _draw_turn_info_hud(self, rect: rl.Rectangle):
    if rect.width < 1200:
      return

    info = self._get_turn_info_hud_data()
    n_go_pos_dist = info["n_go_pos_dist"]
    n_go_pos_time = info["n_go_pos_time"]
    x_turn_info = info["x_turn_info"]
    x_dist_to_turn = info["x_dist_to_turn"]
    has_goal = n_go_pos_dist > 0 and n_go_pos_time > 0

    if not has_goal and x_turn_info <= 0:
      return

    box_w = 790 if has_goal else 360
    tbt_x = int(rect.x + rect.width - box_w - 10)
    tbt_y = int(rect.y + rect.height - 250)

    self._draw_round_box(
      tbt_x,
      tbt_y - 60,
      box_w,
      300,
      rl.Color(0, 0, 0, 120),
      line_color=rl.WHITE,
      roundness=30.0 / 300.0,
      segments=12,
      line_thickness=2,
    )

    if info["tbt_main_text"]:
      self._draw_text_left_bottom(
        info["tbt_main_text"], tbt_x + 20, tbt_y - 15, 40, rl.WHITE,
        font=self._font_display, border_width=2.0, shadow_offset=4.0,
      )

    if x_turn_info > 0:
      bx = tbt_x + 100
      by = tbt_y + 85
      atc_type = info["atc_type"]
      atc_active_type = bool(atc_type and atc_type not in ("none", "none prepare"))

      if atc_active_type:
        fill_color = rl.Color(0, 255, 0, 100) if "prepare" in atc_type else rl.GREEN
        self._draw_round_box(
          bx - 80, by - 90, 160, 230,
          fill_color,
          line_color=rl.BLACK,
          roundness=15.0 / 230.0,
          segments=8,
          line_thickness=1,
        )

      self._draw_turn_icon(x_turn_info, bx, by, 140)

      dist_text = self._format_turn_distance_text(x_dist_to_turn)
      if dist_text:
        draw_text_ui_style(
          dist_text,
          bx, by + 120, 40, rl.WHITE,
          font=self._font_bold,
          border_width=2.0,
          shadow_offset=4.0,
          align="center_bottom",
        )

      if not has_goal:
        if atc_active_type:
          if "canceled" in atc_type:
            atc_label, atc_color = "ATC 취소", rl.YELLOW
          elif "prepare" in atc_type:
            atc_label, atc_color = "ATC 준비", rl.Color(180, 255, 180, 255)
          else:
            atc_label, atc_color = "ATC 작동", rl.GREEN
        else:
          atc_label, atc_color = "V-NAVI", COLORS.VEHICLE_NAVI_LAVENDER
        self._draw_text_left_bottom(
          atc_label, tbt_x + 195, tbt_y + 100, 34, atc_color,
          font=self._font_bold, border_width=2.0, shadow_offset=4.0,
        )

    if not has_goal:
      return

    if info["sdi_descr"]:
      label_x = tbt_x + 200
      label_y = tbt_y + 200
      size = measure_text_cached(self._font_display, info["sdi_descr"], 40)
      box_h = max(48, int(size.y + 13))
      self._draw_round_box(
        label_x - 10,
        label_y - int(size.y) - 2,
        int(size.x) + 20,
        box_h,
        rl.GREEN,
        roundness=10.0 / box_h,
        segments=8,
        line_thickness=0,
      )
      self._draw_text_left_bottom(
        info["sdi_descr"], label_x, label_y, 40, rl.WHITE,
        font=self._font_display, border_width=1.5, shadow_offset=3.0,
      )
    elif info["road_name"]:
      self._draw_text_left_bottom(
        info["road_name"], tbt_x + 200, tbt_y + 200, 40, rl.WHITE,
        font=self._font_display, border_width=1.5, shadow_offset=3.0,
      )

    eta_text = self._format_eta_text(n_go_pos_time)
    if eta_text:
      self._draw_text_left_bottom(
        eta_text, tbt_x + 190, tbt_y + 80, 50, rl.WHITE,
        font=self._font_bold, border_width=2.0, shadow_offset=4.0,
      )

    go_dist_text = self._format_go_pos_distance_text(n_go_pos_dist)
    if go_dist_text:
      self._draw_text_left_bottom(
        go_dist_text, tbt_x + 310, tbt_y + 130, 50, rl.WHITE,
        font=self._font_bold, border_width=2.0, shadow_offset=4.0,
      )

  def _draw_set_speed_carrot(self, rect: rl.Rectangle) -> None:
    # ms-xy drawHud anchor
    bx = int(rect.x + 140)
    by = int(rect.y + rect.height - 230)
    self._panel_max_x = rect.x + rect.width

    snap = self._read_panel_snapshot()
    self._draw_carrot_main_background(bx, by)
    # Read-only navigation signal candidates above the panel; with none (highways) the slot shows auto overtake.
    if not self._draw_naver_signal_hud(rect, bx - 120, by - 85):
      self._draw_auto_overtake_hud(rect, bx - 120, by - 85)
    self._draw_current_speed_center(rect, snap)
    self._draw_carrot_speed_panel(bx, by, snap)
    self._draw_carrot_lower_status(bx, by, snap)
    self._draw_carrot_speed_limit_box(bx, by, snap)
    self._draw_carrot_device_state(rect)
    self._draw_lfa_icon(rect, snap)

    self._draw_turn_info_hud(rect)
    self._draw_lane_info_hud(rect)

  def _draw_reverse_dim(self, rect: rl.Rectangle) -> None:
    """ms-xy: the whole onroad view is dimmed while the gear is in reverse (alerts stay on top)."""
    try:
      if not ui_state.sm.alive['carState'] or str(ui_state.sm['carState'].gearShifter) != 'reverse':
        return
    except Exception:
      return
    rl.draw_rectangle(int(rect.x), int(rect.y), int(rect.width), int(rect.height), rl.Color(0, 0, 0, 180))


class PlotRenderer:
  PLOT_MAX = 400

  def __init__(self):
    self._plot_size = 0
    self._plot_index = 0
    self._plot_queue = [[0.0] * self.PLOT_MAX for _ in range(3)]
    self._plot_min = 0.0
    self._plot_max = 0.0
    self._plot_x = 350.0
    self._plot_width = 1000.0
    self._plot_y = 40.0
    self._plot_height = 300.0
    self._plot_dx = 2.0
    self._show_plot_mode_prev = -1
    self._ready = False
    self._title = ''

  def _clear(self):
    self._plot_size = 0
    self._plot_index = 0
    self._plot_min = 0.0
    self._plot_max = 0.0
    self._plot_queue = [[0.0] * self.PLOT_MAX for _ in range(3)]

  def _make_plot_data(self, sm, show_plot_mode: int):
    car_state = sm['carState']
    lp = sm['longitudinalPlan']
    car_control = sm['carControl']
    controls_state = sm['controlsState']

    a_ego = float(car_state.aEgo)
    v_ego = float(car_state.vEgo)

    accel = 0.0
    try:
      accel = float(lp.accels[0])
    except Exception:
      pass

    speeds_0 = 0.0
    try:
      speeds_0 = float(lp.speeds[0])
    except Exception:
      pass

    accel_out = 0.0
    try:
      accel_out = float(car_control.actuators.accel)
    except Exception:
      pass

    if show_plot_mode in (0, 1):
      return [a_ego, accel, accel_out], '1.Accel (Y:a_ego, G:a_target, O:a_out)'

    if show_plot_mode == 2:
      return [speeds_0, v_ego, a_ego], '2.Speed/Accel(Y:speed_0, G:v_ego, O:a_ego)'

    if show_plot_mode == 3:
      pos_32 = 0.0
      vel_32 = 0.0
      vel_0 = 0.0
      try:
        pos_32 = float(sm['modelV2'].position.x[32])
      except Exception:
        pass
      try:
        vel_32 = float(sm['modelV2'].velocity.x[32])
      except Exception:
        pass
      try:
        vel_0 = float(sm['modelV2'].velocity.x[0])
      except Exception:
        pass
      return [pos_32, vel_32, vel_0], '3.Model(Y:pos_32, G:vel_32, O:vel_0)'

    if show_plot_mode == 4:
      a_lead_k = 0.0
      v_rel = 0.0
      try:
        a_lead_k = float(sm['radarState'].leadOne.aLeadK)
      except Exception:
        pass
      try:
        v_rel = float(sm['radarState'].leadOne.vRel)
      except Exception:
        pass
      return [accel, a_lead_k, v_rel], '4.Lead(Y:accel, G:a_lead, O:v_rel)'

    if show_plot_mode == 5:
      a_lead = 0.0
      j_lead = 0.0
      try:
        a_lead = float(sm['radarState'].leadOne.aLead)
      except Exception:
        pass
      try:
        j_lead = float(sm['radarState'].leadOne.jLead)
      except Exception:
        pass
      return [a_ego, a_lead, j_lead], '5.Lead(Y:a_ego, G:a_lead, O:j_lead)'

    if show_plot_mode == 6:
      actual_lat_accel = 0.0
      desired_lat_accel = 0.0
      output = 0.0
      try:
        actual_lat_accel = float(controls_state.lateralControlState.torqueState.actualLateralAccel) * 10.0
      except Exception:
        pass
      try:
        desired_lat_accel = float(controls_state.lateralControlState.torqueState.desiredLateralAccel) * 10.0
      except Exception:
        pass
      try:
        output = float(controls_state.lateralControlState.torqueState.output) * 10.0
      except Exception:
        pass
      return [actual_lat_accel, desired_lat_accel, output], '6.Steer(Y:actual, G:desire, O:output)'

    if show_plot_mode == 7:
      actual_angle = float(car_state.steeringAngleDeg)
      target_angle = 0.0
      angle_offset = 0.0
      try:
        target_angle = float(car_control.actuators.steeringAngleDeg)
      except Exception:
        pass
      try:
        angle_offset = float(sm['liveParameters'].angleOffsetDeg) * 10.0
      except Exception:
        pass
      return [actual_angle, target_angle, angle_offset], '7.SteerA (Y:Actual, G:Target, O:Offset*10)'

    if show_plot_mode == 8:
      curvature = 0.0
      try:
        curvature = float(car_control.actuators.curvature) * 10000.0
      except Exception:
        pass
      return [curvature, curvature, curvature], '8.Curvature (*10000)'

    return [0.0, 0.0, 0.0], 'no data'

  def _update_plot_queue(self, plot_data):
    self._plot_index = (self._plot_index + 1) % self.PLOT_MAX

    for i in range(3):
      self._plot_queue[i][self._plot_index] = float(plot_data[i])

    if self._plot_size < self.PLOT_MAX:
      self._plot_size += 1

    self._plot_min = float('inf')
    self._plot_max = float('-inf')
    for i in range(3):
      values = self._plot_queue[i][:self._plot_size] if self._plot_size < self.PLOT_MAX else self._plot_queue[i]
      self._plot_min = min(self._plot_min, min(values))
      self._plot_max = max(self._plot_max, max(values))

    if self._plot_min == float('inf'):
      self._plot_min = -2.0
    if self._plot_max == float('-inf'):
      self._plot_max = 2.0

    if self._plot_min > -2.0:
      self._plot_min = -2.0
    if self._plot_max < 2.0:
      self._plot_max = 2.0

  def _draw_plotting(self, index: int, x_base: float, y_base: float, color, font):
    if self._plot_size <= 0:
      return

    plot_range = self._plot_max - self._plot_min
    plot_ratio = self._plot_height if plot_range < 1.0 else (self._plot_height / plot_range)

    prev = None
    latest_x = None
    latest_y = None
    latest_value = 0.0

    for i in range(self._plot_size):
      data = self._plot_queue[index][(self._plot_index - i + self.PLOT_MAX) % self.PLOT_MAX]
      plot_y = y_base + self._plot_height - (data - self._plot_min) * plot_ratio
      plot_x = x_base + (self._plot_size - i) * self._plot_dx

      pt = rl.Vector2(plot_x, plot_y)
      if prev is not None:
        rl.draw_line_ex(prev, pt, 3.0, color)
      else:
        latest_x = plot_x
        latest_y = plot_y
        latest_value = data
      prev = pt

    if latest_x is not None and latest_y is not None:
      draw_text_ui_style(
        f'{latest_value:.2f}', latest_x + 50, latest_y + (40 if index > 0 else 0), 40, color,
        font=font, border_width=2.0, shadow_offset=4.0, align='center_bottom',
      )

  def draw(self, rect: rl.Rectangle, font, show_plot_mode: int) -> None:
    self.update(show_plot_mode)
    self.paint(rect, font)

  def update(self, show_plot_mode: int) -> None:
    self._ready = False
    if show_plot_mode == 0:
      return
    try:
      if not ui_state.sm.alive['carState'] or not ui_state.sm.alive['longitudinalPlan']:
        return
    except Exception:
      return

    if show_plot_mode != self._show_plot_mode_prev:
      self._clear()
      self._show_plot_mode_prev = show_plot_mode

    try:
      plot_data, title = self._make_plot_data(ui_state.sm, show_plot_mode)
    except Exception:
      return

    self._update_plot_queue(plot_data)
    self._title = title
    self._ready = True

  def paint(self, rect: rl.Rectangle, font) -> None:
    if not self._ready or rect.width < 1200:
      return

    x_base = rect.x + self._plot_x
    y_base = rect.y + self._plot_y
    colors = [rl.YELLOW, rl.GREEN, rl.Color(255, 165, 0, 255)]

    for i in range(3):
      self._draw_plotting(i, x_base, y_base, colors[i], font)

    draw_text_ui_style(
      self._title, x_base + 400, y_base - 20, 25, rl.WHITE,
      font=font, border_width=2.0, shadow_offset=4.0, align='center_bottom',
    )
