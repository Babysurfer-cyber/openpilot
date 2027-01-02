"""What the current onroad HUD shows, as one JSON text per UI tick for the native (modern) onroad renderer.

The renderer reads the road, the lead, the speed and the alerts itself. Everything this branch decides in its own HUD
code (navigation box, traffic bar, traffic events, auto overtake, set speed, badges, lamps, ...) comes
from the same objects the current UI uses, so both screens always say the same. Nothing is drawn here.

The keys are read by onroad_native/crates/ingest/src/hud.rs. Lengths are pixels of the 2160 x 1080 screen.
"""
import json
import math
import time

import pyray as rl

from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.carrot_hud import auto_overtake_hud, navi_signal_hud, route_progress, vehicle_navi_hud
from openpilot.selfdrive.ui.carrot_hud import traffic_event_hud as te
from openpilot.selfdrive.ui.carrot_hud.atc_icon import blinker_pulse
from openpilot.selfdrive.ui.carrot_param_cache import BorderParamSnapshot, TimedSnapshotCache, read_border_params
from openpilot.selfdrive.ui.onroad import desire_draw
from openpilot.selfdrive.ui.onroad.border_hud import DECEL_BAR_FULL, BorderBarFilter, border_lamps, corner_texts
from openpilot.selfdrive.ui.onroad.exp_button import experimental_icon_shown
from openpilot.selfdrive.ui.onroad.hud_renderer import HudRenderer, KM_TO_MILE
from openpilot.selfdrive.ui.onroad.second_lead import second_lead_slows
from openpilot.selfdrive.ui.onroad.signal_boxes import frame_boxes
from openpilot.selfdrive.ui.onroad.slow_object_mark import mark_visible, speed_text
from openpilot.selfdrive.ui.onroad.turn_info_hud import RouteBar, format_distance
from openpilot.selfdrive.ui.ui_state import ui_state

SCREEN_W, SCREEN_H = 2160, 1080
VISION_LEAD_OFFSET = 1.52  # model_renderer: camera to radar
ERROR_LOG_INTERVAL = 60.0
# Why the screen recording did not work (Recorder.fault), Korean and English.
RECORD_FAULTS = {'full': ('저장공간 부족', 'Storage full'), 'failed': ('녹화 실패', 'Not recorded')}


def arrival_words(remaining_s: int, korean: bool, wall_now: float) -> str:
  """Arrival clock time: local device time plus the remaining route seconds, 12 h clock."""
  local = time.localtime(wall_now + remaining_s)
  clock = f"{local.tm_hour % 12 or 12}:{local.tm_min:02d}"
  morning = local.tm_hour < 12
  return f"{'오전' if morning else '오후'} {clock} 도착" if korean else f"Arrive {clock} {'am' if morning else 'pm'}"


def remaining_words(dist_m: int, korean: bool, is_metric: bool) -> str:
  value = f"{dist_m / 1000.0 * (1.0 if is_metric else KM_TO_MILE):.1f}{'km' if is_metric else 'mi'}"
  return f"{value} 남음" if korean else f"{value} left"


def _distance(dist_m: int, is_metric: bool) -> list[str]:
  """Number and unit."""
  return format_distance(dist_m, is_metric).split(' ', 1)


def pedal_sets_speed(gas_pressed: bool, state) -> bool:
  """The driver's pedal decides the speed: the accelerator, or the brake held while engaging at a standstill.

  Taking the steering wheel ends up in the same `overriding` state, but the cruise goes on, so the set speed and the
  gap keep their colour (owner request 2026-12-31).
  """
  return bool(gas_pressed) or state == log.SelfdriveState.OpenpilotState.preEnabled


def _route_bar(bar: RouteBar | None, is_metric: bool, korean: bool) -> dict | None:
  if bar is None:
    return None
  state = bar.state
  out: dict = {"travelled": 0.0, "parts": [], "marks": [], "label": "", "plain": bar.segments is None}
  if state.visible and state.total_m > 0:
    out["travelled"] = round(state.fraction, 4)
    for s in bar.segments or ():
      start, end = max(0.0, s.start_m / state.total_m), min(1.0, (s.start_m + s.length_m) / state.total_m)
      if s.code != 0 and end > start:
        out["parts"].append([round(start, 4), round(end, 4), s.code])
    if bar.atc_fraction is not None:
      out["marks"].append(round(bar.atc_fraction, 4))
    marks_m = [*(route_progress.SAFE_PREVIEW_MARKS_M if bar.safe_marks else ()),
               *(vehicle_navi_hud.TRAFFIC_BAR_MARKS_M if bar.stock else ())]
    out["marks"] += [round(mark_m / state.total_m, 4) for mark_m in marks_m]
  if bar.stock:
    out["label"] = f"{'순정' if korean else 'OEM'} {'2km' if is_metric else '1.2mi'}"
  elif bar.safe_marks:
    out["label"] = "1km" if is_metric else "0.6mi"
  return out


class NativeHud:
  """Runs the current HUD's state (HudRenderer and its parts) without drawing it."""

  def __init__(self, recorder=None):
    self._recorder = recorder  # native_recorder.Recorder: the car icon is its button
    self._hud = HudRenderer()
    # The rectangle the current UI draws its HUD in: the sizes some elements ask for are those of the full screen.
    self._hud._rect = rl.Rectangle(UI_BORDER_SIZE, UI_BORDER_SIZE, SCREEN_W - 2 * UI_BORDER_SIZE, SCREEN_H - 2 * UI_BORDER_SIZE)
    self._bars = BorderBarFilter()
    self._border_params = TimedSnapshotCache(
      BorderParamSnapshot(), lambda: read_border_params(ui_state.params))
    self._lane_info = 1
    self._lane_info_next = 0.0
    self._error_log_at = 0.0

  @property
  def lane_blink(self):
    return self._hud.lane_blink

  @property
  def plot_mode(self) -> int:
    return min(max(self._hud._show_plot_mode, 0), 255)

  def update(self) -> str:
    """One UI tick. Call it on every tick: blink phases and filters count these calls."""
    now = time.monotonic()
    self._hud._refresh_hud_params(now)
    self._hud._update_state()
    if now >= self._lane_info_next:
      self._lane_info_next = now + 1.0
      try:
        self._lane_info = ui_state.params.get_int("ShowLaneInfo")
      except Exception:
        pass
    members: list[str] = []
    for part in (self._panel, self._status, self._navigation, self._signals, self._road, self._border):
      try:
        text = json.dumps(part(ui_state.sm, now), ensure_ascii=False, separators=(',', ':'), allow_nan=False)
      except Exception as e:  # one bad value must not take the rest of the screen away
        if now >= self._error_log_at:
          self._error_log_at = now + ERROR_LOG_INTERVAL
          cloudlog.exception(f"native hud: {part.__name__}: {e}")
        continue
      if text != '{}':
        members.append(text[1:-1])
    return '{' + ','.join(members) + '}'

  # ---- lower left panel -----------------------------------------------------------------------------------------

  def _panel(self, sm, now: float) -> dict:
    hud = self._hud
    snap = hud._read_panel_snapshot()
    camera, limit = hud._speed_limit(snap)
    out: dict = {
      "metric": bool(ui_state.is_metric),
      "korean": hud._korean,
      "speed_tone": hud._speed_tone(snap),
      "cruise": {"text": hud._cruise_text, "pump": round((hud._cruise_size - 110.0) / 7.0),
                 "hidden": bool(snap.long_active and snap.gas_pressed and hud._blink_timer > 7),
                 "pedal": pedal_sets_speed(snap.gas_pressed, sm["selfdriveState"].state)},
      "mode": {"kind": snap.driving_mode, "text": hud._driving_mode_badge(snap.driving_mode)[0], "atc": hud._atc_enabled,
               "hidden": hud._auto_text_hidden and snap.driving_mode == 5},
      "gap": max(0, min(hud._get_cruise_gap(), 4)),
      "light": {"red": 1 in (snap.traffic_state, snap.traffic_state_carrot),
                "green": 2 in (snap.traffic_state, snap.traffic_state_carrot), "app": snap.traffic_state_carrot in (1, 2)},
      "apn": hud._apn_state(snap),
      "wifi": snap.wifi,
      "limit": {"camera": camera, "value": limit},
      "wheel": {"on": bool(snap.lat_active or snap.lat_enabled or snap.long_active)},
    }
    if offer := hud._speed_offer(snap):
      out["offer"] = list(offer)
    elif snap.apply_source:
      speed = snap.apply_speed if ui_state.is_metric else snap.apply_speed * KM_TO_MILE + 0.5
      out["source"] = [snap.apply_source, str(int(speed))]
    if hud._remote_battery.connected:
      out["remote"] = {"battery": hud._remote_battery.battery}
    car_state, state = sm["carState"], sm["selfdriveState"]
    if math.isfinite(car_state.steeringAngleDeg):
      out["wheel"]["angle"] = round(float(car_state.steeringAngleDeg), 1)
    out["wheel"]["ready"] = bool(state.engageable or state.enabled)
    out["wheel"]["experimental"] = experimental_icon_shown(state.experimentalMode, sm["longitudinalPlan"].xState)
    return out

  def _status(self, sm, now: float) -> dict:
    hud = self._hud
    out: dict = {"debug": hud._carrot_debug_text if hud._show_debug_ui > 1 else "",
                 "online": sm["deviceState"].networkType.raw != log.DeviceState.NetworkType.none,
                 "reverse": bool(sm.alive["carState"]) and str(sm["carState"].gearShifter) == "reverse"}
    if rows := hud.device_rows(now):
      out["device"] = rows
    if hud._show_tpms in (1, 2, 3):
      car_state = sm["carState"]
      tires = [float(v) for v in (car_state.tpms.fl, car_state.tpms.fr, car_state.tpms.rl, car_state.tpms.rr)]
      out["tires"] = {"place": hud._show_tpms, "values": [hud._get_tpms_text(v).strip() for v in tires],
                      "low": [5 <= v < 31 for v in tires],
                      "door": bool(car_state.doorOpenAny) and hud._door_blink_on()}
    if self._recorder is not None:
      # `on` from the tap on. The first picture is written a second or two later, and the renderer knows when.
      recording, fault = self._recorder.is_recording(), RECORD_FAULTS.get(self._recorder.fault())
      out["record"] = {"on": recording, "fault": fault[0 if hud._korean else 1] if fault else ""}
    return out

  # ---- top left -------------------------------------------------------------------------------------------------

  def _navigation(self, sm, now: float) -> dict:
    metric, korean = bool(ui_state.is_metric), self._hud._korean
    frame, event = self._hud._turn_info.frame, self._hud._traffic_event.display
    out: dict = {}
    if frame.panel is not None:
      panel = frame.panel
      wall_now = time.time()  # noqa: TID251 - arrival is a wall-clock time
      out["route"] = {"arrival": arrival_words(panel.go_pos_time_s, korean, wall_now),
                      "remaining": remaining_words(panel.go_pos_dist_m, korean, metric),
                      "bar": _route_bar(panel.bar, metric, korean)}
      if panel.turn > 0:
        out["route"] |= {"turn": panel.turn, "icon": panel.show_icon, "distance": _distance(panel.turn_distance_m, metric)}
    if frame.safe_bar is not None:
      out["bar"] = _route_bar(frame.safe_bar, metric, korean)
    if frame.vnavi is not None:
      box = frame.vnavi
      out["turn"] = {"icon": box.icon.name.lower(), "shown": box.show_icon, "alpha": round(box.alpha, 2),
                     "distance": _distance(box.distance_m, metric)}
    if event.visible and te.known(event.category):
      place = te.box(frame.traffic_event_anchor, int(self._hud._rect.width))
      if place.w > 0:
        color = te.color(event.category)
        out["event"] = {"x": place.x + UI_BORDER_SIZE, "y": place.y + UI_BORDER_SIZE, "w": place.w, "h": place.h,
                        "color": [color.r, color.g, color.b], "name": te.name(event.category, korean),
                        "distance": te.distance_text(event.distance_m, metric).split(' ', 1),
                        "icon": [[p.shape.name, p.paint.name, p.stroke, *p.v] for p in te.icon(event.category)]}
    return out

  # ---- above the panel -----------------------------------------------------------------------------------------

  def _signals(self, sm, now: float) -> dict:
    hud, out = self._hud, {}
    lights = hud._naver_lights()
    if lights is not None:
      shade = {navi_signal_hud.Shade.red: 1, navi_signal_hud.Shade.green: 2, navi_signal_hud.Shade.yellow: 3}
      out["naver"] = {"lamps": list(hud._naver_lamps_lit(lights)),
                      "time": str(lights.remaining_seconds) if lights.remaining_valid else "--",
                      "shade": shade.get(lights.countdown_shade, 0) if lights.remaining_valid else 0}
    elif (overtake := hud._auto_overtake()) is not None:
      state, label = overtake
      asks = state == auto_overtake_hud.WAITING or auto_overtake_hud.requests_torque(state) or auto_overtake_hud.is_advice(state)
      out["overtake"] = [label, 0 if asks else 1 if state == auto_overtake_hud.OVERTAKING else 2]
    if boxes := self._signal_boxes(sm, now):
      out["boxes"] = boxes
    return out

  def _signal_boxes(self, sm, now: float) -> dict | None:
    """Observed traffic lights as shares (0..1) of the road camera frame they belong to."""
    display = self._hud.signal_display(now)
    if display is None or not (sm.valid["roadCameraState"] and sm.alive["roadCameraState"]):
      return None
    camera = sm["roadCameraState"]
    size = DEVICE_CAMERAS[(str(sm["deviceState"].deviceType), str(camera.sensor))].fcam
    frame_id = int(camera.frameId)
    tracks = display.tracks(now, frame_id, camera.timestampEof / 1e9, size.width, size.height, False)
    whole = rl.Rectangle(0, 0, size.width, size.height)
    boxes = [[round(v, 5) for v in (b.x0 / size.width, b.y0 / size.height, b.x1 / size.width, b.y1 / size.height)] +
             [*b.color, b.thickness, b.dashed, b.label]
             for b in frame_boxes(tracks, size.width, size.height, whole, whole)]
    return {"frame": frame_id, "list": boxes} if boxes else None

  # ---- road -----------------------------------------------------------------------------------------------------

  def _road(self, sm, now: float) -> dict:
    out: dict = {"lane_info": self._lane_info,
                 "icons": [[icon.name, icon.dx] for icon in desire_draw.frame_icons(sm, now)],
                 "carrot_cruise": int(sm["carState"].carrotCruise) > 0,
                 # The car ahead of the lead is why the car slows down now: its frame is red inside.
                 "second_lead_decides": second_lead_slows(sm)}
    leads = sm["modelV2"].leadsV3
    if len(leads) > 0 and leads[0].prob > 0.5 and leads[0].x[0] > VISION_LEAD_OFFSET:
      out["vision_lead"] = round(float(leads[0].x[0]) - VISION_LEAD_OFFSET, 2)
    if sm.valid["radarState"]:
      radar = sm["radarState"]
      slow = radar.slowObject
      if mark_visible(slow) and math.isfinite(slow.dRel) and math.isfinite(slow.yRel):
        out["slow"] = {"distance": round(float(slow.dRel), 2), "left": round(float(slow.yRel), 2),
                       "speed": speed_text(slow.vLead, bool(ui_state.is_metric)), "braking": bool(slow.applied)}
    return out

  def _border(self, sm, now: float) -> dict:
    if not sm.alive["carState"]:
      return {}
    car_state = sm["carState"]
    lit = border_lamps(car_state, bool(sm.valid["carState"]), blinker_pulse(now))
    held = bool(car_state.leftBlinker), bool(car_state.rightBlinker)
    bars = self._bars.update(float(car_state.aEgo), float(car_state.steeringAngleDeg), float(SCREEN_W))
    return {"lamps": [2 if on else 1 if waiting else 0 for on, waiting in zip(lit, held, strict=True)],
            # Deceleration in m/s2, smoothed like the bar of the current screen: the light at the bottom turns red.
            "decel": round(bars.decel_width * DECEL_BAR_FULL / SCREEN_W, 2) if bars.decel_x is not None else 0,
            # The bottom corners stay empty.
            "corners": [*corner_texts(sm, self._border_params.refresh(now)), "", ""]}
