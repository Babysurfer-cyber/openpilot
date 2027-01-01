import math
import os
import subprocess
import threading
import time
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params, UnknownKeyName
from openpilot.system.hardware import PC
# ms-xy1.0: carrot-wip's timezone handling (AGNOS 20.8 boot fix, bf5b339c5) replaces ms-xy's direct symlink.
from openpilot.system.timezone_helper import apply_timezone
from openpilot.system.zone_file import LOCALTIME_PATH
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState
from openpilot.selfdrive.carrot.carrot_navi_control import (CARROT_NAVI_MODE_DISCONNECTED, CARROT_NAVI_MODE_GUIDANCE,
                                                             CARROT_NAVI_MODE_REROUTING, CARROT_NAVI_MODE_SAFE,
                                                             CarrotNaviControl, get_carrot_navi_control, reuse_carrot_navi_control)
from openpilot.selfdrive.carrot.route_congestion_cruise import traffic_snapshot_reason
from openpilot.selfdrive.carrot.route_speed import route_speed_floor
from openpilot.selfdrive.carrot.atc_guidance import (ATC_HOLD_DISTANCE_UNVERIFIED, ATC_HOLD_NONE, AtcActivationWindow,
                                                     GuidanceOdometer, atc_turn_done_type)
from openpilot.selfdrive.carrot.model_decel import ModelDecel
from openpilot.selfdrive.carrot.atc_route_geometry import AtcRouteGeometry
from openpilot.selfdrive.carrot.atc_speed_policy import AtcApproach, atc_city_turn_speed, highway_maneuver_speed, road_class
from openpilot.selfdrive.carrot.vehicle_navi_curve import (ROUTE_CURVE_ALL, ROUTE_CURVE_HIGHWAY, ROUTE_CURVE_SHADOW,
                                                           AtcReserve, CurveReserve, route_curve_gate,
                                                           route_curve_limit, target_bucket)

# Stock navigation (vNAVI): the car's ADASIS selected route (CarState.vehicleNaviTurn*).
VEHICLE_NAVI_TURN_SOURCE_ADASIS = 2
VEHICLE_NAVI_PASSED_HOLD_M = 35.0  # a published turn may continue to -35 m, never start behind the car
VEHICLE_NAVI_SAME_ITEM_TOLERANCE_M = 1.0
# Highway exits/forks of the stock route (CarState.vehicleNaviFork*): 0 off, 1 shadow (log only), 2 ATC fork input.
VEHICLE_NAVI_FORK_OFF, VEHICLE_NAVI_FORK_SHADOW, VEHICLE_NAVI_FORK_ACTIVE = 0, 1, 2
# CarrotNavi destination guidance keeps turn ownership this long after it was last confirmed, through a
# reroute, a TBT or status gap or a short disconnect: the stock route never steps into a CarrotNavi route.
# Explicit SafeGuiding (its route marker or mode='safe_driving') ends the hold at once.
CARROT_NAVI_DESTINATION_HOLD_S = 10.0
# The ownership log re-reads CarrotNavi congestion at most this often (it parses up to 128 sections).
NAVI_OWNER_TRAFFIC_PERIOD_S = 0.5
# The fully latched lever's "turn" deceleration is cancelled by the accelerator held this long after the latch.
MANUAL_TURN_GAS_CANCEL_S = 1.0
STOCK_BUMP_FILE = "/dev/shm/speed_bump_dist"  # written by opendbc hyundai/carstate.py

# Legacy app frames (CarrotServ.update) and Waze datagrams (update_kisa) are plain JSON/text from the local network.
# A value that does not fit its carrotMan field is stored and then fails every publish, so carrotMan stops for the
# whole drive. Numbers are checked before a frame is stored; text is always converted to str.
INT32_MIN, INT32_MAX = -2**31, 2**31 - 1
LEGACY_NAVI_INT_FIELDS = (
  "nSdiType", "nSdiSpeedLimit", "nSdiSection", "nSdiDist", "nSdiBlockType", "nSdiBlockSpeed", "nSdiBlockDist",
  "nSdiPlusType", "nSdiPlusSpeedLimit", "nSdiPlusDist", "nSdiPlusBlockType", "nSdiPlusBlockSpeed", "nSdiPlusBlockDist",
  "roadcate", "nTBTDist", "nTBTTurnType", "nTBTNextRoadWidth", "nTBTDistNext", "nTBTTurnTypeNext", "nGoPosDist", "nGoPosTime",
)
LEGACY_NAVI_FLOAT_FIELDS = ("vpPosPointLat", "vpPosPointLon", "nPosSpeed")
LEGACY_PHONE_GPS_FIELDS = ("heading", "latitude", "longitude", "accuracy")


def navi_int(value):
  number = int(value)
  if not INT32_MIN <= number <= INT32_MAX:
    raise ValueError("number out of range")
  return number


def navi_float(value):
  number = float(value)
  if not math.isfinite(number):
    raise ValueError("number is not finite")
  return number


def navi_text(value):
  if value is None:
    return ""
  return value if isinstance(value, str) else str(value)


def check_navi_numbers(data, int_fields=(), float_fields=()):
  """Raise before anything is stored when a present number is null, not a number, not finite or out of range."""
  for fields, convert in ((int_fields, navi_int), (float_fields, navi_float)):
    for key in fields:
      if key in data:
        try:
          convert(data[key])
        except (TypeError, ValueError, OverflowError) as e:
          raise ValueError(f"invalid navigation number: {key}") from e


# ms-xy1.0: xTurnInfo written from the stock route (city turn 1/2, highway exit/fork 3/4, roundabout ahead 5) as
# navigation maneuvers. "roundabout" shows the navigation model the approach only, not an exit.
VEHICLE_NAVI_NAV_MANEUVERS = {1: ("turn", "left"), 2: ("turn", "right"), 3: ("fork", "left"), 4: ("fork", "right"),
                              5: ("roundabout", "straight")}
# City guidance of the stock route (vehicleNaviTurnInfo): a turn, or a roundabout ahead (slowdown only; its exit follows
# as a right turn).
VEHICLE_NAVI_CITY_TURNS = (1, 2, 5)

nav_type_mapping = {
  12: ("turn", "left", 1),
  16: ("turn", "sharp left", 1),
  1000: ("turn", "slight left", 1),
  1001: ("turn", "slight right", 2),
  1002: ("fork", "slight left", 3),
  1003: ("fork", "slight right", 4),
  1006: ("off ramp", "left", 3),
  1007: ("off ramp", "right", 4),
  13: ("turn", "right", 2),
  19: ("turn", "sharp right", 2),
  102: ("off ramp", "slight left", 3),
  105: ("off ramp", "slight left", 3),
  112: ("off ramp", "slight left", 3),
  115: ("off ramp", "slight left", 3),
  101: ("off ramp", "slight right", 4),
  104: ("off ramp", "slight right", 4),
  111: ("off ramp", "slight right", 4),
  114: ("off ramp", "slight right", 4),
  7: ("fork", "left", 3),
  44: ("fork", "left", 3),
  17: ("fork", "left", 3),
  75: ("fork", "left", 3),
  76: ("fork", "left", 3),
  118: ("fork", "left", 3),
  6: ("fork", "right", 4),
  43: ("fork", "right", 4),
  73: ("fork", "right", 4),
  74: ("fork", "right", 4),
  123: ("fork", "right", 4),
  124: ("fork", "right", 4),
  117: ("fork", "right", 4),
  131: ("rotary", "slight right", 5),
  132: ("rotary", "slight right", 5),
  140: ("rotary", "slight left", 5),
  141: ("rotary", "slight left", 5),
  133: ("rotary", "right", 5),
  134: ("rotary", "sharp right", 5),
  135: ("rotary", "sharp right", 5),
  136: ("rotary", "sharp left", 5),
  137: ("rotary", "sharp left", 5),
  138: ("rotary", "sharp left", 5),
  139: ("rotary", "left", 5),
  142: ("rotary", "straight", 5),
  14: ("turn", "uturn", 5),
  201: ("arrive", "straight", 5),
  51: ("notification", "straight", None),
  52: ("notification", "straight", None),
  53: ("notification", "straight", None),
  54: ("notification", "straight", None),
  55: ("notification", "straight", None),
  153: ("", "", 6),  #TG
  154: ("", "", 6),  #TG
  249: ("", "", 6)   #TG
}

import collections
class CarrotServ:
  def __init__(self):
    self.params = Params()
    self.params_memory = Params("/dev/shm/params")

    self.nRoadLimitSpeed = 30
    self.nRoadLimitSpeed_last = 30
    self.nRoadLimitSpeed_counter = 0

    self.active_carrot = 0     ## 1: CarrotMan Active, 2: sdi active , 3: speed decel active, 4: section active, 5: bump active, 6: speed limit active
    self.active_count = 0
    self.active_sdi_count = 0
    self.active_sdi_count_max = 200 # 20 sec

    self.active_kisa_count = 0

    self.nSdiType = -1
    self.nSdiSpeedLimit = 0
    self.nSdiSection = 0
    self.nSdiDist = 0
    self.nSdiBlockType = -1
    self.nSdiBlockSpeed = 0
    self.nSdiBlockDist = 0

    self.nTBTDist = 0
    self.nTBTTurnType = -1
    self.szTBTMainText = ""
    self.szNearDirName = ""
    self.szFarDirName = ""
    self.nTBTNextRoadWidth = 0

    self.nTBTDistNext = 0
    self.nTBTTurnTypeNext = -1
    self.szTBTMainTextNext = ""

    self.nGoPosDist = 0
    self.nGoPosTime = 0
    self.szPosRoadName = ""
    self.nSdiPlusType = -1
    self.nSdiPlusSpeedLimit = 0
    self.nSdiPlusDist = 0
    self.nSdiPlusBlockType = -1
    self.nSdiPlusBlockSpeed = 0
    self.nSdiPlusBlockDist = 0

    self.goalPosX = 0.0
    self.goalPosY = 0.0
    self.szGoalName = ""
    self.vpPosPointLatNavi = 0.0
    self.vpPosPointLonNavi = 0.0
    self.vpPosPointLat = 0.0
    self.vpPosPointLon = 0.0
    self.roadcate = 8
    self.signal_road_category = (0, False, 0)

    # v2 navigation feeds the existing TBT/SDI control path; keep its ownership
    # and item sequences separate from legacy UDP navigation and remote commands.
    self.carrot_navi_active = False
    self.carrot_navi_has_control = False
    self.carrot_navi_road_limit_valid = False
    self.carrot_navi_off_route = False
    self.carrot_navi_control = None
    self._reset_carrot_navi_sequences("")

    self.nPosSpeed = 0.0
    self.nPosAngle = 0.0
    self.nPosAnglePhone = 0.0

    self.diff_angle_count = 0
    self.last_calculate_gps_time = 0
    self.position_mono_time = 0
    self.last_update_gps_time = 0
    self.last_update_gps_time_phone = 0
    self.last_update_gps_time_navi = 0
    self.bearing_offset = 0.0
    self.bearing_measured = 0.0
    self.bearing = 0.0
    self.gps_valid = False

    self.phone_gps_accuracy = 0.0
    self.gps_accuracy_device = 0.0
    self.phone_latitude = 0.0
    self.phone_longitude = 0.0
    self.phone_gps_frame = 0

    self.totalDistance = 0
    # selfdriveState.distanceTraveled checked for resets and jumps (atc_guidance.py)
    self.guidance_odometer = GuidanceOdometer()
    self.atc_turn_done_logged = ""  # last atc_turn_done_type logged (transitions only)
    # False from an odometer reset/jump until the source sends the item's distance again
    self.atc_distance_verified = True
    self.atc_distance_known = True  # this frame's travel was counted
    self.atc_window = AtcActivationWindow()
    self.xSpdLimit = 0  # the speed to slow down to: the posted limit with AutoNaviSpeedSafetyFactor applied
    self.xSpdPosted = 0  # the limit on the sign, for the screens and nRoadLimitSpeed
    self.xSpdDist = 0
    self.xSpdType = -1

    self.xTurnInfo = -1
    self.xDistToTurn = 0
    self.xTurnInfoNext = -1
    self.xDistToTurnNext = 0

    # Stock-navigation ATC input: off unless enabled and no external navigation owns guidance.
    self.vehicleNaviRouteDrive = False
    self.vehicleNaviAtcSeparateSettings = False
    self.vehicleNaviAtcMode = 0
    self.vehicleNaviAtcTurnSpeed = 20
    self.vehicleNaviAtcTurnEnd = 6
    self.vehicleNaviAtcMapChange = 0
    self.vehicleNaviHighwayFork = VEHICLE_NAVI_FORK_SHADOW
    # Stock-route curve speed (vehicle_navi_curve.py): shadow by default; "route" only with 2 or 3.
    self.vehicleNaviRouteCurve = ROUTE_CURVE_SHADOW
    self.vehicleNaviRouteCurveTime = 2.0
    self.curve_reserve = CurveReserve()
    self.vehicleNaviAtcReserve = 0
    self.atc_reserve = AtcReserve()
    self.vehicle_navi_atc_reserve_m = 0.0  # m the current ATC approach is moved earlier, 0 without the setting
    self.vehicle_navi_curve_gate = "off"
    self.vehicle_navi_curve = None  # RouteCurveLimit of this frame, None without a usable curve
    self.vehicle_navi_curve_reference = 0.0  # km/h the limit is compared with in the log
    self.autoTurnControlEnabled = False
    self.vehicle_navi_tbt_active = False
    self.vehicle_navi_written = None  # (xTurnInfo, xDistToTurn) as last written by the stock navigation
    self.vehicle_navi_blocker = None
    # CarrotNavi driving mode with the destination hold applied; the raw mode is this frame's sample.
    self.carrot_navi_mode = CARROT_NAVI_MODE_DISCONNECTED
    self.carrot_navi_mode_raw = CARROT_NAVI_MODE_DISCONNECTED
    self.carrot_navi_destination_time = None  # monotonic time destination guidance was last confirmed
    self.navi_owner_log_key = None
    self.navi_owner_log = None  # callable(dict); state changes only (see _log_navi_owner)
    self.navi_owner_traffic = None  # (time, valid, reason, safe_bar, age_s), see NAVI_OWNER_TRAFFIC_PERIOD_S

    self.navType, self.navModifier = "invalid", ""
    self.navTypeNext, self.navModifierNext = "invalid", ""

    self.carrotIndex = 0
    self.carrotCmdIndex = 0
    self.carrotCmd = ""
    self.carrotArg = ""
    self.carrotCmdIndex_last = 0

    self.traffic_light_q = collections.deque(maxlen=int(2.0/0.1))  # 2 secnods
    self.traffic_light_count = -1
    self.traffic_state = 0

    self.left_spd_sec = 0
    self.left_tbt_sec = 0
    self.left_sec = 100
    self.max_left_sec = 100
    self.carrot_left_sec = 100
    self.sdi_inform = False


    self.atc_paused = False
    self.atc_activate_count = 0
    self.atc_approach = AtcApproach()
    self.atcHighwayMode = 0
    self.atcHighwaySpeed = 0
    self.atc_route_geometry = AtcRouteGeometry()
    self.atcRouteGeometrySpeed = False
    self.atc_route_path = ((), ())
    self.gas_override_speed = 0
    self.stock_bump_dist = 0.0
    self.model_decel = ModelDecel()
    self.gas_pressed_state = False
    self.source_last = "none"

    self.debugText = ""

    # ▼▼▼ [추가] RAMP 진입 물리 감속 관련 초기 변수 ▼▼▼
    self.ramp_decel_active = False
    self.ramp_start_time = 0.0
    self.ramp_start_v_ego = 0.0
    self.prev_nav_link_class = 0
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    # ▼▼▼ [추가] 사용자 정의 TURN 감속 관련 초기 변수 ▼▼▼
    self.manual_turn_decel_active = False
    self.manual_turn_start_time = 0.0
    self.manual_turn_start_v_ego = 0.0
    self.manual_turn_canceled = False    # ◀◀◀ 이 줄 하나만 미리 추가 (초기화)
    self.manual_turn_gas_start = None    # 레버 완전 체결 중 가속 페달을 밟기 시작한 시각
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    # ▼▼▼ [추가] 차선/차로 폭 검증용 SideState 인스턴스 ▼▼▼
    self.left_side = SideState("left")
    self.right_side = SideState("right")
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲


    self.lang = "en"

    self._params_stamp = None
    self._params_refresh_at = 0.
    self.update_params()

  def _refresh_params(self):
    # Params normally replaces files atomically. Keep a periodic fallback for
    # in-place changes; never delay the driver-controlled ATC toggle or mode.
    try:
      directory = os.stat(self.params.get_param_path())
    except (AttributeError, OSError):
      self._params_stamp = None
      self.update_params()
      return
    stamp = (directory.st_dev, directory.st_ino, directory.st_mtime_ns)
    now = time.monotonic()
    enabled = self.params.get_bool("AutoTurnControlEnabled")
    mode = self.params.get_int("AutoTurnControl") if enabled else 0
    if (stamp != self._params_stamp or now >= self._params_refresh_at
        or enabled != self.autoTurnControlEnabled or mode != self.autoTurnControl):
      self.update_params()
      self._params_stamp = stamp
      self._params_refresh_at = now + 0.5

  def update_params(self):
    self.autoNaviSpeedBumpSpeed = float(self.params.get_int("AutoNaviSpeedBumpSpeed"))
    self.autoNaviSpeedBumpTime = float(self.params.get_int("AutoNaviSpeedBumpTime"))
    self.autoNaviSpeedCtrlEnd = float(self.params.get_int("AutoNaviSpeedCtrlEnd"))
    self.autoNaviSpeedCtrlMode = self.params.get_int("AutoNaviSpeedCtrlMode")
    self.vehicleNaviCanControl = self.params.get_bool("VehicleNaviCanControl") # <--- 이 줄을 꼭 추가해 주세요!

    self.autoNaviSpeedSafetyFactor = float(self.params.get_int("AutoNaviSpeedSafetyFactor")) * 0.01
    self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01

    self.autoNaviCountDownMode = self.params.get_int("AutoNaviCountDownMode")
    self.preview_enabled = self._get_int_param("FarLeadAccelSuppress", 0) == 3
    self.turnSpeedControlMode= self.params.get_int("TurnSpeedControlMode")
    self.mapTurnSpeedFactor= self.params.get_float("MapTurnSpeedFactor") * 0.01

    self.autoTurnControlSpeedTurn = self.params.get_int("AutoTurnControlSpeedTurn")
    self.autoTurnMapChange = self.params.get_int("AutoTurnMapChange")
    configured_atc_mode = self.params.get_int("AutoTurnControl")
    # OFF has precisely the mode-0 behavior without losing the saved setting.
    self.autoTurnControlEnabled = self.params.get_bool("AutoTurnControlEnabled")
    self.autoTurnControl = configured_atc_mode if self.autoTurnControlEnabled else 0
    self.autoTurnControlTurnEnd = self.params.get_int("AutoTurnControlTurnEnd")
    # 0 existing targets (default), 1 fixed freeway speed, 2 adaptive (carrot-wip); atc_speed_policy.py
    self.atcHighwayMode = min(2, max(0, self.params.get_int("AutoTurnControlHighwayMode")))
    self.atcHighwaySpeed = min(120, max(0, self.params.get_int("AutoTurnControlHighwaySpeed")))
    # Junction angle / ramp curves from the route path (atc_route_geometry.py); off until verified on the vehicle.
    self.atcRouteGeometrySpeed = self.params.get_bool("AtcRouteGeometrySpeed")
    # Stock-navigation ATC (optional keys, default off).
    self.vehicleNaviRouteDrive = self._get_bool_param("VehicleNaviRouteDrive", False)
    self.vehicleNaviAtcSeparateSettings = self._get_bool_param("VehicleNaviAtcSeparateSettings", False)
    self.vehicleNaviAtcMode = min(3, max(0, self._get_int_param("VehicleNaviAtcMode", 0)))
    self.vehicleNaviAtcTurnSpeed = min(100, max(0, self._get_int_param("VehicleNaviAtcTurnSpeed", 20)))
    self.vehicleNaviAtcTurnEnd = min(30, max(0, self._get_int_param("VehicleNaviAtcTurnEnd", 6)))
    self.vehicleNaviAtcMapChange = self._get_int_param("VehicleNaviAtcMapChange", 0)
    # 0 off, 1 shadow (default), 2 apply. Literals: update_params is also compiled on its own in standalone tests.
    self.vehicleNaviHighwayFork = min(2, max(0, self._get_int_param("VehicleNaviHighwayFork", 1)))
    # 0 off, 1 shadow (default), 2 motorway/IC/JC, 3 all roads; seconds before the curve to reach its speed.
    self.vehicleNaviRouteCurve = min(3, max(0, self._get_int_param("VehicleNaviRouteCurve", 1)))
    self.vehicleNaviRouteCurveTime = float(min(10, max(0, self._get_int_param("VehicleNaviRouteCurveTime", 2))))
    # 0 off (default), 1 start stock-route curve approaches earlier by the planner's decel build-up (all road classes).
    self.vehicleNaviRouteCurveReserve = min(1, max(0, self._get_int_param("VehicleNaviRouteCurveReserve", 0)))
    # 0 off (default), 1 the same for the stock navigation's ATC turns, exits and forks.
    self.vehicleNaviAtcReserve = min(1, max(0, self._get_int_param("VehicleNaviAtcReserve", 0)))
    self.model_decel_ratio = self._get_int_param("ModelDecelRatio", 0)
    #self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
    lower_limit = self.params.get("AutoCurveSpeedLowerLimit")
    self.autoCurveSpeedLowerLimit = 30 if lower_limit is None else int(lower_limit)  # 30: the registered default
    self.is_metric = self.params.get_bool("IsMetric")
    self.autoRoadSpeedLimitOffset = self.params.get_int("AutoRoadSpeedLimitOffset")

    # 读取语言设置：优先使用 LanguageSetting，与 UI 保持一致；回退读取可能存在的 "lang"
    try:
      lang_val = self.params.get('LanguageSetting') or self.params.get('lang')
    except Exception:
      lang_val = None
    if isinstance(lang_val, bytes):
      try:
        lang_val = lang_val.decode("utf-8", errors="ignore")
      except Exception:
        lang_val = None
    lang_str = str(lang_val).strip() if lang_val is not None else ""
    if lang_str in ("ko", "main_ko"):
      self.lang = "ko"
    elif lang_str in ("zh", "zh-CHS", "main_zh-CHS"):
      self.lang = "zh"
    else:
      self.lang = "en"


  def _get_int_param(self, key, default):
    # Only an unregistered key (an older Params registry) falls back to the
    # default; any other error is a real fault and is not hidden here.
    try:
      return int(self.params.get_int(key))
    except UnknownKeyName:
      return default

  def _get_bool_param(self, key, default):
    try:
      return bool(self.params.get_bool(key))
    except UnknownKeyName:
      return default

  def _use_vehicle_navi_atc_settings(self):
    return self.vehicle_navi_tbt_active and self.vehicleNaviAtcSeparateSettings

  def _atc_mode(self):
    # The LFA long-press toggle (AutoTurnControlEnabled) also turns stock-navigation ATC off.
    if self._use_vehicle_navi_atc_settings():
      return self.vehicleNaviAtcMode if self.autoTurnControlEnabled else 0
    return self.autoTurnControl

  def _atc_turn_settings(self):
    if self._use_vehicle_navi_atc_settings():
      return self.vehicleNaviAtcTurnSpeed, self.vehicleNaviAtcTurnEnd, self.vehicleNaviAtcMapChange
    return self.autoTurnControlSpeedTurn, self.autoTurnControlTurnEnd, self.autoTurnMapChange

  def _update_cmd(self):
    if self.carrotCmdIndex != self.carrotCmdIndex_last:
      self.carrotCmdIndex_last = self.carrotCmdIndex
      command_handlers = {
        "DETECT": self._handle_detect_command,
      }

      handler = command_handlers.get(self.carrotCmd)
      if handler:
        handler(self.carrotArg)

    self.traffic_light_q.append((-1, -1, "none", 0.0))
    self.traffic_light_count -= 1
    if self.traffic_light_count < 0:
      self.traffic_light_count = -1
      self.traffic_state = 0

  def _handle_detect_command(self, xArg):
    elements = [e.strip() for e in xArg.split(',')]
    if len(elements) >= 4:
      try:
        state = elements[0]
        value1 = float(elements[1])
        value2 = float(elements[2])
        value3 = float(elements[3])
        self.traffic_light(value1, value2, state, value3)
        self.traffic_light_count = int(0.5 / 0.1)
      except ValueError:
        pass

  def traffic_light(self, x, y, color, cnf):
    traffic_red = 0
    traffic_green = 0
    traffic_left = 0
    traffic_red_trig = 0
    traffic_green_trig = 0
    traffic_left_trig = 0
    for pdata in self.traffic_light_q:
      px, py, pcolor,pcnf = pdata
      if abs(x - px) < 0.2 and abs(y - py) < 0.2:
        if pcolor in ["Green Light", "Left turn"]:
          if color in ["Red Light", "Yellow Light"]:
            traffic_red_trig += cnf
            traffic_red += cnf
          elif color in ["Green Light", "Left turn"]:
            traffic_green += cnf
        elif pcolor in ["Red Light", "Yellow Light"]:
          if color in ["Green Light"]: #, "Left turn"]:
            traffic_green_trig += cnf
            traffic_green += cnf
          elif color in ["Left turn"]:
            traffic_left_trig += cnf
            traffic_left += cnf
          elif color in ["Red Light", "Yellow Light"]:
            traffic_red += cnf

    #print(self.traffic_light_q)
    if traffic_red_trig > 0:
      self.traffic_state = 1
      #self._add_log("Red light triggered")
      #print("Red light triggered")
    elif traffic_green_trig > 0 and traffic_green > traffic_red:  #주변에 red light의 cnf보다 더 크면 출발... 감지오류로 출발하는경우가 생김.
      self.traffic_state = 2
      #self._add_log("Green light triggered")
      #print("Green light triggered")
    elif traffic_left_trig > 0:
      self.traffic_state = 3
    elif traffic_red > 0:
      self.traffic_state = 1
      #self._add_log("Red light continued")
      #print("Red light continued")
    elif traffic_green > 0:
      self.traffic_state = 2
      #self._add_log("Green light continued")
      #print("Green light continued")
    else:
      self.traffic_state = 0
      #print("TrafficLight none")

    self.traffic_light_q.append((x,y,color,cnf))


  def calculate_current_speed(self, left_dist, safe_speed_kph, safe_time, safe_decel_rate):
    safe_speed = safe_speed_kph / 3.6
    safe_dist = safe_speed * safe_time
    decel_dist = left_dist - safe_dist

    if decel_dist <= 0:
      return safe_speed_kph

    # v_i^2 = v_f^2 + 2ad
    temp = safe_speed**2 + 2 * safe_decel_rate * decel_dist  # 공식에서 감속 적용

    if temp < 0:
      speed_mps = safe_speed
    else:
      speed_mps = math.sqrt(temp)
    return max(safe_speed_kph, min(250, speed_mps * 3.6))

  def _update_tbt(self):
    #xTurnInfo : 1: left turn, 2: right turn, 3: left lane change, 4: right lane change, 5: rotary, 6: tg, 7: arrive or uturn
    turn_type_mapping = {
      12: ("turn", "left", 1),
      16: ("turn", "sharp left", 1),
      13: ("turn", "right", 2),
      19: ("turn", "sharp right", 2),
      102: ("off ramp", "slight left", 3),
      105: ("off ramp", "slight left", 3),
      112: ("off ramp", "slight left", 3),
      115: ("off ramp", "slight left", 3),
      101: ("off ramp", "slight right", 4),
      104: ("off ramp", "slight right", 4),
      111: ("off ramp", "slight right", 4),
      114: ("off ramp", "slight right", 4),
      7: ("fork", "left", 3),
      44: ("fork", "left", 3),
      17: ("fork", "left", 3),
      75: ("fork", "left", 3),
      76: ("fork", "left", 3),
      118: ("fork", "left", 3),
      6: ("fork", "right", 4),
      43: ("fork", "right", 4),
      73: ("fork", "right", 4),
      74: ("fork", "right", 4),
      123: ("fork", "right", 4),
      124: ("fork", "right", 4),
      117: ("fork", "right", 4),
      131: ("rotary", "slight right", 5),
      132: ("rotary", "slight right", 5),
      140: ("rotary", "slight left", 5),
      141: ("rotary", "slight left", 5),
      133: ("rotary", "right", 5),
      134: ("rotary", "sharp right", 5),
      135: ("rotary", "sharp right", 5),
      136: ("rotary", "sharp left", 5),
      137: ("rotary", "sharp left", 5),
      138: ("rotary", "sharp left", 5),
      139: ("rotary", "left", 5),
      142: ("rotary", "straight", 5),
      14: ("turn", "uturn", 7),
      201: ("arrive", "straight", 8),
      51: ("notification", "straight", 0),
      52: ("notification", "straight", 0),
      53: ("notification", "straight", 0),
      54: ("notification", "straight", 0),
      55: ("notification", "straight", 0),
      153: ("", "", 6),  #TG
      154: ("", "", 6),  #TG
      249: ("", "", 6)   #TG
    }

    if self.nTBTTurnType in turn_type_mapping:
      self.navType, self.navModifier, self.xTurnInfo = turn_type_mapping[self.nTBTTurnType]
    else:
      self.navType, self.navModifier, self.xTurnInfo = "invalid", "", -1

    if self.nTBTTurnTypeNext in turn_type_mapping:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = turn_type_mapping[self.nTBTTurnTypeNext]
    else:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = "invalid", "", -1

    if self.nTBTDist > 0 and self.xTurnInfo > 0:
      self.xDistToTurn = self.nTBTDist
      self.atc_distance_verified = True  # a distance from the navigation source, not counted down
    if self.nTBTDistNext > 0 and self.xTurnInfoNext > 0:
      self.xDistToTurnNext = self.nTBTDistNext + self.nTBTDist

  def _get_sdi_descr(self, nSdiType):
    # 多语言映射：ko（韩语，原始），zh（简体中文），en（英文）。
    sdi_ko = {
        0: "신호과속",
        1: "과속 (고정식)",
        2: "구간단속 시작",
        3: "구간단속 끝",
        4: "구간단속중",
        5: "꼬리물기단속카메라",
        6: "신호 단속",
        7: "과속 (이동식)",
        8: "고정식 과속위험 구간(박스형)",
        9: "버스전용차로구간",
        10: "가변 차로 단속",
        11: "갓길 감시 지점",
        12: "끼어들기 금지",
        13: "교통정보 수집지점",
        14: "방범용cctv",
        15: "과적차량 위험구간",
        16: "적재 불량 단속",
        17: "주차단속 지점",
        18: "일방통행도로",
        19: "철길 건널목",
        20: "어린이 보호구역(스쿨존 시작 구간)",
        21: "어린이 보호구역(스쿨존 끝 구간)",
        22: "과속방지턱",
        23: "lpg충전소",
        24: "터널 구간",
        25: "휴게소",
        26: "톨게이트",
        27: "안개주의 지역",
        28: "유해물질 지역",
        29: "사고다발",
        30: "급커브지역",
        31: "급커브구간1",
        32: "급경사구간",
        33: "야생동물 교통사고 잦은 구간",
        34: "우측시야불량지점",
        35: "시야불량지점",
        36: "좌측시야불량지점",
        37: "신호위반다발구간",
        38: "과속운행다발구간",
        39: "교통혼잡지역",
        40: "방향별차로선택지점",
        41: "무단횡단사고다발지점",
        42: "갓길 사고 다발 지점",
        43: "과속 사발 다발 지점",
        44: "졸음 사고 다발 지점",
        45: "사고다발지점",
        46: "보행자 사고다발지점",
        47: "차량도난사고 상습발생지점",
        48: "낙석주의지역",
        49: "결빙주의지역",
        50: "병목지점",
        51: "합류 도로",
        52: "추락주의지역",
        53: "지하차도 구간",
        54: "주택밀집지역(교통진정지역)",
        55: "인터체인지",
        56: "분기점",
        57: "휴게소(lpg충전가능)",
        58: "교량",
        59: "제동장치사고다발지점",
        60: "중앙선침범사고다발지점",
        61: "통행위반사고다발지점",
        62: "목적지 건너편 안내",
        63: "졸음 쉼터 안내",
        64: "노후경유차단속",
        65: "터널내 차로변경단속",
        66: "",
    }

    sdi_en = {
        0: "Signal speed enforcement",
        1: "Speed camera (fixed)",
        2: "Section control start",
        3: "Section control end",
        4: "Under section control",
        5: "Block-the-box camera",
        6: "Signal violation enforcement",
        7: "Speed camera (mobile)",
        8: "Fixed speed camera zone (box)",
        9: "Bus-only lane zone",
        10: "Reversible/variable lane enforcement",
        11: "Shoulder surveillance point",
        12: "No cut-in",
        13: "Traffic data collection point",
        14: "Security CCTV",
        15: "Overloaded vehicle risk zone",
        16: "Improper loading enforcement",
        17: "Parking enforcement point",
        18: "One-way road",
        19: "Railroad crossing",
        20: "School zone start",
        21: "School zone end",
        22: "Speed bump",
        23: "LPG station",
        24: "Tunnel section",
        25: "Rest area",
        26: "Toll gate",
        27: "Fog caution area",
        28: "Hazardous materials area",
        29: "Accident-prone section",
        30: "Sharp curve area",
        31: "Sharp curve section 1",
        32: "Steep slope section",
        33: "Wild animal crossing area",
        34: "Poor visibility (right)",
        35: "Poor visibility",
        36: "Poor visibility (left)",
        37: "Frequent signal violations",
        38: "Frequent speeding",
        39: "Traffic congestion area",
        40: "Lane selection by direction",
        41: "Frequent jaywalking accidents",
        42: "Frequent shoulder accidents",
        43: "Frequent speeding accidents",
        44: "Frequent drowsy driving accidents",
        45: "Accident-prone spot",
        46: "Frequent pedestrian accidents",
        47: "Frequent vehicle theft",
        48: "Falling rock caution area",
        49: "Icy road caution area",
        50: "Bottleneck point",
        51: "Merging road",
        52: "Cliff/Drop caution area",
        53: "Underpass section",
        54: "Residential area (traffic calming)",
        55: "Interchange",
        56: "Junction",
        57: "Rest area (LPG available)",
        58: "Bridge",
        59: "Frequent brake failure accidents",
        60: "Center line invasion accidents",
        61: "Violation-of-passage accidents",
        62: "Destination on opposite side",
        63: "Drowsy rest area",
        64: "Old diesel control",
        65: "Lane change enforcement in tunnel",
        66: "",
    }

    sdi_zh = {
        0: "信号测速/闯灯拍照",
        1: "固定测速摄像头",
        2: "区间测速开始",
        3: "区间测速结束",
        4: "区间测速中",
        5: "路口压线摄像头",
        6: "闯红灯拍照",
        7: "流动测速摄像头",
        8: "测速拍照",
        9: "公交专用车道区间",
        10: "可变/潮汐车道拍照",
        11: "应急车道拍照",
        12: "禁止加塞",
        13: "交通信息采集点",
        14: "治安监控",
        15: "超载车辆风险区",
        16: "装载不当拍照",
        17: "违停拍照点",
        18: "单行道",
        19: "铁路道口",
        20: "学校区域开始",
        21: "学校区域结束",
        22: "减速带",
        23: "LPG加气站",
        24: "隧道区间",
        25: "服务区",
        26: "ETC计费拍照",
        27: "多雾路段",
        28: "危险品区域",
        29: "事故多发路段",
        30: "急弯路段",
        31: "急弯区段1",
        32: "陡坡路段",
        33: "野生动物出没路段",
        34: "右侧视野不良点",
        35: "视野不良点",
        36: "左侧视野不良点",
        37: "闯红灯多发",
        38: "超速多发",
        39: "交通拥堵区域",
        40: "按方向选择车道点",
        41: "行人乱穿马路多发处",
        42: "应急车道事故多发",
        43: "超速事故多发",
        44: "疲劳驾驶事故多发",
        45: "事故多发点",
        46: "行人事故多发点",
        47: "车辆盗窃多发点",
        48: "落石危险路段",
        49: "路面结冰危险",
        50: "瓶颈路段",
        51: "汇入道路",
        52: "坠落危险路段",
        53: "地下车道区间",
        54: "居民区（交通缓和）",
        55: "立交",
        56: "分岔点",
        57: "服务区（可加气）",
        58: "桥梁",
        59: "制动故障事故多发点",
        60: "越线事故多发点",
        61: "违法通行事故多发点",
        62: "目的地在对面",
        63: "瞌睡停车区",
        64: "老旧柴油车管制",
        65: "隧道内变道拍照",
        66: "",
    }

    sdi_map = sdi_en
    if self.lang == "ko":
      sdi_map = sdi_ko
    elif self.lang == "zh":
      sdi_map = sdi_zh

    return sdi_map.get(nSdiType, "")

  def _update_sdi(self):
    #sdiBlockType
    # 1: startOSEPS: 구간단속시작
    # 2: inOSEPS: 구간단속중
    # 3: endOSEPS: 구간단속종료
    # 0:감속안함,1:과속카메라,2:+사고방지턱,3:+이동식카메라
    if self.nSdiType in [0,1,2,3,4,7,8, 75, 76] and self.nSdiSpeedLimit > 0 and self.autoNaviSpeedCtrlMode > 0:
      self.xSpdLimit = self.nSdiSpeedLimit * self.autoNaviSpeedSafetyFactor
      self.xSpdPosted = self.nSdiSpeedLimit
      self.xSpdDist = self.nSdiDist
      self.xSpdType = self.nSdiType
      if self.nSdiBlockType in [2,3]:
        self.xSpdDist = self.nSdiBlockDist
        self.xSpdType = 4
      elif self.nSdiType == 7 and self.autoNaviSpeedCtrlMode < 3: #이동식카메라
        self.xSpdLimit = self.xSpdDist = 0
    # External SDI type 22 (speed bump) is intentionally ignored, including
    # the legacy navigation fallback. OEM CAN bump control below remains active.
    else:
      self.xSpdLimit = 0
      self.xSpdType = -1
      self.xSpdDist = 0

  def _update_gps(self, v_ego, sm, gps_service):
    gps = sm[gps_service]
    #print(f"location = {sm.valid[llk]}, {sm.updated[llk]}, {sm.recv_frame[llk]}, {sm.recv_time[llk]}")
    if not sm.updated['carState'] or not sm.updated['carControl']: # or not sm.updated[llk]:
      return self.nPosAngle
    CS = sm['carState']
    CC = sm['carControl']
    self.gps_valid = sm.updated[gps_service] and gps.hasFix

    now = time.monotonic()
    gps_updated_phone = (now - self.last_update_gps_time_phone) < 3
    gps_updated_navi = (now - self.last_update_gps_time_navi) < 3

    bearing = self.nPosAngle
    if gps_updated_phone:
      self.bearing_offset = 0.0
    elif self.gps_valid:
      bearing = self.nPosAngle = gps.bearingDeg
      if self.gps_valid:
        self.bearing_offset = 0.0
      elif self.active_carrot > 0:
        bearing = self.nPosAnglePhone
        self.bearing_offset = 0.0

    # print(f"bearing = {bearing:.1f}, posA=={self.nPosAngle:.1f}, posP=={self.nPosAnglePhone:.1f}, "
    #       f"offset={self.bearing_offset:.1f}, {gps_updated_phone}, {gps_updated_navi}")
    gpsDelayTimeAdjust = 0.0
    if gps_updated_navi:
      gpsDelayTimeAdjust = 0 #1.0

    external_gps_update_timedout = not (gps_updated_phone or gps_updated_navi)
    #print(f"gps_valid = {self.gps_valid}, bearing = {bearing:.1f}, pos = {location.positionGeodetic.value[0]:.6f}, {location.positionGeodetic.value[1]:.6f}")
    if self.gps_valid and external_gps_update_timedout:    # 내부GPS가 자동하고 carrotman으로부터 gps신호가 없는경우
      self.vpPosPointLatNavi = gps.latitude
      self.vpPosPointLonNavi = gps.longitude
      self.last_calculate_gps_time = now #sm.recv_time[llk]
    elif gps_updated_navi:  # carrot navi로부터 gps신호가 수신되는 경우..
      if abs(self.bearing_measured - bearing) < 0.1:
          self.diff_angle_count += 1
      else:
          self.diff_angle_count = 0
      self.bearing_measured = bearing

      if self.diff_angle_count > 5: # 조향각도변화가 거의 없을때만 업데이트
        diff_angle = (self.nPosAngle - bearing) % 360
        if diff_angle > 180:
          diff_angle -= 360
        self.bearing_offset = self.bearing_offset * 0.9 + diff_angle * 0.1

    bearing_calculated = (bearing + self.bearing_offset) % 360

    dt = now - self.last_calculate_gps_time
    # ms-xy1.0: when xPosLat/xPosLon were computed (carrotMan.positionMonoTime, read by the navigation model).
    self.position_mono_time = now
    #print(f"dt = {dt:.1f}, {self.vpPosPointLatNavi}, {self.vpPosPointLonNavi}")
    if dt > 5.0:
      self.vpPosPointLat, self.vpPosPointLon = 0.0, 0.0
    elif dt == 0:
      self.vpPosPointLat, self.vpPosPointLon = self.vpPosPointLatNavi, self.vpPosPointLonNavi
    else:
      self.vpPosPointLat, self.vpPosPointLon = self.estimate_position(
        float(self.vpPosPointLatNavi), float(self.vpPosPointLonNavi), v_ego, bearing_calculated, dt + gpsDelayTimeAdjust
      )

    #self.debugText = " {} {:.1f},{:.1f}={:.1f}+{:.1f}".format(self.active_sdi_count, self.nPosAngle, bearing_calculated, bearing, self.bearing_offset)
    #print("nPosAngle = {:.1f},{:.1f} = {:.1f}+{:.1f}".format(self.nPosAngle, bearing_calculated, bearing, self.bearing_offset))

    return float(bearing_calculated)


  def estimate_position(self, lat, lon, speed, angle, dt):
    R = 6371000
    angle_rad = math.radians(angle)
    delta_d = speed * dt
    delta_lat = delta_d * math.cos(angle_rad) / R
    new_lat = lat + math.degrees(delta_lat)
    delta_lon = delta_d * math.sin(angle_rad) / (R * math.cos(math.radians(lat)))
    new_lon = lon + math.degrees(delta_lon)

    return new_lat, new_lon

  @staticmethod
  def atc_guide_start_distance(road_limit_kph):
    # One source of truth for the speed-dependent ATC preparation window.
    # numpy.interp clamps <30 km/h to 160m and >100 km/h to 350m.
    return float(np.interp(road_limit_kph, [30, 50, 100], [160, 200, 350]))

  def _atc_route_geometry_speeds(self, x_turn_info, x_dist_to_turn, controlled_access, approach, turn_speed,
                                 maneuver_turn_speed, maneuver_fork_speed):
    points, distances = self.atc_route_path
    if controlled_access:
      # Curves after a freeway fork/turn: the fork is taken no faster than they allow (never raises the target).
      ramp_kph = self.atc_route_geometry.ramp_fork_speed(
        x_turn_info, x_dist_to_turn, points, distances, approach, self.autoCurveSpeedLowerLimit,
        lambda dist, kph: self.calculate_current_speed(dist, kph, self.autoNaviSpeedCtrlEnd, self.autoNaviSpeedDecelRate))
      if ramp_kph is not None:
        return min(maneuver_turn_speed, ramp_kph), min(maneuver_fork_speed, ramp_kph)
    elif x_turn_info in (1, 2):
      # City turn: a validated junction angle eases a shallow turn (carrot-wip atc_city_turn_speed).
      angle = self.atc_route_geometry.turn_angle(x_turn_info, x_dist_to_turn, points, distances)
      if angle is not None:
        maneuver_turn_speed = max(maneuver_turn_speed, atc_city_turn_speed(angle, turn_speed, self.nRoadLimitSpeed, approach))
    return maneuver_turn_speed, maneuver_fork_speed

  @staticmethod
  def _atc_turn_done_side(sm) -> int:
    """modelV2.meta.atcTurnDone (0 none, 1 left, 2 right); 0 when modelV2 is not arriving (SubMaster keeps the last)."""
    try:
      if not sm.alive['modelV2']:
        return 0
      return int(sm['modelV2'].meta.atcTurnDone)
    except Exception:
      return 0

  def _log_atc_turn_done(self, atc_done_type: str) -> None:
    if atc_done_type == self.atc_turn_done_logged:
      return
    self.atc_turn_done_logged = atc_done_type
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.event("atc_turn_done", atc_type=atc_done_type or "released", x_turn=int(self.xTurnInfo),
                     x_dist=float(self.xDistToTurn))
    except Exception:
      pass

  def _vehicle_navi_atc_reserve(self, v_ego_kph, sm, atc_speed, decel):
    """m this ATC approach starts earlier for the planner's deceleration build-up (VehicleNaviAtcReserve).

    Only for the stock navigation's item. It grows with the gap between the car's speed and the ATC speed and is 0
    for none; the ATC speed, where it must be reached and the steering/blinker window do not change.
    """
    if not (self.vehicleNaviAtcReserve and self.vehicle_navi_tbt_active):
      return 0.0
    return self.atc_reserve.update(time.monotonic(), v_ego_kph / 3.6, atc_speed, sm["carState"].aEgo, decel)

  def update_auto_turn(self, v_ego_kph, sm, x_turn_info, x_dist_to_turn, check_steer=False, *, highway=False,
                       controlled_access=False):
    turn_speed, turn_end, map_change = self._atc_turn_settings()
    fork_speed = self.nRoadLimitSpeed
    # ATC turns and forks (1-4) may take the freeway policy; straight (5), tollgate (6) and stops keep theirs.
    maneuver_turn_speed, maneuver_fork_speed = turn_speed, fork_speed
    if x_turn_info in (1, 2, 3, 4):
      if check_steer:
        approach, main_limit = self.atc_approach.update(x_turn_info, x_dist_to_turn, v_ego_kph, self.nRoadLimitSpeed)
      else:
        approach, main_limit = v_ego_kph, self.nRoadLimitSpeed
      highway_speed = highway_maneuver_speed(self.atcHighwayMode, self.atcHighwaySpeed, highway=highway,
                                             controlled_access=controlled_access, approach_kph=approach,
                                             main_limit_kph=main_limit, road_kph=self.nRoadLimitSpeed)
      if highway_speed is not None:
        maneuver_turn_speed = maneuver_fork_speed = highway_speed
      if check_steer and self.atcRouteGeometrySpeed:
        try:
          maneuver_turn_speed, maneuver_fork_speed = self._atc_route_geometry_speeds(
            x_turn_info, x_dist_to_turn, controlled_access, approach, turn_speed, maneuver_turn_speed, maneuver_fork_speed)
        except Exception:
          # Broken path data never breaks the ATC target: the existing targets stand for this item.
          self.atc_route_geometry.reset()
    stop_speed = 1
    turn_dist_for_speed = turn_end * turn_speed / 3.6 # 5
    fork_dist_for_speed = turn_end * fork_speed / 3.6 # 5
    maneuver_turn_dist = turn_end * maneuver_turn_speed / 3.6
    maneuver_fork_dist = turn_end * maneuver_fork_speed / 3.6
    stop_dist_for_speed = 5
    start_fork_dist = self.atc_guide_start_distance(self.nRoadLimitSpeed)
    start_turn_dist = np.interp(self.nTBTNextRoadWidth, [5, 10], [43, 60])
    turn_info_mapping = {
        1: {"type": "turn left", "speed": maneuver_turn_speed, "dist": maneuver_turn_dist, "start": start_fork_dist},
        2: {"type": "turn right", "speed": maneuver_turn_speed, "dist": maneuver_turn_dist, "start": start_fork_dist},
        5: {"type": "straight", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_turn_dist},
        3: {"type": "fork left", "speed": maneuver_fork_speed, "dist": maneuver_fork_dist, "start": start_fork_dist},
        4: {"type": "fork right", "speed": maneuver_fork_speed, "dist": maneuver_fork_dist, "start": start_fork_dist},
        6: {"type": "straight", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        7: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
        8: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
    }

    default_mapping = {"type": "none", "speed": 0, "dist": 0, "start": 1000}

    mapping = turn_info_mapping.get(x_turn_info, default_mapping)

    atc_type = mapping["type"]
    atc_speed = mapping["speed"]
    atc_dist = mapping["dist"]
    atc_start_dist = mapping["start"]

    if check_steer:
      # Once open, the same item's window does not close for a speed limit change or a distance correction.
      window_open = self.atc_window.update(x_turn_info, x_dist_to_turn, atc_start_dist, self.guidance_odometer.total)
    else:
      window_open = x_dist_to_turn <= atc_start_dist
    if not window_open:
      atc_type += " prepare"
      if check_steer:
        self.atc_activate_count = min(0, self.atc_activate_count - 1)
    else:
      if check_steer:
        self.atc_activate_count = max(0, self.atc_activate_count + 1)
      if atc_type in ["turn left", "turn right"] and x_dist_to_turn > start_turn_dist:
        atc_type = "atc left" if atc_type == "turn left" else "atc right"

    if map_change > 0 and check_steer:
      #print(f"x_dist_to_turn: {x_dist_to_turn}, atc_start_dist: {atc_start_dist}")
      #print(f"atc_activate_count: {self.atc_activate_count}")
      if self.atc_activate_count == 2:
        self.carrotCmdIndex += 100
        self.carrotCmd = "DISPLAY"
        self.carrotArg = "MAP"
      elif self.atc_activate_count == -50:
        self.carrotCmdIndex += 100
        self.carrotCmd = "DISPLAY"
        self.carrotArg = "ROAD"

    if check_steer:
      # The driver's cancel belongs to the guidance item: it ends with the item (passed, replaced, cleared), not when
      # the window or the distance moves.
      if window_open and x_dist_to_turn >= 0 and atc_type in ["fork left", "fork right"] and not self.atc_window.paused:
        steering_pressed = sm["carState"].steeringPressed
        steering_torque = sm["carState"].steeringTorque
        if steering_pressed and steering_torque < 0 and atc_type in ["fork left", "atc left"]:
          self.atc_window.paused = True
        elif steering_pressed and steering_torque > 0 and atc_type in ["fork right", "atc right"]:
          self.atc_window.paused = True
      self.atc_paused = self.atc_window.paused

      if self.atc_paused:
        atc_type += " canceled"

    atc_desired = 250
    reserve = 0.0
    # A canceled fork is not taken: its ATC deceleration ends with the cancel (carrot-wip update_auto_turn).
    # Camera, bump, road limit, curve, lead and the planner's acceleration limits are separate and stay.
    if atc_speed > 0 and x_dist_to_turn > 0 and not (check_steer and self.atc_paused):
      decel = self.autoNaviSpeedDecelRate
      safe_sec = 2.0
      if check_steer:
        reserve = self._vehicle_navi_atc_reserve(v_ego_kph, sm, atc_speed, decel)
      atc_desired = min(atc_desired, self.calculate_current_speed(x_dist_to_turn - atc_dist - reserve, atc_speed, safe_sec, decel))
    if check_steer:
      self.vehicle_navi_atc_reserve_m = reserve

    return atc_desired, atc_type, atc_speed, atc_dist

  def update_nav_instruction(self, sm):
    if self.carrot_navi_active:
      return
    if sm.alive['navInstruction'] and sm.valid['navInstruction']:
      msg_nav = sm['navInstruction']

      self.nGoPosDist = int(msg_nav.distanceRemaining)
      self.nGoPosTime = int(msg_nav.timeRemaining)
      if self.active_kisa_count <= 0 and msg_nav.speedLimit > 0:
        self.nRoadLimitSpeed = max(30, round(msg_nav.speedLimit * CV.MS_TO_KPH))
      self.xDistToTurn = int(msg_nav.maneuverDistance)
      self.szTBTMainText = msg_nav.maneuverPrimaryText
      self.xTurnInfo = -1
      for key, value in nav_type_mapping.items():
        if value[0] == msg_nav.maneuverType and value[1] == msg_nav.maneuverModifier:
          self.xTurnInfo = value[2]
          break

      self.debugText = (
        f"{self.nRoadLimitSpeed if self.is_metric else self.nRoadLimitSpeed * CV.KPH_TO_MPH:.0f},{msg_nav.maneuverType},{msg_nav.maneuverModifier} "
      )
      #print(msg_nav)
      #print(f"navInstruction: {self.xTurnInfo}, {self.xDistToTurn}, {self.szTBTMainText}")

  def update_kisa(self, data):
    if self.carrot_navi_active:
      return
    self.active_kisa_count = 100
    if "kisawazecurrentspd" in data:
      pass
    if "kisawazeroadspdlimit" in data:
      road_limit_speed = data["kisawazeroadspdlimit"]
      if isinstance(road_limit_speed, (int, float)) and 0 < road_limit_speed < 1000:
        print(f"kisawazeroadspdlimit: {road_limit_speed} km/h")
        if not self.is_metric:
          road_limit_speed *= CV.MPH_TO_KPH
        self.nRoadLimitSpeed = road_limit_speed
    if "kisawazealert" in data:
      pass
    if "kisawazeendalert" in data:
      pass
    if "kisawazeroadname" in data:
      print(f"kisawazeroadname: {data['kisawazeroadname']}")
      self.szPosRoadName = navi_text(data["kisawazeroadname"])  # parse_kisa_data turns an all-digit name into int
    if "kisawazereportid" in data and "kisawazealertdist" in data:
      id_str = navi_text(data["kisawazereportid"])
      dist_str = navi_text(data["kisawazealertdist"]).lower()
      import re
      match = re.search(r'(\d+)', dist_str)
      distance = min(int(match.group(1)), INT32_MAX) if match else 0
      if not self.is_metric:
        distance = int(distance * 0.3048)
      print(f"{id_str}: {distance} m")
      xSpdType = -1
      if 'camera' in id_str:
        xSpdType = 101    # 101: waze speed cam, 100: police
      elif 'police' in id_str:
        xSpdType = 100

      if xSpdType >= 0:
        offset = 5 if self.is_metric else 5 * CV.MPH_TO_KPH
        self.xSpdLimit = self.nRoadLimitSpeed + offset
        self.xSpdPosted = self.nRoadLimitSpeed

        self.xSpdDist = distance
        self.xSpdType =xSpdType

  def _reset_carrot_navi_sequences(self, session_id):
    self.carrot_navi_session_id = session_id
    self.carrot_navi_speed_sequence = None
    self.carrot_navi_current_sequence = None
    self.carrot_navi_next_sequence = None
    self.carrot_navi_vehicle_sequence = None
    self.carrot_navi_route_sequence = None

  def _external_navigation_connected(self):
    return bool(self.carrot_navi_active or self.active_kisa_count > 0
                or (self.active_count > 0 and self.active_sdi_count > 0))

  def _update_carrot_navi_mode(self, navi, now):
    """Explicit CarrotNavi driving mode, holding destination guidance through short gaps.

    Destination guidance (and its reroute) owns turns; a TBT, route or status gap, a reroute
    reported without a route, or a short disconnect keeps that ownership for
    CARROT_NAVI_DESTINATION_HOLD_S after the last confirmed guidance, so the stock route never
    steps in. SafeGuiding is never destination guidance: its explicit marker ends the hold.
    """
    raw = CARROT_NAVI_MODE_DISCONNECTED if navi is None else navi.mode
    self.carrot_navi_mode_raw = raw
    if raw in (CARROT_NAVI_MODE_GUIDANCE, CARROT_NAVI_MODE_REROUTING):
      self.carrot_navi_destination_time = now
      self.carrot_navi_mode = raw
      return
    explicit_safe = navi is not None and raw == CARROT_NAVI_MODE_SAFE and navi.safe_guidance_ahead and not navi.route_present
    held = self.carrot_navi_destination_time
    if held is not None and not explicit_safe and 0.0 <= now - held <= CARROT_NAVI_DESTINATION_HOLD_S:
      self.carrot_navi_mode = CARROT_NAVI_MODE_REROUTING
      return
    self.carrot_navi_destination_time = None
    self.carrot_navi_mode = raw

  def _vehicle_navi_blocker(self, sm):
    """The navigation that owns turn guidance instead of the stock route, or None.

    CarrotNavi owns it during destination guidance and its reroute (held through short gaps),
    whether or not a TBT item is present right now. CarrotNavi connected without a destination
    (SafeGuiding, cameras, speed limits, congestion, signals) or with an unknown status leaves
    turns to the car's selected route; its camera/congestion data stay as they are. Legacy JSON,
    Waze (kisa) and navInstruction own guidance while active.
    """
    if self.carrot_navi_mode in (CARROT_NAVI_MODE_GUIDANCE, CARROT_NAVI_MODE_REROUTING):
      return "carrot_navi"
    if self.carrot_navi_active:
      return None
    if self.active_count > 0:
      return "legacy"
    if self.active_kisa_count > 0:
      return "kisa"
    if sm.alive['navInstruction'] and sm.valid['navInstruction']:
      return "nav_instruction"
    return None

  @staticmethod
  def _vehicle_navi_fork(CS):
    """(xTurnInfo 3/4, distance) of the stock route's next highway exit/fork, or None."""
    try:
      info = int(CS.vehicleNaviForkInfo)
      return (info, float(CS.vehicleNaviForkDistance)) if info in (3, 4) else None
    except (AttributeError, TypeError, ValueError):
      return None

  def _apply_vehicle_navi_tbt(self, sm, CS, delta_dist):
    """Feed a selected-route city turn, roundabout or highway exit/fork into the existing xTurnInfo/xDistToTurn.

    The distance is replaced from carState every frame (never counted down
    twice here). A new item starts only ahead of the car; a published one may
    continue to -35 m. Nothing here steers or blinks: DesireHelper keeps every
    existing ATC condition. MPP candidates are never read. A highway exit/fork
    (fork left 3 / right 4) is fed only with VehicleNaviHighwayFork 2; in
    shadow (1) it is logged and nothing else changes.
    """
    self.vehicle_navi_blocker = self._vehicle_navi_blocker(sm)
    turn = None
    candidate = None
    if self.vehicleNaviRouteDrive and self.vehicle_navi_blocker is None and CS is not None:
      if int(CS.vehicleNaviTurnSource) == VEHICLE_NAVI_TURN_SOURCE_ADASIS and int(CS.vehicleNaviTurnInfo) in VEHICLE_NAVI_CITY_TURNS:
        candidate = int(CS.vehicleNaviTurnInfo), float(CS.vehicleNaviTurnDistance)
      elif self.vehicleNaviHighwayFork == VEHICLE_NAVI_FORK_ACTIVE:
        candidate = self._vehicle_navi_fork(CS)
    if candidate is not None:
      info, dist = candidate
      written = self.vehicle_navi_written
      same_item = (self.vehicle_navi_tbt_active and written is not None and info == written[0]
                   and dist <= written[1] + VEHICLE_NAVI_SAME_ITEM_TOLERANCE_M)
      if math.isfinite(dist) and (dist > 0 or (same_item and dist > -VEHICLE_NAVI_PASSED_HOLD_M)):
        turn = (info, dist)

    if turn is not None:
      self.xTurnInfo, self.xDistToTurn = turn
      # Never pair a stock-route item with another source's next maneuver.
      self.xTurnInfoNext, self.xDistToTurnNext = -1, 0
      self.szTBTMainText = ""
      self.atc_distance_verified = True  # a fresh distance from its source this frame
      self.vehicle_navi_tbt_active = True
      self.vehicle_navi_written = turn
      return
    if self.vehicle_navi_tbt_active:
      # Cancel, reroute, expiry, setting off or another source: release the item now.
      # Clear only what the stock route wrote; another source's fresh guidance stays.
      written = self.vehicle_navi_written
      if (written is not None and self.xTurnInfo == written[0]
          and abs(self.xDistToTurn - (written[1] - delta_dist)) < 0.01):
        self.xTurnInfo, self.xDistToTurn = -1, 0
        self.szTBTMainText = ""
    self.vehicle_navi_tbt_active = False
    self.vehicle_navi_written = None

  def _roundabout_exit_signal(self, CS):
    """Right turn signal at a roundabout exit of the stock route: ATC on in a mode that signals and steers (1, 2), and
    no other navigation owns the turns. Lamp only: not an ATC item, so no slowdown, guidance or steering follows."""
    mode = self.vehicleNaviAtcMode if self.vehicleNaviAtcSeparateSettings else self.autoTurnControl
    return bool(self.vehicleNaviRouteDrive and self.vehicle_navi_blocker is None and self.autoTurnControlEnabled
                and mode in (1, 2) and CS is not None and CS.vehicleNaviRoundaboutExit)

  def _update_vehicle_navi_curve(self, CS, v_ego_kph):
    """Speed the stock route's curves allow now (VehicleNaviRouteCurve). Shadow (1) feeds only the log."""
    self.vehicle_navi_curve_gate = route_curve_gate(self.vehicleNaviRouteCurve, CS, self.vehicle_navi_blocker)
    limit = None
    floor = route_speed_floor(self.autoCurveSpeedLowerLimit)
    if self.vehicle_navi_curve_gate == "":
      stabilize = None
      if self.vehicleNaviRouteCurveReserve:
        key = (self.vehicleNaviRouteCurve, getattr(CS, 'vehicleNaviRoutePathIndex', None),
               self.mapTurnSpeedFactor, floor, self.autoNaviSpeedDecelRate, self.vehicleNaviRouteCurveTime)
        stabilize = self.curve_reserve.begin_frame(time.monotonic(), key, v_ego_kph / 3.6)
      limit = route_curve_limit(
        CS, self.mapTurnSpeedFactor, floor,
        lambda dist, kph: self.calculate_current_speed(dist, kph, self.vehicleNaviRouteCurveTime, self.autoNaviSpeedDecelRate),
        reserve_decel=self.autoNaviSpeedDecelRate if self.vehicleNaviRouteCurveReserve else None, stabilize=stabilize)
    if limit is None or not self.vehicleNaviRouteCurveReserve:
      self.curve_reserve.reset()
    self.vehicle_navi_curve = limit
    try:
      cruise = float(CS.vCruiseCluster) if CS is not None else 0.0
    except (AttributeError, TypeError, ValueError):
      cruise = 0.0
    self.vehicle_navi_curve_reference = cruise if 0.0 < cruise < 250.0 else v_ego_kph

  def _navi_owner_state(self, sm, CS, now):
    """Which navigation owns ATC turns and whether CarrotNavi congestion is usable (for the log)."""
    cached = self.navi_owner_traffic
    if cached is None or not 0.0 <= now - cached[0] < NAVI_OWNER_TRAFFIC_PERIOD_S:
      try:
        snapshot, reason = traffic_snapshot_reason(sm, now)
      except Exception:
        snapshot, reason = None, "error"
      cached = self.navi_owner_traffic = (now, snapshot is not None, reason, snapshot is not None and snapshot.safe_ahead,
                                          round(snapshot.received_age_s, 2) if snapshot is not None else None)
    _, traffic_valid, traffic_reason, safe_bar, traffic_age = cached
    try:
      vnavi_info = int(CS.vehicleNaviTurnInfo) if CS is not None else -1
      vnavi_source = int(CS.vehicleNaviTurnSource) if CS is not None else 0
      vnavi_dist = float(CS.vehicleNaviTurnDistance) if CS is not None else 0.
    except (AttributeError, TypeError, ValueError):
      vnavi_info, vnavi_source, vnavi_dist = -1, 0, 0.
    fork = self._vehicle_navi_fork(CS) if CS is not None and self.vehicleNaviHighwayFork != VEHICLE_NAVI_FORK_OFF else None
    try:
      fork_kind = int(CS.vehicleNaviForkKind) if fork is not None else 0
    except (AttributeError, TypeError, ValueError):
      fork_kind = 0
    blocker = self.vehicle_navi_blocker
    curve = self.vehicle_navi_curve
    if blocker is not None:
      vnavi_block = blocker
    elif not self.vehicleNaviRouteDrive:
      vnavi_block = "route_drive_off"
    elif not self.autoTurnControlEnabled:
      vnavi_block = "atc_off"
    else:
      vnavi_block = ""
    key = {
      "carrot_mode": self.carrot_navi_mode,
      "carrot_mode_raw": self.carrot_navi_mode_raw,
      "atc_source": blocker if blocker is not None else ("vehicle_navi" if self.vehicleNaviRouteDrive else "none"),
      "vnavi_block": vnavi_block,
      "vnavi_route": vnavi_source == VEHICLE_NAVI_TURN_SOURCE_ADASIS and vnavi_info in VEHICLE_NAVI_CITY_TURNS,
      "vnavi_turn": vnavi_info if vnavi_source == VEHICLE_NAVI_TURN_SOURCE_ADASIS else -1,
      "vnavi_atc": bool(self.vehicle_navi_tbt_active),
      # Highway exit/fork: 3 left, 4 right; kind 1 exit, 2 split. In shadow (mode 1) this log is all it does.
      "vnavi_fork_mode": self.vehicleNaviHighwayFork,
      "vnavi_fork": fork[0] if fork is not None else -1,
      "vnavi_fork_kind": fork_kind,
      # Stock-route curve speed: the limiting curve's target in 10 km/h steps while it is below the set speed.
      "vnavi_curve_mode": self.vehicleNaviRouteCurve,
      "vnavi_curve_reserve": self.vehicleNaviRouteCurveReserve,
      "vnavi_curve_gate": self.vehicle_navi_curve_gate,
      "vnavi_atc_reserve": self.vehicleNaviAtcReserve,
      "vnavi_curve": target_bucket(curve, self.vehicle_navi_curve_reference),
      "traffic_valid": traffic_valid,
      "traffic_reason": traffic_reason,
      "safe_bar": safe_bar,
    }
    detail = {
      "vnavi_dist_m": round(vnavi_dist) if key["vnavi_route"] and math.isfinite(vnavi_dist) else None,
      "vnavi_fork_dist_m": round(fork[1]) if fork is not None and math.isfinite(fork[1]) else None,
      "vnavi_curve_speed": round(curve.speed, 1) if curve is not None else None,
      "vnavi_curve_dist_m": round(curve.distance) if curve is not None else None,
      "vnavi_curve_radius_m": round(curve.radius) if curve is not None else None,
      "vnavi_curve_reserve_m": round(curve.reserve) if curve is not None else None,
      "vnavi_curve_link": int(getattr(CS, 'navLinkClass', -1)) if CS is not None else -1,
      "traffic_age_s": traffic_age,
      "x_turn": int(self.xTurnInfo),
      "x_dist_m": round(self.xDistToTurn) if math.isfinite(self.xDistToTurn) else None,
    }
    return key, detail

  def _log_navi_owner(self, sm, CS, now):
    """Log ATC ownership and congestion validity on state changes only (never per frame)."""
    try:
      key, detail = self._navi_owner_state(sm, CS, now)
    except Exception:
      return
    previous = self.navi_owner_log_key
    if key == previous:
      return
    self.navi_owner_log_key = key
    changed = sorted(name for name in key if previous is None or previous[name] != key[name])
    event = {**key, **detail, "changed": ",".join(changed)}
    try:
      if self.navi_owner_log is not None:
        self.navi_owner_log(event)
      else:
        from openpilot.common.swaglog import cloudlog
        cloudlog.event("navi_atc_owner", **event)
    except Exception:
      self.navi_owner_log = lambda _event: None  # a diagnostic must never interrupt navigation

  def _clear_carrot_navi_control(self):
    self.active_count = self.active_sdi_count = self.active_kisa_count = 0
    self.carrot_navi_has_control = False
    self.carrot_navi_road_limit_valid = False
    self.carrot_navi_off_route = False
    self.carrot_navi_control = None
    self._reset_carrot_navi_sequences("")
    self.nSdiType = self.nSdiBlockType = self.nSdiPlusType = self.nSdiPlusBlockType = -1
    self.nSdiSection = -1
    self.nSdiSpeedLimit = self.nSdiDist = self.nSdiBlockSpeed = self.nSdiBlockDist = 0
    self.nSdiPlusSpeedLimit = self.nSdiPlusDist = self.nSdiPlusBlockSpeed = self.nSdiPlusBlockDist = 0
    self.xSpdType = -1
    self.xSpdLimit = self.xSpdDist = 0
    self.nTBTTurnType = self.nTBTTurnTypeNext = -1
    self.nTBTDist = self.nTBTDistNext = self.nTBTNextRoadWidth = 0
    self.xTurnInfo = self.xTurnInfoNext = -1
    self.xDistToTurn = self.xDistToTurnNext = 0
    self.navType = self.navTypeNext = "invalid"
    self.navModifier = self.navModifierNext = ""
    self.szTBTMainText = self.szTBTMainTextNext = self.szNearDirName = self.szFarDirName = ""
    self.atcType = "none"
    self.atc_paused = False
    self.atc_window.reset()
    self.atc_approach.reset()
    self.atc_route_geometry.reset()
    self.atc_activate_count = 0
    self.nGoPosDist = self.nGoPosTime = 0
    self.last_update_gps_time_navi = 0
    self.szPosRoadName = ""
    self.roadcate = 8
    self.signal_road_category = (0, False, 0)

  def _apply_carrot_navi_speed(self, navi: CarrotNaviControl):
    speed = navi.speed
    self.carrot_navi_road_limit_valid = speed.road_limit_kph is not None
    if speed.road_limit_kph is not None:
      self.nRoadLimitSpeed = speed.road_limit_kph

    if speed.section_active:
      self.nSdiType = 4
      self.nSdiSpeedLimit = self.nSdiBlockSpeed = speed.section_speed_limit_kph
      self.nSdiDist = self.nSdiBlockDist = speed.section_remaining_distance_m
      self.nSdiSection, self.nSdiBlockType = 1, 2
    elif speed.sdi_present:
      self.nSdiType = speed.sdi_type
      self.nSdiSpeedLimit = speed.sdi_speed_limit_kph
      self.nSdiDist = speed.sdi_distance_m
      self.nSdiSection = speed.sdi_section_type
      self.nSdiBlockType = speed.sdi_block_type
      self.nSdiBlockSpeed = speed.sdi_block_speed_kph
      self.nSdiBlockDist = speed.sdi_block_distance_m
    else:
      self.nSdiType = self.nSdiSection = self.nSdiBlockType = -1
      self.nSdiSpeedLimit = self.nSdiDist = self.nSdiBlockSpeed = self.nSdiBlockDist = 0

    if speed.secondary_sdi_present:
      self.nSdiPlusType = speed.secondary_sdi_type
      self.nSdiPlusSpeedLimit = speed.secondary_sdi_speed_limit_kph
      self.nSdiPlusDist = speed.secondary_sdi_distance_m
      self.nSdiPlusBlockType = speed.secondary_sdi_block_type
      self.nSdiPlusBlockSpeed = speed.secondary_sdi_block_speed_kph
      self.nSdiPlusBlockDist = speed.secondary_sdi_block_distance_m
    else:
      self.nSdiPlusType = self.nSdiPlusBlockType = -1
      self.nSdiPlusSpeedLimit = self.nSdiPlusDist = self.nSdiPlusBlockSpeed = self.nSdiPlusBlockDist = 0
    self._update_sdi()

  def _apply_carrot_navi_vehicle(self, navi: CarrotNaviControl):
    vehicle = navi.vehicle
    if not vehicle.present:
      self.carrot_navi_vehicle_sequence = None
      self.last_update_gps_time_navi = 0
      self.szPosRoadName = ""
      return
    if vehicle.sequence == self.carrot_navi_vehicle_sequence:
      return
    now = time.monotonic()
    # A cereal heartbeat must not renew the age of an unchanged GPS fix.
    received = vehicle.received_mono_time_ns / 1e9 if vehicle.received_mono_time_ns else now
    if not 0 <= now - received <= 6.0:
      return
    self.carrot_navi_vehicle_sequence = vehicle.sequence
    self.vpPosPointLatNavi, self.vpPosPointLonNavi = vehicle.latitude, vehicle.longitude
    self.nPosAngle, self.nPosSpeed = vehicle.heading_deg, vehicle.speed_kph
    self.szPosRoadName = vehicle.road_name
    self.last_update_gps_time_navi = self.last_calculate_gps_time = received

  @staticmethod
  def _carrot_navi_route_key(navi: CarrotNaviControl):
    return navi.route.sequence, navi.route.present, navi.mode == CARROT_NAVI_MODE_GUIDANCE

  def _apply_carrot_navi_route(self, navi: CarrotNaviControl):
    route = navi.route
    self.carrot_navi_route_sequence = self._carrot_navi_route_key(navi)
    # A SafeGuiding horizon is not a destination: no remaining distance or arrival time.
    destination = route.present and navi.mode == CARROT_NAVI_MODE_GUIDANCE
    self.nGoPosDist = route.remaining_distance_m if destination else 0
    self.nGoPosTime = route.remaining_time_sec if destination else 0

  def _apply_carrot_navi_guidance(self, navi: CarrotNaviControl, force=False):
    current, next_guidance = navi.current, navi.next
    current_key, next_key = (current.sequence, current.present), (next_guidance.sequence, next_guidance.present)
    current_changed = force or current_key != self.carrot_navi_current_sequence
    next_changed = force or next_key != self.carrot_navi_next_sequence
    if not current_changed and not next_changed:
      return
    old_current_dist, old_next_dist = self.xDistToTurn, self.xDistToTurnNext
    old_distance_verified = self.atc_distance_verified
    if current_changed:
      self.carrot_navi_current_sequence = current_key
      self.nTBTDist = current.distance_m if current.present else 0
      self.nTBTTurnType = current.turn_type if current.present else -1
      self.szTBTMainText = current.main_text if current.present else ""
      self.szNearDirName = current.near_direction if current.present else ""
      self.szFarDirName = current.far_direction if current.present else ""
    if next_changed:
      self.carrot_navi_next_sequence = next_key
      self.nTBTDistNext = next_guidance.distance_m if next_guidance.present else 0
      self.nTBTTurnTypeNext = next_guidance.turn_type if next_guidance.present else -1
      self.szTBTMainTextNext = next_guidance.main_text if next_guidance.present else ""
    self._update_tbt()
    if not current_changed:
      self.xDistToTurn = old_current_dist
      self.atc_distance_verified = old_distance_verified
    elif not current.present or self.xTurnInfo <= 0:
      self.xDistToTurn = 0
    if not next_changed:
      self.xDistToTurnNext = old_next_dist
    elif not next_guidance.present or self.xTurnInfoNext <= 0:
      self.xDistToTurnNext = 0
    else:
      # The next item's distance starts at the current guide point. Its update
      # must not restore distance already travelled since the current update.
      self.xDistToTurnNext = self.xDistToTurn + next_guidance.distance_m

  def _update_carrot_navi(self, sm, navi_sample=None):
    now = time.monotonic()
    navi = (get_carrot_navi_control(sm, now=now) if navi_sample is None
            else reuse_carrot_navi_control(sm, navi_sample, now))
    data = sm['carrotNavi'] if navi is not None else None
    was_active = self.carrot_navi_active
    self.carrot_navi_active = navi is not None
    self._update_carrot_navi_mode(navi, now)
    if navi is None:
      if was_active:
        self._clear_carrot_navi_control()
      return False

    new_session = navi.session_id != self.carrot_navi_session_id
    if new_session:
      self._clear_carrot_navi_control()
      self._reset_carrot_navi_sequences(navi.session_id)
    self.carrot_navi_control = navi
    off_route_changed = navi.off_route != self.carrot_navi_off_route
    self.carrot_navi_off_route = navi.off_route
    self.carrot_navi_road_limit_valid = navi.speed.road_limit_kph is not None
    self.carrot_navi_has_control = bool(navi.speed.present or navi.current.present or navi.next.present
                                       or navi.guidance_active or navi.route.present)
    self.active_kisa_count = 0

    lane = data.laneCurrent
    category_valid = (navi.road_category is not None and lane.meta.present and lane.roadCategoryValid
                      and 0 <= lane.roadCategory <= 12 and lane.meta.receivedMonoTimeNanos > 0
                      and 0 <= now - lane.meta.receivedMonoTimeNanos / 1e9 <= 10.0
                      and not navi.off_route)
    self.roadcate = lane.roadCategory if category_valid else 8
    self.signal_road_category = (lane.roadCategory, True, lane.meta.receivedMonoTimeNanos) if category_valid else (0, False, 0)
    speed_key = (navi.speed.sequence, navi.speed.present, navi.speed.sdi_present,
                 navi.speed.secondary_sdi_present, navi.speed.section_active)
    if new_session or off_route_changed or speed_key != self.carrot_navi_speed_sequence:
      self.carrot_navi_speed_sequence = speed_key
      self._apply_carrot_navi_speed(navi)
    self._apply_carrot_navi_vehicle(navi)
    if new_session or self._carrot_navi_route_key(navi) != self.carrot_navi_route_sequence:
      self._apply_carrot_navi_route(navi)
    self._apply_carrot_navi_guidance(navi, force=new_session or off_route_changed)
    if self.carrot_navi_has_control:
      self.active_count = 80
      self.active_sdi_count = self.active_sdi_count_max
    else:
      self.active_count = self.active_sdi_count = 0
    return self.carrot_navi_has_control

  def _stock_bump_distance(self):
    """Distance (m) to the next bump of the stock navigation, 0 for none.

    carstate empties and rewrites the file 100 times a second, so a read can find it empty. The last distance stands in
    for one such update: the bump and its deceleration must not vanish for a moment.
    """
    last, self.stock_bump_dist = self.stock_bump_dist, 0.0
    try:
      with open(STOCK_BUMP_FILE) as f:
        text = f.read().strip()
      if not text:
        return last
      self.stock_bump_dist = float(text)
    except (OSError, ValueError):
      pass
    return self.stock_bump_dist

  def update_navi(self, remote_ip, sm, pm, vturn_speed, coords, distances, route_speed, gps_service, *, navi_sample=None):

    self.debugText = ""
    # The route ahead of the car (carrot_man.carrot_navi_route): forward/right meters and distance along the route.
    self.atc_route_path = (coords, distances)
    self._refresh_params()
    odometer_available = bool(sm.alive['carState'] and sm.alive['selfdriveState'])
    # Before the navigation update: a distance the source sends in this frame verifies the item again.
    delta_dist, self.atc_distance_known = self.guidance_odometer.update(
      sm['selfdriveState'].distanceTraveled if odometer_available else None, time.monotonic(), odometer_available)
    if odometer_available and not self.atc_distance_known:
      self.atc_distance_verified = False  # reset or jump: the travel since the last sample is unknown
    self._update_carrot_navi(sm, navi_sample)
    if odometer_available:
      CS = sm['carState']
      v_ego = CS.vEgo
      v_ego_kph = v_ego * 3.6
      if CS.speedLimit >= 0 and self.active_carrot <= 1 and not self.carrot_navi_active:
        self.nRoadLimitSpeed = CS.speedLimit
    else:
      v_ego = v_ego_kph = 0
      delta_dist = 0
      CS = None

    road_speed_limit_changed = True if self.nRoadLimitSpeed != self.nRoadLimitSpeed_last else False
    self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
    #self.bearing = self.nPosAngle #self._update_gps(v_ego, sm)
    self.bearing = self._update_gps(v_ego, sm, gps_service)

    self.xSpdDist = max(self.xSpdDist - delta_dist, -1000)
    self.xDistToTurn = self.xDistToTurn - delta_dist
    self.xDistToTurnNext = self.xDistToTurnNext - delta_dist
    self.active_count = max(self.active_count - 1, 0)
    self.active_sdi_count = max(self.active_sdi_count - 1, 0)
    self.active_kisa_count = max(self.active_kisa_count - 1, 0)
    if self.active_kisa_count > 0:
      self.active_carrot = 2

    elif self.active_count > 0:
      self.active_carrot = 2 if self.active_sdi_count > 0 else 1
    else:
      self.active_carrot = 0

    limit_speed = 200
    road_limit_valid = not self.carrot_navi_active or self.carrot_navi_road_limit_valid
    if self.autoRoadSpeedLimitOffset >= 0 and self.active_carrot>=2 and road_limit_valid:
      if self.nRoadLimitSpeed >= 30:
        road_speed_limit_offset = self.autoRoadSpeedLimitOffset
        if not self.is_metric:
          road_speed_limit_offset *= CV.KPH_TO_MPH
        limit_speed = self.nRoadLimitSpeed + road_speed_limit_offset

    if self.active_carrot <= 1:
      self.xSpdType = self.navType = self.xTurnInfo = self.xTurnInfoNext = -1
      self.nSdiType = self.nSdiBlockType = self.nSdiPlusBlockType = -1
      self.nTBTTurnType = self.nTBTTurnTypeNext = -1
      self.roadcate = 8
      self.nGoPosDist = 0
    if self.active_carrot <= 1 or self.active_kisa_count > 0:
      self.update_nav_instruction(sm)
    self._apply_vehicle_navi_tbt(sm, CS, delta_dist)
    self._update_vehicle_navi_curve(CS, v_ego_kph)
    self._log_navi_owner(sm, CS, time.monotonic())

    if self.xSpdType < 0 or (self.xSpdType not in [100,101] and self.xSpdDist <= 0) or (self.xSpdType in [100,101] and self.xSpdDist < -250):
      self.xSpdType = -1
      self.xSpdDist = self.xSpdLimit = 0
    if self.xTurnInfo < 0 or self.xDistToTurn < -50:
      if self.xDistToTurn > 0:
        self.xDistToTurn = 0
      self.xTurnInfo = -1
      self.xDistToTurnNext = 0
      self.xTurnInfoNext = -1

    sdi_speed = 250
    hda_active = False
    vehicle_bump_speed = 250  # <--- [1/3] 초기값 변수 추가
    vehicle_curve_speed = 250 # ▼▼▼ [추가] 커브 속도 변수

    # =========================================================
    # ▼ [수정] 5번 모드(AUTO) 안내음 로직은 cruise.py로 이관 완료!
    # =========================================================
    my_driving_mode = self.params.get_int("MyDrivingMode")

    if not hasattr(self, 'prev_speed_limit'):
      self.prev_speed_limit = self.nRoadLimitSpeed
    if not hasattr(self, 'prev_driving_mode'):
      self.prev_driving_mode = my_driving_mode
    if not hasattr(self, 'was_auto_cam_serv'):
      self.was_auto_cam_serv = False

    is_car_cam = (CS is not None and getattr(CS, 'speedLimit', 0) > 0 and getattr(CS, 'speedLimitDistance', 0) > 0)
    is_app_cam = getattr(self, 'xSpdLimit', 0) > 0 and getattr(self, 'xSpdDist', 0) > 0
    is_cam = is_car_cam or is_app_cam

    if is_car_cam:
      raw_limit = CS.speedLimit
    elif is_app_cam:
      raw_limit = self.xSpdPosted
    elif CS is not None and getattr(CS, 'speedLimit', 0) > 0:
      raw_limit = CS.speedLimit
    else:
      raw_limit = self.nRoadLimitSpeed

    play_prompt = False

    # 💡 모드가 5번으로 방금 막 바뀌었을 때만 여기서 안내음 송출
    if self.prev_driving_mode != 5 and my_driving_mode == 5:
      play_prompt = True
      self.szPosRoadName = "오토모드(5번) 활성화 🔔"

    if my_driving_mode == 5:
      # 💡 5번 모드에서는 cruise.py가 넘겨주는 신호를 기다림
      # UI 표기용 현재 제한속도 (cruise.py와 무관하게 즉시 갱신)
      current_limit = raw_limit
    else:
      # 5번 모드가 아닐 때 (기존 방식 유지)
      self.was_auto_cam_serv = False
      if is_cam:
        if self.prev_speed_limit <= 0:
          current_limit = 0
        elif raw_limit > 0 and raw_limit < self.prev_speed_limit:
          current_limit = self.prev_speed_limit
        else:
          current_limit = raw_limit
      else:
        current_limit = raw_limit

      if current_limit != self.prev_speed_limit:
        self.prev_speed_limit = current_limit

    # 💡 cruise.py에서 생성한 안내음 파일이 있는지 확인하여 파일이 있으면 읽어서 표출
    try:
      with open("/dev/shm/carrot_prompt_text") as f:
        prompt_text = f.read().strip()
        if prompt_text:
          play_prompt = True
          self.szPosRoadName = prompt_text
          os.remove("/dev/shm/carrot_prompt_text") # 읽은 후 삭제
    except FileNotFoundError:
      pass

    if play_prompt:
      try:
        open("/dev/shm/carrot_prompt", "w").close()
      except Exception:
        pass

    self.prev_driving_mode = my_driving_mode
    # =========================================================

    ### 과속카메라, 사고방지턱

    # ▼▼▼ [핵심 1] 차량 순정 내비게이션(4A3/4BE)을 1순위로 역전 ▼▼▼
    is_car_navi_active = CS is not None and getattr(CS, 'speedLimit', 0) > 0 and getattr(CS, 'speedLimitDistance', 0) > 0
    is_app_active = (self.xSpdDist > 0 or self.xSpdType in [100, 101]) and self.active_carrot > 0

    sdi_speed = 250
    hda_active = False

    if is_car_navi_active:
      # 1순위: 차량 순정 내비 (가장 정확함)
      sdi_speed = min(sdi_speed,
                      self.calculate_current_speed(CS.speedLimitDistance,
                                                   CS.speedLimit * self.autoNaviSpeedSafetyFactor,
                                                   self.autoNaviSpeedCtrlEnd,
                                                   self.autoNaviSpeedDecelRate))
      hda_active = True
      final_xSpdLimit = CS.speedLimit
      final_xSpdDist = CS.speedLimitDistance
      final_xSpdType = 1
      self.active_carrot = max(self.active_carrot, 2)

    elif is_app_active:
      # 2순위: 스마트폰 앱 (CarrotMan 등)
      safe_sec = self.autoNaviSpeedBumpTime if self.xSpdType == 22 else self.autoNaviSpeedCtrlEnd
      decel = self.autoNaviSpeedDecelRate
      sdi_speed = min(sdi_speed, self.calculate_current_speed(self.xSpdDist, self.xSpdLimit, safe_sec, decel))
      self.active_carrot = 5 if self.xSpdType == 22 else 3
      if self.xSpdType == 4 or (self.xSpdType in [100, 101] and self.xSpdDist <= 0):
        sdi_speed = self.xSpdLimit
        self.active_carrot = 4

      final_xSpdLimit = self.xSpdPosted
      final_xSpdDist = self.xSpdDist
      final_xSpdType = self.xSpdType

    else:
      final_xSpdLimit = 0
      final_xSpdDist = 0
      final_xSpdType = -1
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
    sdi_type = final_xSpdType  # names sdi_speed below; a bump may take over the published event

    ### TBT 속도제어
    category, category_valid, category_time = self.signal_road_category
    atc_highway, atc_controlled_access = road_class(
      category, category_valid, category_time, time.monotonic(),
      getattr(CS, 'navLinkClass', 0) if CS is not None else 0,
      bool(getattr(CS, 'navDataValid', False)) if CS is not None else False)
    atc_desired, self.atcType, self.atcSpeed, self.atcDist = self.update_auto_turn(
      v_ego*3.6, sm, self.xTurnInfo, self.xDistToTurn, True, highway=atc_highway, controlled_access=atc_controlled_access)
    atc_desired_next, _, next_speed, next_offset = self.update_auto_turn(
      v_ego*3.6, sm, self.xTurnInfoNext, self.xDistToTurnNext, False, highway=atc_highway,
      controlled_access=atc_controlled_access)
    # AtcTurnBlinkerOff 1: a turn the car has already made (DesireHelper's turn tracker) ends with its turn signal:
    # ATC no longer turns or slows down for the item and the UI no longer shows it (atc_guidance.atc_turn_done_type).
    # xTurnInfo/xDistToTurn stay: DesireHelper's turn tracker identifies the item by them.
    atc_done_type = atc_turn_done_type(self.atcType, self.xTurnInfo, self._atc_turn_done_side(sm))
    if atc_done_type:
      self.atcType = atc_done_type
      atc_desired = 250
    self._log_atc_turn_done(atc_done_type)
    if self.atc_paused:
      # The next maneuver lies behind the canceled fork, on the route the car is not taking: no deceleration for it
      # until navigation reroutes (a new current item clears the cancel and judges its next item again).
      atc_desired_next = 250

    vehicle_bump_speed = 250

    # ▼▼▼ [2/3] RAM 디스크에서 방지턱 거리 읽어와서 속도 계산 ▼▼▼
    if getattr(self, 'vehicleNaviCanControl', False) and self.autoNaviSpeedCtrlMode >= 2:
      bump_dist = self._stock_bump_distance()
      if bump_dist > 0:
        bump_offset = 30.0 + v_ego * 2.2
        fake_bump_dist = max(0.0, bump_dist - bump_offset)
        bump_decel_rate = self.autoNaviSpeedDecelRate * 1.0

        # ▼ 원래 설정한 방지턱 통과 속도를 그대로 사용합니다. ▼
        target_bump_speed = self.autoNaviSpeedBumpSpeed

        vehicle_bump_speed = self.calculate_current_speed(fake_bump_dist,
                                                          target_bump_speed,
                                                          self.autoNaviSpeedBumpTime,
                                                          bump_decel_rate)
        # The stock navigation announces a bump up to 2 km ahead: a camera before it stays the published event, and
        # so does a section the car is in (4).
        if sdi_type < 0 or (sdi_type != 4 and bump_dist < final_xSpdDist):
          self.active_carrot = 5
          final_xSpdType = 22
          final_xSpdLimit = target_bump_speed
          final_xSpdDist = fake_bump_dist

    atc_mode = self._atc_mode()
    if atc_mode not in [2, 3]:
      atc_desired = atc_desired_next = 250

    if atc_mode not in [1,2]:
      self.atcType = "none"

    # =========================================================
    # ▼▼▼ [추가] RAMP (IC/JC) 진입 시 5초간 1.5m/s^2 감속 로직 ▼▼▼
    # =========================================================
    current_time = time.monotonic()
    nav_link_class = getattr(CS, 'navLinkClass', 0) if CS is not None else 0

    # 💡 크루즈 설정 속도 가져오기 및 속도 조건 계산
    current_cruise_speed = getattr(CS, 'vCruiseCluster', 0) if CS is not None else 0
    is_speed_condition_met = (current_cruise_speed - v_ego_kph) <= 30.0

    # IC(2) 또는 JC(3) 진입하는 엣지(Edge) 순간 포착
    if nav_link_class in [2, 3] and self.prev_nav_link_class not in [2, 3]:

      # 💡 [핵심1] 모델이 예측하는 전방 최대 거리의 곡률(반경) 계산
      is_straight = True
      if sm.alive['modelV2']:
        model_x = sm['modelV2'].position.x
        model_y = sm['modelV2'].position.y
        if len(model_x) > 0 and len(model_y) > 0:
          last_x = model_x[-1]        # 모델이 보는 가장 먼 거리 (보통 100m 부근)
          last_y = abs(model_y[-1])   # 해당 거리에서의 좌우 편차

          # 곡률 반경 계산 (R = X^2 / 2Y)
          radius = (last_x ** 2) / (2 * last_y) if last_y > 0.1 else float('inf')

          # 곡률 반경이 800m 미만이면 확실한 커브(램프 구간)로 인식
          if radius < 800.0:
            is_straight = False

      if is_speed_condition_met and not is_straight:
        self.ramp_decel_active = True
        self.ramp_start_time = current_time
        self.ramp_start_v_ego = v_ego
        self.ramp_start_cruise_speed = current_cruise_speed # 💡 취소 감지를 위해 진입 시점의 설정 속도 백업
      else:
        reason = "Straight" if is_straight else f"Diff: {current_cruise_speed - v_ego_kph:.0f}"
        self.debugText += f" RAMP Bypass({reason})"

    self.prev_nav_link_class = nav_link_class
    ramp_target_speed_kph = 255.0

    if getattr(self, 'ramp_decel_active', False):
      # 💡 [핵심2] 취소 조건: 가속 페달을 밟거나, 크루즈 설정 속도가 사용자에 의해 변경된 경우 즉시 해제
      if CS is not None and (CS.gasPressed or current_cruise_speed != getattr(self, 'ramp_start_cruise_speed', current_cruise_speed)):
        self.ramp_decel_active = False
        self.szPosRoadName = "RAMP 감속 취소됨"
        self.debugText += " RAMP Canceled"
      else:
        elapsed_time = current_time - self.ramp_start_time
        if elapsed_time <= 5.0:
          current_target_v = self.ramp_start_v_ego - (1.5 * elapsed_time)
          ramp_target_speed_kph = max(60.0, current_target_v * 3.6)
          self.szPosRoadName = f"RAMP 감속중 ({int(ramp_target_speed_kph)}km/h)"
        else:
          self.ramp_decel_active = False
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    # =========================================================
    # ▼▼▼ [추가] SideState 업데이트 (모델 데이터 기반 차선 폭/존재 지속 계산) ▼▼▼
    # =========================================================
    if sm.alive['modelV2']:
      md = sm['modelV2']
      if len(md.laneLines) == 4 and len(md.laneLineProbs) == 4 and len(md.roadEdges) >= 2:
        self.left_side.update_lane_geometry(
          md.laneLines[0], md.laneLineProbs[0],
          md.laneLines[1],
          md.roadEdges[0],
          md.laneLineProbs[1]
        )
        self.right_side.update_lane_geometry(
          md.laneLines[3], md.laneLineProbs[3],
          md.laneLines[2],
          md.roadEdges[1],
          md.laneLineProbs[2]
        )

    # =========================================================
    # ▼▼▼ [수정] 수동 턴(Turn) 감속 0.7m/s^2 로직 (차선 조건 제거, 시속 제한 없음) ▼▼▼
    # =========================================================
    blinker_lever = getattr(CS, 'blinkerLever', 0) if CS is not None else 0
    gas_pressed = getattr(CS, 'gasPressed', False) if CS is not None else False
    is_active = getattr(self, 'manual_turn_decel_active', False)

    # 💡 깜빡이를 끄거나 1단계로 내리면 '취소 기억' 초기화
    if blinker_lever != 2:
      self.manual_turn_canceled = False

    # 💡 [추가] 교차로 진입(도로 경계선이 멀어짐) 판단
    is_edge_far = False
    steering_angle = 0.0
    if CS is not None:
      steering_angle = getattr(CS, 'steeringAngleDeg', 0.0)
      if getattr(CS, 'leftBlinker', False):
        is_edge_far = getattr(self.left_side, 'edge_far', False)
      elif getattr(CS, 'rightBlinker', False):
        is_edge_far = getattr(self.right_side, 'edge_far', False)

    # 레버를 완전히 체결한 뒤 가속 페달을 끊김 없이 밟은 시간. 떼거나 레버를 풀면 다시 센다.
    if blinker_lever != 2 or not gas_pressed:
      self.manual_turn_gas_start = None
    elif self.manual_turn_gas_start is None:
      self.manual_turn_gas_start = current_time
    gas_held = (self.manual_turn_gas_start is not None
                and current_time - self.manual_turn_gas_start >= MANUAL_TURN_GAS_CANCEL_S - 1e-6)

    # 💡 엑셀을 1초 이상 밟거나, 스티어링 휠을 70도 이상 돌렸거나, '교차로 진입(edge_far)' 시 영구 취소
    if blinker_lever == 2 and (gas_held or abs(steering_angle) >= 70.0 or is_edge_far):
      self.manual_turn_canceled = True

    # 💡 속도 조건: 200km/h 이하일 때만 허용
    speed_cond_met = False
    if v_ego_kph <= 200.0:
      speed_cond_met = True

    # 조건: 2단 & 속도조건 충족 & 영구취소 안됨!
    turn_cond_met = (blinker_lever == 2) and \
                    speed_cond_met and \
                    (not getattr(self, 'manual_turn_canceled', False))

    # 취소되기 전에 페달을 떼면 그때 속도에서 감속을 다시 시작한다(밟는 동안 목표속도만 내려가 급감속하지 않게).
    if turn_cond_met and (not is_active or gas_pressed):
      self.manual_turn_decel_active = True
      self.manual_turn_start_time = current_time
      self.manual_turn_start_v_ego = max(0.0, v_ego - (5.0 / 3.6))

    elif not turn_cond_met:
      self.manual_turn_decel_active = False

    manual_turn_target_speed_kph = 255.0
    if getattr(self, 'manual_turn_decel_active', False):
      elapsed_time = current_time - self.manual_turn_start_time
      current_target_v = self.manual_turn_start_v_ego - (0.7 * elapsed_time)
      manual_turn_target_speed_kph = max(20.0, current_target_v * 3.6)
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    speed_n_sources = [
      (atc_desired, "atc"),
      (atc_desired_next, "atc2"),
      (
        sdi_speed,
        "HDA"
        if hda_active
        else "bump"
        if sdi_type == 22
        else "section"
        if sdi_type == 4
        else "police"
        if sdi_type == 100
        else "waze"
        if sdi_type == 101
        else "CAM",
      ),
      (vehicle_bump_speed, "bump"),
      (limit_speed, "road"),
      (ramp_target_speed_kph, "RAMP"),
      (manual_turn_target_speed_kph, "turn"),  # 💡 [추가] 턴 감속을 배열에 넣고 UI 텍스트 "turn" 지정
    ]

    if self.turnSpeedControlMode in [1,2]:
      speed_n_sources.append((max(abs(vturn_speed), self.autoCurveSpeedLowerLimit), "VTRUN"))

    route_speed = max(route_speed * self.mapTurnSpeedFactor, route_speed_floor(self.autoCurveSpeedLowerLimit))
    if self.turnSpeedControlMode == 2:
      if -500 < self.xDistToTurn < 500:
        speed_n_sources.append((route_speed, "route"))
    elif self.turnSpeedControlMode in [3, 4]:
      speed_n_sources.append((route_speed, "route"))
    # Stock-route curves (VehicleNaviRouteCurve 2 motorway/IC/JC, 3 all roads); never while another navigation
    # owns guidance, so CarrotNavi's own route speed above is not doubled.
    if self.vehicleNaviRouteCurve in (ROUTE_CURVE_HIGHWAY, ROUTE_CURVE_ALL) and self.vehicle_navi_curve is not None:
      speed_n_sources.append((self.vehicle_navi_curve.speed, "route"))

    # =========================================================
    # ▼ [수정된 모델 턴 감속] 오토모드(5번)와 일반 모드 분리
    # =========================================================
    if my_driving_mode == 5:
      # 오토모드: 모델 커브 속도에 여유를 주고, 내비게이션(vturn) 조건 삭제 + 최저 30 보장 💡
      model_turn_speed = max(30.0, max(sm['modelV2'].meta.modelTurnSpeed, self.autoCurveSpeedLowerLimit) * 1.25)
      if model_turn_speed < 200:
        speed_n_sources.append((model_turn_speed, "MODEL"))
    else:
      # 기존 모드: 오리지널 로직 유지 + 최저 30 보장 💡
      model_turn_speed = max(30.0, max(sm['modelV2'].meta.modelTurnSpeed, self.autoCurveSpeedLowerLimit) * 1.25)
      if model_turn_speed < 200 and abs(vturn_speed) < 0:
        speed_n_sources.append((model_turn_speed, "MODEL"))

    # Model longitudinal action is independent of turn-speed prediction and driving mode.
    model_decel_speed = self.model_decel.update(sm, current_time, self.model_decel_ratio) if CS is not None else None
    if model_decel_speed is not None:
      speed_n_sources.append((model_decel_speed, "MODEL"))

    desired_speed, source = min(speed_n_sources, key=lambda x: x[0])
    # =========================================================

    if CS is not None:
      if source != self.source_last:
        self.gas_override_speed = 0
        self.gas_pressed_state = CS.gasPressed
      if CS.vEgo < 0.1 or desired_speed > 150 or source in ["cam", "section", "police"] or CS.brakePressed or road_speed_limit_changed:
        self.gas_override_speed = 0
      elif CS.gasPressed and not self.gas_pressed_state:
        self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)
      else:
        self.gas_pressed_state = False
      self.source_last = source

      self.debugText += f"route={route_speed:.1f}"

    left_spd_sec = 100
    left_tbt_sec = 100
    if self.autoNaviCountDownMode > 0:
      if final_xSpdType == 22 and self.autoNaviCountDownMode == 1:
        pass
      else:
        if final_xSpdDist > 0:
          left_spd_sec = min(self.left_spd_sec, int(max(final_xSpdDist - v_ego, 1) / max(1, v_ego) + 0.5))

      if self.xDistToTurn > 0:
        left_tbt_sec = min(self.left_tbt_sec, int(max(self.xDistToTurn - v_ego, 1) / max(1, v_ego) + 0.5))

    self.left_spd_sec = left_spd_sec
    self.left_tbt_sec = left_tbt_sec

    left_sec = min(left_spd_sec, left_tbt_sec)

    if left_sec > 11:
      self.left_sec = 100
      self.max_left_sec = 100
    else:
      self.sdi_inform = True if source in ["cam", "hda"] else False
      self.max_left_sec = min(11, max(6, int(v_ego_kph/10) + 1))

    if left_sec != self.left_sec:
      if left_sec == self.max_left_sec and self.sdi_inform:
        self.carrot_left_sec = 11
      elif 1 <= left_sec < self.max_left_sec:
        self.carrot_left_sec = left_sec
      elif left_sec == 0 and self.left_sec == 1:
        self.carrot_left_sec = left_sec

      self.left_sec = left_sec

    self._update_cmd()
    msg = messaging.new_message('carrotMan')
    msg.valid = True
    msg.carrotMan.activeCarrot = self.active_carrot
    # ▼▼▼ [핵심 수정] 5번 오토모드에서는 크루즈 속도 변경 시점(current_limit)에만 화면 표지판(AUTO 문구 포함) 동기화! ▼▼▼
    display_limit = current_limit if my_driving_mode == 5 else raw_limit
    msg.carrotMan.nRoadLimitSpeed = int(display_limit)
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
    msg.carrotMan.remote = remote_ip
    # ▼▼▼ [핵심 4] 화면(UI) 변수에 중복 덮어쓰기가 제거되었습니다! ▼▼▼
    msg.carrotMan.xSpdType = int(final_xSpdType)
    msg.carrotMan.xSpdLimit = int(final_xSpdLimit)
    msg.carrotMan.xSpdDist = int(final_xSpdDist)
    msg.carrotMan.xSpdCountDown = int(left_spd_sec)
    msg.carrotMan.xTurnInfo = int(self.xTurnInfo)
    msg.carrotMan.xDistToTurn = int(self.xDistToTurn)
    # The HUD must use the real road-speed preparation window, not its AUTO speed-limit label.
    msg.carrotMan.atcGuideStartDistanceM = self.atc_guide_start_distance(self.nRoadLimitSpeed)
    msg.carrotMan.xTurnCountDown = int(left_tbt_sec)
    msg.carrotMan.atcType = self.atcType
    msg.carrotMan.vehicleNaviAtcActive = bool(self.vehicle_navi_tbt_active)
    msg.carrotMan.atcRoundaboutExit = self._roundabout_exit_signal(CS)
    # New ATC requests need a guidance distance that is counted on a known odometer (atc_guidance.py).
    distance_ok = self.atc_distance_verified and self.atc_distance_known
    msg.carrotMan.atcHoldReason = ATC_HOLD_NONE if distance_ok or self.xTurnInfo <= 0 else ATC_HOLD_DISTANCE_UNVERIFIED
    if getattr(self, 'preview_enabled', False) and CS is not None and sm.valid['carState']:
      preview = []
      if distance_ok and self.autoTurnControlEnabled and not self.atc_paused and atc_mode in (2, 3):
        if not atc_done_type and atc_desired < 250:
          preview.append(('atc', self.xDistToTurn - self.atcDist - self.vehicle_navi_atc_reserve_m, self.atcSpeed, 2.))
        if atc_desired_next < 250:
          preview.append(('atc2', self.xDistToTurnNext - next_offset, next_speed, 2.))
      curve = self.vehicle_navi_curve
      if curve is not None and not self.atc_paused and self.vehicleNaviRouteCurve in (ROUTE_CURVE_HIGHWAY, ROUTE_CURVE_ALL):
        preview.append(('adasis', curve.distance - curve.reserve, curve.target, self.vehicleNaviRouteCurveTime))
      if not self.atc_paused and (self.turnSpeedControlMode in (3, 4)
                                  or (self.turnSpeedControlMode == 2 and abs(self.xDistToTurn) < 500)):
        # A farther, faster point cannot constrain more than a closer, slower point.
        lowest = 200.
        for dist, speed in getattr(self, 'preview_route', ()):
          if dist > 0 and 0 < speed < lowest:
            preview.append(('route', dist, speed, 0.))
            lowest = speed
      targets = []
      for name, distance, speed, seconds in preview:
        if 0 < distance <= 1000 and 0 < speed < 200 and 0 <= seconds <= 60 and 0 < self.autoNaviSpeedDecelRate <= 10:
          targets.append(dict(source=name, distance=max(.01, float(distance - speed * seconds / 3.6)),
                              speedKph=float(speed), decel=float(self.autoNaviSpeedDecelRate)))
      msg.carrotMan.accelPreview = targets
    msg.carrotMan.vTurnSpeed = int(vturn_speed)
    msg.carrotMan.szPosRoadName = self.szPosRoadName + self.debugText
    msg.carrotMan.szTBTMainText = self.szTBTMainText
    msg.carrotMan.desiredSpeed = int(desired_speed)
    msg.carrotMan.desiredSource = source
    msg.carrotMan.carrotCmdIndex = int(self.carrotCmdIndex) & INT32_MAX  # app counter: only its changes matter
    msg.carrotMan.carrotCmd = self.carrotCmd
    msg.carrotMan.carrotArg = self.carrotArg
    msg.carrotMan.trafficState = self.traffic_state

    msg.carrotMan.xPosSpeed = float(v_ego_kph)
    msg.carrotMan.xPosAngle = float(self.bearing)
    msg.carrotMan.xPosLat = float(self.vpPosPointLat)
    msg.carrotMan.xPosLon = float(self.vpPosPointLon)
    # ms-xy1.0: position freshness for the navigation model (navigation/helpers.navigation_position, carrot-wip
    # 4a1195bf6): the last fix (comma, CarrotNavi or phone) and the dead-reckoned position time. positionSource
    # stays empty: ms-xy fuses the sources without labelling them.
    msg.carrotMan.positionFixMonoTime = max(0, int(self.last_calculate_gps_time * 1e9))
    msg.carrotMan.positionMonoTime = max(0, int(self.position_mono_time * 1e9))
    # ms-xy1.0: route owner flags for mapsd/navd (carrot-wip 59f608171). An external route is the phone app or
    # CarrotNavi (Waze supplies speed data only); the stock navigation is available once its turn receiver reports.
    msg.carrotMan.externalRouteActive = bool(self.carrot_navi_active or self.active_count > 0)
    try:
      vnavi_source = int(CS.vehicleNaviTurnSource) if CS is not None else 0
    except (AttributeError, TypeError, ValueError):
      vnavi_source = 0
    msg.carrotMan.vehicleNaviAvailable = vnavi_source != 0
    msg.carrotMan.vehicleNaviActive = bool(self.vehicle_navi_tbt_active)

    msg.carrotMan.nGoPosDist = self.nGoPosDist
    msg.carrotMan.nGoPosTime = self.nGoPosTime
    msg.carrotMan.szSdiDescr = self._get_sdi_descr(-1 if self.nSdiType == 0 and self.nSdiDist == 0 else self.nSdiType)

    coords_str = ";".join([f"{x:.2f},{y:.2f},{d:.2f}" for (x, y), d in zip(coords, distances, strict=False)])
    msg.carrotMan.naviPaths = coords_str

    msg.carrotMan.leftSec = int(self.carrot_left_sec)
    category, category_valid, category_time = self.signal_road_category
    msg.carrotMan.roadCategory = category
    msg.carrotMan.roadCategoryValid = category_valid and self.active_carrot > 1
    msg.carrotMan.roadCategoryMonoTimeNanos = category_time
    pm.send('carrotMan', msg)


    # ms-xy1.0: valid only while an instruction is present; the navigation model treats a valid message as guidance
    # (carrot-wip 59f608171).
    inst = messaging.new_message('navInstructionCarrot', valid=False)
    if self.active_carrot > 1 and self.active_kisa_count <= 0:
      inst.valid = True

      instruction = inst.navInstructionCarrot
      instruction.distanceRemaining = self.nGoPosDist
      instruction.timeRemaining = self.nGoPosTime
      # ▼▼▼ [핵심 3] 내비게이션 안내용 속도 표지판도 완벽 동기화 ▼▼▼
      instruction.speedLimit = display_limit / 3.6 if display_limit > 0 else 0
      # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
      instruction.maneuverDistance = float(self.nTBTDist)
      instruction.maneuverSecondaryText = self.szNearDirName
      if self.szFarDirName and len(self.szFarDirName):
        instruction.maneuverSecondaryText += "[{}]".format(self.szFarDirName)
      instruction.maneuverPrimaryText = self.szTBTMainText
      instruction.timeRemainingTypical = self.nGoPosTime

      navType, navModifier, xTurnInfo1 = "invalid", "", -1
      if self.nTBTTurnType in nav_type_mapping:
        navType, navModifier, xTurnInfo1 = nav_type_mapping[self.nTBTTurnType]
      navTypeNext, navModifierNext, xTurnInfoNext = "invalid", "", -1
      if self.nTBTTurnTypeNext in nav_type_mapping:
        navTypeNext, navModifierNext, xTurnInfoNext = nav_type_mapping[self.nTBTTurnTypeNext]

      instruction.maneuverType = navType
      instruction.maneuverModifier = navModifier

      maneuvers = []
      if self.nTBTTurnType >= 0:
        maneuver = {}
        maneuver['distance'] = float(self.xDistToTurn)
        maneuver['type'] = navType
        maneuver['modifier'] = navModifier
        maneuvers.append(maneuver)
        if self.nTBTDistNext >= self.nTBTDist:
          maneuver = {}
          maneuver['distance'] = float(self.nTBTDistNext)
          maneuver['type'] = navTypeNext
          maneuver['modifier'] = navModifierNext
          maneuvers.append(maneuver)

      instruction.allManeuvers = maneuvers
    elif self.vehicle_navi_tbt_active and self.xTurnInfo in VEHICLE_NAVI_NAV_MANEUVERS:
      # ms-xy1.0: the stock route's turn or exit/fork that ATC uses, for the navigation model (carrot-wip 59f608171).
      nav_type, modifier = VEHICLE_NAVI_NAV_MANEUVERS[self.xTurnInfo]
      distance = float(max(0.0, self.xDistToTurn))
      inst.valid = True
      instruction = inst.navInstructionCarrot
      instruction.speedLimit = display_limit / 3.6 if display_limit > 0 else 0
      instruction.maneuverDistance = distance
      instruction.maneuverType = nav_type
      instruction.maneuverModifier = modifier
      instruction.allManeuvers = [{'distance': distance, 'type': nav_type, 'modifier': modifier}]
    elif not (self.carrot_navi_active or self.active_count > 0) and sm.alive['navInstruction'] and sm.valid['navInstruction']:
      # ms-xy1.0: Mapbox (navd) guidance only without an external route, matching the route carrot_man publishes.
      inst.valid = True
      inst.navInstructionCarrot = sm['navInstruction']

    pm.send('navInstructionCarrot', inst)

  def _update_system_time(self, epoch_time_remote, timezone_remote):
    epoch_time = int(time.time())
    if epoch_time_remote > 0:
      epoch_time_offset = epoch_time_remote - epoch_time
      print(f"epoch_time_offset = {epoch_time_offset}")
      if abs(epoch_time_offset) > 60:
        os.system(f"sudo timedatectl set-timezone {timezone_remote}")
        formatted_time = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(epoch_time_remote))
        print(f"Setting system time to: {formatted_time}")
        os.system(f'sudo date -s "{formatted_time}"')

  def set_time(self, epoch_time, timezone):
    # ms-xy1.0: carrot-wip 96988e938/bf5b339c5. The zone goes through apply_timezone, which keeps
    # /data/etc/localtime a regular file (a symlink there fails AGNOS 20.8 boot.service).
    import datetime
    new_time = datetime.datetime.utcfromtimestamp(epoch_time)
    diff = datetime.datetime.utcnow() - new_time
    close = abs(diff) < datetime.timedelta(seconds=10)
    if close and not LOCALTIME_PATH.is_symlink() and LOCALTIME_PATH.is_file() and LOCALTIME_PATH.stat().st_size:
      return

    if not apply_timezone(timezone, "app", self.params):
      return
    if close:
      return

    try:
      subprocess.run(f"TZ=UTC date -s '{new_time}'", shell=True, check=True)
    except subprocess.CalledProcessError:
      print("timed.failed_setting_time")

  def update(self, json):
    if json is None:
      return
    if "carrotIndex" in json:
      self.carrotIndex = int(json.get("carrotIndex"))

    #print(json)
    if self.carrotIndex % 60 == 0 and "epochTime" in json:
      # op는 ntp를 사용하기때문에... 필요없는 루틴으로 보임.
      timezone_remote = json.get("timezone", "Asia/Seoul")

      if not PC:
        try:
          self.set_time(int(json.get("epochTime")), timezone_remote)
        except Exception as e:  # a bad clock value must not drop the guidance of this frame
          print(f"set_time error: {e}")

      #self._update_system_time(int(json.get("epochTime")), timezone_remote)

    if "carrotCmd" in json:
      #print(json.get("carrotCmd"), json.get("carrotArg"))
      self.carrotCmdIndex = self.carrotIndex
      self.carrotCmd = navi_text(json.get("carrotCmd"))
      self.carrotArg = navi_text(json.get("carrotArg"))
      print(f"carrotCmd = {self.carrotCmd}, {self.carrotArg}")

    if not self.carrot_navi_active:
      self.active_count = 80
    now = time.monotonic()

    if not self.carrot_navi_active and "goalPosX" in json:
      self.goalPosX = float(json.get("goalPosX", self.goalPosX))
      self.goalPosY = float(json.get("goalPosY", self.goalPosY))
      self.szGoalName = navi_text(json.get("szGoalName", self.szGoalName))

    if not self.carrot_navi_active and "nRoadLimitSpeed" in json:
      from openpilot.selfdrive.carrot.signal_road_policy import road_category_observation
      self.signal_road_category = road_category_observation(json, time.monotonic_ns())
      #print(json)
      self.active_sdi_count = self.active_sdi_count_max
      ### roadLimitSpeed
      nRoadLimitSpeed = navi_int(json.get("nRoadLimitSpeed", 20))
      if nRoadLimitSpeed > 0:
        if nRoadLimitSpeed > 200:
          nRoadLimitSpeed = (nRoadLimitSpeed - 20) / 10
        elif nRoadLimitSpeed == 120:
          nRoadLimitSpeed = 115 # 120 -> 115 fix bug
      else:
        nRoadLimitSpeed = 30
      #self.nRoadLimitSpeed = nRoadLimitSpeed
      if self.nRoadLimitSpeed != nRoadLimitSpeed:
        self.nRoadLimitSpeed_counter += 1
        if self.nRoadLimitSpeed_counter > 5:
          self.nRoadLimitSpeed = nRoadLimitSpeed
      else:
        self.nRoadLimitSpeed_counter = 0

      check_navi_numbers(json, LEGACY_NAVI_INT_FIELDS, LEGACY_NAVI_FLOAT_FIELDS)
      ### SDI
      self.nSdiType = int(json.get("nSdiType", -1))
      self.nSdiSpeedLimit = int(json.get("nSdiSpeedLimit", 0))
      self.nSdiSection = int(json.get("nSdiSection", -1))
      self.nSdiDist = int(json.get("nSdiDist", -1))
      self.nSdiBlockType = int(json.get("nSdiBlockType", -1))
      self.nSdiBlockSpeed = int(json.get("nSdiBlockSpeed", 0))
      self.nSdiBlockDist = int(json.get("nSdiBlockDist", 0))

      self.nSdiPlusType = int(json.get("nSdiPlusType", -1))
      self.nSdiPlusSpeedLimit = int(json.get("nSdiPlusSpeedLimit", 0))
      self.nSdiPlusDist = int(json.get("nSdiPlusDist", 0))
      self.nSdiPlusBlockType = int(json.get("nSdiPlusBlockType", -1))
      self.nSdiPlusBlockSpeed = int(json.get("nSdiPlusBlockSpeed", 0))
      self.nSdiPlusBlockDist = int(json.get("nSdiPlusBlockDist", 0))
      self.roadcate = int(json.get("roadcate", 0))

      ## GuidePoint
      self.nTBTDist = int(json.get("nTBTDist", 0))
      self.nTBTTurnType = int(json.get("nTBTTurnType", -1))
      self.szTBTMainText = navi_text(json.get("szTBTMainText", ""))
      self.szNearDirName = navi_text(json.get("szNearDirName", ""))
      self.szFarDirName = navi_text(json.get("szFarDirName", ""))

      self.nTBTNextRoadWidth = int(json.get("nTBTNextRoadWidth", 0))
      self.nTBTDistNext = int(json.get("nTBTDistNext", 0))
      self.nTBTTurnTypeNext = int(json.get("nTBTTurnTypeNext", -1))
      self.szTBTMainTextNext = self.szTBTMainText

      self.nGoPosDist = int(json.get("nGoPosDist", 0))
      self.nGoPosTime = int(json.get("nGoPosTime", 0))
      self.szPosRoadName = navi_text(json.get("szPosRoadName", ""))
      if self.szPosRoadName == "null":
        self.szPosRoadName = ""

      self.vpPosPointLatNavi = float(json.get("vpPosPointLat", 0.0))
      self.vpPosPointLonNavi = float(json.get("vpPosPointLon", 0.0))
      if self.vpPosPointLatNavi != 0.0:
        self.last_update_gps_time_navi = self.last_calculate_gps_time = now
        self.nPosAngle = navi_float(json.get("nPosAngle", self.nPosAngle))

      self.nPosSpeed = float(json.get("nPosSpeed", self.nPosSpeed))
      self._update_tbt()
      self._update_sdi()
      print(
        f"sdi = {self.nSdiType}, {self.nSdiSpeedLimit}, {self.nSdiPlusType}, " +
        f"tbt = {self.nTBTTurnType}, {self.nTBTDist}, " +
        f"next = {self.nTBTTurnTypeNext}, {self.nTBTDistNext}"
      )
      #print(json)
    else:
      #print(json)
      pass

    # 3초간 navi 데이터가 없으면, phone gps로 업데이트
    if "latitude" in json:
      check_navi_numbers(json, float_fields=LEGACY_PHONE_GPS_FIELDS)
      self.nPosAnglePhone = float(json.get("heading", self.nPosAngle))
      self.phone_latitude = float(json.get("latitude", self.vpPosPointLatNavi))
      self.phone_longitude = float(json.get("longitude", self.vpPosPointLonNavi))
      self.phone_gps_accuracy = float(json.get("accuracy", 0))
      if self.phone_gps_accuracy < 15.0:
        self.phone_gps_frame += 1
      if (now - self.last_update_gps_time_navi) > 3.0:
        self.vpPosPointLatNavi = self.phone_latitude
        self.vpPosPointLonNavi = self.phone_longitude

        self.nPosAngle = self.nPosAnglePhone
        # self.nPosSpeed = self.ve # TODO speed from v_ego
        self.last_update_gps_time_phone = self.last_calculate_gps_time = now
        self.nPosSpeed = navi_float(json.get("gps_speed", 0) or 0)
        print(f"phone gps: {self.vpPosPointLatNavi}, {self.vpPosPointLonNavi}, {self.phone_gps_accuracy}, {self.nPosSpeed}")


import traceback

def main():
  print("CarrotManager Started")
  #print("Carrot GitBranch = {}, {}".format(Params().get("GitBranch"), Params().get("GitCommitDate")))
  # 延迟导入，避免与 carrot_man 中导入 CarrotServ 的循环依赖
  from openpilot.selfdrive.carrot.carrot_man import CarrotMan
  carrot_man = CarrotMan()

  print(f"CarrotMan {carrot_man}")
  threading.Thread(target=carrot_man.kisa_app_thread).start()
  while True:
    try:
      carrot_man.carrot_man_thread()
    except Exception as e:
      print(f"carrot_man error...: {e}")
      traceback.print_exc()
      time.sleep(10)


if __name__ == "__main__":
  main()
