from collections import deque
import copy
import math
import numpy as np
import ast

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs, DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.navi_traffic import NaviTraffic
from opendbc.car.hyundai.navi_turn import SEGMENT, NaviTurn, accepted_navigation_batch
from opendbc.car.hyundai.speed_limit_display import SpeedLimitDisplay
from opendbc.car.hyundai.vehicle_gps import VehicleGPS, register_vehicle_gps
from opendbc.car.hyundai.blindspot import CornerBsdSupplement
from opendbc.car.hyundai.blindspot_inputs import (
  CORNER_MESSAGES, MAX_SAMPLE_AGE_NS, STOCK_BSD_MESSAGE, BlindspotInputState, corner_radar_blocked, read_corner_samples,
  read_stock_blindspots, read_stock_bsd_sound, register_seen_messages,
)
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams, CAMERA_SCC_CAR, HyundaiExtFlags
from opendbc.car.interfaces import CarStateBase

from openpilot.common.params import Params

from datetime import datetime
from zoneinfo import ZoneInfo


ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125 * CV.KPH_TO_MS
CANFD_AVH_RELEASE_GRACE_FRAMES = round(0.5 / DT_CTRL)
CANFD_AVH_LAMP_ACTIVE = 2
CAMERA_SCC_STEERING_START_MAX_AGE_NS = 100_000_000
# Two periods of the EV6's 50 Hz 0x1CF source, for camera forwarding only.
EV6_CAMERA_CRUISE_BUTTONS_MAX_AGE_NS = 40_000_000
LANE_LINE_INFO_MESSAGES = ("CAM_0x2a4", "CAM_0x362")
# Same staleness bound as the BSD inputs (blindspot_inputs.MAX_SAMPLE_AGE_NS).
LANE_LINE_INFO_MAX_AGE_NS = MAX_SAMPLE_AGE_NS

# ▼▼▼ [추가] 방지턱 전용 상수 ▼▼▼
VEHICLE_NAVI_MAX_EVENT_DISTANCE = 2500.0
VEHICLE_NAVI_PASSED_EVENT_DISTANCE = 30.0
VEHICLE_NAVI_MAX_EVENTS = 32
VEHICLE_NAVI_POSITION_TIMEOUT_NS = 1_000_000_000
PROLONG = 0x4BE  # NEW_MSG_4BE, ADASIS PROFILE LONG
# EV6 legacy 8-byte navi frames (HDA info, ADASIS POSITION, SEGMENT, PROFILE SHORT, STUB). CAM_0x2a3 (32 B)
# is never read as turn-by-turn, and other messages keep their parsing.
VEHICLE_NAVI_SIZE_CHECKED_MESSAGES = ("HDA_INFO_4A3", "NEW_MSG_4B4", "NEW_MSG_4B9", "NEW_MSG_4BA", "NEW_MSG_4BF")
# ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel, Buttons.LFA_BUTTON: ButtonType.lfaButton}

GearShifter = structs.CarState.GearShifter
READY_COUNT_OK = 200


NUMERIC_TO_TZ = {
    840: "America/New_York",   # 미국 (US) → 동부 시간대
    124: "America/Toronto",    # 캐나다 (CA) → 동부 시간대
    250: "Europe/Paris",       # 프랑스 (FR)
    276: "Europe/Berlin",      # 독일 (DE)
    826: "Europe/London",      # 영국 (GB)
    392: "Asia/Tokyo",         # 일본 (JP)
    156: "Asia/Shanghai",      # 중국 (CN)
    410: "Asia/Seoul",         # 한국 (KR)
     36: "Australia/Sydney",   # 호주 (AU)
    356: "Asia/Kolkata",       # 인도 (IN)
}


def is_canfd_avh_active(avh_state: int) -> bool:
  return avh_state in (1, 2)


def is_canfd_parking_brake_active(parking_brake_state: int) -> bool:
  return parking_brake_state == 1


def update_canfd_auto_hold_interlock_state(avh_state: int, avh_lamp: int, oem_hold_latched: bool,
                                           release_grace_frames: int) -> tuple[bool, int]:
  """Track an OEM AutoHold without confusing SCC-induced hydraulic holds.

  AVH_Sta reports the hydraulic service-brake state and is also asserted by
  openpilot longitudinal control. AVH_LAMP identifies the OEM AutoHold state:
  2 is actively holding and 3 is ready/releasing. Start the interlock only from
  the active lamp state, then retain it through AVH release and short dropouts.
  """
  if avh_lamp == CANFD_AVH_LAMP_ACTIVE:
    oem_hold_latched = True
    release_grace_frames = CANFD_AVH_RELEASE_GRACE_FRAMES
  elif oem_hold_latched and avh_state == 2:
    release_grace_frames = CANFD_AVH_RELEASE_GRACE_FRAMES
  elif oem_hold_latched:
    release_grace_frames = max(0, release_grace_frames - 1)
    if release_grace_frames == 0:
      oem_hold_latched = False
  else:
    release_grace_frames = 0

  return oem_hold_latched, release_grace_frames

class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)

    self.gear_msg_canfd = "GEAR" if CP.extFlags & HyundaiExtFlags.CANFD_GEARS_69 else \
                          "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"

    self.use_accelerator = self.gear_msg_canfd == "ACCELERATOR"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0

    # for generic CAN parsing
    self.fca11 = None
    self.scc11 = None
    self.scc12 = None
    self.scc13 = None
    self.scc14 = None
    self.lkas11 = None
    self.clu11 = None

    # for CANFD parsing
    self.scc_control = None
    self.lfa = None
    self.lfa_alt = None
    self.lfahda_cluster = None
    self.adrv_0x161 = None
    self.adrv_0x200 = None
    self.adrv_0x1ea = None
    self.adrv_0x160 = None
    self.ccnc_0x162 = None
    self.hda_info_4a3 = None

    # ▼▼▼ [추가] 순정 내비 방지턱 트래킹 초기화 ▼▼▼
    self.navi_segment_4b9 = None
    self.navi_turn = NaviTurn()
    self.navi_traffic = NaviTraffic()
    self.vehicle_gps = VehicleGPS()
    self.navi_profile_4be = None
    self.vehicleNaviEvents = []
    self.vehicleNaviSegmentTimestamp = 0
    self.vehicleNaviProfileTimestamp = 0
    self.vehicleNaviRouteResetTimestamp = 0
    self.speed_limit_display = SpeedLimitDisplay()
    self.frame_for_params = 0
    self.vehicleNaviCanControl = False
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    self.tcs = None
    self.mdps = None
    self.camera_scc_steering_ready = False
    self.steer_touch_2af = None
    self.cruise_buttons_msg = None
    self.cam_0x362 = None
    self.cam_0x2a4 = None
    self.manual_speed_limit_assist = None
    self.accelerator = None
    self.blinkers = None
    self.blinkers_alt = None  # 추가
    self.blinker_stalks = None  # 추가
    self.left_stalk_prev = self.right_stalk_prev = False  # 추가
    self.left_blinker_stalk_count = self.right_blinker_stalk_count = 0  # 추가
    self.doors_seatbelts = None
    self.cruise_buttons_alt2 = None

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)

    self.main_enabled = True if Params().get_int("AutoEngage") == 2 else False
    self.gear_shifter = GearShifter.drive # Gear_init for Nexo ?? unknown 21.02.23.LSW

    self.totalDistance = 0.0
    self.speedLimitDistance = 0
    self.pcmCruiseGap = 0

    self.cruise_buttons_alt =  True if self.CP.carFingerprint in (CAR.HYUNDAI_CASPER, CAR.HYUNDAI_CASPER_EV) else False
    self.MainMode_ACC = False
    self.ACCMode = 0
    self.LFA_ICON = 0
    self.paddle_button_prev = 0
    # CAN-FD AutoHold interlock (openpilot longitudinal): the OEM hold latch and the SCC-induced hydraulic hold.
    self.canfdSccHoldActive = False
    self.canfdOemBrakeHoldLatched = False
    self.canfdAvhReleaseGraceFrames = 0

    self.lf_distance = 0
    self.rf_distance = 0
    self.lr_distance = 0
    self.rr_distance = 0
    #self.lf_lateral = 0
    #self.rf_lateral = 0

    fingerprints_str = Params().get("FingerPrints")
    fingerprints = ast.literal_eval(fingerprints_str)
    #print("fingerprints =", fingerprints)
    ecu_disabled = False
    if self.CP.openpilotLongitudinalControl and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
      ecu_disabled = True


    self.HAS_LFA_BUTTON = True if 913 in fingerprints[0] else False
    self.CRUISE_BUTTON_ALT = True if 1007 in fingerprints[0] else False

    cam_bus = CanBus(CP).CAM
    pt_bus = CanBus(CP).ECAN
    alt_bus = CanBus(CP).ACAN
    self.GEAR = True if 69 in fingerprints[pt_bus] else False
    self.GEAR_ALT = True if 64 in fingerprints[pt_bus] else False
    self.TPMS = True if 0x3a0 in fingerprints[pt_bus] else False
    self.LOCAL_TIME = True if 1264 in fingerprints[pt_bus] else False

    self.cp_bsm = None
    self.corner_bsd = CornerBsdSupplement()
    self.stock_bsd = (False, False)
    self.stock_bsd_sound = (False, False)
    self.bsd_inputs = BlindspotInputState()
    self.bsd_reference_ns = 0
    self.bsd_data_monitor_available = CP.carFingerprint == CAR.KIA_EV6 and bool(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    self.time_zone = "UTC"

    self.cp = None
    self.cp_cam = None
    self.cp_alt = None
    self.controls_ready_count = 0

  def camera_cruise_buttons(self, now_nanos: int) -> dict[str, float] | None:
    buttons = self.cruise_buttons_msg
    if buttons is None or self.CP.carFingerprint != CAR.KIA_EV6 or self.cruise_btns_msg_canfd != "CRUISE_BUTTONS":
      return buttons

    # The parser cache retains the last good frame even when the sender goes
    # silent. Compare it with control time as well as the newest CAN batch so
    # an empty batch cannot keep the old counter alive.
    if self.cp is None:
      return None
    received = self.cp.ts_nanos["CRUISE_BUTTONS"]["COUNTER"]
    now = max(now_nanos, self.cp._last_update_nanos)
    return buttons if received > 0 and 0 <= now - received <= EV6_CAMERA_CRUISE_BUTTONS_MAX_AGE_NS else None

  def monitor_fingerprint(self, can_parsers, canfd):
    if self.controls_ready_count <= READY_COUNT_OK:
      if Params().get_bool("ControlsReady"):
        self.controls_ready_count += 1
      self.cp = can_parsers[Bus.pt]
      self.cp_cam = can_parsers[Bus.cam]
      self.cp_alt = can_parsers[Bus.alt] if Bus.alt in can_parsers else None

      def add_if_seen(parser, name, ignore_counter = False):
        msg = parser.dbc.name_to_msg.get(name)
        if not msg:
          print(f"{name} not in DBC")
          return
        if msg.address not in parser.seen_addresses:
          return
        if msg.address in parser.addresses:
          return
        parser._add_message(name, ignore_counter = ignore_counter)   # ← 이름으로 등록

      def add_and_cache(parser, name: str, attr: str, ignore_counter: bool = False):
        add_if_seen(parser, name, ignore_counter)
        if name in parser.vl:   # 등록 성공했을 때만
          setattr(self, attr, parser.vl[name])
          return True
        return False

      # ▼▼▼ [핵심 업스트림 기능] 실시간 코너 레이더 동적 감지 로직 추가 ▼▼▼
      def _discover_canfd_camera_tx_messages(parser, attr_mapping):
        for msg_name, attr in attr_mapping:
          add_and_cache(parser, msg_name, attr)
      # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

      if self.controls_ready_count == 50:
        self.cp.controls_ready = self.cp_cam.controls_ready = True
        if self.cp_alt is not None:
          self.cp_alt.controls_ready = True
      elif self.controls_ready_count == 100:
        self.cp.enable_capture = self.cp_cam.enable_capture = False
        if self.cp_alt is not None:
          self.cp_alt.enable_capture = False
      elif self.controls_ready_count == 101:
        print("cp_cam.seen_addresses =", self.cp_cam.seen_addresses)
      elif self.controls_ready_count == 102:
        print("cp.seen_addresses =", self.cp.seen_addresses)
      elif self.controls_ready_count == 103:
        if self.cp_alt is not None:
          print("cp_alt.seen_addresses =", self.cp_alt.seen_addresses)
        else:
          print("cp_alt.seen_addresses = None")

      if not canfd:
        if self.controls_ready_count == 104:
          if not add_and_cache(self.cp_cam, "FCA11", "fca11"):
            add_and_cache(self.cp, "FCA11", "fca11")
          add_and_cache(self.cp_cam, "LKAS11", "lkas11")
          add_and_cache(self.cp, "CLU11", "clu11")
        elif self.controls_ready_count == 105:
          cp_cruise = self.cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else self.cp
          add_and_cache(cp_cruise, "SCC11", "scc11")
          add_and_cache(cp_cruise, "SCC12", "scc12")
          add_and_cache(cp_cruise, "SCC13", "scc13")
          add_and_cache(cp_cruise, "SCC14", "scc14")
      else: # canfd
        # ▼▼▼ 매 루프마다 코너 레이더 메시지를 동적으로 탐색합니다 ▼▼▼
        CANFD_CAMERA_TX_MESSAGES = (
          ("LFA", "lfa"), ("LFA_ALT", "lfa_alt"),
          ("LFAHDA_CLUSTER", "lfahda_cluster"),
          ("ADRV_0x161", "adrv_0x161"), ("ADRV_0x200", "adrv_0x200"),
          ("ADRV_0x1ea", "adrv_0x1ea"), ("ADRV_0x160", "adrv_0x160"),
          ("CCNC_0x162", "ccnc_0x162"),
        )
        _discover_canfd_camera_tx_messages(self.cp_cam, CANFD_CAMERA_TX_MESSAGES)
        # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

        if self.controls_ready_count == 120:
          cp_cruise = self.cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else self.cp
          add_and_cache(cp_cruise, "SCC_CONTROL", "scc_control")
        elif self.controls_ready_count == 121:
          add_and_cache(self.cp, "TCS", "tcs")
          add_and_cache(self.cp, "MDPS", "mdps")
        elif self.controls_ready_count == 123:
          add_and_cache(self.cp, "HDA_INFO_4A3", "hda_info_4a3")
          add_and_cache(self.cp, "NEW_MSG_4B9", "navi_segment_4b9")
          add_and_cache(self.cp, "NEW_MSG_4BE", "navi_profile_4be")
          add_and_cache(self.cp, "STEER_TOUCH_2AF", "steer_touch_2af")
        elif self.controls_ready_count == 124:
          add_and_cache(self.cp, self.cruise_btns_msg_canfd, "cruise_buttons_msg")
          if not add_and_cache(self.cp_cam, "CAM_0x362", "cam_0x362") and self.cp_alt is not None:
            add_and_cache(self.cp_alt, "CAM_0x362", "cam_0x362")
          if not add_and_cache(self.cp_alt, "CAM_0x2a4", "cam_0x2a4") and self.cp_cam is not None:
            add_and_cache(self.cp_cam, "CAM_0x2a4", "cam_0x2a4")
        elif self.controls_ready_count == 125:
          add_and_cache(self.cp, "MANUAL_SPEED_LIMIT_ASSIST", "manual_speed_limit_assist", ignore_counter = True)
          if self.gear_msg_canfd == "ACCELERATOR":
            add_and_cache(self.cp, "ACCELERATOR", "accelerator", ignore_counter = True)
          add_and_cache(self.cp, "BLINKERS", "blinkers")
          add_and_cache(self.cp, "BLINKERS_ALT", "blinkers_alt")
          add_and_cache(self.cp, "BLINKER_STALKS", "blinker_stalks", ignore_counter=True)
          add_and_cache(self.cp, "DOORS_SEATBELTS", "doors_seatbelts")
        elif self.controls_ready_count == 126:
          add_and_cache(self.cp, "CRUISE_BUTTONS_ALT2", "cruise_buttons_alt2", ignore_counter = True)


  def _update_camera_scc_steering(self, cp, cp_cam):
    if not self.CP.flags & HyundaiFlags.CAMERA_SCC:
      return

    # MDPS is already parsed for steering feedback, but the old startup
    # sequence did not bind its forwarding cache until ready-count 121.
    # Bind it alongside the camera commands, including late arrivals after
    # fingerprint discovery ends. Keep the existing parser checks intact.
    for parser, name, attr in ((cp, "MDPS", "mdps"), (cp_cam, "LFA", "lfa"),
                               (cp_cam, "LFA_ALT", "lfa_alt")):
      message = parser.dbc.name_to_msg.get(name)
      if message is not None and message.address in parser.seen_addresses and message.address not in parser.addresses:
        parser._add_message(name)
      timestamp = self._vehicle_navi_message_timestamp(parser, name)
      setattr(self, attr, parser.vl[name] if timestamp > 0 else None)

    if self.camera_scc_steering_ready:
      # Admission is startup-only. A transient gap after takeover must not
      # silently release the Panda override back to stock steering.
      return

    command = "LFA_ALT" if self.CP.flags & HyundaiFlags.ANGLE_CONTROL else "LFA"
    now = max(cp._last_update_nanos, cp_cam._last_update_nanos)
    timestamps = (self._vehicle_navi_message_timestamp(cp, "MDPS"),
                  self._vehicle_navi_message_timestamp(cp_cam, command))
    self.camera_scc_steering_ready = all(
      timestamp > 0 and 0 <= now - timestamp <= CAMERA_SCC_STEERING_START_MAX_AGE_NS
      for timestamp in timestamps
    )

  def update(self, can_parsers) -> structs.CarState:
    self.monitor_fingerprint(can_parsers, self.CP.flags & HyundaiFlags.CANFD)
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_alt = can_parsers[Bus.alt] if Bus.alt in can_parsers else None

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])
    ret.doorOpenAny = ret.doorOpen  # Display-only mirror for non-CAN-FD Hyundai cars.

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    ret.wheelSpeeds = self.get_wheel_speeds(
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.vEgoRaw = (ret.wheelSpeeds.fl + ret.wheelSpeeds.fr + ret.wheelSpeeds.rl + ret.wheelSpeeds.rr) / 4.
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.wheelSpeeds.fl <= STANDSTILL_THRESHOLD and ret.wheelSpeeds.rr <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    #ret.vEgoCluster = self.cluster_speed * speed_conv

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.yawRate = cp.vl["ESP12"]["YAW_RATE"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = self.main_enabled and self.controls_ready_count >= READY_COUNT_OK #cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    elif not self.CP.flags & HyundaiFlags.CC_ONLY_CAR:
      self.main_enabled = ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

      ret.pcmCruiseGap = cp_cruise.vl["SCC11"]["TauGapSet"]

    # TODO: Find brake pressure
    ret.brake = 0
    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR:
      ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
      ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
      ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
      ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
      ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
      ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED
      ret.brakeLights = bool(cp.vl["TCS13"]["BrakeLight"] or ret.brakePressed)

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gas = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] / 254.
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gas = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] / 254.
      else:
        ret.gas = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] / 254.
      ret.gasPressed = ret.gas > 0
    else:
      ret.gas = cp.vl["EMS12"]["PV_AV_CAN"] / 100.
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
      ret.gearStep = cp.vl["ELECT_GEAR"]["Elect_Gear_Step"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]
      ret.gearStep = cp.vl["LVR11"]["CF_Lvr_GearInf"]

    if not self.CP.carFingerprint in (CAR.HYUNDAI_NEXO):
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))
    else:
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
      gear_disp = cp.vl["ELECT_GEAR"]

      gear_shifter = GearShifter.unknown

      if gear == 1546:  # Thank you for Neokii  # fix PolorBear 22.06.05
        gear_shifter = GearShifter.drive
      elif gear == 2314:
        gear_shifter = GearShifter.neutral
      elif gear == 2569:
        gear_shifter = GearShifter.park
      elif gear == 2566:
        gear_shifter = GearShifter.reverse

      if gear_shifter != GearShifter.unknown and self.gear_shifter != gear_shifter:
        self.gear_shifter = gear_shifter

      ret.gearShifter = self.gear_shifter

    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR and (not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC):
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.enableBsm:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    #self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    #carrot {{
    #if self.CRUISE_BUTTON_ALT and cp.vl["CRUISE_BUTTON_ALT"]["SET_ME_1"] == 1:
    #  self.cruise_buttons_alt = True

    cruise_button = [Buttons.NONE]
    if self.cruise_buttons_alt:
      lfa_button = cp.vl["CRUISE_BUTTON_LFA"]["CruiseSwLfa"]
      cruise_button = [Buttons.LFA_BUTTON] if lfa_button > 0 else [cp.vl["CRUISE_BUTTON_ALT"]["CruiseSwState"]]
    elif self.HAS_LFA_BUTTON and cp.vl["BCM_PO_11"]["LFA_Pressed"] == 1:  # for K5
      cruise_button = [Buttons.LFA_BUTTON]
    else:
      cruise_button = cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"]
    self.cruise_buttons.extend(cruise_button)
    # }} carrot
    prev_main_buttons = self.main_buttons[-1]
    #self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    if self.cruise_buttons_alt:
      self.main_buttons.extend(cp.vl_all["CRUISE_BUTTON_ALT"]["CruiseSwMain"])
    else:
      self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    self.mdps12 = copy.copy(cp.vl["MDPS12"])

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise})]


    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR:
      tpms_unit = cp.vl["TPMS11"]["UNIT"] * 0.725 if int(cp.vl["TPMS11"]["UNIT"]) > 0 else 1.
      ret.tpms.fl = tpms_unit * cp.vl["TPMS11"]["PRESSURE_FL"]
      ret.tpms.fr = tpms_unit * cp.vl["TPMS11"]["PRESSURE_FR"]
      ret.tpms.rl = tpms_unit * cp.vl["TPMS11"]["PRESSURE_RL"]
      ret.tpms.rr = tpms_unit * cp.vl["TPMS11"]["PRESSURE_RR"]

    cluSpeed = cp.vl["CLU11"]["CF_Clu_Vanz"]
    decimal = cp.vl["CLU11"]["CF_Clu_VanzDecimal"]
    if 0. < decimal < 0.5:
      cluSpeed += decimal

    ret.vEgoCluster = cluSpeed * speed_conv
    vEgoClu, aEgoClu = self.update_clu_speed_kf(ret.vEgoCluster)
    ret.vCluRatio = (ret.vEgo / vEgoClu) if (vEgoClu > 3. and ret.vEgo > 3.) else 1.0

    if self.CP.extFlags & HyundaiExtFlags.NAVI_CLUSTER.value:
      speedLimit = cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"]
      speedLimitCam = cp.vl["Navi_HU"]["SpeedLim_Nav_Cam"]
      ret.speedLimit = speedLimit if speedLimit < 255 and speedLimitCam == 1 else 0
      speed_limit_cam = speedLimitCam == 1
    else:
      ret.speedLimit = 0
      ret.speedLimitDistance = 0
      speed_limit_cam = False

    self.update_speed_limit(ret, speed_limit_cam)
    ret.speedLimitDisplay = ret.speedLimit
    ret.speedLimitDisplayCamera = ret.speedLimit > 0 and ret.speedLimitDistance > 0

    if prev_main_buttons == 0 and self.main_buttons[-1] != 0:
      self.main_enabled = not self.main_enabled

    return ret

  # ▼▼▼ [추가] 순정 내비 방지턱 데이터 파싱 및 RAM 디스크 저장 (카메라 무시) ▼▼▼
  def _clear_vehicle_navi_events(self):
    self.vehicleNaviEvents = []

  @staticmethod
  def _vehicle_navi_message_timestamp(cp, name):
    return max(cp.ts_nanos.get(name, {}).values(), default=0)

  @staticmethod
  def _vehicle_navi_message_recent(cp, name):
    timestamp = CarState._vehicle_navi_message_timestamp(cp, name)
    return timestamp > 0 and 0 <= cp._last_update_nanos - timestamp <= VEHICLE_NAVI_POSITION_TIMEOUT_NS

  def _update_vehicle_navi_freshness(self, cp, ret, *, mixed_source=False):
    # Navigation messages are optional, so canValid alone does not establish
    # that cached road metadata or a cached camera/profile limit is current.
    ret.navDataValid = self.hda_info_4a3 is not None and self._vehicle_navi_message_recent(cp, "HDA_INFO_4A3")
    ret.speedLimitDataValid = (self._vehicle_navi_message_recent(cp, "NEW_MSG_4BE")
                               if mixed_source else ret.navDataValid)

  @staticmethod
  def _decode_vehicle_navi_segment(values):
    raw = sum(int(values.get(f"BYTE_{i + 1}", 0)) << (i * 8) for i in range(8))
    return {"offset": raw & 0x1fff, "calculated_route": (raw >> 22) & 0x3}

  @staticmethod
  def _decode_vehicle_navi_profile(values):
    return {
      "value": int(values.get("PROLONG_VALUE", 0xffffffff)),
      "offset": int(values.get("PROLONG_OFFSET", 8191)),
      "profile_type": int(values.get("PROLONG_PROFILE_TYPE", 31)),
    }

  @staticmethod
  def _classify_vehicle_navi_profile(profile):
    if profile["profile_type"] != 16:
      return None

    val = profile["value"]
    offset = profile.get("offset", 0)

    if val == 6 and 0 < offset <= VEHICLE_NAVI_MAX_EVENT_DISTANCE:
      return "bump", 0, 6

    # ▼▼▼ 카메라 및 국도 제한속도 구역 디코딩 복구 ▼▼▼
    kind = val & 0xF
    speed_code = val >> 4
    if speed_code > 0:
      speed_limit = (speed_code - 1) * 5
      if speed_limit > 0:
        if kind in (0, 1, 2) and 0 < offset <= VEHICLE_NAVI_MAX_EVENT_DISTANCE:
          return "camera", speed_limit, kind
        elif kind == 7:
          return "speed_limit_zone", speed_limit, kind
    return None

  def _add_vehicle_navi_event(self, event_type, speed, kind, offset):
    target = self.totalDistance + offset
    for event in self.vehicleNaviEvents:
      if event["type"] == event_type and abs(event["target"] - target) < 20:
        event["target"] = target
        return
    self.vehicleNaviEvents.append({"type": event_type, "speed": speed, "kind": kind, "target": target})
    self.vehicleNaviEvents.sort(key=lambda event: event["target"])
    self.vehicleNaviEvents = self.vehicleNaviEvents[:VEHICLE_NAVI_MAX_EVENTS]


  def _update_blinker_stalks(self, ret):
    """Turn-signal lever (BLINKER_STALKS): presses (rising edges) into carState.*BlinkerStalkCount, position into blinkerLever."""
    if self.blinker_stalks is not None:
      left_stalk, right_stalk = bool(self.blinker_stalks["LEFT_BLINKER"]), bool(self.blinker_stalks["RIGHT_BLINKER"])
      if left_stalk and not self.left_stalk_prev:
        self.left_blinker_stalk_count = (self.left_blinker_stalk_count + 1) % 256
      if right_stalk and not self.right_stalk_prev:
        self.right_blinker_stalk_count = (self.right_blinker_stalk_count + 1) % 256
      self.left_stalk_prev, self.right_stalk_prev = left_stalk, right_stalk
      # *_TAP is set only in the one-touch detent; a latch passes through it for ~0.1 s
      tap = self.blinker_stalks["LEFT_BLINKER_TAP"] or self.blinker_stalks["RIGHT_BLINKER_TAP"]
      ret.blinkerLever = 1 if tap else 2 if (left_stalk or right_stalk) else 0
    ret.leftBlinkerStalkCount = self.left_blinker_stalk_count
    ret.rightBlinkerStalkCount = self.right_blinker_stalk_count

  def _update_blinker_lamp_feedback(self, ret):
    """Expose fresh raw turn-lamp bits to modeld; never synthesize lamp ON."""
    cp = self.cp
    ret.blinkerLampMonitorAvailable = self.blinker_stalks is not None
    if not ret.blinkerLampMonitorAvailable:
      return
    now_ns = getattr(cp, "_last_update_nanos", 0)

    def fresh(message_name):
      stamp = max(cp.ts_nanos.get(message_name, {}).values(), default=0)
      return stamp > 0 and 0 <= now_ns - stamp <= 250_000_000

    if not fresh("BLINKER_STALKS"):
      return
    for message_name in ("BLINKERS", "BLINKERS_ALT"):
      if not fresh(message_name):
        continue
      lamps = cp.vl[message_name]
      ret.blinkerLampFeedbackValid = True
      ret.leftBlinkerLampRaw = bool(lamps.get("LEFT_LAMP", 0) or lamps.get("LEFT_LAMP_ALT", 0))
      ret.rightBlinkerLampRaw = bool(lamps.get("RIGHT_LAMP", 0) or lamps.get("RIGHT_LAMP_ALT", 0))
      return


  def _update_vehicle_navi_events(self, cp):
    if not getattr(self, 'vehicleNaviCanControl', False):
      return 0.0, 0.0

    if self.navi_segment_4b9 is not None:
      timestamp = self._vehicle_navi_message_timestamp(cp, "NEW_MSG_4B9")
      if timestamp > self.vehicleNaviSegmentTimestamp:
        self.vehicleNaviSegmentTimestamp = timestamp
        if self._decode_vehicle_navi_segment(self.navi_segment_4b9)["calculated_route"] == 2:
          self.vehicleNaviRouteResetTimestamp = timestamp
          self._clear_vehicle_navi_events()

    if self.navi_profile_4be is not None:
      timestamp = self._vehicle_navi_message_timestamp(cp, "NEW_MSG_4BE")
      if timestamp > self.vehicleNaviProfileTimestamp:
        self.vehicleNaviProfileTimestamp = timestamp
        profile = self._decode_vehicle_navi_profile(self.navi_profile_4be)
        event = self._classify_vehicle_navi_profile(profile)
        if event is not None and timestamp > self.vehicleNaviRouteResetTimestamp:
          self._add_vehicle_navi_event(*event, profile.get("offset", 0))

    self.vehicleNaviEvents = [e for e in self.vehicleNaviEvents if e["target"] >= self.totalDistance - VEHICLE_NAVI_PASSED_EVENT_DISTANCE]
    bumps = [e for e in self.vehicleNaviEvents if e["type"] == "bump" and e["target"] > self.totalDistance]

    # ▼▼▼ 카메라와 일반구역 데이터 추출 복구 ▼▼▼
    cameras = [e for e in self.vehicleNaviEvents if e["type"] == "camera" and e["target"] > self.totalDistance]
    zones = [e for e in self.vehicleNaviEvents if e["type"] == "speed_limit_zone"]

    bump_dist = bumps[0]["target"] - self.totalDistance if bumps else 0.0
    cam_dist = 0.0
    cam_limit = 0.0

    # ▼▼▼ [추가] 4BE 카메라 속도별 거리 제한 필터링 ▼▼▼
    valid_cameras = []
    for c in cameras:
      c_dist = c["target"] - self.totalDistance
      c_limit = c["speed"]

      # 80 미만은 300m 이하일 때, 80 이상은 600m 이하일 때만 유효한 카메라로 인정!
      if c_limit < 80 and c_dist <= 50:
        valid_cameras.append(c)
      elif c_limit >= 80 and c_dist <= 100:
        valid_cameras.append(c)

    if valid_cameras:
      cam_dist = valid_cameras[0]["target"] - self.totalDistance
      cam_limit = valid_cameras[0]["speed"]
    elif zones:
      # 유효한 카메라가 없거나 너무 멀리 있으면 일반 제한속도(zone)를 따름
      cam_dist = 0.0
      cam_limit = zones[-1]["speed"]
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    try:
      with open("/dev/shm/speed_bump_dist", "w") as f:
        f.write(str(bump_dist))
    except Exception:
      pass

    return cam_limit, cam_dist
  # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

  @staticmethod
  def _matched_vehicle_navi_camera_distance(ret, cam_limit, cam_dist):
    # 0 means unknown; no synthetic or ordinary speed-zone distance.
    return (cam_dist if ret.navDataValid and ret.mapSource == 2
            and cam_limit == ret.navSpeedLimit and 30 <= cam_limit <= 160
            and 0 < cam_dist <= VEHICLE_NAVI_MAX_EVENT_DISTANCE else 0.0)

  def update_speed_limit(self, ret, speed_limit_cam):
    self.totalDistance += ret.vEgo * DT_CTRL

    # [수정] 엑셀(gasPressed)을 밟아도 카메라 거리를 0으로 날리지 않도록 조건 제거!
    if ret.speedLimit > 0 and speed_limit_cam:
      if self.speedLimitDistance <= self.totalDistance:
        self.speedLimitDistance = self.totalDistance + ret.speedLimit * 6
      self.speedLimitDistance = max(self.totalDistance + 1, self.speedLimitDistance)
    else:
      self.speedLimitDistance = self.totalDistance

    ret.speedLimitDistance = self.speedLimitDistance - self.totalDistance

  def _update_speed_limit_display(self, cp, ret):
    # On-screen LIMIT/CAM only (speed_limit_display.py): reads its own copy of every 0x4B9/0x4BE receipt and
    # pure 0x4A3, whatever VehicleNaviCanControl and auto mode are, and writes nothing speed control reads.
    display = self.speed_limit_display
    now = cp._last_update_nanos
    frames = [(timestamp, address, payload) for address, key in ((SEGMENT, "BYTE_1"), (PROLONG, "PROLONG_VALUE"))
              for timestamp, payload in accepted_navigation_batch(cp, address, key, now)
              if timestamp > display.seen.get(address, 0)]
    # Receive order, SEGMENT first at equal receipts (a burst shares one receipt and keeps its order).
    for timestamp, address, payload in sorted(frames, key=lambda frame: (frame[0], frame[1] != SEGMENT)):
      display.seen[address] = timestamp
      if address == SEGMENT:
        if self._decode_vehicle_navi_segment(payload)["calculated_route"] == 2:
          display.route_reset(timestamp)
        continue
      profile = self._decode_vehicle_navi_profile(payload)
      event = self._classify_vehicle_navi_profile(profile)
      if event is not None:
        display.add(timestamp, event[0], event[1], profile["offset"], self.totalDistance)
    ret.speedLimitDisplay, ret.speedLimitDisplayCamera = display.update(self.totalDistance, ret.navDataValid,
                                                                        ret.navSpeedLimit, ret.mapSource)

  def _update_vehicle_navi_section(self, cp, ret):
    # 0x4BE previews and MapSource do not distinguish a section's start/end.
    # The stock navigation's 0x4B4 average is zero outside, and 1..510 inside.
    # Missing/stale data is unknown, never evidence that a start camera passed.
    timestamp = self._vehicle_navi_message_timestamp(cp, "NEW_MSG_4B4")
    age = cp._last_update_nanos - timestamp
    average_speed = cp.vl["NEW_MSG_4B4"]["POS_RANGE_AVG_SPEED"] if timestamp > 0 else 511
    ret.navSectionValid = bool(
      timestamp > 0 and 0 <= age <= VEHICLE_NAVI_POSITION_TIMEOUT_NS
      and 0 <= average_speed < 511
    )
    ret.navSectionActive = ret.navSectionValid and average_speed > 0

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_alt = can_parsers[Bus.alt] if Bus.alt in can_parsers else None

    ret = structs.CarState()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      offset = 255. if self.CP.flags & HyundaiFlags.EV else 1023.
      ret.gas = (cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] / offset if not self.use_accelerator
                 else 0 if self.accelerator is None else self.accelerator["ACCELERATOR_PEDAL"] / offset)
      ret.gasPressed = ret.gas > 1e-5
    else:
      ret.gasPressed = (bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"]) if not self.use_accelerator
                        else False if self.accelerator is None else bool(self.accelerator["ACCELERATOR_PEDAL_PRESSED"]))

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1
    #print(cp.vl["TCS"], cp.vl_all["TCS"]["DriverBraking"][-10:])

    if self.doors_seatbelts is not None:
      ret.doorOpen = self.doors_seatbelts["DRIVER_DOOR"] == 1
      # Keep the existing driver-door control signal unchanged.
      # doorOpenAny is only for the TPMS car icon on the UI.
      ret.doorOpenAny = any(self.doors_seatbelts[door] == 1 for door in (
        "DRIVER_DOOR", "PASSENGER_DOOR", "DRIVER_REAR_DOOR", "PASSENGER_REAR_DOOR"
      ))
      ret.seatbeltUnlatched = self.doors_seatbelts["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"] if not self.use_accelerator else 0 if self.accelerator is None else self.accelerator["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if self.TPMS:
      tpms_unit = cp.vl["TPMS"]["UNIT"] * 0.725 if int(cp.vl["TPMS"]["UNIT"]) > 0 else 1.
      ret.tpms.fl = tpms_unit * cp.vl["TPMS"]["PRESSURE_FL"]
      ret.tpms.fr = tpms_unit * cp.vl["TPMS"]["PRESSURE_FR"]
      ret.tpms.rl = tpms_unit * cp.vl["TPMS"]["PRESSURE_RL"]
      ret.tpms.rr = tpms_unit * cp.vl["TPMS"]["PRESSURE_RR"]

    # TODO: figure out positions
    ret.wheelSpeeds = self.get_wheel_speeds(
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_1"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_2"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_3"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_4"],
    )
    ret.vEgoRaw = (ret.wheelSpeeds.fl + ret.wheelSpeeds.fr + ret.wheelSpeeds.rl + ret.wheelSpeeds.rr) / 4.
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.wheelSpeeds.fl <= STANDSTILL_THRESHOLD and ret.wheelSpeeds.rr <= STANDSTILL_THRESHOLD

    ret.brakeLights = ret.brakePressed or cp.vl["TCS"]["BrakeLight"] == 1 or ret.aEgo < -0.5

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]

    # steering angle deg값이 이상함. mdps값이 더 신뢰가 가는듯.. torque steering 차량도 확인해야함.
    #ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"] * -1
    #ret.steeringAngleDeg = cp.vl["MDPS"]["STEERING_ANGLE"] * -1
    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      ret.steeringAngleDeg = cp.vl["MDPS"]["STEERING_ANGLE_2"] * -1
    else:
      ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"] * -1

    ret.steeringTorque = cp.vl["MDPS"]["STEERING_COL_TORQUE"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["STEERING_OUT_TORQUE"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["LKA_FAULT"] != 0 or cp.vl["MDPS"]["LFA2_FAULT"] != 0
    self._update_camera_scc_steering(cp, cp_cam)
    #ret.steerFaultTemporary = False

    # ▼▼▼ 레버 상태 업데이트 함수 호출 추가 ▼▼▼
    self._update_blinker_stalks(ret)
    self._update_blinker_lamp_feedback(ret)

    # ▼▼▼ 기존 램프 처리 로직을 BLINKERS_ALT도 지원하도록 보강 ▼▼▼
    blinkers_info = self.blinkers if self.blinkers is not None else self.blinkers_alt if self.blinkers_alt is not None else None
    if blinkers_info is not None:
      left_blinker_lamp = blinkers_info["LEFT_LAMP"] or blinkers_info["LEFT_LAMP_ALT"]
      right_blinker_lamp = blinkers_info["RIGHT_LAMP"] or blinkers_info["RIGHT_LAMP_ALT"]
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, left_blinker_lamp, right_blinker_lamp)

    # cruise state
    if self.cruise_buttons_alt2 is not None:
      cruise_button = self.cruise_buttons_alt2["CRUISE_BUTTONS"]
    else:
      cruise_button = cp.vl[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"]
    if cruise_button in [Buttons.RES_ACCEL, Buttons.SET_DECEL] and self.CP.openpilotLongitudinalControl:
      self.main_enabled = True
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = self.main_enabled and self.controls_ready_count >= READY_COUNT_OK #cp.vl["TCS"]["ACCEnable"] == 0
    if self.CP.flags & HyundaiFlags.CAMERA_SCC.value:
      self.MainMode_ACC = cp_cam.vl["SCC_CONTROL"]["MainMode_ACC"] == 1
      self.ACCMode = cp_cam.vl["SCC_CONTROL"]["ACCMode"]
      self.LFA_ICON = cp_cam.vl["LFAHDA_CLUSTER"]["HDA_LFA_SymSta"]
      # Log only: openpilot replaces this request, so it shows what the stock SCC would have done.
      ret.stockSccAccel = float(cp_cam.vl["SCC_CONTROL"]["aReqValue"])
      ret.stockSccAccelValid = self.ACCMode in (1, 2) and self._vehicle_navi_message_recent(cp_cam, "SCC_CONTROL")

    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      if self.MainMode_ACC or self.main_enabled:
        self.main_enabled = True
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      if cp_cruise_info.vl["SCC_CONTROL"]["MainMode_ACC"] == 1: # carrot
        ret.cruiseState.available = self.main_enabled = True
        ret.pcmCruiseGap = int(np.clip(cp_cruise_info.vl["SCC_CONTROL"]["DISTANCE_SETTING"], 1, 4))
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["InfoDisplay"] >= 4
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
      # CAN-FD DBC: 0 off, 1 fault, 2 actively holding, 3 ready.
      ret.brakeHoldActive = cp.vl["ESP_STATUS"].get("AVH_LAMP", 0) == 2 and \
                            cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] not in (1, 2)

    # AutoHold interlock: AVH_Sta is also asserted by the SCC hold openpilot longitudinal requests, so only the OEM
    # AutoHold lamp (2 = active) starts the latch, which survives the release state and short dropouts.
    esp_status = cp.vl["ESP_STATUS"]
    avh_state = int(esp_status.get("AVH_Sta", 0))
    self.canfdSccHoldActive = avh_state == 1
    oem_hold, self.canfdAvhReleaseGraceFrames = update_canfd_auto_hold_interlock_state(
      avh_state, int(esp_status.get("AVH_LAMP", 0)), self.canfdOemBrakeHoldLatched, self.canfdAvhReleaseGraceFrames,
    )
    self.canfdOemBrakeHoldLatched = oem_hold
    if self.CP.openpilotLongitudinalControl:
      ret.brakeHoldActive = oem_hold
    ret.parkingBrake = is_canfd_parking_brake_active(int(cp.vl["TCS"].get("ESC_PrkBrkActvSta", 0)))

    speed_limit_cam = False
    self._update_canfd_blindspots(ret, cp, cp_cam)

    if self.hda_info_4a3 is not None:
      speedLimit = self.hda_info_4a3["SPEED_LIMIT"]
      if not self.is_metric:
        speedLimit *= CV.MPH_TO_KPH
      ret.speedLimit = speedLimit if speedLimit < 255 else 0

      # ▼▼▼ [추가된 핵심 로직] 4BE가 섞이기 전에 순수 4A3 신호만 밖으로 빼냅니다! ▼▼▼
      ret.navSpeedLimit = ret.speedLimit
      ret.mapSource = int(self.hda_info_4a3.get("MapSource", 0))  # 💡 에러 방지 안전장치!
      ret.navLinkClass = int(self.hda_info_4a3.get("LinkClass", 0)) # 💡 IC/JC 판별용 링크 클래스 추가!
      ret.navTollExist = int(self.hda_info_4a3.get("TollExist", 0)) # 💡 [추가] 톨게이트 판별용 추가!
      ret.navFrwinfo = int(self.hda_info_4a3.get("Frwinfo", 0))     # 💡 [추가] Frwinfo 신호 전달!
      # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

      if int(self.hda_info_4a3.get("MapSource", 0)) == 2:         # 💡 에러 방지 안전장치!
        speed_limit_cam = True

      if self.time_zone == "UTC":
        country_code = int(self.hda_info_4a3.get("CountryCode", 0)) # 💡 에러 방지 안전장치!
        self.time_zone = ZoneInfo(NUMERIC_TO_TZ.get(country_code, "UTC"))

    self._update_vehicle_navi_freshness(cp, ret)
    self._update_vehicle_navi_section(cp, ret)

    ret.gearStep = cp.vl["GEAR"]["GEAR_STEP"] if self.GEAR else 0
    if 1 <= ret.gearStep <= 8 and ret.gearShifter == GearShifter.unknown:
      ret.gearShifter = GearShifter.drive
    ret.gearStep = cp.vl["GEAR_ALT"]["GEAR_STEP"] if self.GEAR_ALT else ret.gearStep
    # carrot-wip: receive-only CAN-FD 0x206 position, optional (never affects canValid).
    ret.vehicleGps = self.vehicle_gps.update(cp, ret.vEgoRaw, ret.gearShifter == GearShifter.reverse)

    lane_info = self.cam_0x2a4 if self.cam_0x2a4 is not None else self.cam_0x362

    if lane_info is not None:
      left_lane_prob = lane_info["LEFT_LANE_PROB"]
      right_lane_prob = lane_info["RIGHT_LANE_PROB"]
      # 0: dashed, 1: solid, 2: undecided, 3: road edge, 4: DLM Inner Solid, 5: DLM Inner Dashed
      # 6: DLM Inner Undecided, 7: Botts Dots, 8: Barrier
      left_lane_type = lane_info["LEFT_LANE_TYPE"]
      right_lane_type = lane_info["RIGHT_LANE_TYPE"]
      left_lane_color = lane_info["LEFT_LANE_COLOR"]
      right_lane_color = lane_info["RIGHT_LANE_COLOR"]
      left_lane_info = left_lane_color * 10 + left_lane_type
      right_lane_info = right_lane_color * 10 + right_lane_type
      ret.leftLaneLine = left_lane_info
      ret.rightLaneLine = right_lane_info
      # The parser keeps the last values of a stopped message: only a fresh one may report the line type.
      ret.laneLineInfoValid = self._lane_line_info_fresh(lane_info, (cp_alt, cp_cam))

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      if self.manual_speed_limit_assist is not None:
        #ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1
        ret.cruiseState.nonAdaptive = self.manual_speed_limit_assist["MSLA_ENABLED"] == 1

    if self.LOCAL_TIME and self.time_zone != "UTC":
      lt = cp.vl["LOCAL_TIME"]
      y, m, d, H, M, S = int(lt["YEAR"]) + 2000, int(lt["MONTH"]), int(lt["DATE"]), int(lt["HOURS"]), int(lt["MINUTES"]), int(lt["SECONDS"])
      try:
        dt_local = datetime(y, m, d, H, M, S, tzinfo=self.time_zone)
        ret.datetime = int(dt_local.timestamp() * 1000)
      except:
        #print(f"Error parsing local time: {y}-{m}-{d} {H}:{M}:{S} in {self.time_zone}")
        pass

    prev_cruise_buttons = self.cruise_buttons[-1]
    #self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    #carrot {{

    if self.cruise_buttons_alt2 is not None:
      if int(self.cruise_buttons_alt2.get("LFA_BTN", 0)) == 1:
        cruise_button = [Buttons.LFA_BUTTON]
      else:
        v = int(self.cruise_buttons_alt2.get("CRUISE_BUTTONS", 0))
        cruise_button = [v if v < 5 else Buttons.NONE]
    elif cp.vl[self.cruise_btns_msg_canfd]["LFA_BTN"]:
      cruise_button = [Buttons.LFA_BUTTON]
    else:
      cruise_button = cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"]

    self.cruise_buttons.extend(cruise_button)
    # }} carrot


    #if self.cruise_btns_msg_canfd in cp.vl:
    #  self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])
    """
    if self.cruise_btns_msg_canfd in cp.vl: #carrot
      if not cp.vl[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"]:
        pass
        #print("empty cruise btns...")
      else:
        self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])
     """
    prev_main_buttons = self.main_buttons[-1]
    #self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    if self.cruise_buttons_alt2 is not None:
      self.main_buttons.extend([1 if int(self.cruise_buttons_alt2.get("CRUISE_BUTTONS", 0)) == 8 else 0])
    else:
      self.main_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"])
    if self.main_buttons[-1] != prev_main_buttons and not self.main_buttons[-1]: # and self.CP.openpilotLongitudinalControl: #carrot
      self.main_enabled = not self.main_enabled
      print("main_enabled = {}".format(self.main_enabled))
    self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    speed_conv = CV.KPH_TO_MS # if self.is_metric else CV.MPH_TO_MS
    cluSpeed = cp.vl["CRUISE_BUTTONS_ALT"]["CLU_SPEED"]
    ret.vEgoCluster = cluSpeed  * speed_conv # MPH단위에서도 KPH로 나오는듯..
    vEgoClu, aEgoClu = self.update_clu_speed_kf(ret.vEgoCluster)
    ret.vCluRatio = (ret.vEgo / vEgoClu) if (vEgoClu > 3. and ret.vEgo > 3.) else 1.0

    # ▼▼▼ [수정] 토글 상태 갱신 및 4A3/4BE 우선순위 로직 실행 ▼▼▼
    self.frame_for_params += 1
    if self.frame_for_params % 100 == 0:
      self.vehicleNaviCanControl = Params().get_bool("VehicleNaviCanControl")

    # 기존 코드
    cam_limit, cam_dist = self._update_vehicle_navi_events(cp)
    # Only the decoded camera queue supplies this distance. The legacy
    # speedLimitDistance can be synthesized as limit * 6 and must not
    # authorize a pre-pass event. 4BE profiles are sparse; the queue tracks
    # traveled distance and is cleared on route reset. Require current
    # 4A3 corroboration, including an identical camera speed.
    ret.navCameraDistance = self._matched_vehicle_navi_camera_distance(ret, cam_limit, cam_dist)
    nav_toll_exist = getattr(ret, 'navTollExist', 0)

    # ▼▼▼ [추가] 링크 클래스 확인 ▼▼▼
    nav_link_class = getattr(ret, 'navLinkClass', 0)
    is_ic_jc = (nav_link_class in [2, 3])

    # Allow mixed 4BE for camera, tollgate, missing 4A3 or confirmed IC/JC.
    if cam_limit > 0 and (cam_dist > 0 or nav_toll_exist != 0 or ret.speedLimit == 0 or is_ic_jc):
      ret.speedLimit = cam_limit
      self._update_vehicle_navi_freshness(cp, ret, mixed_source=True)
      if cam_dist > 0:
        speed_limit_cam = True
        self.speedLimitDistance = self.totalDistance + cam_dist
      else:
        # 💡 [핵심 수정] 구간단속(mapSource == 2) 중에는 4BE 거리가 0이 되어도 카메라 신호를 강제로 끄지 않음!
        if getattr(ret, 'mapSource', 0) != 2:
          speed_limit_cam = False

    self.update_speed_limit(ret, speed_limit_cam)
    self._update_speed_limit_display(cp, ret)
    self._update_vehicle_navi_turn(cp, ret)
    self._update_vehicle_navi_traffic(cp, ret)

    paddle_button = self.paddle_button_prev
    if self.cruise_btns_msg_canfd == "CRUISE_BUTTONS":
      paddle_button = 1 if cp.vl["CRUISE_BUTTONS"]["LEFT_PADDLE"] == 1 else 2 if cp.vl["CRUISE_BUTTONS"]["RIGHT_PADDLE"] == 1 else 0
    elif self.gear_msg_canfd == "GEAR":
      paddle_button = 1 if cp.vl["GEAR"]["LEFT_PADDLE"] == 1 else 2 if cp.vl["GEAR"]["RIGHT_PADDLE"] == 1 else 0

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(paddle_button, self.paddle_button_prev, {1: ButtonType.paddleLeft, 2: ButtonType.paddleRight}),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise})]

    self.paddle_button_prev = paddle_button
    return ret

  def _update_vehicle_navi_turn(self, cp, ret):
    # Geometry-derived turns are an optional ATC input only. They are read after
    # the camera/section/bump speed decisions above, which never consult them.
    link_class = int(ret.navLinkClass) if ret.navDataValid else -1
    turn = self.navi_turn.update(cp, self.totalDistance, hda_fresh=ret.navDataValid, link_class=link_class,
                                 reverse=ret.gearShifter == GearShifter.reverse)
    out = self.navi_turn.output
    if turn is not None:
      ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance = turn
      ret.vehicleNaviTurnSource = 2
    ret.vehicleNaviRouteState = out.route_state
    ret.vehicleNaviRouteActive = out.route_active
    ret.vehicleNaviRoutePathIndex = out.route_path
    ret.vehicleNaviMppTurnInfo = out.mpp_turn_info
    ret.vehicleNaviMppDistance = out.mpp_distance
    ret.vehicleNaviMppAngle = out.mpp_angle
    ret.vehicleNaviMppPathIndex = out.mpp_path
    ret.vehicleNaviMppAge = out.mpp_age
    ret.vehicleNaviMppValid = out.mpp_valid
    ret.vehicleNaviMapLaneCount = out.map_lane_count
    ret.vehicleNaviMapLaneCountValid = out.map_lane_count_valid
    ret.vehicleNaviSegmentLaneCount = out.segment_lane_count
    ret.vehicleNaviSegmentFow = out.segment_fow
    ret.vehicleNaviSegmentLaneValid = out.segment_lane_valid
    ret.vehicleNaviForkInfo = out.fork_info
    ret.vehicleNaviForkDistance = out.fork_distance
    ret.vehicleNaviForkKind = out.fork_kind
    ret.vehicleNaviForkLaneCount = out.fork_lane_count
    ret.vehicleNaviRoundaboutExit = out.ring_exit
    if out.exits:
      ret.vehicleNaviExitPoints = [{"source": source, "side": side, "distance": dist, "length": length}
                                   for source, side, dist, length in out.exits]
    ret.vehicleNaviCurveValid = out.curve_valid
    ret.vehicleNaviCurveDistances = out.curve_distances
    ret.vehicleNaviCurveRadii = out.curve_radii

  def _update_vehicle_navi_traffic(self, cp, ret):
    # Traffic levels of the road ahead. Users: the driving screen and the Auto Mode set speed, both only while
    # CarrotNavi gives no congestion.
    out = self.navi_traffic.update(cp, self.totalDistance, hda_fresh=ret.navDataValid)
    ret.vehicleNaviTrafficValid = out.valid
    ret.vehicleNaviTrafficLevel = out.level
    ret.vehicleNaviTrafficLevelEnd = out.level_end
    ret.vehicleNaviTrafficNextLevel = out.next_level
    ret.vehicleNaviTrafficNextEnd = out.next_end

  def _lane_line_info_fresh(self, lane_info, parsers):
    parsers = [parser for parser in parsers if parser is not None]
    # The BSD reference clock keeps running while the buses are quiet.
    now_ns = max(getattr(self, "bsd_reference_ns", 0), *(parser._last_update_nanos for parser in parsers))
    for parser in parsers:
      for name in LANE_LINE_INFO_MESSAGES:
        if dict.get(parser.vl, name) is lane_info:
          stamp = max(parser.ts_nanos.get(name, {}).values(), default=0)
          return stamp > 0 and 0 <= now_ns - stamp <= LANE_LINE_INFO_MAX_AGE_NS
    return False

  def _update_canfd_blindspots(self, ret, cp, cp_cam):
    # BSD discovery stays live after monitor_fingerprint's startup window.
    # Read factory distance messages before our ECAN cluster forwarding.
    register_seen_messages(cp_cam, CORNER_MESSAGES)
    stock_parsers = (cp, cp_cam) if self.CP.enableBsm or self.bsd_data_monitor_available else ()
    for parser in stock_parsers:
      register_seen_messages(parser, (STOCK_BSD_MESSAGE,))
    for name, attr in (("ADRV_0x1ea", "adrv_0x1ea"), ("CCNC_0x162", "ccnc_0x162")):
      if any(cp_cam.ts_nanos.get(name, {}).values()):
        setattr(self, attr, cp_cam.vl[name])

    now_ns = self.bsd_inputs.reference_time(max(cp._last_update_nanos, cp_cam._last_update_nanos))
    self.bsd_reference_ns = now_ns  # lane type/color ages on the same clock
    source_timestamps = self.bsd_inputs.source_timestamps
    samples = read_corner_samples(cp_cam, now_ns, source_timestamps)
    # Keep a fresh empty observation distinguishable from a missing or stale stream.
    ret.bsdDataMonitorAvailable = self.bsd_data_monitor_available
    radar_blocked = self.bsd_data_monitor_available and corner_radar_blocked(cp_cam, now_ns, source_timestamps)
    ret.leftBsdCornerValid = not radar_blocked and "LF" in samples and "LR" in samples
    ret.rightRearRadarValid = not radar_blocked and "RR" in samples
    ret.rightBsdCornerValid = ret.rightRearRadarValid and "RF" in samples
    for corner, longitudinal, lateral in (
      ("LF", "leftLongDist", "leftLatDist"), ("RF", "rightLongDist", "rightLatDist"),
      ("LR", "leftRearLongDist", "leftRearLatDist"), ("RR", "rightRearLongDist", "rightRearLatDist"),
    ):
      sample = samples.get(corner)
      setattr(ret, longitudinal, sample.distance if sample is not None else 0.0)
      setattr(ret, lateral, sample.lateral if sample is not None else 0.0)
    self.lf_distance, self.rf_distance = ret.leftLongDist, ret.rightLongDist
    self.lr_distance, self.rr_distance = ret.leftRearLongDist, ret.rightRearLongDist
    supplemental = self.corner_bsd.update(now_ns, samples)
    self.bsd_limits = self.corner_bsd.limits.copy()
    stock_left, stock_right, ret.leftBsdStockValid, ret.rightBsdStockValid = read_stock_blindspots(stock_parsers, now_ns, source_timestamps)
    self.stock_bsd = (stock_left, stock_right)
    self.stock_bsd_sound = read_stock_bsd_sound(stock_parsers, now_ns, source_timestamps)
    # A supplemental expiry or cancellation must never clear a fresh OEM BSD.
    ret.leftBlindspot = stock_left or supplemental["L"]
    ret.rightBlindspot = stock_right or supplemental["R"]

  def get_can_parsers_canfd(self, CP):
    msgs = []
    # ▼▼▼ [수정] 4B9, 4BE 등록 ▼▼▼
    # Navigation is optional and may start after fingerprint capture ends.
    # Register 4A3 up front so its cached dictionary also receives late data.
    msgs = [("HDA_INFO_4A3", math.nan), ("NEW_MSG_4B9", math.nan),
            ("NEW_MSG_4BE", math.nan), ("NEW_MSG_4B4", math.nan),
            ("NEW_MSG_4BF", math.nan), ("NEW_MSG_4BA", math.nan)]
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        ("CRUISE_BUTTONS", 50)
      ]
    pt_parser = register_vehicle_gps(CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN))
    # Legacy 8-byte ADASIS frames only: a frame of another length must not enter
    # vl/vl_all and be decoded as a route, position, curvature profile or turn stub. Optional
    # (NaN-frequency) messages never affect canValid.
    for name in VEHICLE_NAVI_SIZE_CHECKED_MESSAGES:
      pt_parser.message_states[pt_parser.dbc.name_to_msg[name].address].enforce_size = True
    return {
      Bus.pt: pt_parser,
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).CAM),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).ACAN),
    }

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
