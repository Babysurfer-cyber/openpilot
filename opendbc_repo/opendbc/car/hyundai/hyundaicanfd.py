import copy
import math  # <--- 이 부분이 있는지 확인하고 없으면 추가
import numpy as np
from opendbc.car import CanBusBase, DT_CTRL
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiExtFlags
from opendbc.car.hyundai.one_touch_bsd_warning import lfa_warning_fields
from opendbc.car.hyundai.lane_change_blink_hold import LaneChangeBlinkHold
from opendbc.car.hyundai.blinker_kick import LAMP_PERIOD
from opendbc.car.hyundai.stop_object import SignalStopObject
from openpilot.common.params import Params
from openpilot.common.filter_simple import FirstOrderFilter
from opendbc.car.common.conversions import Conversions as CV
from openpilot.cereal import log

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire

RADAR_CUTIN_DISPLAY_MAX_AGE_S = 0.25
ACC_CONTROL_DT = 1.0 / 50.0


def longitudinal_interlock_active(CS) -> bool:
  """OEM AutoHold or the parking brake: openpilot longitudinal sends no SCC request or automatic button."""
  return bool(CS.out.brakeHoldActive or CS.out.parkingBrake)


def apply_accel_jerk_limit(a_raw: float, a_value_last: float, jerk_u: float, jerk_l: float,
                           dt: float = ACC_CONTROL_DT) -> float:
  """Ramp aReqValue toward aReqRaw using the asymmetric stock SCC jerk limits."""
  upper_step = max(0.0, float(jerk_u)) * dt
  lower_step = max(0.0, float(jerk_l)) * dt
  return min(max(a_raw, a_value_last - lower_step), a_value_last + upper_step)


def radar_cutin_detected(radar_state, *, valid, received_s, now_s):
  """Confirmed CUT-IN indication for the legacy and trajectory radar paths."""
  if (not valid or radar_state is None
      or not math.isfinite(now_s) or not math.isfinite(received_s) or received_s <= 0.0
      or not 0.0 <= now_s - received_s <= RADAR_CUTIN_DISPLAY_MAX_AGE_S):
    return False
  errors = getattr(radar_state, "radarErrors", None)
  if any(getattr(errors, name, False) for name in
         ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")):
    return False

  def measured_lead(lead):
    return (lead is not None and lead.status and lead.radar
            and math.isfinite(lead.dRel) and lead.dRel > 0.2 and math.isfinite(lead.vRel))

  lead_one = getattr(radar_state, "leadOne", None)
  legacy_cutin = measured_lead(lead_one) and lead_one.radarTrackId == -1
  # A corner may have a positive ID and never replace the front leadOne.
  # leadsCutIn contains confirmed entries, including those not yet in leadTwo.
  # Ordinary observations and the separate early leadCutInRisk are not entries.
  return bool(legacy_cutin or any(measured_lead(lead) for lead in getattr(radar_state, "leadsCutIn", ())))


def hyundai_crc8(data: bytes) -> int:
  poly = 0x2F
  crc = 0xFF

  for byte in data:
    crc ^= byte
    for _ in range(8):
      if crc & 0x80:
        crc = ((crc << 1) ^ poly) & 0xFF
      else:
        crc = (crc << 1) & 0xFF

  return crc ^ 0xFF

class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = CP.flags & HyundaiFlags.CANFD_HDA2.value if CP is not None else False

    # On the CAN-FD platforms, the LKAS camera is on both A-CAN and E-CAN. LKA steering cars
    # have a different harness than the LFA steering variants in order to split
    # a different bus, since the steering is done by different ECUs.
    self._a, self._e = 1, 0
    if lka_steering and Params().get_int("HyundaiCameraSCC") == 0:  #배선개조는 무조건 Bus0가 ECAN임.
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam

# CAN LIST (CAM)  - 롱컨개조시... ADAS + CAM
# 160: ADRV_0x160
# 1da: ADRV_0x1da
# 1ea: ADRV_0x1ea
# 200: ADRV_0x200
# 345: ADRV_0x345
# 1fa: CLUSTER_SPEED_LIMIT
# 12a: LFA
# 1e0: LFAHDA_CLUSTER
# 11a:
# 1b5:
# 1a0: SCC_CONTROL

# CAN LIST (ACAN)
# 160: ADRV_0x160
# 51: ADRV_0x51
# 180: CAM_0x180
# ...
# 185: CAM_0x185
# 1b6: CAM_0x1b6
# ...
# 1b9: CAM_0x1b9
# 1fb: CAM_0x1fb
# 2a2 - 2a4
# 2bb - 2be
# LKAS
# 201 - 2a0



def read_atc_lane_blink(sm, now_s):
  # uiDebug is on-demand. Its alive flag alone cannot detect a frozen UI.
  if not sm.seen["uiDebug"] or not sm.valid["uiDebug"]:
    return None
  if not 0 <= now_s - sm.recv_time["uiDebug"] <= 0.2:
    return None
  hud = sm["uiDebug"]
  direction = getattr(hud, "atcLaneDirection", 0)
  if direction not in (1, 2):
    return None
  return direction, hud.atcIconVisible


def cluster_lane_display_value(CC, CS, frame):
  """Only the requested lane can turn white, independent of cruise engagement."""

  carstate = CS.out
  direction = 0
  # A tap or latched stalk takes priority over a conflicting model/HUD request.
  if carstate.blinkerLever in (1, 2):
    stalk = getattr(CS, "blinker_stalks", None) or {}
    stalk_left = bool(stalk.get("LEFT_BLINKER_TAP") or stalk.get("LEFT_BLINKER"))
    stalk_right = bool(stalk.get("RIGHT_BLINKER_TAP") or stalk.get("RIGHT_BLINKER"))
    if stalk_left and stalk_right:
      return 0
    if stalk_left != stalk_right:
      direction = 1 if stalk_left else 2

  if not direction and getattr(CS, "MD_valid", False):
    direction = int(getattr(CS.MD.meta, "clusterLaneIntentDirection", 0))
  hud = getattr(CS, "atc_lane_blink", None)
  if hud is not None and direction in (0, hud[0]):
    return hud[0] if hud[1] else 0
  if direction not in (1, 2):
    return 0

  # Fixed nominal indicator cadence, independent of physical lamp feedback:
  # Reuse the stock EV6 flasher period measured in the blinker-kick logs.
  # At 100 Hz: 35 frames grey, 35 frames white (0.70 s total).
  period_frames = round(LAMP_PERIOD / DT_CTRL)
  return 0 if frame % period_frames < period_frames // 2 else direction


def create_steering_messages_camera_scc(frame, packer, CP, CAN, CC, lat_active, apply_steer, CS, apply_angle, max_torque, angle_control, bsd_warning_direction=0):
  # Start command replacement and MDPS feedback forwarding together. Before
  # actual samples are ready, leave the existing Panda stock forwarding in
  # place rather than replacing an active LFA with an unpaired idle command.
  if not CS.camera_scc_steering_ready:
    return []

  emergency_steering = False
  if CS.adrv_0x161 is not None:
    values = CS.adrv_0x161
    emergency_steering = values["ALERTS_1"] in [11, 12, 13, 14, 15, 21, 22, 23, 24, 25, 26]


  ret = []
  if CS.mdps is not None:
    values = copy.copy(CS.mdps)
    # carrot-wip 1ab344814: seed once from RX; subsequent counters follow actual transmissions, not RX timing.
    rx_counter = values.pop("COUNTER", None)
    if angle_control:
      if CS.lfa_alt is not None:
        values["LFA2_ACTIVE"] = CS.lfa_alt["LKAS_ANGLE_ACTIVE"]
    else:
      if CS.lfa is not None:
        values["LKA_ACTIVE"] = 1 if CS.lfa["STEER_REQ"] == 1 else 0

    if frame % 1000 < 40:
      values["STEERING_COL_TORQUE"] += 220
    ret.append(packer.make_can_msg("MDPS", CAN.CAM, values, rx_counter=rx_counter))

  if frame % 10 == 0:
    if CS.steer_touch_2af is not None:
      values = copy.copy(CS.steer_touch_2af)
      if frame % 1000 < 40:
        values["TOUCH_DETECT"] = 3
        values["TOUCH1"] = 50
        values["TOUCH2"] = 50
        values["CHECKSUM_"] = 0
        dat = packer.make_can_msg("STEER_TOUCH_2AF", 0, values)[1]
        values["CHECKSUM_"] = hyundai_crc8(dat[1:8])

      ret.append(packer.make_can_msg("STEER_TOUCH_2AF", CAN.CAM, values))

  if angle_control:
    if CS.lfa_alt is not None:
      values = copy.copy(CS.lfa_alt)
      rx_counter = values.pop("COUNTER", None)
      if emergency_steering:
        pass
      else:
        #values = {} #CS.lfa_alt
        values["LKAS_ANGLE_ACTIVE"] = 2 if CC.latActive else 1
        values["LKAS_ANGLE_CMD"] = -apply_angle
        values["LKAS_ANGLE_MAX_TORQUE"] = max_torque if CC.latActive else 0
      ret.append(packer.make_can_msg("LFA_ALT", CAN.ECAN, values, rx_counter = rx_counter))

    if CS.lfa is not None:
      values = copy.copy(CS.lfa)
      rx_counter = values.pop("COUNTER", None)
      if not emergency_steering:
        values["LKA_MODE"] = 0
        values["LKA_ICON"] = 2 if CC.hudControl.leadVisible else 0
        values["TORQUE_REQUEST"] = -1024  # apply_steer,
        values["VALUE63"] = 0 # LKA_ASSIST
        values["STEER_REQ"] = 0  # 1 if lat_active else 0,
        values["HAS_LANE_SAFETY"] = 0  # hide LKAS settings
        values["LKA_ACTIVE"] = 3 if CC.latActive else 0  # this changes sometimes, 3 seems to indicate engaged
        values["VALUE64"] = 0  #STEER_MODE, NEW_SIGNAL_2
        values["LKAS_ANGLE_CMD"] = -25.6 #-apply_angle,
        values["LKAS_ANGLE_ACTIVE"] = 0 #2 if lat_active else 1,
        values["LKAS_ANGLE_MAX_TORQUE"] = 0 #max_torque if lat_active else 0,
        values["NEW_SIGNAL_1"] = 10
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, values, rx_counter = rx_counter))

  elif CS.lfa is not None:
    values = {}
    values["LKA_MODE"] = 2
    values["LKA_ICON"] = 2 if CC.hudControl.leadVisible else 0
    values["TORQUE_REQUEST"] = apply_steer
    values["STEER_REQ"] = 1 if lat_active else 0
    values["VALUE64"] = 0  # STEER_MODE, NEW_SIGNAL_2
    values["HAS_LANE_SAFETY"] = 0
    # Cluster display: keep both lanes grey except for the intended side during a blink.
    values["LKA_ACTIVE"] = cluster_lane_display_value(CC, CS, frame)
    if bsd_warning_direction:
      values.update(lfa_warning_fields(bsd_warning_direction))

    values["DampingGain"] = 0 if lat_active else 100
    #values["VALUE63"] = 0

    #values["VALUE82_SET256"] = 0

    ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret

def create_steering_messages(packer, CP, CAN, enabled, lat_active, apply_steer, apply_angle, max_torque, angle_control):

  ret = []
  if angle_control:
    values = {
      "LKA_MODE": 0,
      "LKA_ICON": 0,
      "TORQUE_REQUEST": 0,  # apply_steer,
      "VALUE63": 0, # LKA_ASSIST
      "STEER_REQ": 0,  # 1 if lat_active else 0,
      "HAS_LANE_SAFETY": 0,  # hide LKAS settings
      "LKA_ACTIVE": 3 if lat_active else 0,  # this changes sometimes, 3 seems to indicate engaged
      "VALUE64": 0,  #STEER_MODE, NEW_SIGNAL_2
      "LKAS_ANGLE_CMD": -apply_angle,
      "LKAS_ANGLE_ACTIVE": 2 if lat_active else 1,
      "LKAS_ANGLE_MAX_TORQUE": max_torque if lat_active else 0,

      # test for EV6PE
      "NEW_SIGNAL_1": 10, #2,
      "DampingGain": 9,
      "VALUE231": 146,
      "VALUE239": 1,
      "VALUE247": 255,
      "VALUE255": 255,
    }
  else:
    values = {
      "LKA_MODE": 2,
      "LKA_ICON": 0,
      "TORQUE_REQUEST": apply_steer,
      "DampingGain": 100, #3 if enabled else 100,
      "STEER_REQ": 1 if lat_active else 0,
      #"STEER_MODE": 0,
      "HAS_LANE_SAFETY": 0,  # hide LKAS settings
      "VALUE63": 0,
      "VALUE64": 100,
    }

  if CP.flags & HyundaiFlags.CANFD_HDA2:
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_HDA2_ALT_STEERING else "LKAS"
    if CP.openpilotLongitudinalControl:
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))
    if not (CP.flags & HyundaiFlags.CAMERA_SCC.value):
      ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, values))
  else:
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret

def create_suppress_lfa(packer, CAN, CS):
  if CS.cam_0x362 is not None:
    suppress_msg = "CAM_0x362"
    lfa_block_msg = CS.cam_0x362
  elif CS.cam_0x2a4 is not None:
    suppress_msg = "CAM_0x2a4"
    lfa_block_msg = CS.cam_0x2a4
  else:
    return []

  #values = {f"BYTE{i}": lfa_block_msg[f"BYTE{i}"] for i in range(3, msg_bytes) if i != 7}
  values = copy.copy(lfa_block_msg)
  values["COUNTER"] = lfa_block_msg["COUNTER"]
  values["SET_ME_0"] = 0
  values["SET_ME_0_2"] = 0
  values["LEFT_LANE_LINE"] = 3
  values["RIGHT_LANE_LINE"] = 3

  return [packer.make_can_msg(suppress_msg, CAN.ACAN, values)]

def create_buttons(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  }

  #bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_HDA2 else CAN.CAM
  bus = CAN.ECAN
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)

def create_acc_cancel(packer, CP, CAN, cruise_info_copy):
  # TODO: why do we copy different values here?
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "NEW_SIGNAL_1",
      "MainMode_ACC",
      "ACCMode",
      "ZEROS_9",
      "CRUISE_STANDSTILL",
      "ZEROS_5",
      "DISTANCE_SETTING",
      "VSetDis",
    ]}
  else:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "ACCMode",
      "VSetDis",
      "CRUISE_STANDSTILL",
    ]}
  values.update({
    "ACCMode": 4,
    "aReqRaw": 0.0,
    "aReqValue": 0.0,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)

def create_lfahda_cluster(packer, CS, CAN, long_active, lat_active, hud_control):

  if CS.lfahda_cluster is not None:
    values = copy.copy(CS.lfahda_cluster)
    rx_counter = values.pop("COUNTER", None)
  else:
    return []

  values["HDA_CntrlModSta"] = 2 if long_active else 0

  # ▼▼▼ [수정된 부분] 1차로(좌측 로드엣지) + 80km/h 이상 + 후방 좌/우 중 하나라도 ±1.5m 이내 시 2점등 ▼▼▼
  nav_link_class = getattr(CS.out, 'navLinkClass', 0)
  left_lane_type = getattr(CS.out, 'leftLaneLine', 0) % 10
  v_ego_kph = getattr(CS.out, 'vEgo', 0) * CV.MS_TO_KPH

  lr_lat = getattr(CS.out, 'leftRearLatDist', 99.0)
  rr_lat = getattr(CS.out, 'rightRearLatDist', 99.0)

  # Linkclass가 1이고, 좌측이 로드엣지(3)이고, 80km/h 이상이며,
  # 좌/우측 후방 레이더 중 "둘다" 가로 거리가 -1.8m ~ 1.8m 사이일 때
  if nav_link_class == 1 and left_lane_type == 3 and v_ego_kph >= 80.0 and \
     ((-1.8 <= lr_lat <= 1.8) or (-1.8 <= rr_lat <= 1.8)):
    values["HDA_LFA_SymSta"] = 2
  else:
    values["HDA_LFA_SymSta"] = 1 if lat_active else 0
  # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

  return [packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values, rx_counter=rx_counter)]

def create_lfa_icon_non_camera_scc(packer, CS, CAN, CC):
  ret = []
  if CS.adrv_0x161 is not None:
    values = copy.copy(CS.adrv_0x161)
    rx_counter = values.pop("COUNTER", None)

    lat_active = CC.latActive
    lat_enabled = CS.out.latEnabled

    values["LFA_ICON"] = 2 if lat_active else 1 if lat_enabled else 0
    values["LKA_ICON"] = 4 if lat_active else 3 if lat_enabled else 0

    if values["ALERTS_2"] in [1, 2, 5, 6, 10, 21, 22]:
      values["ALERTS_2"] = 0
      values["DAW_ICON"] = 0

    if values["ALERTS_1"] == 0:
      values["SOUNDS_1"] = 0
      values["SOUNDS_2"] = 0
      values["SOUNDS_4"] = 0

    if values["ALERTS_3"] in [3, 4, 11, 12, 13, 14, 17, 19, 26, 7, 8, 9, 10]:
      values["ALERTS_3"] = 0
      values["SOUNDS_3"] = 0

    if values["ALERTS_5"] in [1, 2, 3, 4, 5]:
      values["ALERTS_5"] = 0

    ret.append(packer.make_can_msg("ADRV_0x161", CAN.ECAN, values, rx_counter=rx_counter))
  return ret

def _display_lead(radar_state):
  leads = (getattr(radar_state, name, None) for name in ("leadOne", "leadTwo"))
  return min((lead for lead in leads
              if lead is not None and lead.status and lead.dRel > 0
              and all(math.isfinite(v) for v in (lead.dRel, lead.yRel, lead.vRel))),
             key=lambda lead: lead.dRel, default=None)

def _display_lead_lateral(lead, model_v2):
  lateral = -lead.yRel
  position = getattr(model_v2, "position", None)
  if position is not None:
    x, y = position.x, position.y
    if (len(x) >= 2 and len(x) == len(y)
        and all(math.isfinite(v) for v in x) and all(math.isfinite(v) for v in y)
        and all(x[i] > x[i - 1] for i in range(1, len(x)))):
      # 레이더의 yRel과 모델의 예상 경로(x, y)를 퓨전하여 정확한 곡률 보정 좌표를 구함
      lateral -= float(np.interp(lead.dRel, x, y))
  return lateral

class DisplayLeadLateralFilter:
  """carrot-wip 8ff0609d4: HUD-only path-relative lateral smoothing, updated once per control tick."""
  def __init__(self):
    self.filter = FirstOrderFilter(0.0, 0.4, DT_CTRL, initialized=False)
    self.target = None
    self.distance = None

  def update(self, radar_state, model_v2=None):
    lead = _display_lead(radar_state)
    if lead is None:
      self.filter.initialized = False
      self.target = self.distance = None
      return 0.0

    # A leadOne/leadTwo role change must not reset the same radar target.
    target = (getattr(lead, "radar", False), getattr(lead, "radarTrackId", -1))
    # Also reject a discontinuous range jump (reused track ID / vision-only lead).
    if target != self.target or (self.distance is not None and abs(lead.dRel - self.distance) > 5.0):
      self.filter.initialized = False
    self.target, self.distance = target, lead.dRel
    return self.filter.update(_display_lead_lateral(lead, model_v2))


def _apply_scc_lead(values, radar_state, model_v2=None, hud_lateral=None):
  lead = _display_lead(radar_state)
  values.update(ACC_ObjDist=204.6, ACC_ObjLatPos=0.0, ACC_ObjRelSpd=239.4, HUD_LEAD_INFO=0)
  if lead is not None:
    # ▼▼▼ 세로(앞뒤 거리) 떨림 보정을 위한 EMA 필터 적용 ▼▼▼
    target_dist = lead.dRel
    if not hasattr(_apply_scc_lead, '_filt_dist'):
      _apply_scc_lead._filt_dist = target_dist

    # 거리는 반응성이 중요하므로 가로(0.05)보다 높은 0.15 ~ 0.25 사이를 추천합니다.
    alpha_dist = 0.2
    _apply_scc_lead._filt_dist = (alpha_dist * target_dist) + ((1.0 - alpha_dist) * _apply_scc_lead._filt_dist)

    values["ACC_ObjDist"] = float(np.clip(_apply_scc_lead._filt_dist, 0.1, 204.5))
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    target_lateral = _display_lead_lateral(lead, model_v2) if hud_lateral is None else hud_lateral

    # ▼▼▼ [회원님 아이디어] 시각적 오차(탈선 현상)를 줄이기 위한 n% 공간 압축 (Scaling) ▼▼▼
    # 비율을 곱해서 움직임은 부드럽게 유지하되 튀어나가는 폭을 줄임
    target_lateral = target_lateral * 0.8
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    if hud_lateral is not None:
      # ms-xy1.0: carrot-wip 8ff0609d4. The controller's DisplayLeadLateralFilter already smoothed this value
      # (0.4 s, reset on a new target or range jump), so it replaces the EMA below instead of filtering twice.
      lateral_out = target_lateral
    else:
      if not hasattr(_apply_scc_lead, '_filt_lateral'):
        _apply_scc_lead._filt_lateral = target_lateral

      # alpha 값 (0.0 ~ 1.0): 작을수록 묵직하고 부드러워짐(대신 반응이 살짝 느림).
      # 기본 0.15 추천. 여전히 흔들리면 0.05~0.10으로 낮추시면 됩니다.
      alpha = 0.1
      _apply_scc_lead._filt_lateral = (alpha * target_lateral) + ((1.0 - alpha) * _apply_scc_lead._filt_lateral)
      lateral_out = _apply_scc_lead._filt_lateral
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    values["ACC_ObjLatPos"] = float(np.clip(lateral_out, -45.6, 5.5))
    values["ACC_ObjRelSpd"] = float(np.clip(lead.vRel, -170.0, 239.3))
    values["HUD_LEAD_INFO"] = 1 if lead.vRel > 0.3 else 2
  else:
    # 앞차가 없어지면 필터 기록 초기화
    if hasattr(_apply_scc_lead, '_filt_lateral'):
      del _apply_scc_lead._filt_lateral
    if hasattr(_apply_scc_lead, '_filt_dist'):
      del _apply_scc_lead._filt_dist

def create_acc_control_scc2(packer, CAN, enabled, accel_value_last, accel, stopping, gas_override, set_speed, hud_control, hyundai_jerk, CS,
                            stop_object: SignalStopObject | None = None, hud_lateral=None):
  """Returns (SCC_CONTROL frame or None, the aReqValue sent): aReqValue ramps from the previous frame's value."""
  if stop_object is not None:
    stop_object.active = False
  if CS.scc_control is None:
    return None, accel_value_last
  interlock_active = longitudinal_interlock_active(CS)

  # ▼▼▼ 1. 패들 타이머(롱클릭 감지) 로직 추가 ▼▼▼
  if not hasattr(CS, 'paddle_timer'):
    CS.paddle_timer = 0

  if CS.paddle_button_prev != 0:  # 패들이 눌려있는 동안 타이머 증가
    CS.paddle_timer += 1
  else:                           # 손을 떼면 즉시 초기화
    CS.paddle_timer = 0

  # 약 0.5초~0.8초(40프레임) 이상 유지 시 롱클릭으로 간주
  is_paddle_long_pressed = (CS.paddle_timer > 30)
  # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

  # ▼▼▼ 2. 롱클릭일 때만 크루즈(방어막)를 해제하여 순정 회생제동이 작동하게 함 ▼▼▼
  # AutoHold / parking brake interlock: no SCC request while the OEM hold or the parking brake holds the car.
  enabled = (enabled or CS.softHoldActive > 0) and not is_paddle_long_pressed and not interlock_active

  acc_mode = 0 if not enabled else (2 if gas_override else 1)

  if hyundai_jerk.carrot_cruise == 1:
    acc_mode = 4 if enabled else 0
    enabled = False
    accel = accel_value_last = 0.5

  elif hyundai_jerk.carrot_cruise == 2:
    accel = accel_value_last = hyundai_jerk.carrot_cruise_accel

  # Jerk filter: aReqValue ramps toward aReqRaw with the SCC jerk limits sent in the same frame.
  jerk_u = 2.0 if stopping or CS.softHoldActive else hyundai_jerk.jerk_u
  jerk_l = hyundai_jerk.jerk_l
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = apply_accel_jerk_limit(a_raw, accel_value_last, jerk_u, jerk_l)

  values = copy.copy(CS.scc_control)
  rx_counter = values.pop("COUNTER", None)
  values["ACCMode"] = acc_mode
  values["MainMode_ACC"] = 1
  # 1: Stop control is required, 2: Not used, 3: Error Indicator
  values["StopReq"] = 1 if not interlock_active and (stopping or CS.softHoldActive > 0) else 0
  values["aReqValue"] = a_val
  values["aReqRaw"] = a_raw
  values["VSetDis"] = set_speed
  values["JerkLowerLimit"] = jerk_l if enabled else 1
  values["JerkUpperLimit"] = jerk_u
  values["DISTANCE_SETTING"] = hud_control.leadDistanceBars

  values["DriveMode"] = 0 # 0: Default, 1: Comfort Mode, 2:Normal mode, 3:Dynamic mode, reserved

  # ▼▼▼ Raw 레이더 & 모델 경로 데이터 퓨전 로직 호출 ▼▼▼
  # c3-wip 구조에 맞춰 모델 데이터는 CS.MD, 레이더는 CS.radarState로 가져옵니다.
  _apply_scc_lead(values, getattr(CS, "radarState", None), getattr(CS, "MD", None), hud_lateral)
  # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

  values["DriverAlert"] = 0   # 1: SCC Disengaged, 2: No SCC Engage condition, 3: SCC Disenganed when the vehicle stops

  # 타겟 거리는 회원님의 기존 로직(실거리 + 90m 제한) 유지
  if hud_control.leadVisible:
    values["TARGET_DISTANCE"] = min(hud_control.leadDistance, 90.0)
  else:
    values["TARGET_DISTANCE"] = 0

  soft_hold_info = 1 if CS.softHoldActive > 1 and enabled else 0

  if values["InfoDisplay"] != 5: #5: Front Car Departure Notice
    # 1: SCC mode, 2: conventional cruise, 3: object disappeared at low speed, 4: resume available
    # 5: front vehicle departure notice, 6: reserved, 7: invalid
    values["InfoDisplay"] = 4 if not interlock_active and stopping and CS.out.aEgo > -0.3 else 0

  values["TakeOverReq"] = 0    # 1: Takeover request, 2: Not used, 3: Error indicator , 이것이 켜지면 가속을 안하는듯함.
  # 1: performance degradation, 2: temporarily unavailable, 3: SCC service required
  # 눈으로 레이더가 가려져 2가 되면 가속하지 않습니다.
  values["SysFailState"] = 0

  values["AccelLimitBandUpper"] = 0.0   # 이값이 1.26일때 가속을 안하는 증상이 보임..
  values["AccelLimitBandLower"] = 0.0

  values["ZEROS_7"] = 1

  # Camera SCC stop object: a stationary object on the final, already-interlocked frame (stop_object.py).
  if stop_object is not None:
    stop_object.apply(values, CS, hud_control)

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values), values["aReqValue"]

def create_acc_control(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control, jerk_u, jerk_l, CS):

  interlock_active = longitudinal_interlock_active(CS)
  enabled = (enabled or CS.softHoldActive > 0) and not interlock_active
  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)

  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if not interlock_active and (stopping or CS.softHoldActive > 0) else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    #"JerkLowerLimit": jerk if enabled else 1,
    #"JerkUpperLimit": 3.0,
    "JerkLowerLimit": jerk_l if enabled else 1,
    "JerkUpperLimit": jerk_u,

    "ACC_ObjDist": 1,
    #"ObjValid": 0,
    #"OBJ_STATUS": 2,
    "NSCCOper": 0,
    "NSCCOnOff": 2,
    "DriveMode": 0,
    #"SET_ME_3": 0x3,
    "ACC_ObjLatPos": 0x64,
    "DISTANCE_SETTING": hud_control.leadDistanceBars, # + 5,
    "InfoDisplay": 4 if not interlock_active and stopping and CS.out.cruiseState.standstill else 0,
  }

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_spas_messages(packer, CAN, frame, left_blink, right_blink):
  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("SPAS1", CAN.ECAN, values))

  blink = 0
  if left_blink:
    blink = 3
  elif right_blink:
    blink = 4
  values = {
    "BLINKER_CONTROL": blink,
  }
  ret.append(packer.make_can_msg("SPAS2", CAN.ECAN, values))

  return ret


def create_fca_warning_light(CP, packer, CAN, frame):
  ret = []
  if CP.flags & HyundaiFlags.CAMERA_SCC.value:
    return ret

  if frame % 2 == 0:
    values = {
      'AEB_SETTING': 0x1,  # show AEB disabled icon
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
      #'DATA102': 1,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret

def create_tcs_messages(packer, CAN, CS):
  ret = []
  if CS.tcs is not None:
    values = copy.copy(CS.tcs)
    # carrot-wip 1ab344814: keep an independent TX sequence even when the latest RX snapshot repeats or skips.
    rx_counter = values.pop("COUNTER", None)
    values["DriverBraking"] = 0
    values["NEW_SIGNAL_20"] = 0
    values["NEW_SIGNAL_11"] = 0
    values["DriverBrakingLowSens"] = 0
    #values["NEW_SIGNAL_1"] = 0 # accel과 관련..  옆두부 꺼지는것과 관련? 확인필요
    #values["ACC_REQ"] = 1 # 옆두부 꺼지는것과 관련? 확인필요.. 항상 켜지게함..
    values["NEW_SIGNAL_1"] = 0 if values["ACC_REQ"] == 1 else 1 # 옆두부..
    ret.append(packer.make_can_msg("TCS", CAN.CAM, values, rx_counter=rx_counter))
  return ret

def forward_button_message(packer, CAN, CS, cruise_buttons_msg, cruise_button, MainMode_ACC_trigger, LFA_trigger):
  if cruise_buttons_msg is None:
    return []

  values = copy.copy(cruise_buttons_msg)
  if values["CRUISE_BUTTONS"] == 0:
    values["CRUISE_BUTTONS"] = cruise_button
  if MainMode_ACC_trigger <= 0 and LFA_trigger > 0:
    values["LFA_BTN"] = 1

  return [packer.make_can_msg(CS.cruise_btns_msg_canfd, CAN.CAM, values)]

def create_adrv_messages(CP, packer, CAN, frame):
  # messages needed to car happy after disabling
  # the ADAS Driving ECU to do longitudinal control

  ret = []

  if not CP.flags & HyundaiFlags.CAMERA_SCC.value:
    values = {}

    ret.extend(create_fca_warning_light(CP, packer, CAN, frame))
    if frame % 5 == 0:
      values = {
        #'HDA_MODE1': 0x8,
        'HDA_MODE2': 0x1,
        #'SET_ME_1C': 0x1c,
        'SET_ME_FF': 0xff,
        #'SET_ME_TMP_F': 0xf,
        #'SET_ME_TMP_F_2': 0xf,
        #'DATA26': 1,  #1
        #'DATA32': 5,  #5
      }
      ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

      values = {
        'SET_ME_E1': 0xe1,
        #'SET_ME_3A': 0x3a,
        'TauGapSet' : 1,
        'NEW_SIGNAL_2': 3,
      }
      ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

    if frame % 20 == 0:
      values = {
        'SET_ME_15': 0x15,
      }
      ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

    if frame % 100 == 0:
      values = {
        'SET_ME_22': 0x22,
        'SET_ME_41': 0x41,
      }
      ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

  return ret

## carrot
def alt_cruise_buttons(packer, CP, CAN, buttons, cruise_btns_msg, cnt):
  cruise_btns_msg["CRUISE_BUTTONS"] = buttons
  cruise_btns_msg["COUNTER"] = (cruise_btns_msg["COUNTER"] + 1 + cnt) % 256
  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_HDA2 else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS_ALT", bus, cruise_btns_msg)

def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  if len(d) == 8:
    crc ^= 0x5F29
  elif len(d) == 16:
    crc ^= 0x041D
  elif len(d) == 24:
    crc ^= 0x819D
  elif len(d) == 32:
    crc ^= 0x9F5B
  return crc




def _clip_int(x, lo, hi):
  return lo if x < lo else hi if x > hi else int(x)

def _get_desire_and_lane_changing(md):
  desire = 0
  lane_changing = 0
  if md is not None:
    desire = md.meta.desire.raw
    ds = md.meta.desireState
    if len(ds) > 4:
      #if ds[1] > 0.9: lane_changing = 1
      #if ds[2] > 0.9: lane_changing = 2
      if ds[3] > 0.9:
        lane_changing = 3
      if ds[4] > 0.9:
        lane_changing = 4
    # The OEM hold needs a continuous lane-change state, not a brief >0.9
    # network probability spike. The FSM is authoritative once STARTING.
    # Without this handoff the third stock flash can end while the car moves.
    state = getattr(md.meta.laneChangeState, "raw", md.meta.laneChangeState)
    direction = getattr(md.meta.laneChangeDirection, "raw", md.meta.laneChangeDirection)
    if state in (2, 3) and direction in (1, 2):
      lane_changing = 3 if direction == 1 else 4
  return desire, lane_changing

def _apply_lane_desire(values, desire):
  values['LANE_CHANGING'] = 0

  #if desire == 1:  # 좌회전
    #values['LANE_CHANGING'] = 1
    #values["LANELINE_CURVATURE"] = 15
    #values["LANELINE_CURVATURE_DIRECTION"] = 0

  #elif desire == 2:  # 우회전
    #values['LANE_CHANGING'] = 2
    #values["LANELINE_CURVATURE"] = 15
    #values["LANELINE_CURVATURE_DIRECTION"] = 1

  if desire == 3:  # 좌차선변경
    values['LANE_CHANGING'] = 3

  elif desire == 4:  # 우차선변경
    values['LANE_CHANGING'] = 4

def _apply_radar_blink(values, radar_pairs, frame, CS, *,
                      disp_dist=20.0, min_dist=14.0, max_dist=20.0,
                      max_interval=100, t=1.0):
  """
  거리 > min_dist 일 때만 깜빡임.
  거리 멀수록 interval 커짐(느리게).
  거리 > max_dist (30m) 일 때는 아예 표시하지 않음 (0).
  """
  for det_key, dist_key in radar_pairs:
    dist = values[dist_key]

    if dist > max_dist:
      values[det_key] = 0
      continue

    if dist <= min_dist:
      continue

    d = min(dist, disp_dist)
    interval = int((1 + (max_interval - 1) * (d / disp_dist)) * t)
    interval = _clip_int(interval, 1, max_interval)

    blink = (frame // interval) & 1

    # 원래의 안정적인 0 / 1 깜빡임 패턴으로 완벽 원복
    values[det_key] = 1 - blink
    values[dist_key] = min_dist

def _make_ccnc_values(values, CS, lat_active, frame, hud_control,
                     lane_line=True, corner_radar=True,
                     desire=0,
                     blink_pairs=None,
                     blink_t=1.0):
  if lane_line:
    md = getattr(CS, 'MD', None)

    lane_reliable = (md is not None and
                     len(md.laneLineProbs) > 2 and
                     (md.laneLineProbs[1] > 0.5 or md.laneLineProbs[2] > 0.5) and
                     len(md.position.x) > 20 and len(md.position.y) > 20)

    if lane_reliable:
      y_40m = float(np.interp(40.0, list(md.position.x), list(md.position.y)))
      target_curve = -y_40m * 6.0
    else:
      target_curve = CS.out.steeringAngleDeg / 1.4

    if not hasattr(_make_ccnc_values, '_filt_curve'):
      _make_ccnc_values._filt_curve = target_curve

    alpha = 0.4
    _make_ccnc_values._filt_curve = (alpha * target_curve) + ((1.0 - alpha) * _make_ccnc_values._filt_curve)

    curvature = int(round(_make_ccnc_values._filt_curve))

    mag = min(abs(curvature), 15)
    curv = mag + (-1 if curvature < 0 else 0)
    direction = 1 if curvature < 0 else 0

    values["LANELINE_CURVATURE"] = curv if lat_active else 0
    values["LANELINE_CURVATURE_DIRECTION"] = direction if lat_active else 0
    if desire:
      _apply_lane_desire(values, desire)

  if corner_radar:
    radar_all = [
      ('LF_DETECT', 'LF_DETECT_DISTANCE'),
      ('RF_DETECT', 'RF_DETECT_DISTANCE'),
      ('LR_DETECT', 'LR_DETECT_DISTANCE'),
      ('RR_DETECT', 'RR_DETECT_DISTANCE'),
    ]
    for det_key, dist_key in radar_all:
      if values.get(det_key, 0) >= 4 and values.get(dist_key, 0) != 0:
        # 기존의 고정값 1 할당으로 원복 (ccNC 계기판 오류 방지)
        values[det_key] = 1

    if blink_pairs:
      _apply_radar_blink(values, blink_pairs, frame, CS, t=blink_t)

    # ▼▼▼ [최종 하이브리드] 후방은 순정 BSD 연동 무조건 +1, 전방은 가변거리 이내 진입 시 +1 ▼▼▼
    left_bsd = getattr(CS.out, 'leftBlindspot', False)
    right_bsd = getattr(CS.out, 'rightBlindspot', False)

    # 1. 속도 조건 (1km/h 이상)
    v_ego_kph = getattr(CS.out, 'vEgo', 0) * CV.MS_TO_KPH
    is_speed_valid = (v_ego_kph >= 1.0)

    # 2. 차선 인식 확인 (갓길 제외)
    left_raw = getattr(CS.out, 'leftLaneLine', 0)
    right_raw = getattr(CS.out, 'rightLaneLine', 0)
    left_possible = (left_raw != 0)
    right_possible = (right_raw != 0)

    # 3. 위험 발동 조건 (속도 + 차선 + BSD)
    left_danger = is_speed_valid and left_possible and left_bsd
    right_danger = is_speed_valid and right_possible and right_bsd

    # 방향별 위험 상태 매핑
    danger_mapping = {
      'LF_DETECT': left_danger, 'LR_DETECT': left_danger,
      'RF_DETECT': right_danger, 'RR_DETECT': right_danger
    }

    # 💡 CarState에서 계산한 실시간 전방 가변거리 불러오기 (기본값 5.0m)
    bsd_limits = getattr(CS, 'bsd_limits', {'LF_DETECT': 5.0, 'RF_DETECT': 5.0})

    for det_key, dist_key in radar_all:
      dist = values.get(dist_key, 0)
      if dist == 0:
        continue

      if danger_mapping[det_key]:
        current_val = values.get(det_key, 0)

        # 💡 [후방 레이더: LR, RR] 거리 불문, 순정 BSD가 켜지고 차가 잡히면 무조건 빨간색(+1)
        if det_key in ('LR_DETECT', 'RR_DETECT'):
          if current_val in [0, 1]:
            values[det_key] = current_val + 1

        # 💡 [전방 레이더: LF, RF] 상대 속도에 따라 늘어나고 줄어드는 가변 거리(2~10m) 이내일 때만 빨간색(+1)
        elif det_key in ('LF_DETECT', 'RF_DETECT'):
          front_limit = bsd_limits.get(det_key, 5.0)
          if dist <= front_limit:
            if current_val in [0, 1]:
              values[det_key] = current_val + 1
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

# 💡 파라미터에 corner_radar_cutin 추가
class CameraSetSpeedSync:
  """Keep the camera's stock SCC set speed (SCC_CONTROL VSetDis) equal to the driver's cruise set speed.

  Purpose:
    With openpilot longitudinal on a camera-SCC CAN-FD car, the camera's stock SCC keeps cruising in the background
    (create_ccnc_messages keeps it active with SET_DECEL pulses) while its output is replaced by ours. When the device
    drops out (reboot, crash, panda loss) panda stops replacing it and the car continues on the camera's OWN VSetDis,
    which only follows the driver's physical +/- presses. After openpilot changed the set speed by itself (road limit,
    navigation, RES+ restore), a drop-out therefore handed the car a different speed. This class presses +/- on the
    camera bus until the two agree.

  Scope:
    - Hand-over only: it never changes openpilot's set speed, our SCC_CONTROL output, or how the car is driven while
      engaged. The presses go to the camera bus only (CAN.CAM).
    - The target is the driver's cruise set speed (CarState.vCruiseCluster), not hudControl.setSpeed: the latter is
      the displayed speed, which follows the planned speed at a red light and temporary curve/navigation speeds.
    - Called only through CameraSync (see its gates); always on for camera-SCC CAN-FD with openpilot longitudinal on
      the CRUISE_BUTTONS / CRUISE_BUTTONS_ALT path that create_ccnc_messages forwards to the camera.

  Rules (each one prevents a specific, observed or code-proven failure):
    - target outside MIN..MAX (stock set range) = no press: an unreachable target would otherwise be pressed forever,
      and clamping would move a camera that already matches (e.g. 25 mph raised to 30).
    - camera 0 or >= 255 = no valid set speed (255 = MAIN off on the Ioniq 5 PE): no press.
    - overshoot -> `done` for this target: on cars whose short press steps by 5/10 units, alternating +/- would never
      settle. A new target clears it.
    - jump guard: while the car is faster than VSetDis, a stock +/- press SETS VSetDis to the current speed instead of
      stepping it (Ioniq 5 PE route 00000089 seg20: 81 -> 127). Press + only if that jump cannot pass the target
      (speed <= target); press - only if no jump can happen (speed <= camera). Otherwise wait. The speed is the
      cluster speed (integer CLU_SPEED), rounded so the comparison is exact.
    - one short press per 0.3 s (frame % 30 window), so the camera always sees separate short presses (a long press
      steps by 10).
    - `busy` (pressing or waiting on the jump guard) makes the gap sync wait."""
  # shortcut: stock SCC set range assumed 30..180 (km/h or mph units); a target outside is left alone
  MIN, MAX = 30, 180

  def __init__(self):
    self.target = None
    self.direction = 0
    self.done = False
    self.busy = False  # still working toward the target (pressing or waiting on the jump guard): gap sync waits

  def button(self, target_speed, camera_speed, frame, v_ego=0.):
    """target_speed, camera_speed and v_ego in the cluster unit (km/h or mph). Returns 1 (+), 2 (-) or 0 (no press)."""
    target = int(round(target_speed))
    if target != self.target:
      self.target, self.direction, self.done = target, 0, False
    camera = int(camera_speed)
    if camera == target:
      self.direction = 0  # reached: a later mismatch (driver press) is a new approach, not an overshoot
    self.busy = (not self.done and self.MIN <= target <= self.MAX and 0 < camera < 255 and camera != target)
    if not self.busy:
      return 0
    direction = 1 if target > camera else -1
    if self.direction and direction != self.direction:
      self.done, self.busy = True, False  # overshot: this car's short press is not a single unit; stop, do not toggle
      return 0
    if round(v_ego) > (target if direction > 0 else camera):
      return 0  # jump guard (class docstring)
    self.direction = direction
    if not 10 < frame % 30 <= 16:  # one short press every 0.3 s
      return 0
    return 1 if direction > 0 else 2  # Buttons.RES_ACCEL (+) / Buttons.SET_DECEL (-)


class CameraGapSync:
  """Keep the camera's stock SCC gap (SCC_CONTROL DISTANCE_SETTING) equal to openpilot's leadDistanceBars.

  Purpose: the same drop-out hand-over as CameraSetSpeedSync. Driver GAP presses reach both, yet the two drifted one
  step apart on the Ioniq 5 PE (11-08/09 logs: camera = bars - 1, openpilot 1 <-> camera 4), so a drop-out handed stock
  SCC another gap. The stock gap cycles 1 -> 2 -> 3 -> 4 -> 1 per press, so GAP is pressed until it matches.

  Rules: only 1..4 on both sides are valid; one press per second (frame % 100 window) so the camera's new gap is read
  back before the next press; at most MAX_PRESSES (two full cycles) per target, after which a camera that does not
  follow is left alone instead of getting a press every second for the whole drive. A new target clears the count.
  Runs only when the set speed sync is not busy (see CameraSync).

  Driving style: while the stock SCC is "based on driving style" its gap reads 14 and it keeps a distance of its own,
  whatever openpilot has (most EV6 drives e3a-e88: 14 with TauGapSet 2, and after a drop-out the driver got gap 2).
  Holding GAP switches that mode on and off; the EV6 camera did it 1.10 s and 1.11 s into the press, while it was still
  held (dd2 segments 5 and 13). So GAP is held until the camera leaves 14, then the short presses take over."""
  MAX_PRESSES = 8  # two full cycles; beyond that the camera is not following, so stop for this target
  DRIVING_STYLE = 14
  HOLD_FRAMES = 150  # the longest hold (1.5 s); it is released as soon as the camera leaves the driving style
  MAX_HOLDS = 3  # full holds without effect; beyond that the camera is not following, so stop for this target

  def __init__(self):
    self.target = None
    self.presses = 0
    self.window = None
    self.holds = 0
    self.hold_start = None
    self.hold_frame = 0
    self.rest_until = 0  # no GAP before this frame, so the camera sees the release of the last hold

  def button(self, target_bars, camera_gap, frame):
    target, camera = int(target_bars), int(camera_gap)
    if target != self.target or camera == target:
      self.target, self.presses, self.holds = target, 0, 0
    if camera == self.DRIVING_STYLE and 1 <= target <= 4:
      return self._leave_driving_style(frame)
    if self.hold_start is not None:
      self.hold_start, self.rest_until = None, frame + 100
    if camera == target or not (1 <= target <= 4 and 1 <= camera <= 4) or self.presses >= self.MAX_PRESSES:
      return 0
    if frame < self.rest_until:
      return 0
    if not 10 < frame % 100 <= 16:  # one short press per second, so the camera's gap updates before the next one
      return 0
    if frame // 100 != self.window:
      self.window = frame // 100
      self.presses += 1
    return 3  # Buttons.GAP_DIST

  def _leave_driving_style(self, frame):
    if self.hold_start is not None:
      cut_short = frame - self.hold_frame > 4  # by a CameraSync gate, e.g. the accelerator: it does not count
      if cut_short or frame - self.hold_start > self.HOLD_FRAMES:
        self.holds += not cut_short
        self.hold_start, self.rest_until = None, frame + 200
    if self.hold_start is None:
      if frame < self.rest_until or self.holds >= self.MAX_HOLDS:
        return 0
      self.hold_start = frame
    self.hold_frame = frame
    return 3  # Buttons.GAP_DIST


# The camera gets the driver's own +/-/GAP press first; openpilot's set speed / bars follow up to ~60 ms later, so a sync
# press in between is one extra step. A long GAP press (driving mode) or CruiseGapLevels 2/3 change openpilot's bars
# without the camera following one-to-one. Syncing resumes only after 1 s without any driver button press.
SYNC_DRIVER_HOLD_FRAMES = 100
# A long GAP press switches openpilot's driving mode, but the camera's stock SCC would switch to its driving style with
# it (CameraGapSync). The camera gets only the first 0.5 s of the press, which it takes as a short one.
GAP_FORWARD_FRAMES = 50
# A different sync button (GAP after +/-, or +/- after GAP) starts only 0.3 s after the last sync press. The camera reads
# a press on release (its gap changed 83-90 ms after release on the Ioniq 5 PE), so two different buttons back to back
# without a released frame could merge or drop one.
SYNC_SWITCH_FRAMES = 30


class CameraSync:
  """Decides the CameraSetSpeedSync / CameraGapSync button for the camera bus each frame (0 = no press).

  Used only from the engaged branch of create_ccnc_messages after the keep-alive branches, i.e. while the camera's stock
  SCC already cruises. Every gate below only removes presses; none adds one. When a gate is not met the frame carries
  the driver's own buttons unchanged.
    - no driver button press in the last SYNC_DRIVER_HOLD_FRAMES (note_driver is called on every button frame).
    - CS.ACCMode == 1 only (the camera's stock SCC state): 2 = gas override, where a press sets VSetDis to the current
      speed; 3 = not a plain active state, so it is not touched; 0/4 are handled by the keep-alive branch before.
    - 0 < VSetDis < 255 (255 = MAIN off / no valid set speed) and a set cruise speed (0 < vCruiseCluster < 255).
    - moving (vEgo > 3 m/s), like the keep-alive pulses: a stock + press at standstill is a RESUME from hold.
    - set speed first, gap after: while the set speed sync is busy the gap waits.
    - SYNC_SWITCH_FRAMES between two different sync buttons, so +/- and GAP never follow each other without a release."""

  def __init__(self):
    self.speed, self.gap = CameraSetSpeedSync(), CameraGapSync()
    self.driver_frame = -SYNC_DRIVER_HOLD_FRAMES - 1
    self.gap_press_frame = None
    self.last_button, self.last_frame = 0, -SYNC_SWITCH_FRAMES - 1

  def note_driver(self, frame, driver_pressed):
    if driver_pressed:
      self.driver_frame = frame

  def driver_button(self, button, frame):
    """The driver's CRUISE_BUTTONS as the camera may see it: a GAP press ends after GAP_FORWARD_FRAMES."""
    if button != 3:  # Buttons.GAP_DIST
      self.gap_press_frame = None
      return button
    if self.gap_press_frame is None:
      self.gap_press_frame = frame
    return button if frame - self.gap_press_frame < GAP_FORWARD_FRAMES else 0

  def button(self, CS, hud_control, frame):
    scc = CS.scc_control
    set_kph = CS.out.vCruiseCluster
    if (scc is None or frame - self.driver_frame <= SYNC_DRIVER_HOLD_FRAMES or CS.ACCMode != 1 or
        not 0 < scc["VSetDis"] < 255 or not 0 < set_kph < 255 or CS.out.vEgo <= 3.):
      return 0
    recent = frame - self.last_frame <= SYNC_SWITCH_FRAMES
    if not (recent and self.last_button == 3):
      kph_to_unit = 1. if CS.is_metric else CV.KPH_TO_MPH
      button = self.speed.button(set_kph * kph_to_unit, scc["VSetDis"], frame, CS.out.vEgoCluster * CV.MS_TO_KPH * kph_to_unit)
      if button or self.speed.busy:
        return self._sent(button, frame)
    if recent and self.last_button in (1, 2):
      return 0
    return self._sent(self.gap.button(hud_control.leadDistanceBars, scc["DISTANCE_SETTING"], frame), frame)

  def _sent(self, button, frame):
    if button:
      self.last_button, self.last_frame = button, frame
    return button


def create_ccnc_messages(CP, packer, CAN, frame, CC, CS, hud_control,
                         disp_angle, left_lane_warning, right_lane_warning,
                         corner_radar_cutin, enable_corner_radar, stopping, canfd_debug, *, cruise_buttons_msg=None):
  ret = []

  md = CS.MD
  if not hasattr(create_ccnc_messages, '_lane_line_check') or frame % 100 == 0:
    create_ccnc_messages._lane_line_check = Params().get_int("LaneLineCheck")
  if not hasattr(create_ccnc_messages, '_camera_sync'):
    create_ccnc_messages._camera_sync = CameraSync()
  lane_line_check = create_ccnc_messages._lane_line_check
  desire, lane_changing = _get_desire_and_lane_changing(md)
  # The ADRV blink hold has its own end (lane_change_blink_hold.py): it follows the model's >0.9 lane change desire,
  # with the FSM only bridging the start. lane_changing above still marks the whole lane change for the warnings.
  if not hasattr(create_ccnc_messages, '_blink_hold'):
    create_ccnc_messages._blink_hold = LaneChangeBlinkHold()
  blink_hold_changing = create_ccnc_messages._blink_hold.update(md)

  if CP.flags & HyundaiFlags.CAMERA_SCC.value:
    # 💡 [추가] 순정 MAIN 활성화 발동 조건 체크 (GitHub 변경점 반영)
    keep_stock_scc_main = (
      getattr(CP, "openpilotLongitudinalControl", False) and enable_corner_radar > 0
      and CS.scc_control is not None and CS.lfahda_cluster is not None
      and CS.out.canValid and CS.out.gearShifter == "drive"
      and math.isfinite(CS.out.vEgo) and CS.out.vEgo > 3. and not CS.out.brakePressed and not longitudinal_interlock_active(CS)
    )

    HDA_CntrlModSta = 0
    HDA_LFA_SymSta = 0
    if CS.lfahda_cluster is not None:
      HDA_CntrlModSta = CS.lfahda_cluster["HDA_CntrlModSta"]
      HDA_LFA_SymSta = CS.lfahda_cluster["HDA_LFA_SymSta"]

    if frame % 2 == 0:
      if cruise_buttons_msg is not None:
        values = copy.copy(cruise_buttons_msg)

        # 💡 물리적 버튼 입력 감지 (운전자 조작 우선권 보장)
        driver_pressed = (values.get("LFA_BTN", 0) != 0 or values.get("CRUISE_BUTTONS", 0) != 0
                          or values.get("ADAPTIVE_CRUISE_MAIN_BTN", 0) != 0
                          or values.get("NORMAL_CRUISE_MAIN_BTN", 0) != 0)
        create_ccnc_messages._camera_sync.note_driver(frame, driver_pressed)
        if "CRUISE_BUTTONS" in values:
          values["CRUISE_BUTTONS"] = create_ccnc_messages._camera_sync.driver_button(values["CRUISE_BUTTONS"], frame)

        # ▼▼▼ [유지] 운전자가 누른 LFA 버튼 신호를 차량이 모르게 0으로 숨김 (코너 레이더 리셋 방지) ▼▼▼
        if "LFA_BTN" in values and values["LFA_BTN"] == 1:
            values["LFA_BTN"] = 0
        # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

        if HDA_LFA_SymSta == 0 and 0 < frame % 200 < 12:
          values["LFA_BTN"] = 1

        # 💡 [핵심 수정] CC.enabled(제어 중)이거나 keep_stock_scc_main(대기 중 유지)일 때 MAIN을 켬
        # AutoHold / parking brake interlock: no automatic MAIN / SET / sync press while the car is held.
        if (CC.enabled or keep_stock_scc_main) and not longitudinal_interlock_active(CS):
          if not CS.MainMode_ACC:
            # 운전자가 직접 버튼을 누르지 않은 상태에서만 가짜 MAIN 신호 송신
            if not driver_pressed and 10 < frame % 200 <= 16 and CS.out.vEgo > 3.:
              values["ADAPTIVE_CRUISE_MAIN_BTN"] = 1
          # 💡 CC.enabled 안전장치: 속도 설정(SET)이나 재출발 조작은 실제 제어 중일 때만 허용
          elif CC.enabled and CS.ACCMode in [0, 4]:
            if 10 < frame % 200 <= 16 and CS.out.vEgo > 3.:
              values["CRUISE_BUTTONS"] = 2
          elif CC.enabled and CS.scc_control is not None and CS.scc_control["InfoDisplay"] == 4:
            if 10 < frame % 30 <= 16 and not stopping:
              values["CRUISE_BUTTONS"] = 2
          # Camera SCC set speed / gap sync: the camera's stock VSetDis and gap follow openpilot's, so a device
          # drop-out hands the car the same speed and gap (CameraSync).
          elif CC.enabled and (sync_button := create_ccnc_messages._camera_sync.button(CS, hud_control, frame)):
            values["CRUISE_BUTTONS"] = sync_button
          # 아래 주석처리, 고속도로 크루즈시 옆두부 10초 주기로 꺼졌다 켜짐
          #else:
            #if CS.adrv_0x1ea is not None and CS.adrv_0x1ea["HDA_MODE2"] == 0: # if corner radar is disabled, send main btn
              #if 10 < frame % 1000 <= 16 and CS.out.vEgo > 3:
                #values["ADAPTIVE_CRUISE_MAIN_BTN"] = 1

        ret.append(packer.make_can_msg(CS.cruise_btns_msg_canfd, CAN.CAM, values))

    # --- 0x161/0x200/0x1ea/0x162 (frame%5) ---
    if frame % 5 == 0:
      lat_active = CC.latActive

      if CS.adrv_0x161 is not None:
        main_enabled = CS.out.cruiseState.available
        cruise_enabled = CC.enabled
        lat_enabled = CS.out.latEnabled
        nav_active = hud_control.activeCarrot > 1

        # hdpuse carrot
        hdp_use = int(Params().get("HDPuse") or 0)
        hdp_active = False
        if hdp_use == 1:
          hdp_active = cruise_enabled and nav_active
        elif hdp_use == 2:
          hdp_active = cruise_enabled
        # hdpuse carrot

        values = copy.copy(CS.adrv_0x161)
        rx_counter = values.pop("COUNTER", None)
        values["SETSPEED"] = (6 if hdp_active else 3 if cruise_enabled else 1) if main_enabled else 0
        values["SETSPEED_HUD"] = (5 if hdp_active else 3 if cruise_enabled else 1) if main_enabled else 0

        set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)
        values["vSetDis"] = int(set_speed_in_units + 0.5)
        values["DISTANCE"] = 4 if hdp_active else hud_control.leadDistanceBars
        values["DISTANCE_LEAD"] = 2 if cruise_enabled and hud_control.leadVisible else 1 if main_enabled and hud_control.leadVisible else 0
        values["DISTANCE_CAR"] = 3 if hdp_active else 2 if cruise_enabled else 1 if main_enabled else 0
        values["DISTANCE_SPACING"] = 5 if hdp_active else 1 if cruise_enabled else 0
        values["TARGET"] = 1 if main_enabled else 0
        values["TARGET_DISTANCE"] = int(hud_control.leadDistance)

        values["BACKGROUND"] = 6 if CS.paddle_button_prev > 0 else 1 if cruise_enabled else 3 if lat_active else 7
        values["CENTERLINE"] = 1 if HDA_CntrlModSta > 0 else 0
        values["CAR_CIRCLE"] = 2 if hdp_active else 1 if cruise_enabled else 0

        values["NAV_ICON"] = 2 if nav_active else 0
        values["HDA_ICON"] = 5 if hdp_active else 2 if cruise_enabled else 1 if main_enabled else 0
        values["LFA_ICON"] = 5 if hdp_active else 2 if lat_active else 1 if lat_enabled else 0
        values["LKA_ICON"] = 4 if lat_active else 3 if lat_enabled else 0
        values["FCA_ALT_ICON"] = 0

        if values["ALERTS_2"] in [1, 2, 5, 6, 10, 21, 22]:
          values["ALERTS_2"] = 0
          values["DAW_ICON"] = 0

        if values["ALERTS_1"] == 0: # alerts가 있으면 사운드도 같이 나옴
          values["SOUNDS_1"] = 0
          values["SOUNDS_2"] = 0
          values["SOUNDS_4"] = 0

        if values["ALERTS_3"] in [3, 4, 11, 12, 13, 14, 17, 19, 26, 7, 8, 9, 10]: # hide gap distance msg.(11,12,13,14)
          values["ALERTS_3"] = 0
          values["SOUNDS_3"] = 0

        if values["ALERTS_5"] in [1, 2, 3, 4, 5]:
          values["ALERTS_5"] = 0

        if values["ALERTS_5"] in [11] and CS.softHoldActive == 0:
          values["ALERTS_5"] = 0

        # curvature 표시(0x161쪽 기존 로직 유지)
        curvature = round(CS.out.steeringAngleDeg / 3)
        values["LANELINE_CURVATURE"] = (min(abs(curvature), 15) + (-1 if curvature < 0 else 0)) if lat_active else 0
        values["LANELINE_CURVATURE_DIRECTION"] = 1 if curvature < 0 and lat_active else 0

        # 위험 경고 로직 전부 삭제, 보이면 무조건 2, 안 보이면 0
        # 아래코드 작동 안함, 차선색 표현에 한계가 있는듯
        values["LANELINE_LEFT"] = 1
        values["LANELINE_RIGHT"] = 1

        values["LCA_LEFT_ARROW"] = 2 if CS.out.leftBlinker else 0
        values["LCA_RIGHT_ARROW"] = 2 if CS.out.rightBlinker else 0

        values["LCA_LEFT_ICON"] = 1 if CS.out.leftBlindspot else 2
        values["LCA_RIGHT_ICON"] = 1 if CS.out.rightBlindspot else 2

        values["LANE_LEFT"] = 1 if desire in (1, 3) else 0
        values["LANE_RIGHT"] = 1 if desire in (2, 4) else 0

        ret.append(packer.make_can_msg("ADRV_0x161", CAN.ECAN, values, rx_counter = rx_counter))

      if CS.adrv_0x200 is not None:
        values = copy.copy(CS.adrv_0x200)
        rx_counter = values.pop("COUNTER", None)
        values["TauGapSet"] = hud_control.leadDistanceBars
        ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values, rx_counter = rx_counter))

      if CS.adrv_0x1ea is not None:
        values = copy.copy(CS.adrv_0x1ea)
        rx_counter = values.pop("COUNTER", None)

        # ==========================================================
        # ▼ [차선 변경 불가 알림] 실선 감지(10번) & BSD 장애물 감지(1번)
        # ==========================================================
        alc_msg = 0
        v_ego_kph = CS.out.vEgo * CV.MS_TO_KPH

        # 1. 차선 변경 시작 여부 판단 (오픈파일럿 제어 or 모델 예측)
        is_changing_lane = (desire in (3, 4)) or (lane_changing in (3, 4))

        # 2. 실선 감지 (계기판 주황색 라인 연동)
        left_raw = getattr(CS.out, 'leftLaneLine', 0)
        right_raw = getattr(CS.out, 'rightLaneLine', 0)

        if lane_line_check >= 1:
            left_solid = (left_raw % 10) not in (0, 5)
            right_solid = (right_raw % 10) not in (0, 5)
        else:
            left_solid = left_raw >= 20
            right_solid = right_raw >= 20

        # 3. 전측방/후측방 종합 위험 판단 (BSD 감지)
        danger_left = CS.out.leftBlindspot or left_lane_warning
        danger_right = CS.out.rightBlindspot or right_lane_warning

        is_only_left_blinker = CS.out.leftBlinker and not CS.out.rightBlinker
        is_only_right_blinker = CS.out.rightBlinker and not CS.out.leftBlinker

        # ==========================================================
        # ▼ [깜빡이 세션 관리] (핵심 수정)
        # 차선 변경이 한 번이라도 시작되면, 깜빡이가 꺼질 때까지 경고를 영구 차단!
        # ==========================================================
        if not hasattr(create_ccnc_messages, '_blinker_timer'):
            create_ccnc_messages._blinker_timer = 0
            create_ccnc_messages._lever_max_level = 0
            create_ccnc_messages._lane_changed_this_session = False

        current_lever = getattr(CS.out, 'blinkerLever', 0)

        if is_only_left_blinker or is_only_right_blinker:
            if is_changing_lane:
                # 💡 차선 변경이 시작됨 -> 이번 깜빡이 세션에서는 경고 완전 차단 기록
                create_ccnc_messages._lane_changed_this_session = True
                create_ccnc_messages._blinker_timer = 0
            elif not create_ccnc_messages._lane_changed_this_session:
                # 💡 차선 변경 시작 전일 때만 타이머 증가
                create_ccnc_messages._blinker_timer += 5
                if current_lever > create_ccnc_messages._lever_max_level:
                    create_ccnc_messages._lever_max_level = current_lever
        else:
            # 💡 깜빡이가 꺼지면 다음 차선 변경을 위해 모든 상태 초기화
            create_ccnc_messages._blinker_timer = 0
            create_ccnc_messages._lever_max_level = 0
            create_ccnc_messages._lane_changed_this_session = False

        # 💡 타이머가 30프레임(0.3초) 이상이고, 1단계(살짝 누름)이며,
        # "아직 차선 변경을 안 했을 때"만 경고가 유효함!
        blinker_valid = (create_ccnc_messages._blinker_timer >= 30) and \
                        (create_ccnc_messages._lever_max_level == 1) and \
                        not create_ccnc_messages._lane_changed_this_session

        # 4. 팝업 및 경고 조건 판단 (25km/h 이상, 조건 충족 시에만)
        if v_ego_kph >= 25.0 and blinker_valid:
            if is_only_left_blinker:
                if danger_left:
                    alc_msg = 1   # BSD/장애물 감지
                elif left_solid:
                    alc_msg = 10  # 실선 감지
            elif is_only_right_blinker:
                if danger_right:
                    alc_msg = 1   # BSD/장애물 감지
                elif right_solid:
                    alc_msg = 10  # 실선 감지

        values['AUTOLANECHANGE_MSG'] = alc_msg

        # Hand off the pending one-touch extension to FSM-based lane-change
        # hold with no probability threshold gap. Stale model and disengaged
        # lateral control must never sustain a software hold request.
        blocked_hold = getattr(CS, 'blocked_blinker_hold', 0)
        normal_hold = blink_hold_changing if lat_active and getattr(CS, 'MD_valid', True) else 0
        values['LEFT_BLINK_HOLD'] = 1 if normal_hold == 3 or (normal_hold == 0 and blocked_hold == 1) else 0
        values['RIGHT_BLINK_HOLD'] = 1 if normal_hold == 4 or (normal_hold == 0 and blocked_hold == 2) else 0

        # BSD 위험 경고(HDA_MODE2=2) 역시 차선 변경 전 경고 유효 상태에서만 띄움
        bsd_warning_active = blinker_valid and (
                             (is_only_left_blinker and danger_left) or
                             (is_only_right_blinker and danger_right)
                             )

        if corner_radar_cutin:
          values['HDA_MODE2'] = 4
        else:
          values['HDA_MODE2'] = 1

        _make_ccnc_values(
          values, CS, lat_active, frame, hud_control,
          lane_line=True,
          corner_radar=True,
          desire=desire,
          blink_pairs=[('LR_DETECT', 'LR_DETECT_DISTANCE'),
                       ('RR_DETECT', 'RR_DETECT_DISTANCE')],
          blink_t=1.0
        )

        ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values, rx_counter = rx_counter))

      if CS.ccnc_0x162 is not None:
        values = copy.copy(CS.ccnc_0x162)

        if hud_control.leadDistance > 0:
          values["FF_DISTANCE"] = hud_control.leadDistance
          ff_type = 3 if hud_control.leadRadar == 1 else 3 #13을 3으로 수정, 13이 꼬깔콘 인듯
          values["FF_DETECT"] = ff_type if hud_control.leadRelSpeed > -0.1 else ff_type + 1

        _make_ccnc_values(
          values, CS, lat_active, frame, hud_control,
          lane_line=False,
          corner_radar=True,
          desire=0,
          # 필요하면 162도 깜빡임 적용(원래 코드처럼 LR/RR만)
          blink_pairs=[('LR_DETECT', 'LR_DETECT_DISTANCE'),
                       ('RR_DETECT', 'RR_DETECT_DISTANCE')],
          blink_t=1.0
        )

        if (left_lane_warning and not CS.out.leftBlinker) or (right_lane_warning and not CS.out.rightBlinker):
          values["VIBRATE"] = 1

        if canfd_debug > 0:
          values["FAULT_LSS"] = 0
          values["FAULT_DAS"] = 0

        ret.append(packer.make_can_msg("CCNC_0x162", CAN.ECAN, values))

    # --- NEW_MSG_4B9 (corner radar keep-alive?) ---
    if enable_corner_radar > 0:
      if HDA_CntrlModSta == 0:
        if frame % 500 in [10, 20, 30]:
          values = {
            'BYTE_1': 0,
            'BYTE_2': 0,
            'BYTE_3': 0x80,
            'BYTE_4': 0x8A,
            'BYTE_5': 0x32,
            'BYTE_6': 0x30,
            'BYTE_7': 0x01,
            'BYTE_8': 0x00,
          }
          ret.append(packer.make_can_msg("NEW_MSG_4B9", CAN.CAM, values))
        elif frame % 500 in [40, 50, 60]:
          values = {
            'BYTE_1': 0xff,
            'BYTE_2': 0xff,
            'BYTE_3': 0xff,
            'BYTE_4': 0xff,
            'BYTE_5': 0xff,
            'BYTE_6': 0xff,
            'BYTE_7': 0xff,
            'BYTE_8': 0xff,
          }
          ret.append(packer.make_can_msg("NEW_MSG_4B9", CAN.CAM, values))

      if False:  # canfd_debug > 1 and frame % 20 == 0:
        if CS.hda_info_4a3 is not None:
          values = copy.copy(CS.hda_info_4a3)
          values["LinkClass"] = 1
          values["SPEED_LIMIT"] = 100
          ret.append(packer.make_can_msg("HDA_INFO_4A3", CAN.CAM, values))

  return ret
