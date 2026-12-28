import time
from enum import Enum
import os

from openpilot.cereal import log
from openpilot.common.params import Params
import numpy as np
from openpilot.common.realtime import DT_MDL
from openpilot.common.constants import CV
from openpilot.common.filter_simple import MyMovingAverage
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.controls.lib.overtake_accel import overtake_accel_limit
from openpilot.selfdrive.carrot.radar_motion.lane_change_gap import LaneChangeGapPlan, LaneChangeGapTracker

EventName = log.OnroadEvent.EventName
LaneChangeState = log.LaneChangeState

class XState(Enum):
  lead = 0
  cruise = 1
  e2eCruise = 2
  e2eStop = 3
  e2ePrepare = 4
  e2eStopped = 5
  e2eStopPrepare = 6

  def __str__(self):
    return self.name

class DrivingMode(Enum):
  Eco = 1
  Safe = 2
  Normal = 3
  High = 4
  Auto = 5  # ▼ [추가] 5번 자동 모드 정의

  def __str__(self):
    return self.name

class TrafficState(Enum):
  off = 0
  red = 1
  green = 2

  def __str__(self):
    return self.name

A_CRUISE_MAX_BP_CARROT = [0., 10 * CV.KPH_TO_MS, 40 * CV.KPH_TO_MS, 60 * CV.KPH_TO_MS, 80 * CV.KPH_TO_MS, 110 * CV.KPH_TO_MS, 140 * CV.KPH_TO_MS]

class CarrotPlanner:
  def __init__(self, signal_assist=None, start_guard=None, stop_prepare=None):
    # SignalAssistMode defaults OFF; injected helpers support offline comparison.
    self._signal_injected = any(helper is not None for helper in (signal_assist, start_guard, stop_prepare))
    self._signal_feature_active = self._signal_injected
    self.signal_assist = signal_assist
    self._signal_runtime = None
    if signal_assist is None:
      from openpilot.selfdrive.carrot.signal_assist_runtime import SignalAssistRuntime
      runtime = SignalAssistRuntime()
      if runtime.assist is not None:
        self._signal_runtime = runtime
        self.signal_assist = runtime.assist
    self.signal_decision = None
    from openpilot.selfdrive.carrot.signal_start_guard import SignalStartRuntime
    self._start_runtime = SignalStartRuntime() if start_guard is None else None
    self.start_guard = start_guard if start_guard is not None else self._start_runtime.guard
    self.start_decision = None
    from openpilot.selfdrive.carrot.signal_stop_prepare_runtime import SignalPrepareRuntime
    self._prepare_runtime = SignalPrepareRuntime() if stop_prepare is None else None
    self.stop_prepare = stop_prepare if stop_prepare is not None else self._prepare_runtime.prepare
    self.prepare_decision = None
    self.prepare_control_active = False
    self.signal_detection_suspended = False
    self.signal_observation_color = 0
    self.signal_green_active = False
    self.signal_lead_present = False
    self._signal_stop_owned = False
    self._navi_signal_assist = None
    self._navi_signal_runtime = None
    self.navi_signal_decision = None
    self._navi_stop_owned = False
    self._navi_prepare_active = False
    self._navi_prepare_alert_time = -float('inf')
    self._navi_prepare_context = None
    self._navi_notice_red = None
    self.params = Params()
    self.params_count = 0
    self.frame = 0

    # [추가] 새로운 앞차 1회성 알림 및 끼어들기 감지를 위한 상태 변수
    self.lead_alerted = False
    self.lead_lost_count = 0
    self.lead_detect_count = 0  # 앞차를 인식한 시간을 재는 타이머
    self.prev_lead_dist = 250.0   # 이전 앞차와의 거리 (끼어들기 감지용)
    self.prev_lead_status = False # 이전 앞차 인식 여부 (끼어들기 감지용)

    #self.log = ""

    #self.aChangeCost = 200
    #self.aChangeCostStart = 40
    #self.tFollowSpeedAdd = 0.0
    #self.tFollowSpeedAddM = 0.0
    #self.tFollowLeadCarSpeed = 0.0
    #self.tFollowLeadCarAccel = 0.0
    #self.lo_timer = 0
    #self.v_ego_prev = 0.0

    self.trafficState = TrafficState.off
    self.xStopFilter = MyMovingAverage(3)
    self.xStopFilter2 = MyMovingAverage(15)
    self.vFilter = MyMovingAverage(10)
    #self.t_follow_prev = self.get_T_FOLLOW()
    self.stop_distance = 6.0
    self.fakeCruiseDistance = 0.0
    self.xState = XState.cruise
    self.xStop = 0.0
    self.actual_stop_distance = 0.0
    #self.debugLongText = ""
    self.stopping_count = 0
    self.traffic_starting_count = 0
    self.user_stop_distance = -1

    self.t_follow_last = 1.5
    # ms-xy1.0: carrot-wip c909ac3bc/2dac67cc4 lane-change gap guard.
    self.lane_change_active = False
    self.lane_change_gap = LaneChangeGapPlan()
    self._lane_change_tracker = LaneChangeGapTracker()
    self._lane_change_model_ns = 0

    self.startSignCount = 0
    self.stopSignCount = 0

    self.stop_distance = 6.0
    self.trafficStopDistanceAdjust = 2.5 #params.get_float("TrafficStopDistanceAdjust") / 100.
    self.comfortBrake = 2.4
    self.comfort_brake = self.comfortBrake

    self.soft_hold_active = 0
    self.events = Events()
    self.myDrivingMode = DrivingMode(self.params.get_int("MyDrivingMode"))
    self.myDrivingMode_last = self.myDrivingMode
    self.myDrivingMode_disable_auto = False
    self.myEcoModeFactor = 0.9
    self.mySafeModeFactor = 0.8
    self.myHighModeFactor = 1.2
    self.drivingModeDetector = DrivingModeDetector()
    self.mySafeFactor = 1.0

    self.tFollowGap1 = 1.1
    self.tFollowGap2 = 1.3
    self.tFollowGap3 = 1.45
    self.tFollowGap4 = 1.6

    self.dynamicTFollow = 0.0
    self.dynamicTFollowLC = 0.0
    # EnableSpeedTF (ajouatom 방식)
    self.enableSpeedTF = 0
    self.tFollowDecelBoost = 0.0
    self.personality = 1

    self.cruiseMaxVals0 = 1.6
    self.cruiseMaxVals1 = 1.6
    self.cruiseMaxVals2 = 1.2
    self.cruiseMaxVals3 = 1.0
    self.cruiseMaxVals4 = 0.8
    self.cruiseMaxVals5 = 0.7
    self.cruiseMaxVals6 = 0.6

    self.aChangeCostStarting = 10.0

    self.trafficLightDetectMode = 2 # 0: None, 1:Stop, 2:Stop&Go
    self.trafficState_carrot = 0
    self.carrot_stay_stop = False

    self.eco_over_speed = 2
    self.eco_target_speed = 0

    self.autoNaviSpeedDecelRate = 1.5

    self.desireState = 0.0
    self.desireStateCount = 0
    self.jerk_factor = 1.0
    self.jerk_factor_apply = 1.0

    self.j_lead_factor = 0.0

    self.activeCarrot = 0
    self.xDistToTurn = 0
    self.atcType = ""
    self.atc_active = False

    self._stop_x_rl = None
    self.last_event_time = 0.0

  def _params_update(self):
    self.frame += 1
    self.params_count += 1
    if self.params_count % 10 == 0:
      myDrivingMode = DrivingMode(self.params.get_int("MyDrivingMode"))
      if myDrivingMode != self.myDrivingMode_last:
        self.myDrivingMode_disable_auto = True
      self.myDrivingMode_last = myDrivingMode

      self.myDrivingModeAuto = self.params.get_int("MyDrivingModeAuto")
      if self.myDrivingModeAuto > 0 and not self.myDrivingMode_disable_auto:
        self.myDrivingMode = self.drivingModeDetector.get_mode()
      else:
        self.myDrivingMode = myDrivingMode

    if self.params_count == 10:
      self.myHighModeFactor = 1.2 #float(self.params.get_int("MyHighModeFactor")) / 100.

      # 당근맨 앱에 설정된 TrafficLightDetectMode 값을 먼저 읽어옵니다.
      app_traffic_mode = self.params.get_int("TrafficLightDetectMode")

      # 현재 주행 모드에 따라 신호등 감지 모드를 결정합니다.
      if self.myDrivingMode == DrivingMode.Normal:
        # 3번 일반모드일 경우 신호등 감지 모드를 0으로 강제합니다.
        self.trafficLightDetectMode = 0
      elif self.myDrivingMode == DrivingMode.Auto:
        # 5번 오토모드일 경우 당근맨 앱의 설정을 그대로 따릅니다.
        self.trafficLightDetectMode = app_traffic_mode
      else:
        # 그 외 모드(Eco, Safe, High)의 경우에도 기본적으로 앱 설정을 따르도록 합니다.
        self.trafficLightDetectMode = app_traffic_mode
    elif self.params_count == 20:
      self.tFollowGap1 = self.params.get_float("TFollowGap1") / 100.
      self.tFollowGap2 = self.params.get_float("TFollowGap2") / 100.
      self.tFollowGap3 = self.params.get_float("TFollowGap3") / 100.
      self.tFollowGap4 = self.params.get_float("TFollowGap4") / 100.
      self.dynamicTFollow = self.params.get_float("DynamicTFollow") / 100.
      self.dynamicTFollowLC = self.params.get_float("DynamicTFollowLC") / 100.
      self.enableSpeedTF = self.params.get_int("EnableSpeedTF")
      self.tFollowDecelBoost = self.params.get_float("TFollowDecelBoost") / 100.
    elif self.params_count == 30:
      self.cruiseMaxVals0 = self.params.get_float("CruiseMaxVals0") / 100.
      self.cruiseMaxVals1 = self.params.get_float("CruiseMaxVals1") / 100.
      self.cruiseMaxVals2 = self.params.get_float("CruiseMaxVals2") / 100.
      self.cruiseMaxVals3 = self.params.get_float("CruiseMaxVals3") / 100.
      self.cruiseMaxVals4 = self.params.get_float("CruiseMaxVals4") / 100.
      self.cruiseMaxVals5 = self.params.get_float("CruiseMaxVals5") / 100.
      self.cruiseMaxVals6 = self.params.get_float("CruiseMaxVals6") / 100.
    elif self.params_count == 40:
      self.stop_distance = self.params.get_float("StopDistanceCarrot") / 100.
      self.j_lead_factor = self.params.get_float("JLeadFactor3") / 100.
      self.eco_over_speed = self.params.get_int("CruiseEcoControl")
      self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
      self.aChangeCostStarting = self.params.get_float("AChangeCostStarting")
      self.trafficStopDistanceAdjust = self.params.get_float("TrafficStopDistanceAdjust") / 100.
    elif self.params_count >= 100:

      self.params_count = 0

  def get_carrot_accel(self, v_ego, overtake_gain=1.0):
    """Cruise acceleration limit from CruiseMaxVals0..6; overtake_gain > 1 while the automatic overtake is overtaking
    (overtake_accel.py: up to 1.5x the configured value, never above ACCEL_MAX)."""
    cruiseMaxVals = [
      self.cruiseMaxVals0,
      self.cruiseMaxVals1,
      self.cruiseMaxVals2,
      self.cruiseMaxVals3,
      self.cruiseMaxVals4,
      self.cruiseMaxVals5,
      self.cruiseMaxVals6,
    ]
    factor = self.myHighModeFactor if self.myDrivingMode == DrivingMode.High else self.mySafeFactor
    return overtake_accel_limit(float(np.interp(v_ego, A_CRUISE_MAX_BP_CARROT, cruiseMaxVals)), factor, overtake_gain)

  def _get_base_t_follow(self, personality, v_ego):
    if self.enableSpeedTF < 0:
      TF_SPEED_BPS = {
        -1: [0, 30, 60, 90],
        -2: [0, 40, 80, 120],
        -3: [0, 50, 100, 150],
      }

      v_kph = v_ego * CV.MS_TO_KPH
      bp = TF_SPEED_BPS.get(self.enableSpeedTF, [0, 30, 60, 90])

      tf_base = float(np.interp(
        v_kph,
        bp,
        [self.tFollowGap1, self.tFollowGap2, self.tFollowGap3, self.tFollowGap4]
      ))

      self.jerk_factor = float(np.interp(v_kph, bp, [1.0, 0.7, 0.5, 0.5]))

      if personality == log.LongitudinalPersonality.moreRelaxed:
        tf_base *= 2.0
      elif personality == log.LongitudinalPersonality.relaxed:
        tf_base *= 1.6
      elif personality == log.LongitudinalPersonality.standard:
        tf_base *= 1.3
      elif personality == log.LongitudinalPersonality.aggressive:
        tf_base *= 1.0
      else:
        raise NotImplementedError("Longitudinal personality not supported")

    else:
      if personality == log.LongitudinalPersonality.moreRelaxed:
        self.jerk_factor = 1.0
        tf_base = self.tFollowGap4
      elif personality == log.LongitudinalPersonality.relaxed:
        self.jerk_factor = 1.0
        tf_base = self.tFollowGap3
      elif personality == log.LongitudinalPersonality.standard:
        self.jerk_factor = 1.0 if self.myDrivingMode == DrivingMode.Safe else 0.7
        tf_base = self.tFollowGap2
      elif personality == log.LongitudinalPersonality.aggressive:
        self.jerk_factor = 1.0 if self.myDrivingMode == DrivingMode.Safe else 0.5
        tf_base = self.tFollowGap1
      else:
        raise NotImplementedError("Longitudinal personality not supported")

    return float(tf_base)


  def _apply_speed_t_follow_scale(self, tf_base, v_ego):
    tf_target = float(tf_base)

    # enableSpeedTF > 0:
    # 저속에서는 차간거리 축소, 고속으로 갈수록 원래값으로 복귀
    if self.enableSpeedTF > 0:
      reduce = self.enableSpeedTF * 0.01
      s = float(np.clip(v_ego * CV.MS_TO_KPH / 100.0, 0.0, 1.0))
      scale = (1.0 - reduce) + reduce * s
      tf_target *= scale

    return float(tf_target)


  def _apply_decel_hold_and_boost_t_follow(self, tf_target, a_ego):
    if not hasattr(self, "_tf_applied") or self._tf_applied <= 0.0:
      self._tf_applied = float(tf_target)

    DECEL_HOLD_A = -0.2  # m/s^2

    # 감속 중에는 t_follow 축소를 막음
    if a_ego <= DECEL_HOLD_A and tf_target < self._tf_applied:
      tf_held = float(self._tf_applied)
    else:
      tf_held = float(tf_target)

    # 감속 중에는 속도 감소로 실제 거리 여유가 줄 수 있으므로 약간 추가 확보
    # a_ego = -0.2 부근에서는 거의 0, 더 강한 감속일수록 boost 증가
    decel_boost = float(np.interp(a_ego, [-2.5, -1.0, -0.2, 0.0],
                                  [0.25, 0.12, 0.02, 0.0]))

    return float(tf_held + decel_boost * self.tFollowDecelBoost)


  def _clip_t_follow(self, t_follow):
    tf_min = float(min(self.tFollowGap1, self.tFollowGap2, self.tFollowGap3, self.tFollowGap4))
    tf_max = float(max(self.tFollowGap1, self.tFollowGap2, self.tFollowGap3, self.tFollowGap4))
    return float(np.clip(t_follow, max(0.3, tf_min), tf_max))

  def get_T_FOLLOW(self, personality=log.LongitudinalPersonality.standard, v_ego=0.0, a_ego=0.0):
    tf_base = self._get_base_t_follow(personality, v_ego)
    tf_target = self._apply_speed_t_follow_scale(tf_base, v_ego)
    tf_adjusted = self._apply_decel_hold_and_boost_t_follow(tf_target, a_ego)
    tf_safe = float(tf_adjusted * self.mySafeFactor)
    tf_final = self._clip_t_follow(tf_safe)
    self._tf_applied = float(tf_final)
    return self.apply_t_follow(tf_final)


  def _update_model_desire(self, sm):
    meta = sm['modelV2'].meta
    carState = sm['carState']
    self.lane_change_active = meta.laneChangeState in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)

    if meta.laneChangeState == LaneChangeState.laneChangeStarting:
      self.desireState = meta.desireState[3] if carState.leftBlinker else meta.desireState[4]
      self.desireStateCount += 1
    else:
      self.desireState = 0.0
      self.desireStateCount = 0

    self._update_lane_change_gap(sm)

  def _update_lane_change_gap(self, sm):
    # Measured lateral clearance of the old primary (model path, yaw rate, radar)
    # decides whether any departure credit is allowed during a lane change.
    state, model, radar = sm['carState'], sm['modelV2'], sm['radarState']
    signal = state.leftBlinker != state.rightBlinker
    direction = ((-1 if state.leftBlinker else 1) if signal else self._lane_change_tracker.direction) if self.lane_change_active else 0
    valid = False
    if direction != 0:  # outside a lane change no message timing is read
      now_ns = int(sm.logMonoTime['modelV2'])
      valid = all(sm.valid[key] and sm.alive[key] for key in ('carState', 'modelV2', 'radarState'))
      valid = valid and abs(now_ns - int(sm.logMonoTime['radarState'])) <= 200_000_000
    if not valid or direction == 0:
      self._lane_change_tracker.reset()
      self.lane_change_gap = LaneChangeGapPlan(active=self.lane_change_active, reason='invalid-input' if self.lane_change_active else 'inactive')
      self._lane_change_model_ns = 0
      return
    if now_ns == self._lane_change_model_ns:
      return  # fast radar must not count the same model/pose twice
    self._lane_change_model_ns = now_ns
    pose = sm['livePose']
    angular = pose.angularVelocityDevice
    pose_valid = (sm.valid['livePose'] and sm.alive['livePose'] and pose.inputsOK and pose.sensorsOK and angular.valid
                  and abs(now_ns - int(sm.logMonoTime['livePose'])) <= 150_000_000)
    self.lane_change_gap = self._lane_change_tracker.update(
      now=now_ns * 1e-9, direction=direction, v_ego=float(state.vEgo),
      yaw_rate=float(angular.z) if pose_valid else float('nan'),
      path_t=tuple(model.position.t), path_x=tuple(model.position.x), path_y=tuple(model.position.y),
      primary=radar.leadOne, secondary=radar.leadTwo,
      blindspot=not signal or bool(state.leftBlindspot if direction == -1 else state.rightBlindspot), valid=valid,
    )


  def dynamic_t_follow(self, t_follow, lead, desired_follow_distance, prev_a):
    self.jerk_factor_apply = self.jerk_factor

    # ms-xy1.0: carrot-wip c909ac3bc. A lane change keeps the baseline TF and jerk cost
    # for every obstacle; only the measured departure credit in MPC may relax the old primary.
    if self.lane_change_active:
      return self.apply_t_follow(t_follow, 0.0)

    # 일반 lead follow: lead.jLead 기반 동적 조절
    if lead.status and self.dynamicTFollow > 0.0:
      # lead.jLead < 0 : 앞차가 감속 방향으로 변함 -> 차간거리 증가
      # lead.jLead > 0 : 앞차가 가속 방향으로 변함 -> 차간거리 감소
      t_follow += np.interp(lead.jLead, [-3.0, -0.5, 0.5, 2.0], [1.0, 0.0, 0.0, -1.0]) * self.dynamicTFollow

      # 앞차가 풀어주는 상황에서는 jerk factor 약간 낮춰서 더 민첩하게
      if lead.jLead > 0.2:
        self.jerk_factor_apply = self.jerk_factor * 0.5

      t_follow = np.clip(t_follow, 0.3, 2.0)

    return self.apply_t_follow(t_follow, 0.0)


  def apply_t_follow(self, t_follow, adjust_t_follow=0.0):
    # t_follow가 급격히 증가하면 목표거리도 급격히 증가하여 강한 감속을 유도할 수 있으므로
    # 증가 방향만 천천히 반영
    if t_follow > self.t_follow_last:
      t_follow = min(t_follow, self.t_follow_last + 0.1 * DT_MDL)

    self.t_follow_last = float(t_follow)
    return float(t_follow + adjust_t_follow)

  def update_stop_dist(self, stop_x):
    stop_x = self.xStopFilter.process(stop_x, median = True)
    stop_x = self.xStopFilter2.process(stop_x)
    return stop_x

  def check_model_stopping(self, v_cruise, v, v_ego, a_ego, model_x, y, d_rel):
    v_ego_kph = v_ego * CV.MS_TO_KPH
    model_v = self.vFilter.process(v[-1])
    startSign = model_v > 5.0 or model_v > (v[0] + 2)

    if v_ego_kph < 1.0:
      stopSign = model_x < 20.0 and model_v < 10.0
    elif v_ego_kph < 82.0:
      stopSign = (model_x < d_rel - 3.0 and
                  model_x < np.interp(v[0] * 3.6, [60, 80], [120.0, 150]) and
                  ((model_v < 3.0) or (model_v < v[0] * 0.7)) and
                  abs(y[-1]) < 5.0)
      # 정상주행중 감속하는 경우(카메라 감속등), 오감지가 많음.
      # 회생감속시:v_cruise=0에는 신호호감지하도록함.
      if v_cruise != 0 and (self.xState == XState.e2eCruise and a_ego < -1.0):
        stopSign = False
    else:
      stopSign = False

    # self.stopSignCount = (
    #   self.stopSignCount + 1
    #   if (
    #     stopSign
    #     and (
    #       model_x > get_safe_obstacle_distance(
    #         v_ego,
    #         t_follow=0,
    #         comfort_brake=COMFORT_BRAKE,
    #         stop_distance=-1.0,
    #       )
    #     )
    #   )
    #   else 0
    # )
    self.stopSignCount = self.stopSignCount + 1 if stopSign else 0
    self.startSignCount = self.startSignCount + 1 if startSign and not stopSign else 0

    if self.stopSignCount * DT_MDL > 0.0:
      self.trafficState = TrafficState.red
    elif self.startSignCount * DT_MDL > 0.2:
      self.trafficState = TrafficState.green
    else:
      self.trafficState = TrafficState.off

  def _update_carrot_man(self, sm, v_ego_kph, v_cruise_kph):
    atc_active = False
    if sm.alive['carrotMan']:
      carrot_man = sm['carrotMan']
      traffic_state = 0 if self.signal_detection_suspended else carrot_man.trafficState
      atc_turn_left = carrot_man.atcType in ["turn left", "atc left"]
      trigger_start = self.carrot_stay_stop = False
      if atc_turn_left or sm['carState'].leftBlinker:
        if self.trafficState_carrot == 1 and traffic_state == 3: # red -> left triggered
          trigger_start = True
        elif traffic_state in [1, 2]:
          self.carrot_stay_stop = True
      elif self.trafficState_carrot == 1 and traffic_state == 2:  # red -> green triggered
        trigger_start = True
      else:
        trigger_start = False
      self.trafficState_carrot = traffic_state

      if trigger_start:
        if self.soft_hold_active > 0:
          self.add_signal_event(EventName.trafficSignChanged)
        elif self.xState in [XState.e2eStop, XState.e2eStopped]:
          self.xState = XState.e2eCruise
          self.traffic_starting_count = 10.0 / DT_MDL

      self.activeCarrot = carrot_man.activeCarrot
      self.xDistToTurn = carrot_man.xDistToTurn
      atc_active = self.activeCarrot > 1 and 0 < self.xDistToTurn < 100
      self.atcType = carrot_man.atcType

      # carrotMan is on-demand. Do not retain a MODEL cap if its publisher stalls.
      if (getattr(carrot_man, "desiredSource", "") != "MODEL" or
          (sm.valid['carrotMan'] and 0 <= time.monotonic() - sm.recv_time['carrotMan'] <= 0.25)):
        v_cruise_kph = min(v_cruise_kph, carrot_man.desiredSpeed)

    return v_cruise_kph, atc_active

  def cruise_eco_control(self, v_ego_kph, v_cruise_kph):
    v_cruise_kph_apply = v_cruise_kph
    if self.eco_over_speed > 0:
      if self.eco_target_speed > 0:
        if self.eco_target_speed < v_cruise_kph:
          self.eco_target_speed = v_cruise_kph
        elif self.eco_target_speed > v_cruise_kph:
          self.eco_target_speed = 0
      elif self.eco_target_speed == 0 and v_ego_kph + 3 < v_cruise_kph and v_cruise_kph > 20.0:  # 주행중 속도가 떨어지면 다시 크루즈연비제어 시작.
        self.eco_target_speed = v_cruise_kph

      if self.eco_target_speed != 0:  ## 크루즈 연비 제어모드 작동중일때: 연비제어 종료지점
        if v_ego_kph > self.eco_target_speed: # 설정속도를 초과하면..
          self.eco_target_speed = 0
        else:
          v_cruise_kph_apply = self.eco_target_speed + self.eco_over_speed  # + 설정 속도로 설정함.
    else:
      self.eco_target_speed = 0

    return v_cruise_kph_apply

  def add_event(self, event_name):
    now = time.time()
    if now - self.last_event_time > 5.0:
      self.events.add(event_name)
      self.last_event_time = now

  def add_signal_event(self, event_name, *, immediate=False):
    # A lead at any distance mutes signal notices, independently of control.
    if self._signal_feature_active and self.signal_lead_present:
      return
    if immediate:
      self.events.add(event_name)
    else:
      self.add_event(event_name)

  def _notify_stopped_navi_green(self, cs, navi, assist_mode, allowed, suspended):
    # Alert-only: never feed a navigation-only standstill release into trafficState.
    # Require a continuous stopped, same-movement red -> confirmed green observation.
    key = getattr(self._navi_signal_assist, 'key', None)
    eligible = (assist_mode in (3, 4) and allowed and not suspended
                and cs.standstill and abs(cs.vEgo) <= .3 and str(cs.gearShifter) == 'drive'
                and not cs.gasPressed and not self.signal_lead_present
                and navi is not None and navi.available and navi.direction_verified
                and navi.distance_valid and 0 <= navi.distance_m <= 70
                and key is not None)
    if not eligible:
      self._navi_notice_red = None
      return
    anchor = self._navi_notice_red
    if anchor is not None and (anchor[0] != key or abs(anchor[1] - navi.distance_m) > 5):
      self._navi_notice_red = anchor = None
    if not navi.confirmed:
      return
    if navi.color in ('red', 'yellow'):
      if anchor is None:
        self._navi_notice_red = (key, navi.distance_m)
    elif navi.color == 'green':
      self._navi_notice_red = None
      if anchor is not None and EventName.trafficSignChanged not in self.events.names:
        self.add_signal_event(EventName.trafficSignChanged, immediate=True)
    else:
      self._navi_notice_red = None

  @staticmethod
  def _navi_motion_turning(sm, now):
    """Independent motion gate; a missing camera color observation is harmless."""
    try:
      if not (sm.seen['livePose'] and sm.valid['livePose'] and sm.alive['livePose']
              and 0 <= now-sm.recv_time['livePose'] <= .2):
        return True
      pose = sm['livePose']
      angular = pose.angularVelocityDevice
      values = np.asarray([angular.x, angular.y, angular.z])
      std = np.asarray([angular.xStd, angular.yStd, angular.zStd])
      healthy = (pose.inputsOK and pose.posenetOK and pose.sensorsOK and angular.valid
                 and np.isfinite(values).all() and np.isfinite(std).all() and (std >= 0).all())
      # Norm is independent of mounting/calibration axes. It keeps the turn
      # exclusion without requiring the color detector's camera geometry.
      return not (healthy and np.linalg.norm(values) <= np.deg2rad(1.5)
                  and np.linalg.norm(std) <= np.deg2rad(2.0))
    except (AttributeError, KeyError, TypeError, ValueError):
      return True

  def _update_navi_signal(self, sm, assist_mode, allowed, suspended, lead_in_stop_range,
                          navi_observation, navi_context):
    if self._navi_signal_assist is None:
      if assist_mode not in (3, 4):
        self.navi_signal_decision = None
        self._navi_prepare_context = None
        return None
      from openpilot.selfdrive.carrot.navi_signal_assist import NaviSignalAssist, NaviSignalRuntime
      self._navi_signal_assist = NaviSignalAssist()
      self._navi_signal_runtime = NaviSignalRuntime()
    cs = sm['carState']
    if navi_context is None:
      navi_observation, source_valid, received_s, now = self._navi_signal_runtime.read(assist_mode)
      try:
        services = ('carState', 'modelV2', 'radarState', 'selfdriveState', 'carControl')
        vehicle_valid = all(sm.seen[s] and sm.valid[s] and sm.alive[s]
                            and 0 <= now-sm.recv_time[s] <= .25 for s in services)
        vehicle_valid = vehicle_valid and cs.canValid
        enabled = sm['selfdriveState'].enabled and sm['carControl'].longActive
      except (AttributeError, KeyError, TypeError, ValueError):
        vehicle_valid = enabled = False
      navi_context = dict(now=now, valid=source_valid and vehicle_valid, received_s=received_s,
                          enabled=enabled, drive=str(cs.gearShifter) == 'drive',
                          turning=self._navi_motion_turning(sm, now))
    context = navi_context
    self._navi_prepare_context = context
    full_left = getattr(cs, 'blinkerLever', 0) == 2 and cs.leftBlinker and not cs.rightBlinker
    direction = 'LEFT' if full_left else 'STRAIGHT'
    # A one-touch lane-change input does not select the protected-left signal.
    turning = bool((cs.leftBlinker and cs.rightBlinker)
                   or (getattr(cs, 'blinkerLever', 0) == 2 and cs.rightBlinker)
                   or (self.atcType in ('turn left', 'turn right') and not full_left))
    self.navi_signal_decision = self._navi_signal_assist.update(
      context['now'], navi_observation, mode=assist_mode,
      valid=context['valid'], received_s=context['received_s'],
      # Mode 4 reads navigation reference even with cruise disengaged. The helper
      # has no auxiliary veto/preparation path; guarded model correction is below.
      enabled=(context['enabled'] and allowed and not suspended) if assist_mode == 3 else True,
      drive=context['drive'],
      speed=cs.vEgo, gas=cs.gasPressed, brake=cs.brakePressed, turning=turning,
      direction=direction,
      departure=not lead_in_stop_range and (self.trafficState == TrafficState.green
        or sm['radarState'].leadOne.status or self.xState not in (XState.e2eStop, XState.e2eStopped)))
    return self.navi_signal_decision

  def update(self, sm, v_cruise_kph, mode, *, signal_observation=None, signal_context=None,
             start_observation=None, start_context=None, prepare_observation=None, prepare_context=None,
             navi_observation=None, navi_context=None):
    from openpilot.selfdrive.carrot.signal_mode import signal_mode
    from openpilot.selfdrive.carrot.signal_road_policy import signal_detection_suspended
    from openpilot.selfdrive.carrot.signal_assist import departed_signal_stop
    assist_mode = signal_mode()
    # Mode 4 keeps navigation reference/model correction without auxiliary camera/stop logic.
    self._signal_feature_active = self._signal_injected or assist_mode in (1, 2, 3)
    suspended = self._signal_feature_active and signal_detection_suspended(sm)
    if suspended != self.signal_detection_suspended:
      self.vFilter = MyMovingAverage(10)
      self.stopSignCount = self.startSignCount = 0
    self.signal_detection_suspended = suspended
    if suspended and sm['carState'].softHoldActive == 0 and self.user_stop_distance < 0:
      if self.xState in (XState.e2eStop, XState.e2eStopped, XState.e2ePrepare, XState.e2eStopPrepare):
        self.xState = XState.e2eCruise
        self.actual_stop_distance = 0.0
        self.stopping_count = 0
    self._params_update()
    self._update_model_desire(sm)

    self.events = Events()

    # AUTO(5) -> NORM(3) by gap-button long press: play the existing
    # tici_disengaged.wav through EventName.audio0 -> longDisengaged.
    # Give this transition priority over a pending auto speed-change chime.
    auto_mode_off_file = "/dev/shm/carrot_auto_mode_off"
    speed_change_file = "/dev/shm/carrot_prompt"
    remote_locked_file = "/dev/shm/carrot_remote_locked"  # bluetooth/daemon.py: a remote locked by too many presses
    if os.path.isfile(auto_mode_off_file):
      self.events.add(EventName.audio0)
      try:
        os.remove(auto_mode_off_file)
      except OSError:
        pass
      # Do not immediately play a stale mode-5 speed-change bell after exit.
      try:
        os.remove(speed_change_file)
      except FileNotFoundError:
        pass
    elif os.path.isfile(speed_change_file):
      self.events.add(EventName.audio10)
      try:
        os.remove(speed_change_file)
      except OSError:
        pass
    if os.path.isfile(remote_locked_file):
      self.events.add(EventName.bluetoothRemoteLocked)
      try:
        os.remove(remote_locked_file)
      except OSError:
        pass

    carstate = sm['carState']
    vCluRatio = carstate.vCluRatio
    #controlsState = sm['controlsState']
    radarstate = sm['radarState']
    self.signal_lead_present = bool(radarstate.leadOne.status)
    model = sm['modelV2']

    #self.soft_hold_active = sm['carControl'].hudControl.softHoldActive # carrot 1
    self.soft_hold_active = sm['carState'].softHoldActive # carrot 2

    self.comfort_brake = self.comfortBrake

    v_ego = carstate.vEgo
    a_ego = carstate.aEgo
    v_ego_kph = v_ego * CV.MS_TO_KPH
    v_ego_cluster = carstate.vEgoCluster
    v_ego_cluster_kph = v_ego_cluster * CV.MS_TO_KPH

    # Both auxiliary guards may have injected e2eStopped on the previous cycle.
    # Retiring their latch must retire that injected state too, before the normal
    # model/lead state machine runs again. Explicit driver holds retain ownership.
    if self.xState != XState.e2eStopped:
      self._signal_stop_owned = False
    departed_hold = departed_signal_stop(v_ego) and (
      self._signal_stop_owned
      or (self.start_guard is not None and self.start_guard.hold)
      or (self.signal_assist is not None and self.signal_assist.hold))
    if (departed_hold and self.xState == XState.e2eStopped
        and self.soft_hold_active == 0 and self.user_stop_distance < 0 and not self.carrot_stay_stop):
      self.xState = XState.e2eCruise
      self.actual_stop_distance = 0.0
      self.stopping_count = 0
      self._signal_stop_owned = False

    leadOne = radarstate.leadOne
    self.mySafeFactor = 1.0
    if self.myDrivingMode == DrivingMode.Eco: # eco
      self.mySafeFactor = self.myEcoModeFactor
    elif self.myDrivingMode == DrivingMode.Safe: #safe
      self.mySafeFactor = self.mySafeModeFactor


    self.drivingModeDetector.update_data(carstate, leadOne)

    # ms-xy1.0: carrot-wip red-light slow-roll hold. While a red stop rolls to the line below 3 m/s, a green/off frame
    # does not end it. In a night drive log the model planned "go" 2 m before a red stop line and the car accelerated
    # 1.4 -> 10 km/h. Once stopped (e2eStopped) a green starts the car as before.
    stop_hold = self.xState == XState.e2eStop and v_ego < 3.0

    v_cruise_kph = self.cruise_eco_control(v_ego_cluster_kph, v_cruise_kph)
    v_cruise_kph, atc_active = self._update_carrot_man(sm, v_ego_kph, v_cruise_kph)

    #if atc_active and not self.atc_active and self.xState not in [XState.e2eStop, XState.e2eStopped, XState.lead]:
    #  if self.atcType in ["turn left", "turn right", "atc left", "atc right"]:
    #    self.xState = XState.e2ePrepare
    self.atc_active = atc_active

    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if vCluRatio > 0.5:
      v_cruise *= vCluRatio

    x = model.position.x
    y = model.position.y
    v = model.velocity.x

    self.fakeCruiseDistance = 0.0
    lead_detected = radarstate.leadOne.status # & radarstate.leadOne.radar
    is_cruising = carstate.cruiseState.enabled # 크루즈 작동 여부 확인

    # ▼ [추가] 이전 프레임의 가속도를 불러와서 순간 감속률(Jerk) 계산 ▼
    prev_a = getattr(self, 'a_ego_prev', a_ego)
    jerk = a_ego - prev_a  # 음수면 감속이 갑자기 깊어짐을 의미

    # [수정] 앞차 최초 인식 + 끼어들기 감지 알림 로직 통합 (심플하고 완벽하게!)
    if lead_detected:
      current_lead_dist = radarstate.leadOne.dRel

      # =========================================================
      # 1. 상태 리셋: 새로운 차 인식 OR 거리가 5m 이상 훅 줄어들 때(끼어들기)
      # =========================================================
      is_new_lead = not self.prev_lead_status
      is_cut_in = self.prev_lead_status and (self.prev_lead_dist - current_lead_dist) > 5.0

      if is_new_lead or is_cut_in:
        # 잡다한 예외(브레이크 등) 다 지우고, 무조건 타이머와 도장을 초기화!
        self.lead_alerted = False
        self.lead_detect_count = 0
      # =========================================================

      # 다음 프레임 비교를 위해 저장
      self.prev_lead_dist = current_lead_dist
      self.prev_lead_status = True

      self.lead_lost_count = 0
      self.lead_detect_count += 1  # 앞차를 인식한 시간 카운트 시작

      # 2. 최초 인식/끼어들기 후 0.2초 이내 "감속률 급증" 알림
      if not self.lead_alerted:

        # 조건: 크루즈 중 + 🚫내가 브레이크 안 밟음 + 감속(a_ego < -0.5) + 제동이 훅 들어갈 때(jerk < -0.05)
        if is_cruising and not carstate.brakePressed and a_ego < -0.5 and jerk < -0.05 and self.lead_detect_count <= 20:

         # self.events.add(EventName.audio9)
          self.lead_alerted = True # 알림 도장 쾅!

        # 감속률 증가 없이 0.2초가 평화롭게 지나갔다면 기회 박탈
        elif self.lead_detect_count > 20:
          self.lead_alerted = True

    else:
      self.prev_lead_dist = 250.0
      self.prev_lead_status = False

      # 앞차를 완전히 놓쳤을 때 (깜빡임 방지를 위해 1초 대기 후 초기화)
      self.lead_lost_count += 1
      if self.lead_lost_count > 100:
        self.lead_alerted = False
        self.lead_detect_count = 0  # 새로운 차를 위해 타이머 초기화

    # ▼ [추가] 다음 프레임의 Jerk 계산을 위해 현재 가속도 업데이트 ▼
    self.a_ego_prev = a_ego

    self.xStop = self.update_stop_dist(x[31])

    stop_model_x_raw = self.xStop

    if self._stop_x_rl is None:
      self._stop_x_rl = stop_model_x_raw
    else:
      max_close = v_ego * DT_MDL + 0.5
      if stop_model_x_raw > self._stop_x_rl:
        self._stop_x_rl = stop_model_x_raw
      else:
        self._stop_x_rl = max(self._stop_x_rl - max_close, stop_model_x_raw)

    stop_model_x = self._stop_x_rl
    stop_model_x_rl = self._stop_x_rl

    lead_in_stop_range = (lead_detected and np.isfinite(radarstate.leadOne.dRel)
                          and radarstate.leadOne.dRel > 0 and np.isfinite(stop_model_x_raw)
                          and (radarstate.leadOne.dRel - stop_model_x_raw) < 2.0)

    trafficState_last = self.trafficState
    #self.check_model_stopping(v, v_ego, self.xStop, y)
    if suspended:
      self.trafficState = TrafficState.off
      self.stopSignCount = self.startSignCount = 0
    else:
      self.check_model_stopping(v_cruise, v, v_ego, a_ego, x[-1], y, radarstate.leadOne.dRel if lead_detected else 1000)

    if self.myDrivingMode == DrivingMode.High or self.trafficLightDetectMode == 0:
      self.trafficState = TrafficState.off
    if abs(carstate.steeringAngleDeg) > 20:
      self.trafficState = TrafficState.off

    # Keep the branch's existing driving-mode and steering restrictions.
    traffic_control_allowed = (self.myDrivingMode != DrivingMode.High and self.trafficLightDetectMode != 0
                               and abs(carstate.steeringAngleDeg) <= 20)
    navi = self._update_navi_signal(sm, assist_mode, traffic_control_allowed, suspended,
                                    lead_in_stop_range, navi_observation, navi_context)
    # Without active route guidance, mode 3 accepts NAV recognition like mode 4
    # but never creates navigation-owned auxiliary stop/prepare actions.
    nav_reference_only = bool(self._navi_signal_assist is not None
                              and self._navi_signal_assist.reference_only)
    # Modes 3 & 4: 70:30 is categorical navigation/Comma priority, NOT a
    # calibrated probability. Fresh confirmed navigation plus locally matched
    # STRAIGHT/LEFT movement is eligible irrespective of distance or a missing
    # distance_m. This only changes classification: nav RED/YELLOW vetoes Comma
    # GREEN to UNKNOWN, without creating a navigation-only braking target.
    # A nav GREEN may release a rolling MODEL-owned red/unknown stop only with
    # model/nav stop-line agreement and independent motion safety checks.
    # A latched LEFT lever with a confirmed protected-LEFT green is eligible
    # for that same rolling release; never a standstill, obstacle, driver/camera
    # hold, active physical turn, or unverified movement.
    self.mode4_signal_vote = None  # Shared 3/4 vote; keep name for existing telemetry/tests.
    if assist_mode in (3, 4):
      from openpilot.selfdrive.carrot.navi_signal_assist import mode4_weighted_signal
      nav_distance = navi.distance_m if navi is not None and navi.distance_valid else -1
      model_distance_agrees = (
        np.isfinite(stop_model_x_rl) and 0. <= stop_model_x_rl <= 70.
        and nav_distance >= 0 and abs(float(nav_distance) - stop_model_x_rl) <= 20.)
      # Permit the matched protected-LEFT green signal to take the same
      # verified *rolling* green path as STRAIGHT. A fully latched LEFT stalk
      # is required; one-touch lane changes and right turns must not qualify.
      # This signal selection alone does not verify the physical intersection.
      protected_left_green = (
        navi is not None and navi.available and navi.confirmed
        and navi.color == 'green' and navi.direction_verified
        and getattr(carstate, 'blinkerLever', 0) == 2
        and carstate.leftBlinker and not carstate.rightBlinker)
      movement_allows_green_release = (
        not (carstate.leftBlinker or carstate.rightBlinker)
        or protected_left_green)
      rolling_green_release = (
        # Recognition remains available even if vehicle control is disabled;
        # only the safety-gated physical stop release needs control permission.
        traffic_control_allowed and not suspended and
        # No fixed driving-speed window. Keep explicit standstill and all
        # physical stop-line, motion, pedal, lead and red-hold interlocks.
        not carstate.standstill
        # Missing or unhealthy pose is not evidence that the vehicle is going straight.
        and self._navi_prepare_context is not None and self._navi_prepare_context.get('turning') is False
        and self.xState in (XState.e2eStop, XState.e2eCruise)
        and model_distance_agrees and not (lead_detected or radarstate.leadTwo.status)
        and not (carstate.brakePressed or carstate.gasPressed)
        and movement_allows_green_release
        and self.soft_hold_active == 0 and self.user_stop_distance < 0
        and not self.carrot_stay_stop and not self._signal_stop_owned
        and not self._navi_stop_owned
        and not (self.start_guard is not None and self.start_guard.hold)
        and not (self.signal_assist is not None and self.signal_assist.hold))
      self.mode4_signal_vote = mode4_weighted_signal(
        self.trafficState.name, navi, allow_green_release=rolling_green_release)
      if self.mode4_signal_vote.eligible and traffic_control_allowed and not suspended:
        self.trafficState = TrafficState[self.mode4_signal_vote.safe_state]
    start_hold = False
    camera_start_hold = False
    self.signal_observation_color = 0
    self.signal_green_active = False
    if self.start_guard is not None:
      if start_context is None and self._start_runtime is not None:
        start_observation, start_context = self._start_runtime.read(sm)
      context = start_context or {'now': time.monotonic(), 'enabled': False, 'valid': False, 'drive': False}
      from openpilot.selfdrive.carrot.signal_start_guard import observation_color
      self.signal_observation_color = observation_color(
        start_observation, context['now'], enabled=context['enabled'] and not suspended and assist_mode != 4,
        valid=context['valid'], drive=context['drive'])
      self.start_decision = self.start_guard.update(
        context['now'], start_observation,
        enabled=context['enabled'] and not suspended and traffic_control_allowed and assist_mode != 4,
        valid=context['valid'],
        drive=context['drive'], gas=carstate.gasPressed, speed=v_ego,
        departure=self.trafficState == TrafficState.green or lead_detected or
                  self.xState not in (XState.e2eStop, XState.e2eStopped))
      camera_start_hold = self.start_decision.hold
      if navi is not None:
        from dataclasses import replace
        if navi.available:
          self.signal_observation_color = {'red': 1, 'yellow': 3, 'green': 2}.get(navi.color, 0)
          if navi.color != 'green' and not nav_reference_only:
            self.start_decision = replace(self.start_decision, green_confirmed=False, released=False)
        if navi.hold:
          self.start_decision = replace(self.start_decision, hold=True,
                                        warn=self.start_decision.warn or navi.warn,
                                        green_confirmed=False, released=False, reason='navigation_stop')
      if lead_in_stop_range and self.start_decision.hold:
        from dataclasses import replace
        self.start_guard.warned = False  # no refusal was emitted while following
        # Preserve red memory during stop/creep only. The guard retires it above
        # that scope, so lead loss after departure cannot resurrect this stop.
        self.start_decision = replace(self.start_decision, hold=False, warn=False,
                                      released=False, green_confirmed=False, reason='lead_follow')
      start_hold = self.start_decision.hold
      # A fresh transition from the same previously red signal supplies the
      # normal green input. It does not set acceleration or bypass driver holds.
      if (getattr(self.start_decision, 'green_confirmed', False) and v_ego < 5/3.6
          and self.xState in (XState.e2eStop, XState.e2eStopped, XState.e2eCruise)
          and self.soft_hold_active == 0 and not self.carrot_stay_stop and self.user_stop_distance < 0
          and not (carstate.brakePressed or carstate.gasPressed or carstate.leftBlinker or carstate.rightBlinker)
          and self.trafficLightDetectMode == 2 and self.myDrivingMode != DrivingMode.High):
        self.trafficState = TrafficState.green
        self.signal_green_active = True
        if (self.start_decision.released and self.xState == XState.e2eStopped
            and getattr(carstate, 'standstill', False) and abs(v_ego) < .1):
          # The stopped red guard already confirmed >=700ms of fresh green.
          # Do not add its repeatedly rearmed 0.5s stop timer after release.
          self.stopping_count = 0
      if self.start_decision.warn:
        # Bypass unrelated navigation-event cooldown. refuse.wav plays once.
        self.add_signal_event(EventName.audioRefuse, immediate=True)
      if self._start_runtime is not None:
        self._start_runtime.record(self.start_decision, v_ego, stop_model_x_rl)

    # Mode 4 publishes the fresh navigation color for the display ring, separately
    # from the guarded model correction above and without auxiliary stop control.
    if assist_mode == 4 and navi is not None and navi.available:
      self.signal_observation_color = {'red': 1, 'yellow': 3, 'green': 2}.get(navi.color, 0)

    signal_hold = False
    if self.signal_assist is not None:
      if signal_context is None and self._signal_runtime is not None:
        signal_observation, signal_context = self._signal_runtime.read(sm)
      context = signal_context or {'now': time.monotonic(), 'enabled': False, 'valid': False, 'drive': False}
      self.signal_decision = self.signal_assist.update(
        context['now'], signal_observation,
        enabled=context['enabled'] and not suspended and traffic_control_allowed and assist_mode != 4,
        valid=context['valid'], drive=context['drive'],
        gas=carstate.gasPressed, speed=v_ego, model_distance=stop_model_x_rl,
        model_y=y[-1], comfort_brake=self.comfortBrake, lead=lead_detected,
        entry_allowed=abs(carstate.steeringAngleDeg) <= 20 and self.traffic_starting_count == 0,
        turning=carstate.leftBlinker or carstate.rightBlinker)
      if lead_in_stop_range:
        from dataclasses import replace
        self.signal_decision = replace(self.signal_decision, hold=False, red_sign=False,
                                       released=False, reason='lead_follow')
      signal_hold = self.signal_decision.hold
      if self.signal_decision.red_sign:
        self.trafficState = TrafficState.red
      if self._signal_runtime is not None:
        self._signal_runtime.record(self.signal_decision, v_ego, stop_model_x_rl)

    navi_hold = navi is not None and navi.hold and not lead_in_stop_range
    if (navi_hold and not camera_start_hold and not signal_hold
        and self.xState not in (XState.e2eStop, XState.e2eStopped)):
      self._navi_stop_owned = True
    if self._navi_stop_owned and not navi_hold:
      self._navi_stop_owned = False
      # Only retire the stop injected by this source. Navigation green never
      # overrides an existing model/camera red, soft hold, or driver's stop.
      if (not (start_hold or signal_hold) and self.trafficState != TrafficState.red
          and self.xState == XState.e2eStopped and self.soft_hold_active == 0
          and self.user_stop_distance < 0 and not self.carrot_stay_stop):
        self.xState = XState.e2eCruise
        self.actual_stop_distance = 0.0
        self.stopping_count = 0
        self._signal_stop_owned = False

    guards_disabled = (self.start_decision is None or self.start_decision.reason == 'disabled') and (
      self.signal_decision is None or self.signal_decision.reason == 'disabled')
    if (self._signal_stop_owned and not (signal_hold or start_hold) and guards_disabled
        and self.xState == XState.e2eStopped and self.soft_hold_active == 0
        and self.user_stop_distance < 0 and not self.carrot_stay_stop):
      self.xState = XState.e2eCruise
      self.actual_stop_distance = 0.0
      self.stopping_count = 0
      self._signal_stop_owned = False

    #self.update_user_control()
    if carstate.gasPressed or carstate.brakePressed:
      self.user_stop_distance = -1

    if signal_hold or start_hold:
      self._signal_stop_owned = True
      # Outside the existing lead-follow boundary, unknown retains the veto.
      # Radar obstacles remain in MPC, including during the lead exception.
      self.xState = XState.e2eStopped
      self.actual_stop_distance = 0.0
      stop_model_x = 0.0
      self.stopping_count = max(self.stopping_count, 0.5 / DT_MDL)
      v_cruise = 0.0
      if start_hold:
        self.trafficState = TrafficState.red
    elif self.soft_hold_active > 0:
      self._signal_stop_owned = False
      self.xState = XState.e2eStopped
      # ▼ 수정 1: 소프트 홀드 중일 때, 기어가 D일 때만 알림
      if trafficState_last in [TrafficState.off, TrafficState.red] and self.trafficState == TrafficState.green and carstate.gearShifter == "drive":
        self.add_signal_event(EventName.trafficSignChanged)
    elif self.xState == XState.e2eStopped:
      if carstate.gasPressed:
        self.xState = XState.e2eCruise #XState.e2ePrepare
      elif lead_detected and (radarstate.leadOne.dRel - stop_model_x_raw) < 2.0:
        self.xState = XState.lead
      elif self.stopping_count == 0:
        # 1. 일단 파란불이고 좌회전 대기가 아니면 무조건 진입! (모드 1 조건 뺌)
        if self.trafficState == TrafficState.green and not self.carrot_stay_stop and not carstate.leftBlinker:

          # 2. ▼ 수정 2: e2e 정지 상태일 때, 방금 전까지 빨간불이었고 기어가 D일 때만 알림!
          if trafficState_last in [TrafficState.off, TrafficState.red] and carstate.gearShifter == "drive":
            self.add_signal_event(EventName.trafficSignChanged, immediate=True)  # 기어가 D일 때만 띵동!

          # 3. 차가 스스로 출발하는 건 '모드 1'이 아닐 때만!
          if self.trafficLightDetectMode != 1:
            self.xState = XState.e2eCruise  # 차 출발

      self.stopping_count = max(0, self.stopping_count - 1)
      v_cruise = 0
    elif self.xState == XState.e2eStop:
      self.stopping_count = 0
      if carstate.gasPressed:  # Stop detecting traffic signal for 10 seconds
        #self.xState = XState.e2ePrepare
        self.xState = XState.e2eCruise
        self.traffic_starting_count = 10.0 / DT_MDL
      elif lead_detected and (radarstate.leadOne.dRel - stop_model_x_raw) < 2.0:
        self.xState = XState.lead
      else:
        if self.trafficState == TrafficState.green and not stop_hold:
          self.add_signal_event(EventName.trafficSignGreen)
          self.xState = XState.e2eCruise
        else:
          self.comfort_brake = self.comfortBrake * 0.9
          #self.comfort_brake = COMFORT_BRAKE
          self.trafficStopAdjustRatio = np.interp(v_ego_kph, [0, 100], [1.0, 0.7])
          stop_dist = stop_model_x_rl * np.interp(stop_model_x_rl, [0, 50], [1.0, self.trafficStopAdjustRatio])  ##Ÿ  Ÿ
          if stop_hold:
            # ms-xy1.0: carrot-wip slow-roll hold. A green/off frame carries the model's go plan (~140 m) into
            # xStopFilter and _stop_x_rl for ~1 s. Track only frames that plan a stop, so the target dead-reckons
            # through them and still converges on the line.
            if self.actual_stop_distance > 10.0 and v[-1] < max(3.0, v[0] * 0.7):
              hold_x = x[31] * np.interp(x[31], [0, 50], [1.0, self.trafficStopAdjustRatio])
              self.actual_stop_distance += 0.1 * (hold_x - self.actual_stop_distance)
          elif stop_dist > 10.0: ### 10M̻϶, self.actual_stop_distance Ʈ.
            self.actual_stop_distance = stop_dist
          stop_model_x = 0
          self.fakeCruiseDistance = 0 if self.actual_stop_distance > 10.0 else 10.0
          if v_ego < 0.3:
            self.stopping_count = 0.5 / DT_MDL
            self.xState = XState.e2eStopped
    elif self.xState == XState.e2ePrepare:
      if lead_detected:
        self.xState = XState.lead
      elif self.atc_active:
        if carstate.gasPressed:
          self.xState = XState.e2eCruise
      elif v_ego_kph < 5.0 and self.trafficState != TrafficState.green and not suspended:
        self.xState = XState.e2eStop
        self.actual_stop_distance = 5.0 #2.0
      elif v_ego_kph > 5.0: # and stop_model_x > 30.0:
        self.xState = XState.e2eCruise
    else: #XState.lead, XState.cruise, XState.e2eCruise
      self.traffic_starting_count = max(0, self.traffic_starting_count - 1)
      if lead_detected:
        self.xState = XState.lead
      elif self.trafficState == TrafficState.red and abs(carstate.steeringAngleDeg) < 30 and self.traffic_starting_count == 0:
        self.add_signal_event(EventName.trafficStopping)
        self.xState = XState.e2eStop
        self.actual_stop_distance = stop_model_x_rl
      else:
        self.xState = XState.e2eCruise

    # ms-xy1.0: carrot-wip slow-roll hold keeps its stop target through off/green frames.
    if ((self.trafficState in [TrafficState.off, TrafficState.green] and not stop_hold)
        or self.xState not in [XState.e2eStop, XState.e2eStopped]):
      stop_model_x = 1000.0

    if self.user_stop_distance >= 0 and not start_hold:
      self._signal_stop_owned = False
      if suspended:
        stop_model_x = 0.0
      self.user_stop_distance = max(0, self.user_stop_distance - v_ego * DT_MDL)
      self.actual_stop_distance = self.user_stop_distance
      self.xState = XState.e2eStop if self.user_stop_distance > 0 else XState.e2eStopped

    if start_hold:
      mode = 'acc'
    elif mode == 'acc':
      mode = 'blended' if self.xState in [XState.e2ePrepare] else 'acc'

    self.comfort_brake *= self.mySafeFactor
    self.actual_stop_distance = max(0, self.actual_stop_distance - (v_ego * DT_MDL))

    if stop_model_x == 1000.0: ##  e2eCruise, leadΰ
      self.actual_stop_distance = 0.0
    elif self.actual_stop_distance > 0: ## e2eStop, e2eStoppedΰ..
      stop_model_x = 0.0

    stopping_active = self.xState not in [XState.e2eStop, XState.e2eStopped]
    if not stopping_active:
      self._stop_x_rl = stop_model_x_raw

    # self.debugLongText = (
    #   f"XState({str(self.xState)})," +
    #   f"stop_x={stop_x:.1f}," +
    #   f"stopDist={self.actual_stop_distance:.1f}," +
    #   f"Traffic={str(self.trafficState)}"
    # )
    #ȣ  self.xState.value

    stop_dist =  stop_model_x + self.actual_stop_distance
    stop_dist = max(stop_dist, 0.0)

    stopping_active = (self.xState in [XState.e2eStop, XState.e2eStopped])
    if stopping_active and stop_dist < 300.0:
      stop_dist_soft = max(stop_dist - 1.0, 0.0)
      v_soft = float(np.sqrt(max(0.0, 2.0 * self.comfort_brake * stop_dist_soft)))
      v_cruise = min(v_cruise, v_soft)

    self.v_cruise = v_cruise
    self.stop_dist = stop_dist
    self.mode = mode
    if self.stop_prepare is not None:
      from openpilot.selfdrive.carrot.signal_stop_prepare import prepare_lead_blocked
      if prepare_context is None and self._prepare_runtime is not None:
        prepare_observation, prepare_context = self._prepare_runtime.read(sm)
      context = prepare_context or {'now': time.monotonic(), 'enabled': False, 'valid': False, 'drive': False}
      self.prepare_decision = self.stop_prepare.update(
        context['now'], prepare_observation,
        enabled=context['enabled'] and not suspended and traffic_control_allowed and assist_mode != 4
                and not (navi is not None and navi.available and not nav_reference_only),
        valid=context['valid'], drive=context['drive'],
        speed=v_ego, gas=carstate.gasPressed, brake=carstate.brakePressed,
        lead=prepare_lead_blocked(radarstate),
        turning=bool(context.get('turning', True)) or carstate.leftBlinker or carstate.rightBlinker,
        model_stopping=self.xState in (XState.e2eStop, XState.e2eStopped, XState.e2ePrepare),
        entry_allowed=self.traffic_starting_count == 0 and self.user_stop_distance < 0 and mode == 'acc' and self.soft_hold_active == 0,
        geometry=context.get('geometry', lambda box: None), alignment=context.get('alignment'),
        night_geometry=context.get('night_geometry'))
      self.prepare_control_active = self.prepare_decision.active and context.get('actuate', True)
      if navi is not None and navi.available and assist_mode == 3 and not nav_reference_only:
        from openpilot.selfdrive.carrot.signal_stop_prepare import PrepareDecision
        nav_context = self._navi_prepare_context
        # This adds only mode 2's bounded preparation cap. A navigation color
        # is not a measured stop line and must not create a full-stop target.
        active = (navi.confirmed and navi.color in ('red', 'yellow')
                  and nav_context['enabled'] and nav_context['valid'] and nav_context['drive']
                  and not suspended and traffic_control_allowed
                  and not (carstate.gasPressed or carstate.brakePressed)
                  and 5/3.6 < v_ego < 82/3.6
                  and not prepare_lead_blocked(radarstate)
                  and not (nav_context.get('turning', True) or carstate.leftBlinker or carstate.rightBlinker)
                  and self.xState not in (XState.e2eStop, XState.e2eStopped, XState.e2ePrepare)
                  and self.traffic_starting_count == 0 and self.user_stop_distance < 0
                  and nav_context['now'] >= self.stop_prepare.cooldown
                  and mode == 'acc' and self.soft_hold_active == 0)
        entered = active and not self._navi_prepare_active and nav_context['now']-self._navi_prepare_alert_time >= 10.
        if entered:
          self._navi_prepare_alert_time = nav_context['now']
        self.prepare_decision = PrepareDecision(active=active, entered=entered,
          reason='navigation_prepare' if active else 'navigation_reference',
          priority='navigation_left' if (getattr(carstate, 'blinkerLever', 0) == 2
            and carstate.leftBlinker and not carstate.rightBlinker) else 'navigation_straight',
          evidence_kind='navigation')
        self.prepare_control_active = active and assist_mode == 3
        self._navi_prepare_active = active
      else:
        self._navi_prepare_active = False
      if self.prepare_control_active:
        self.xState = XState.e2eStopPrepare
      if self.prepare_decision.entered:
        self.add_signal_event(EventName.trafficSignChanged, immediate=True)
      if self._prepare_runtime is not None:
        self._prepare_runtime.record_prepare(self.prepare_decision)
    self._notify_stopped_navi_green(carstate, navi, assist_mode, traffic_control_allowed, suspended)
    #return v_cruise, stop_dist, mode

    return v_cruise_kph

class DrivingModeDetector:
    def __init__(self):
        self.congested = False

        self.counter = 0
        self.enter_needed = 5
        self.exit_needed = 5

        self.distance_threshold = 12
        self.speed_threshold = 2
        self.accel_threshold = 1.5
        self.lead_speed_exit_threshold = 35

    def update_data(self, carstate, leadOne):
      my_speed = carstate.vEgo * CV.MS_TO_KPH
      my_accel = carstate.aEgo
      lead_speed = 0
      lead_accel = 0
      distance = 200
      if leadOne.status:
        lead_speed = leadOne.vLead * CV.MS_TO_KPH
        lead_accel = leadOne.aLead
        distance = leadOne.dRel

      # ---- 진입 조건(OR로 묶기) ----
      enter = (
          (distance <= self.distance_threshold and lead_speed <= self.speed_threshold) or
          (lead_speed < 5 and lead_accel < 0.2 and my_speed > 1.0 and distance < 200)
      )

      # ---- 탈출 조건(더 보수적으로) ----
      exit_ = (
          (lead_accel > self.accel_threshold) or
          (my_speed > self.lead_speed_exit_threshold) or
          (distance >= 200)
      )

      # ---- 디바운스 로직 ----
      if enter:
        self.counter += 1
      elif exit_:
        self.counter -= 1

      if self.counter >= self.enter_needed:
        self.congested = True
        self.counter = self.enter_needed
      elif self.counter <= - self.exit_needed:
        self.congested = False
        self.counter = - self.exit_needed

    def get_mode(self):
        return DrivingMode.Safe if self.congested else DrivingMode.Normal
