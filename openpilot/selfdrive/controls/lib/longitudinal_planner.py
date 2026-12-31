#!/usr/bin/env python3
import math
import time
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import DANGER_ZONE_COST, LongitudinalMpc, N, blended_follow_danger_cost
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.cutin_predecel import (
  NoseInEase,
  apply_cutin_predecel_accel_limit,
  get_cutin_predecel_accel_limit,
)
from openpilot.selfdrive.controls.lib.far_lead_accel import MODE_PREVIEW, FarLeadAccelSuppressor, FarLeadInputs
from openpilot.selfdrive.controls.lib.preview_accel import PreviewLimiter, road_targets
from openpilot.selfdrive.controls.lib.human_like_lane_changes import HumanLikeLaneChanges
from openpilot.selfdrive.controls.lib.overtake_accel import OvertakeAccelBoost
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_speed_error, get_accel_from_plan
from openpilot.selfdrive.controls.lib.turn_accel import get_future_curvature, limit_accel_in_turns
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.selfdrive.carrot.signal_stop_prepare import PrepareAccel


LON_MPC_STEP = 0.2  # first step is 0.2s
A_CRUISE_MIN = -2.0 #-1.2
A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.5
MIN_ALLOW_THROTTLE_SPEED = 2.5
RESET_DECEL_RAMP_TIME = 2.0


def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.output_a_target = 0.0
    self.output_v_target_now = 0.0
    self.output_j_target_now = 0.0
    self.output_should_stop = False
    self._signal_prepare_accel = PrepareAccel()
    self._signal_prepare_time = None
    self._signal_prepare_previous = None
    self.signal_prepare_active = False
    self.nose_in_ease = NoseInEase()

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self.solverExecutionTime = 0.0

    self.vCluRatio = 1.0
    self.reset_decel_timer = 0
    self.reset_decel_start_a = 0.0

    self.v_cruise_kph = 0.0

    self.params = Params()
    self._human_like_lane_changes = HumanLikeLaneChanges()
    self.overtake_accel = OvertakeAccelBoost()
    self.far_lead = FarLeadAccelSuppressor(dt)
    self.preview = PreviewLimiter()

  def _update_far_lead(self, sm, carrot, v_ego, v_cruise, max_accel, reset_state, radar_state_current, overtake_gain):
    meta = sm['modelV2'].meta
    cs = sm['carState']
    inputs = FarLeadInputs(
      v_ego=v_ego, a_ego=cs.aEgo, a_desired=self.a_desired, v_cruise=v_cruise,
      steering_deg=cs.steeringAngleDeg, t_follow=self.mpc.t_follow, lead=sm['radarState'].leadOne,
      lane_change=meta.laneChangeState != log.LaneChangeState.off or bool(getattr(carrot, 'lane_change_active', False)),
      blinker=bool(cs.leftBlinker or cs.rightBlinker),
      overtaking=bool(self.overtake_accel.overtaking or overtake_gain > 1.0),
      engaged=bool(sm['carControl'].longActive and not reset_state and not cs.gasPressed and radar_state_current),
      a_target=self.output_a_target,
      comfort_brake=float(getattr(carrot, 'comfort_brake', 2.5)), stop_distance=float(getattr(carrot, 'stop_distance', 6.0)),
    )
    self.far_lead.update(inputs)
    if self.far_lead.mode == MODE_PREVIEW:
      # Blinkers/overtaking only invalidate the current-lane lead. Road constraints remain independent.
      inputs.engaged = bool(sm['carControl'].longActive and not reset_state and not cs.gasPressed
                            and not cs.brakePressed and sm.valid['carState'] and sm.alive['carState']
                            and sm.valid['modelV2'] and sm.alive['modelV2'] and self.mpc.mode == 'acc')
      self.preview.cap = self.far_lead.cap_now
      previous = self.preview.source
      limited = self.preview.update(inputs, max_accel, self.far_lead.active, road_targets(sm, v_ego), self.dt)
      if previous != self.preview.source:
        cloudlog.event("accel_preview", source=self.preview.source, previous=previous,
                       maxAccelBefore=float(max_accel), maxAccelAfter=float(limited))
      # Transfer the actual ramp to the legacy limiter for a smooth mode change.
      self.far_lead.cap_now = self.preview.cap
    else:
      if math.isfinite(self.preview.cap) or math.isfinite(self.preview.lead_cap) or self.preview.source:
        self.preview = PreviewLimiter()
      limited = self.far_lead.apply(max_accel)
    for event, fields in self.far_lead.events:
      if self.far_lead.mode == MODE_PREVIEW:
        fields['cap'] = float(limited)
      cloudlog.event("far_lead_accel", phase=event, maxAccelBefore=round(float(max_accel), 2),
                     maxAccelAfter=round(float(limited), 2), aTargetPrev=round(float(self.output_a_target), 2), **fields)
    return limited

  @staticmethod
  def parse_model(model_msg):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
      len(model_msg.velocity.x) == ModelConstants.IDX_N and
      len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x)
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x)
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))
    if len(model_msg.meta.disengagePredictions.gasPressProbs) > 1:
      throttle_prob = model_msg.meta.disengagePredictions.gasPressProbs[1]
    else:
      throttle_prob = 1.0
    return x, v, a, j, throttle_prob

  def update(self, sm, carrot):
    experimental_mode = sm['selfdriveState'].experimentalMode
    self.mpc.mode = 'blended' if experimental_mode else 'acc'

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)

    self.v_cruise_kph = carrot.update(sm, v_cruise_kph, self.mpc.mode)
    self.mpc.mode = carrot.mode
    v_cruise = self.v_cruise_kph * CV.KPH_TO_MS

    # --- [당근파일럿 V-Turn 완벽 이식: 목표 속도(v_cruise) 강제 제어] ---
    if self.mpc.mode == 'acc':
      TARGET_LAT_A = 1.9  # 당근파일럿 순정 승차감 한계치 (1.9G)

      # UI에서 설정한 커브 비율 가져오기
      try:
        curve_factor = self.params.get_int("AutoCurveSpeedFactor") * 0.01
        if curve_factor <= 0.01:
          curve_factor = 1.0
      except:
        curve_factor = 1.0

      model_msg = sm['modelV2']

      if len(model_msg.orientationRate.z) > 0 and len(model_msg.velocity.x) > 0:
        orientation_rate = np.array(model_msg.orientationRate.z)
        velocity = np.array(model_msg.velocity.x)

        # 1. 당근 오리지널 로직: 예상 횡가속도(max_pred_lat_acc)를 먼저 구함
        #    여기에 curve_factor(비율)를 곱해야 수학적으로 완벽히 동일함!
        max_pred_lat_acc = np.amax(np.abs(orientation_rate) * velocity) * curve_factor

        # 2. 곡률로 역산 (v_ego 0으로 나누기 방지)
        v_ego_safe = max(v_ego, 0.1)
        max_curve = max_pred_lat_acc / (v_ego_safe**2)

        # 3. 목표 감속 속도 계산 및 덮어쓰기
        if max_curve > 0.0001:
          # 시속 5km/h(1.38 m/s) 하한선 적용
          turn_speed_ms = max(abs(TARGET_LAT_A / max_curve)**0.5, 5.0 / 3.6)

          # 목표 속도(v_cruise)가 안전 속도(turn_speed_ms)보다 높으면 깎아내림
          v_cruise = min(v_cruise, turn_speed_ms)
    # -------------------------------------------------------------------

    vCluRatio = sm['carState'].vCluRatio
    if vCluRatio > 0.5:
      self.vCluRatio = vCluRatio
      v_cruise *= vCluRatio

    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized or carrot.soft_hold_active

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Automatic overtake: up to 1.5x the configured speed-band acceleration while overtaking (overtake_accel.py).
    model_ok = bool(sm.alive['modelV2'] and sm.valid['modelV2'])
    overtake_gain = self.overtake_accel.update(model_ok, sm['modelV2'].meta.autoOvertakeAccelState)

    if self.mpc.mode == 'acc':
      #accel_limits = [A_CRUISE_MIN, get_max_accel(v_ego)]
      if overtake_gain > 1.0:
        accel_limits = [A_CRUISE_MIN, carrot.get_carrot_accel(v_ego, overtake_gain)]
      else:
        accel_limits = [A_CRUISE_MIN, carrot.get_carrot_accel(v_ego)]
      steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['liveParameters'].angleOffsetDeg
      a_lat_max = 3.0

      # 당근파일럿은 목표 속도에서 이미 감속하므로, 여기는 가속 상한만 제한하는 '최후의 안전 보루'임.
      # ms-xy1.0: carrot-wip f9d25bc08/89cbd54f8. Cap positive acceleration with the current curvature and the
      # model's upcoming curve (reachable distance within 3 s), not only the curvature under the car.
      curvature_future = get_future_curvature(sm['modelV2'], sm['controlsState'].desiredCurvature)
      accel_limits_turns = limit_accel_in_turns(
        v_ego, curvature_future, accel_limits, a_lat_max,
        model_msg=sm['modelV2'], v_cruise=v_cruise,
        current_curvature=sm['controlsState'].curvature,
      )
    else:
      accel_limits = [ACCEL_MIN, ACCEL_MAX]
      accel_limits_turns = [ACCEL_MIN, ACCEL_MAX]

    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = np.clip(sm['carState'].aEgo, accel_limits[0], accel_limits[1])

      self.mpc.prev_a = np.full(N+1, self.a_desired) ## carrot

      self.reset_decel_timer = int(RESET_DECEL_RAMP_TIME / self.dt)
      self.reset_decel_start_a = self.a_desired

    elif self.reset_decel_timer > 0:
      ramp_steps = max(1, int(RESET_DECEL_RAMP_TIME / self.dt))
      t = float(np.clip(self.reset_decel_timer / ramp_steps, 0.0, 1.0))
      self.reset_decel_timer -= 1

      # 2초 동안 감속 하한을 현재 가속도 근처에서 원래 limit으로 천천히 복귀
      soft_min_accel = min(0.0, self.reset_decel_start_a - 0.05)
      ramped_min_accel = soft_min_accel * t + accel_limits_turns[0] * (1.0 - t)

      accel_limits_turns[0] = max(
        accel_limits_turns[0],
        min(0.0, ramped_min_accel)
      )

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    x, v, a, j, throttle_prob = self.parse_model(sm['modelV2'])
    # Don't clip at low speeds since throttle_prob doesn't account for creep
    self.allow_throttle = True #throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    if not self.allow_throttle:
      clipped_accel_coast = max(accel_coast, accel_limits_turns[0])
      clipped_accel_coast_interp = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_limits_turns[1], clipped_accel_coast])
      accel_limits_turns[1] = min(accel_limits_turns[1], clipped_accel_coast_interp)

    if force_slow_decel:
      v_cruise = 0.0
    radar_state_current = sm.all_checks(service_list=['radarState'])
    cutin_predecel_limit = (
      get_cutin_predecel_accel_limit(sm['radarState'])
      if radar_state_current and not reset_state and not sm['carState'].gasPressed
      else None
    )
    # Far slower lead: lower only the acceleration ceiling (far_lead_accel.py). Mode 0 never touches it.
    self.far_lead.read_mode(self.params)
    if self.far_lead.mode or math.isfinite(self.far_lead.cap_now):
      accel_limits_turns[1] = self._update_far_lead(sm, carrot, v_ego, v_cruise, accel_limits_turns[1],
                                                    reset_state, radar_state_current, overtake_gain)
    # clip limits, cannot init MPC outside of bounds
    accel_limits_turns[0] = min(accel_limits_turns[0], self.a_desired + 0.05)
    accel_limits_turns[1] = apply_cutin_predecel_accel_limit(
      accel_limits_turns[1], self.a_desired, cutin_predecel_limit,
    )

    blended_danger_cost = DANGER_ZONE_COST
    if (experimental_mode and self.mpc.mode == 'blended' and radar_state_current
        and prev_accel_constraint and not force_slow_decel and sm['carControl'].longActive
        and not (sm['carState'].gasPressed or sm['carState'].brakePressed)):
      blended_danger_cost = blended_follow_danger_cost(v_ego, sm['radarState'])
    self.mpc.set_weights(
      prev_accel_constraint,
      personality=sm['selfdriveState'].personality,
      # ms-xy1.0: carrot-wip c909ac3bc. No previous-cycle dynamic jerk boost on lane-change entry.
      jerk_factor=carrot.jerk_factor if getattr(carrot, 'lane_change_active', False) else carrot.jerk_factor_apply,
      a_change_cost_starting=carrot.aChangeCostStarting,
      blended_danger_cost=blended_danger_cost,
    )
    self.mpc.set_accel_limits(accel_limits_turns[0], accel_limits_turns[1])
    self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    human_lane_changes = self.params.get_bool("HumanLikeLaneChanges")
    lane_change_kwargs = {}
    # Warm the target-lane identity cache before STARTING; a toggle during an
    # ongoing maneuver cannot arm it without a preceding acquisition window.
    lane_change_eligible = bool(
      human_lane_changes and self.CP.openpilotLongitudinalControl
      and self.mpc.mode == 'acc' and not reset_state and not force_slow_decel
      and not self.output_should_stop
      and sm['carControl'].longActive and sm['carControl'].latActive
    )
    lane_change_lead = self._human_like_lane_changes.update(sm, lane_change_eligible)
    if human_lane_changes:
      lane_change_kwargs = {
        'human_lane_changes_enabled': (
          lane_change_eligible
          and sm['modelV2'].meta.laneChangeState == log.LaneChangeState.laneChangeStarting
        ),
        'lane_change_lead': lane_change_lead,
      }
    self.mpc.update(
      carrot, reset_state, sm['radarState'], v_cruise, x, v, a, j,
      personality=sm['selfdriveState'].personality,
      cutout_relief_enabled=(
        radar_state_current and not reset_state and not sm['carState'].gasPressed
        and not force_slow_decel and not self.output_should_stop
        and sm['modelV2'].meta.laneChangeState == log.LaneChangeState.off
        and not getattr(carrot, 'lane_change_active', False)
      ),
      # ms-xy1.0: carrot-wip c909ac3bc. The cut-out veto above stays; during a lane change
      # only the measured departure credit may relax the old primary (DynamicTFollowLC < 100).
      lane_change_credit_enabled=(
        radar_state_current and not reset_state and not sm['carState'].gasPressed
        and not force_slow_decel and not self.output_should_stop
        and getattr(carrot, 'lane_change_active', False)
      ),
      **lane_change_kwargs,
    )

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill and not reset_state
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(np.interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    longitudinalActuatorDelay = self.params.get_float("LongActuatorDelay")*0.01
    vEgoStopping = self.params.get_float("VEgoStopping") * 0.01
    action_t =  longitudinalActuatorDelay + DT_MDL

    output_a_target_mpc, output_should_stop_mpc, output_v_target_mpc, _ = get_accel_from_plan(
      self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX, action_t=action_t, vEgoStopping=vEgoStopping
    )
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    output_v_target_now_e2e = sm['modelV2'].action.desiredVelocity

    if self.mpc.mode == 'acc':
      output_a_target = output_a_target_mpc
      output_v_target_now = output_v_target_mpc
      self.output_should_stop = output_should_stop_mpc
    else:
      output_a_target = min(output_a_target_mpc, output_a_target_e2e)
      output_v_target_now = min(output_v_target_mpc, output_v_target_now_e2e)
      self.output_should_stop = output_should_stop_e2e or output_should_stop_mpc

    # ==============================================================
    # ▼ [추가] 코너 레이더: 거리 & 상대속도 비례 유동적 감속 로직 ▼
    # ==============================================================
    lead_one = sm['radarState'].leadOne

    if lead_one.status and getattr(lead_one, 'radar', False):
      track_id = getattr(lead_one, 'radarTrackId', 0)

      # 1. 코너 레이더로 감지한 차량 (track_id == -1)
      # 2. 세로 거리가 2m 이내일 때 (dRel <= 2.0)
      if track_id == -1 and lead_one.dRel <= 2.0:

        # 3. 끼어드는 차량이 내 차보다 느리거나, 조금 빠를 때 (vRel <= 1.5 m/s, 약 +5.4km/h 이내)
        # (확 빠르면 알아서 멀어지므로 이 유동적 방어 로직을 무시함)
        if lead_one.vRel <= 1.5:

          # [유동적 감속도 계산]
          # (A) 거리에 따른 기본 제동량 (가까울수록 세게 밟음)
          # 딱 2m 경계선일 때는 0.0, 0m 코앞으로 밀고 들어올수록 -1.2까지 점진적 할당
          a_dist = float(np.interp(lead_one.dRel, [0.0, 2.0], [-1.2, -0.0]))

          # (B) 상대속도에 따른 추가 제동량 (앞차가 나보다 많이 느릴수록 세게 밟음)
          # 내 차와 속도가 같거나 빠르면(0.0 이상) 추가 제동 없음, 나보다 4m/s(약 14km/h) 더 느리면 -2.8 추가 할당
          a_vrel = float(np.interp(lead_one.vRel, [-4.0, 0.0], [-2.8, 0.0]))

          # (C) 최종 강제 제동값 산출 = (A) + (B)
          # 두 값이 합쳐져서 너무 콱 박히는 급브레이크가 걸리지 않도록 최대 한계선을 -4.0으로 방어
          cutin_a_target = max(-4.0, a_dist + a_vrel)

          # 모델 계산값(output_a_target)보다 우리가 계산한 유동적 감속값이 더 강할 때만 적용
          if cutin_a_target < output_a_target:
            output_a_target = cutin_a_target
            # 브레이크 즉각 반응을 위해 목표 속도도 감속도에 비례해서 유동적으로 낮춤
            output_v_target_now = max(0.0, sm['carState'].vEgo + (cutin_a_target * 1.5))
    # ==============================================================

    #for idx in range(2):
    #  accel_clip[idx] = np.clip(accel_clip[idx], self.prev_accel_clip[idx] - 0.05, self.prev_accel_clip[idx] + 0.05)
    #self.output_a_target = np.clip(output_a_target, accel_clip[0], accel_clip[1])
    #self.prev_accel_clip = accel_clip
    previous_a_target = self.output_a_target
    self.output_a_target = output_a_target
    self.output_v_target_now = output_v_target_now
    self.output_j_target_now = self.j_desired_trajectory[0]

    self.apply_nose_in_ease(sm['radarState'], v_ego, previous_a_target, cutin_predecel_limit is not None)
    self.apply_signal_stop_prepare(sm, carrot, reset_state)
    self.apply_signal_start_guard(carrot, v_ego)

  def apply_nose_in_ease(self, radar_state, v_ego, previous, active):
    """A car beside us is about to come in (LowSpeedNoseIn 3): ease off before it is a lead."""
    eased = self.nose_in_ease.apply(self.output_a_target, previous, self.dt, radar_state, active)
    if eased < self.output_a_target:
      self.output_a_target = eased
      self.output_v_target_now = min(self.output_v_target_now, max(0.0, v_ego + eased * self.dt))
      self.output_j_target_now = min(self.output_j_target_now, (eased - previous) / self.dt)
      self.a_desired = min(self.a_desired, eased)

  def apply_signal_stop_prepare(self, sm, carrot, reset_state, now=None):
    from openpilot.selfdrive.carrot.signal_stop_prepare import prepare_lead_blocked
    now = time.monotonic() if now is None else now
    elapsed = self.dt if self._signal_prepare_time is None else now - self._signal_prepare_time
    self._signal_prepare_time = now
    cs = sm['carState']
    decision = getattr(carrot, 'prepare_decision', None)
    active = (decision is not None and decision.active
              and carrot.prepare_control_active
              and not reset_state and not cs.gasPressed and not cs.brakePressed
              and 5 / 3.6 < cs.vEgo < 82 / 3.6 and cs.softHoldActive == 0
              and 0 < elapsed <= .2
              and not self.output_should_stop and self.mpc.mode == 'acc'
              and not prepare_lead_blocked(sm['radarState']))
    self.signal_prepare_active = active
    previous = cs.aEgo if self._signal_prepare_previous is None else self._signal_prepare_previous
    uncapped = self.output_a_target
    self.output_a_target = self._signal_prepare_accel.apply(self.output_a_target, previous, elapsed, active)
    self._signal_prepare_previous = self.output_a_target
    if active:
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo + self.output_a_target * self.dt))
      self.a_desired = min(self.a_desired, self.output_a_target)
      if self.output_a_target < uncapped:
        self.output_j_target_now = min(self.output_j_target_now, (self.output_a_target - previous) / elapsed)

  def apply_signal_start_guard(self, carrot, v_ego):
    from openpilot.selfdrive.carrot.signal_assist import departed_signal_stop
    decision = getattr(carrot, 'start_decision', None)
    if not departed_signal_stop(v_ego) and decision is not None and decision.hold:
      self.output_should_stop = True
      self.output_v_target_now = 0.0
      self.output_a_target = min(self.output_a_target, 0.0)

  def publish(self, sm, pm, carrot):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState', 'selfdriveState'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.status
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.vTargetNow = float(self.output_v_target_now)
    longitudinalPlan.jTargetNow = float(self.output_j_target_now)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    longitudinalPlan.xState = carrot.xState.value
    longitudinalPlan.trafficState = carrot.trafficState.value
    longitudinalPlan.cruiseTarget = self.v_cruise_kph
    longitudinalPlan.tFollow = float(self.mpc.t_follow)
    longitudinalPlan.desiredDistance = float(self.mpc.desired_distance)
    longitudinalPlan.events = carrot.events.to_msg()
    longitudinalPlan.myDrivingMode = carrot.myDrivingMode.value
    longitudinalPlan.signalDetectionSuspended = carrot.signal_detection_suspended
    longitudinalPlan.signalObservationColor = carrot.signal_observation_color
    fused = getattr(carrot, 'mode4_signal_vote', None)
    fusion_active = bool(fused is not None and fused.eligible)
    longitudinalPlan.signalFusionApplied = fusion_active
    # Record the NAV-preferred recognition separately from trafficState, which
    # remains subject to red-stop / lead / driver / physical-signal interlocks.
    longitudinalPlan.signalFusionPreferredColor = (
      {'red': 1, 'green': 2}.get(fused.preferred, 0) if fusion_active else 0)
    # The Cereal telemetry field is Int16; a valid distant navigation signal
    # must not crash plan publication when its distance exceeds that range.
    fusion_distance = getattr(getattr(carrot, 'navi_signal_decision', None), 'distance_m', -1)
    longitudinalPlan.signalFusionDistanceM = (
      int(fusion_distance) if fusion_active and type(fusion_distance) is int
      and 0 <= fusion_distance <= 32767 else -1)
    longitudinalPlan.signalAssistAction = (1 if carrot.start_decision and carrot.start_decision.hold else
                                         2 if self.signal_prepare_active else
                                         3 if carrot.signal_green_active else 0)

    pm.send('longitudinalPlan', plan_send)
