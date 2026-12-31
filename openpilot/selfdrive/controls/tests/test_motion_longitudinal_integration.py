"""Run production planner/MPC methods with a recording optimizer, without acados.

The source AST is executed unchanged. Only the generated solver and process
infrastructure are replaced; obstacle construction and planner gates stay real.
This checks integration, not vehicle motion or optimizer convergence.
"""

import ast
import math
import os
import struct
import time
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car, log
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.cutin_predecel import (
  NOSE_IN_MIN_ACCEL_LIMIT,
  NOSE_IN_SCORE,
  NoseInEase,
  apply_cutin_predecel_accel_limit,
  get_cutin_predecel_accel_limit,
)
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.controls.lib.far_lead_accel import MODE_PREVIEW, FarLeadAccelSuppressor, FarLeadInputs
from openpilot.selfdrive.controls.lib.preview_accel import PreviewLimiter, road_targets
from openpilot.selfdrive.controls.lib.longitudinal_cutout import cutout_obstacle_relief
from openpilot.selfdrive.controls.lib.overtake_accel import OvertakeAccelBoost
from openpilot.selfdrive.modeld.constants import ModelConstants, index_function
from openpilot.selfdrive.carrot.signal_stop_prepare import PrepareAccel
from openpilot.selfdrive.carrot.radar_motion.lane_change_gap import LaneChangeGapPlan
from openpilot.selfdrive.controls.lib.turn_accel import get_future_curvature, limit_accel_in_turns


LIB = Path(__file__).resolve().parents[1] / "lib"


class RecordingSolver:
  def __init__(self, _name, _solver_type, horizon):
    self.horizon = horizon
    self.reset()

  def reset(self):
    self.parameters = {}
    self.weights = {}
    self.ego_bias = 0.0

  def cost_set(self, stage, key, value):
    self.weights[stage, key] = np.array(value, copy=True)

  def set(self, stage, key, value):
    self.parameters[stage, key] = np.array(value, copy=True)

  def constraints_set(self, _stage, _key, _value):
    pass

  def solve(self):
    return 0

  def get_stats(self, _name):
    return np.array([0.0])

  def get(self, stage, key):
    if key == "u":
      return np.array([0.0])
    return np.array([self.ego_bias + 15.0 * index_function(stage, max_val=10.0, max_idx=self.horizon), 15.0, 0.0])


def production_definitions(path, namespace):
  tree = ast.parse(path.read_text(encoding="utf-8"))
  definitions = [node for node in tree.body if isinstance(node, (ast.Assign, ast.AnnAssign, ast.FunctionDef, ast.ClassDef))]
  exec(compile(ast.Module(body=definitions, type_ignores=[]), str(path), "exec"), namespace)
  return namespace


@pytest.fixture(scope="module")
def mpc_module():
  path = LIB / "longitudinal_mpc_lib/long_mpc.py"
  return production_definitions(path, {
    "__file__": str(path), "os": os, "math": math, "struct": struct, "time": time, "np": np, "log": log,
    "ACCEL_MIN": ACCEL_MIN, "DT_MDL": 0.05, "_LEAD_ACCEL_TAU": 1.5,
    "index_function": index_function, "cutout_obstacle_relief": cutout_obstacle_relief,
    "AcadosOcpSolverCython": RecordingSolver,
    # ms-xy1.0: lane-change gap guard (carrot-wip c909ac3bc).
    "LaneChangeGapPlan": LaneChangeGapPlan,
  })


def lead_message(distance=25.0, confidence=0.0):
  return log.RadarState.LeadData.new_message(
    status=True, radar=True, radarTrackId=50, radarSource="frontRadar",
    dRel=distance, vRel=-1.0, vLead=14.0, vLeadK=14.0,
    aLeadK=-0.5, aLeadTau=1.5, modelProb=0.99,
    cutOutTime=1.0, cutOutConfidence=confidence,
  )


def run_mpc(module, *, confidence=0.0, mode="acc", reset=False, enabled=True,
            second_distance=100.0, stop_distance=1000.0, ego_bias=0.0):
  mpc = module["LongitudinalMpc"](mode=mode)
  mpc.set_cur_state(15.0, 0.0)
  mpc.set_accel_limits(-1.2, 1.5)
  mpc.solver.ego_bias = ego_bias
  radar = log.RadarState.new_message()
  radar.leadOne = lead_message(confidence=confidence)
  radar.leadTwo = lead_message(second_distance)
  carrot = NS(get_T_FOLLOW=lambda *_: 1.45,
              dynamic_t_follow=lambda current, *_: current,
              comfort_brake=2.5, stop_distance=6.0, j_lead_factor=1.0,
              v_cruise=20.0, stop_dist=stop_distance, mode=mode,
              trafficStopDistanceAdjust=0.0, autoNaviSpeedDecelRate=1.0)
  arrays = [np.zeros(module["N"] + 1) for _ in range(4)]
  mpc.update(carrot, reset, radar, 20.0, *arrays, cutout_relief_enabled=enabled)
  return mpc


def test_cutout_changes_only_postclearance_follow_obstacle(mpc_module):
  baseline = run_mpc(mpc_module)
  changed = run_mpc(mpc_module, confidence=1.0)
  times = mpc_module["T_IDXS"]
  np.testing.assert_array_equal(changed.params[times <= 1.3], baseline.params[times <= 1.3])
  assert np.any(changed.params[:, 2] > baseline.params[:, 2])
  np.testing.assert_array_equal(changed.params[:, [0, 1, 3, 4, 5, 6, 7]], baseline.params[:, [0, 1, 3, 4, 5, 6, 7]])
  assert changed.source == baseline.source
  for stage in range(mpc_module["N"] + 1):
    np.testing.assert_array_equal(changed.solver.parameters[stage, "p"], changed.params[stage])


@pytest.mark.parametrize("changes", [
  {"mode": "blended"}, {"reset": True}, {"enabled": False},
  {"second_distance": 10.0}, {"stop_distance": 5.0},
])
def test_other_obstacles_and_disabled_modes_keep_existing_plan(mpc_module, changes):
  baseline = run_mpc(mpc_module, **changes)
  changed = run_mpc(mpc_module, confidence=1.0, **changes)
  np.testing.assert_array_equal(changed.params, baseline.params)
  assert changed.source == baseline.source


def test_cutout_does_not_relax_fcw_measurements(mpc_module):
  baseline = run_mpc(mpc_module, ego_bias=60.0)
  changed = run_mpc(mpc_module, confidence=1.0, ego_bias=60.0)
  assert baseline.crash_cnt == changed.crash_cnt == 1


class TestParams:
  def get_bool(self, _key):
    return False

  def get_int(self, _key):
    return 0

  def get_float(self, key):
    return {"LongActuatorDelay": 20, "VEgoStopping": 5}.get(key, 0)


class PlannerMpc:
  def __init__(self, dt):
    self.mode = "acc"
    self.prev_a = np.zeros(13)
    self.v_solution = np.full(13, 15.0)
    self.a_solution = np.zeros(13)
    self.j_solution = np.zeros(12)
    self.crash_cnt = 0

  def set_weights(self, *_args, **kwargs):
    self.blended_danger_cost = kwargs["blended_danger_cost"]

  def set_accel_limits(self, minimum, maximum):
    self.accel_limits = minimum, maximum

  def set_cur_state(self, speed, acceleration):
    self.current_state = speed, acceleration

  def update(self, *_args, **kwargs):
    self.cutout_enabled = kwargs["cutout_relief_enabled"]
    self.update_kwargs = kwargs


@pytest.fixture(scope="module")
def planner_module(mpc_module):
  from openpilot.selfdrive.controls.lib.human_like_lane_changes import HumanLikeLaneChanges
  path = LIB / "longitudinal_planner.py"
  return production_definitions(path, {
    "__file__": str(path), "math": math, "time": time, "np": np, "log": log,
    "CV": CV, "ACCEL_MIN": ACCEL_MIN, "ACCEL_MAX": ACCEL_MAX, "DT_MDL": 0.05,
    "CONTROL_N": CONTROL_N, "ModelConstants": ModelConstants,
    "FirstOrderFilter": FirstOrderFilter, "LongitudinalMpc": PlannerMpc,
    "N": mpc_module["N"], "T_IDXS_MPC": mpc_module["T_IDXS"],
    "DANGER_ZONE_COST": mpc_module["DANGER_ZONE_COST"],
    "blended_follow_danger_cost": mpc_module["blended_follow_danger_cost"],
    "LongCtrlState": car.CarControl.Actuators.LongControlState,
    "V_CRUISE_MAX": 145.0, "V_CRUISE_UNSET": 255.0, "Params": TestParams,
    "get_accel_from_plan": get_accel_from_plan,
    "get_cutin_predecel_accel_limit": get_cutin_predecel_accel_limit,
    "apply_cutin_predecel_accel_limit": apply_cutin_predecel_accel_limit,
    "NoseInEase": NoseInEase,
    "PrepareAccel": PrepareAccel,
    "HumanLikeLaneChanges": HumanLikeLaneChanges,
    "OvertakeAccelBoost": OvertakeAccelBoost,
    "FarLeadAccelSuppressor": FarLeadAccelSuppressor, "FarLeadInputs": FarLeadInputs,
    # ms-xy1.0: the planner's preview limiter (FarLeadAccelSuppress mode 3) was missing from this namespace.
    "MODE_PREVIEW": MODE_PREVIEW, "PreviewLimiter": PreviewLimiter, "road_targets": road_targets,
    # ms-xy1.0: curve-anticipating accel limit (carrot-wip f9d25bc08/89cbd54f8).
    "get_future_curvature": get_future_curvature, "limit_accel_in_turns": limit_accel_in_turns,
  })


class PlannerInputs(dict):
  def __init__(self, *, fresh=True, gas=False, reset=False, force=False, lane_change="off", risk=True):
    model = log.ModelDataV2.new_message()
    model.meta.laneChangeState = lane_change
    model.action.desiredVelocity = 15.0
    radar = log.RadarState.new_message()
    radar.leadCutInRisk.status = risk
    radar.leadCutInRisk.radar = True
    radar.leadCutInRisk.score = 0.9
    radar.leadCutInRisk.dRel = 20.0
    radar.leadCutInRisk.vRel = -6.5
    super().__init__(
      carControl=NS(orientationNED=[]),
      carState=NS(vEgo=15.0, aEgo=0.0, vCruise=72.0, vCluRatio=1.0,
                  steeringAngleDeg=0.0, standstill=False, gasPressed=gas,
                  brakePressed=False, softHoldActive=0),
      controlsState=NS(forceDecel=force, desiredCurvature=0.0, curvature=0.0,
                       longControlState=car.CarControl.Actuators.LongControlState.off if reset else car.CarControl.Actuators.LongControlState.pid),
      selfdriveState=NS(enabled=not reset, experimentalMode=False, personality=log.LongitudinalPersonality.standard),
      liveParameters=NS(angleOffsetDeg=0.0), modelV2=model, radarState=radar,
    )
    self.fresh = fresh
    self.alive = {"modelV2": True}
    self.valid = {"modelV2": True}

  def all_checks(self, service_list):
    assert service_list == ["radarState"]
    return self.fresh


def planner_carrot(mode="acc", lane_change=False):
  return NS(mode=mode, soft_hold_active=False, jerk_factor_apply=1.0, jerk_factor=1.0,
            aChangeCostStarting=10.0, lane_change_active=lane_change,
            update=lambda *_: 72.0, get_carrot_accel=lambda _: 1.0)


def run_planner(module, *, stop=False, carrot_lane_change=False, sm=None, **inputs):
  if sm is None:
    sm = PlannerInputs(**inputs)
  planner = module["LongitudinalPlanner"](NS(openpilotLongitudinalControl=True), init_v=15.0)
  planner.output_should_stop = stop
  mode = "blended" if sm["selfdriveState"].experimentalMode else "acc"
  planner.update(sm, planner_carrot(mode, carrot_lane_change))
  return planner


def test_production_planner_passes_risk_ceiling_into_mpc(planner_module):
  ordinary = run_planner(planner_module, risk=False)
  changed = run_planner(planner_module)
  assert ordinary.mpc.accel_limits[1] == 1.0
  assert changed.mpc.accel_limits[1] == pytest.approx(-0.15)
  assert changed.mpc.cutout_enabled


def nose_inputs(**changes):
  sm = PlannerInputs(**changes)
  sm["carState"].vEgo = 4.0
  risk = sm["radarState"].leadCutInRisk
  risk.score, risk.dRel, risk.vRel, risk.vLead = NOSE_IN_SCORE, 3.0, -0.5, 3.5
  return sm


def test_production_planner_eases_off_for_a_nose_about_to_come_in(planner_module):
  plain, eased = nose_inputs(risk=False), nose_inputs()
  ordinary, changed = run_planner(planner_module, sm=plain), run_planner(planner_module, sm=eased)
  assert ordinary.output_a_target >= 0.0 and changed.mpc.accel_limits[1] == 0.0
  for _ in range(12):
    changed.update(eased, planner_carrot())
  assert changed.output_a_target == pytest.approx(NOSE_IN_MIN_ACCEL_LIMIT)
  assert changed.a_desired <= changed.output_a_target
  assert changed.output_v_target_now <= 4.0


@pytest.mark.parametrize("changes", [{"fresh": False}, {"gas": True}, {"reset": True}])
def test_production_planner_does_not_ease_off_when_stale_or_overridden(planner_module, changes):
  baseline, planner = (run_planner(planner_module, sm=nose_inputs(risk=risk, **changes)) for risk in (False, True))
  assert planner.output_a_target == baseline.output_a_target and planner.nose_in_ease.cap is None


@pytest.mark.parametrize("changes", [{"fresh": False}, {"gas": True}, {"reset": True}])
def test_production_planner_ignores_stale_or_overridden_risk(planner_module, changes):
  baseline = run_planner(planner_module, risk=False, **changes)
  changed = run_planner(planner_module, **changes)
  assert changed.mpc.accel_limits == baseline.mpc.accel_limits
  assert not changed.mpc.cutout_enabled


@pytest.mark.parametrize("changes", [
  {"force": True}, {"stop": True}, {"lane_change": "preLaneChange"},
  {"lane_change": "laneChangeStarting"}, {"lane_change": "laneChangeFinishing"},
  {"carrot_lane_change": True},
])
def test_production_planner_vetoes_cutout_during_stop_or_lane_change(planner_module, changes):
  assert not run_planner(planner_module, **changes).mpc.cutout_enabled


@pytest.mark.parametrize(("input_changes", "experimental", "long_active", "brake", "multiplier"), [
  ({}, True, True, False, 2),
  ({}, False, True, False, 1),
  ({"fresh": False}, True, True, False, 1),
  ({"reset": True}, True, True, False, 1),
  ({"force": True}, True, True, False, 1),
  ({"gas": True}, True, True, False, 1),
  ({}, True, True, True, 1),
  ({}, True, False, False, 1),
])
def test_planner_uses_high_speed_follow_cost_only_while_controlling(
  planner_module, input_changes, experimental, long_active, brake, multiplier,
):
  sm = PlannerInputs(risk=False, **input_changes)
  sm["selfdriveState"].experimentalMode = experimental
  sm["carControl"].longActive = long_active
  sm["carState"].brakePressed = brake
  sm["carState"].vEgo = 35.0
  sm["radarState"].leadOne = lead_message(distance=60.0)
  sm["radarState"].leadOne.vLead = 35.0
  planner = run_planner(planner_module, sm=sm)
  assert planner.mpc.blended_danger_cost == planner_module["DANGER_ZONE_COST"] * multiplier
