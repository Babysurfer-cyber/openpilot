"""ms-xy1.0: carrot-wip c909ac3bc lane-change gap guard on the ms-xy MPC.

During the ego lane change the old primary drifts sideways in the radar frame and
can look like a cut-out. The cut-out relief must not apply then; only the bounded
lane-change departure credit (zero unless body clearance was measured) may.
"""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.carrot.radar_motion.lane_change_gap import LaneChangeGapPlan
from openpilot.selfdrive.controls.lib.longitudinal_cutout import cutout_obstacle_relief
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  LongitudinalMpc, T_IDXS, get_stopped_equivalence_factor,
)

T_FOLLOW = 1.45
STOP_DISTANCE = 6.0


def lead(status=True, track=50, d_rel=30.0, v_lead=14.0, confidence=0.9):
  return NS(status=status, radar=True, radarTrackId=track, dRel=d_rel, vRel=v_lead - 15.0, vLead=v_lead,
            aLeadK=0.0, aLeadTau=1.5, jLead=0.0, modelProb=0.99, cutOutTime=1.0, cutOutConfidence=confidence)


class RecordingCarrot:
  def __init__(self, plan=None, ratio=1.0):
    self.comfort_brake = 2.5
    self.stop_distance = STOP_DISTANCE
    self.v_cruise = 25.0
    self.stop_dist = 1000.0
    self.mode = 'acc'
    self.trafficStopDistanceAdjust = 0.0
    self.autoNaviSpeedDecelRate = 1.0
    self.j_lead_factor = 0.0
    self.dynamicTFollowLC = ratio
    if plan is not None:
      self.lane_change_gap = plan

  def get_T_FOLLOW(self, *args, **kwargs):
    return T_FOLLOW

  def dynamic_t_follow(self, t_follow, *args):
    return t_follow


class CreditPlan:
  active = True

  def __init__(self, amount):
    self.amount = amount
    self.calls = []

  def credit(self, primary, horizons, v_ego, max_accel, t_follow, stop_distance, ratio):
    self.calls.append((primary.radarTrackId, t_follow, stop_distance, ratio))
    return np.full_like(horizons, self.amount)


def run(carrot, primary, *, cutout=True, credit=True, reset=False):
  mpc = LongitudinalMpc()
  mpc.set_accel_limits(-1.2, 1.5)
  mpc.set_cur_state(15.0, 0.0)
  radar = NS(leadOne=primary, leadTwo=lead(status=False, track=-1))
  zeros = np.zeros(len(T_IDXS))
  mpc.update(carrot, reset, radar, 25.0, zeros.copy(), zeros.copy(), zeros.copy(), zeros.copy(),
             cutout_relief_enabled=cutout, lane_change_credit_enabled=credit)
  return mpc


def lead0_obstacle(mpc, primary):
  xv, _ = mpc.process_lead(primary, 0.0)
  return xv[:, 0] + get_stopped_equivalence_factor(xv[:, 1])


def test_cutout_relief_still_applies_outside_lane_change():
  primary = lead()
  mpc = run(RecordingCarrot(LaneChangeGapPlan()), primary)
  relief = cutout_obstacle_relief(primary, 15.0, T_IDXS, T_FOLLOW, STOP_DISTANCE)
  assert relief.max() > 0.0
  np.testing.assert_allclose(mpc.params[:, 2], lead0_obstacle(mpc, primary) + relief)


def test_carrot_without_lane_change_attributes_keeps_cutout_path():
  primary = lead()
  carrot = RecordingCarrot()
  assert not hasattr(carrot, 'lane_change_gap')
  mpc = run(carrot, primary)
  relief = cutout_obstacle_relief(primary, 15.0, T_IDXS, T_FOLLOW, STOP_DISTANCE)
  np.testing.assert_allclose(mpc.params[:, 2], lead0_obstacle(mpc, primary) + relief)


def test_lane_change_without_measured_clearance_removes_cutout_relief():
  primary = lead()
  plan = LaneChangeGapPlan(active=True, reason='invalid-input')
  mpc = run(RecordingCarrot(plan, ratio=0.2), primary)
  np.testing.assert_allclose(mpc.params[:, 2], lead0_obstacle(mpc, primary))


@pytest.mark.parametrize('amount', [0.0, 3.0])
def test_lane_change_uses_only_the_departure_credit(amount):
  primary = lead()
  plan = CreditPlan(amount)
  mpc = run(RecordingCarrot(plan, ratio=0.8), primary)
  assert plan.calls == [(50, T_FOLLOW, STOP_DISTANCE, 0.8)]
  np.testing.assert_allclose(mpc.params[:, 2], lead0_obstacle(mpc, primary) + amount)


def test_lane_change_entry_uses_baseline_jerk_factor():
  import ast
  from pathlib import Path
  path = Path(__file__).resolve().parents[1] / 'lib' / 'longitudinal_planner.py'
  source = path.read_text(encoding='utf-8')
  call = next(node for node in ast.walk(ast.parse(source)) if isinstance(node, ast.Call)
              and getattr(node.func, 'attr', '') == 'set_weights')
  jerk = next(k.value for k in call.keywords if k.arg == 'jerk_factor')
  expr = ast.Expression(jerk)
  code = compile(expr, str(path), 'eval')
  assert eval(code, {'getattr': getattr, 'carrot': NS(lane_change_active=True, jerk_factor=0.7, jerk_factor_apply=0.35)}) == 0.7
  assert eval(code, {'getattr': getattr, 'carrot': NS(lane_change_active=False, jerk_factor=0.7, jerk_factor_apply=0.35)}) == 0.35
  assert eval(code, {'getattr': getattr, 'carrot': NS(jerk_factor=0.7, jerk_factor_apply=0.35)}) == 0.35


@pytest.mark.parametrize('kwargs', [{'credit': False}, {'credit': False, 'cutout': False}, {'reset': True}])
def test_lane_change_credit_needs_its_own_planner_gate(kwargs):
  primary = lead()
  plan = CreditPlan(3.0)
  mpc = run(RecordingCarrot(plan, ratio=0.8), primary, **kwargs)
  assert plan.calls == []
  if not kwargs.get('reset'):
    np.testing.assert_allclose(mpc.params[:, 2], lead0_obstacle(mpc, primary))


def test_planner_keeps_cutout_veto_and_gates_credit_on_lane_change():
  import ast
  from pathlib import Path
  path = Path(__file__).resolve().parents[1] / 'lib' / 'longitudinal_planner.py'
  call = next(node for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'))) if isinstance(node, ast.Call)
              and ast.unparse(node.func) == 'self.mpc.update')
  kwargs = {k.arg: ast.unparse(k.value) for k in call.keywords if k.arg}
  assert "sm['modelV2'].meta.laneChangeState == log.LaneChangeState.off" in kwargs['cutout_relief_enabled']
  assert "not getattr(carrot, 'lane_change_active', False)" in kwargs['cutout_relief_enabled']
  credit = kwargs['lane_change_credit_enabled']
  for gate in ('radar_state_current', 'not reset_state', "not sm['carState'].gasPressed", 'not force_slow_decel',
               'not self.output_should_stop', "getattr(carrot, 'lane_change_active', False)"):
    assert gate in credit
