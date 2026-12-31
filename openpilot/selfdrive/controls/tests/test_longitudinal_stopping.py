"""Baseline stop-intent timing and same-cycle publication."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan


@pytest.mark.parametrize('threshold', [.07, .5])
def test_stop_waits_for_normal_action_horizon(threshold):
  # The removed preview used to request a stop on this approaching trajectory.
  times = np.array([0., .25, .5, 1., 1.25, 1.5, 2.25, 2.5])
  speeds = np.array([.6, .55, .34, .08, 0., 0., 0., 0.])
  accels = np.array([-.5, -.5, -.5, -.2, 0., 0., 0., 0.])
  _, should_stop, _, _ = get_accel_from_plan(speeds, accels, times, action_t=.25, vEgoStopping=threshold)
  assert not should_stop
  _, should_stop, _, _ = get_accel_from_plan(speeds, accels, times, action_t=1.25, vEgoStopping=threshold)
  assert should_stop


def run_planner_output(mode='acc', *, mpc_stop=False, model_stop=False, lead=None):
  """Run the end of LongitudinalPlanner.update, from the MPC/model selection to the published targets."""
  path = Path(__file__).resolve().parents[1] / 'lib/longitudinal_planner.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  update = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'update')
  start = next(i for i, n in enumerate(update.body) if isinstance(n, ast.If)
               and any(isinstance(x, ast.Assign) and any(ast.unparse(t) == 'self.output_should_stop' for t in x.targets)
                       for x in n.body))
  # The easing for a nose about to come in and the signal assist run after the selection and have tests of their own.
  steps = []
  state = SimpleNamespace(
    mpc=SimpleNamespace(mode=mode), j_desired_trajectory=[0.], output_a_target=0.,
    apply_nose_in_ease=lambda radar_state, v_ego, previous, active: steps.append('nose in'),
    apply_signal_stop_prepare=lambda sm, carrot, reset_state: steps.append('prepare'),
    apply_signal_start_guard=lambda carrot, v_ego: steps.append('guard'),
  )
  sm = {'radarState': SimpleNamespace(leadOne=lead or SimpleNamespace(status=False)), 'carState': SimpleNamespace(vEgo=5.)}
  ns = {'self': state, 'np': np, 'sm': sm, 'carrot': None, 'reset_state': False, 'v_ego': 5.,
        'cutin_predecel_limit': None, 'output_should_stop_mpc': mpc_stop, 'output_should_stop_e2e': model_stop,
        'output_a_target_mpc': -.3, 'output_a_target_e2e': -.5,
        'output_v_target_mpc': .6, 'output_v_target_now_e2e': .4}
  exec(compile(ast.Module(body=update.body[start:], type_ignores=[]), str(path), 'exec'), ns)
  assert steps == ['nose in', 'prepare', 'guard']
  return state


@pytest.mark.parametrize('mode', ['acc', 'blended'])
@pytest.mark.parametrize('mpc_stop', [False, True])
@pytest.mark.parametrize('model_stop', [False, True])
def test_planner_uses_current_mpc_or_model_stop_without_early_override(mode, mpc_stop, model_stop):
  state = run_planner_output(mode, mpc_stop=mpc_stop, model_stop=model_stop)
  assert state.output_should_stop == (mpc_stop if mode == 'acc' else mpc_stop or model_stop)
  # Only the blended mode may take the model's stronger braking and lower speed.
  assert state.output_a_target == (-.3 if mode == 'acc' else -.5)
  assert state.output_v_target_now == (.6 if mode == 'acc' else .4)


def corner_lead(**changes):
  return SimpleNamespace(**({'status': True, 'radar': True, 'radarTrackId': -1, 'dRel': 1., 'vRel': -1.} | changes))


def test_corner_radar_cut_in_brakes_by_gap_and_closing_speed():
  # 1 m ahead: -0.6, closing at 1 m/s: -0.7. The planned speed follows the stronger braking.
  state = run_planner_output(lead=corner_lead())
  assert state.output_a_target == pytest.approx(-1.3)
  assert state.output_v_target_now == pytest.approx(5. - 1.3 * 1.5)
  assert run_planner_output(lead=corner_lead(dRel=0., vRel=-10.)).output_a_target == pytest.approx(-4.)


@pytest.mark.parametrize('changes', [
  {'radarTrackId': 35}, {'radar': False}, {'status': False}, {'dRel': 2.1}, {'vRel': 1.6}, {'dRel': 2., 'vRel': 0.},
])
def test_other_leads_keep_the_mpc_target(changes):
  state = run_planner_output(lead=corner_lead(**changes))
  assert state.output_a_target == -.3
  assert state.output_v_target_now == .6


def test_controlsd_publishes_new_longitudinal_state_in_same_cycle():
  path = Path(__file__).resolve().parents[1] / 'controlsd.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)
                and any(isinstance(x, ast.Assign) and isinstance(x.value, ast.Call)
                        and ast.unparse(x.value.func) == 'self.LoC.update' for x in n.body))
  start = next(i for i, n in enumerate(method.body) if isinstance(n, ast.Assign)
               and isinstance(n.value, ast.Call) and ast.unparse(n.value.func) == 'self.LoC.update')
  end = next(i for i in range(start, len(method.body)) if isinstance(method.body[i], ast.Assign)
             and any(ast.unparse(t) == 'actuators.accel' for t in method.body[i].targets))
  control = SimpleNamespace(long_control_state='pid')
  def update(*args):
    control.long_control_state = 'stopping'
    return -.5, -.5, 0.
  control.update = update
  actuators = SimpleNamespace(longControlState='pid')
  ns = {'self': SimpleNamespace(LoC=control, sm={'radarState': None}), 'CC': SimpleNamespace(longActive=True),
        'CS': None, 'long_plan': None, 'pid_accel_limits': None, 't_since_plan': 0., 'actuators': actuators}
  exec(compile(ast.Module(body=method.body[start:end+1], type_ignores=[]), str(path), 'exec'), ns)
  assert actuators.longControlState == 'stopping'
  assert actuators.accel == -.5
