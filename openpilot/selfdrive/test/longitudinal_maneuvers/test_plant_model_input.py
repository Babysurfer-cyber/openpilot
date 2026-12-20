"""Independent model inputs must obey kinematics and the E2E model hold."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.modeld.constants import ModelConstants

ROOT = Path(__file__).resolve().parents[3]


def test_free_flow_plan_has_continuous_position_and_velocity():
  # Load the pure fixture helper without the native MPC/IPC dependencies.
  plant = ast.parse((ROOT / 'selfdrive/test/longitudinal_maneuvers/plant.py').read_text())
  helper = next(node for node in plant.body if isinstance(node, ast.FunctionDef) and node.name == 'free_flow_model_plan')
  for speed, cruise in ((0., 5.), (10., 9.5), (35., 30.), (10., 10.), (10., float('nan'))):
    target = cruise if np.isfinite(cruise) else speed
    rate = float(np.clip(target - speed, -1., 1.))
    reach = (target - speed) / rate if rate else 0.
    times = np.unique(np.append(ModelConstants.T_IDXS, reach))
    namespace = {'np': np, 'ModelConstants': NS(T_IDXS=times)}
    exec(compile(ast.Module(body=[helper], type_ignores=[]), '<plant-model-helper>', 'exec'), namespace)
    x, v, a = namespace['free_flow_model_plan'](speed, cruise)
    assert np.all(np.isfinite([x, v, a])) and np.min(v) >= 0.
    assert x[0] == 0. and v[0] == speed
    # Include the target-arrival boundary so every interval has constant a.
    np.testing.assert_allclose(np.diff(x), .5 * (v[1:] + v[:-1]) * np.diff(times), rtol=0., atol=1e-10)
    np.testing.assert_allclose(np.diff(v), a[:-1] * np.diff(times), rtol=0., atol=1e-10)
    assert v[-1] == target


@pytest.mark.parametrize(('mode', 'mpc_accel', 'expected'), [('acc', .5, .5), ('blended', .5, 0.), ('blended', -1., -1.)])
def test_zero_model_action_holds_e2e_acceleration_but_preserves_mpc_braking(mode, mpc_accel, expected):
  planner = ast.parse((ROOT / 'selfdrive/controls/lib/longitudinal_planner.py').read_text())
  update = next(node for node in ast.walk(planner) if isinstance(node, ast.FunctionDef) and node.name == 'update')
  start = next(i for i, node in enumerate(update.body) if isinstance(node, ast.Assign)
               and isinstance(node.targets[0], ast.Name) and node.targets[0].id == 'output_a_target_e2e')
  selection = ast.Module(body=update.body[start:start + 4], type_ignores=[])
  namespace = {'self': NS(mpc=NS(mode=mode)),
               'sm': {'modelV2': NS(action=NS(desiredAcceleration=0., desiredVelocity=1., shouldStop=False))},
               'output_a_target_mpc': mpc_accel, 'output_v_target_mpc': 1., 'output_should_stop_mpc': False}
  exec(compile(selection, '<planner-output-selection>', 'exec'), namespace)
  assert namespace['output_a_target'] == expected
