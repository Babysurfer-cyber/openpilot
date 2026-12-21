"""carrot-wip f5e4f8b8a on the ms-xy controls: live center-of-gravity tuning without restart.

Real producer (paramsd learner), the real VehicleModel and the production
controlsd/lateral planner code run; only IPC, the native Kalman filter and the
lateral optimizer are replaced.
"""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from opendbc.car.lateral_geometry import LateralGeometry, requested_center_to_front_ratio
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.lateral_readiness import LateralStartupGate, lateral_vehicle_parameters
from openpilot.selfdrive.controls.lib.steer_ratio import resolve_vehicle_model_steer_ratio
from openpilot.selfdrive.controls.tests.test_laneless_planner_standalone import Inputs, create_planner

CONTROLS = Path(__file__).parents[1]

# create_planner() uses this geometry (default ratio 1.2 / 2.9).
PLANNER_CP = NS(wheelbase=2.9, centerToFront=1.2, mass=2000., tireStiffnessFront=100000., tireStiffnessRear=100000.)


def car_params():
  return NS(wheelbase=2.9, centerToFront=1.3, mass=2100., rotationalInertia=3500., steerRatio=15.0,
            steerRatioRear=0.0, tireStiffnessFront=190000., tireStiffnessRear=210000.)


def production_learner(CP, ratio=None):
  class Filter:
    def __init__(self):
      self.rewinds = 0

    def reset_rewind(self):
      self.rewinds += 1

  class Kalman:
    initial_x = np.array([1., 15., 0., 0., 10., 0., 0., 0., 0.])
    P_initial = np.eye(9) * 1e-6

    def __init__(self, *args):
      self.filter = Filter()
      self.init_count = 0
      self.t = 0.0

    def set_globals(self, **values):
      self.globals = values

    def init_state(self, x, covs, filter_time):
      self.init_count += 1
      self.x, self.P = x.copy(), covs.copy()

  def new_message(service):
    event = log.Event.new_message()
    event.init(service)
    return event

  source = CONTROLS.parent / 'locationd/paramsd.py'
  tree = ast.parse(source.read_text(encoding='utf-8'))
  nodes = [ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0)]
  nodes += [node for node in tree.body if isinstance(node, ast.Assign) or
            isinstance(node, ast.ClassDef) and node.name == 'VehicleParamsLearner' or
            isinstance(node, ast.FunctionDef) and node.name == 'check_valid_with_hysteresis']
  states = NS(STIFFNESS=slice(0, 1), STEER_RATIO=slice(1, 2), ANGLE_OFFSET=slice(2, 3),
              ANGLE_OFFSET_FAST=slice(3, 4), YAW_RATE=slice(6, 7), ROAD_ROLL=slice(8, 9))
  namespace = {'np': np, 'math': math, 'DT_MDL': 0.05, 'CarKalman': Kalman, 'States': states,
               'GENERATED_DIR': '', 'LateralGeometry': LateralGeometry, 'PoseCalibrator': lambda: NS(),
               'messaging': NS(new_message=new_message), 'log': log,
               'cloudlog': NS(error=lambda *args: None)}
  exec(compile(ast.fix_missing_locations(ast.Module(body=nodes, type_ignores=[])), str(source), 'exec'), namespace)
  return namespace['VehicleParamsLearner'](CP, 17.0, 0.8, 0.01, geometry_ratio=ratio)


def controls_vehicle_model_prefix(CP):
  """Production state_control through VM.update_params, with a real VehicleModel."""
  path = CONTROLS / "controlsd.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  controls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "Controls")
  method = next(n for n in controls.body if isinstance(n, ast.FunctionDef) and n.name == "state_control")
  end = next(i for i, n in enumerate(method.body) if isinstance(n, ast.Expr)
             and isinstance(n.value, ast.Call) and ast.unparse(n.value.func) == "self.VM.update_params")
  method.body = method.body[:end + 1]
  namespace = {"resolve_vehicle_model_steer_ratio": resolve_vehicle_model_steer_ratio,
               "lateral_vehicle_parameters": lateral_vehicle_parameters, "np": np, "CV": CV}
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), namespace)

  class Messages(dict):
    seen = {'liveParameters': True}

    def all_checks(self, _services):
      return True

  settings = {"CustomSR": 0.0, "SteerRatioRate": 100.0, "CustomSRLocalHigh": 0.0}
  instance = NS(lateral_startup=LateralStartupGate(ready=True), CP=CP, VM=VehicleModel(CP),
                params=NS(get_float=lambda key: settings[key]),
                sm=Messages(carState=NS(vEgo=20.0, navLinkClass=0), carrotMan=NS(linkClass=0)))
  return instance, lambda: namespace["state_control"](instance)


def planner_step(planner, lp):
  sm = Inputs(speed=10.)
  sm["liveParameters"] = lp
  planner.update(sm, NS(atc_active=False))
  return planner.lat_mpc.inputs[1][:, 1]


def test_live_edit_and_zero_restore_reach_controller_and_planner_without_restart():
  cp = car_params()
  learner = production_learner(cp)
  control, step_control = controls_vehicle_model_prefix(cp)
  planner = create_planner()
  original_vm = control.VM
  original_mpc = planner.lat_mpc
  original_state, original_cov = learner.kf.x.copy(), learner.kf.P.copy()
  values = {'CenterToFrontRatio': 60}
  params = NS(get_int=lambda key: values[key])
  old_ratio = learner.geometry.ratio
  for value in (60, 0):
    values['CenterToFrontRatio'] = value
    target = requested_center_to_front_ratio(params, cp)
    for _ in range(45):
      learner.update_geometry(target, 0.05)
      assert abs(learner.geometry.ratio - old_ratio) <= 0.0050001
      old_ratio = learner.geometry.ratio
      # The serialized producer message, including the additive field.
      event = learner.get_msg(True)
      with log.Event.from_bytes(event.to_bytes()) as received:
        lp = received.liveParameters
        control.sm['liveParameters'] = lp
        step_control()
        assert control.VM.geometry.ratio == pytest.approx(lp.centerToFrontRatio)
        assert control.VM.aF == pytest.approx(cp.wheelbase * lp.centerToFrontRatio)
        assert control.VM.aR == pytest.approx(cp.wheelbase * (1 - lp.centerToFrontRatio))
        assert control.VM.cF == pytest.approx(max(lp.stiffnessFactor, 0.1) * control.VM.cF_orig)
      assert learner.kf.globals['center_to_front'] == pytest.approx(learner.geometry.center_to_front)
    assert learner.geometry.ratio == pytest.approx(target)
  # The vehicle default is restored and nothing was rebuilt or relearned.
  assert control.VM is original_vm and planner.lat_mpc is original_mpc
  assert control.VM.aF == pytest.approx(cp.centerToFront)
  assert control.VM.cF_orig == pytest.approx(cp.tireStiffnessFront)
  assert learner.kf.init_count == 1
  np.testing.assert_array_equal(learner.kf.x, original_state)
  np.testing.assert_array_equal(learner.kf.P, original_cov)
  assert learner.kf.filter.rewinds > 0


def test_planner_follows_applied_geometry_and_ignores_absent_or_invalid_ratios():
  planner = create_planner()
  default = LateralGeometry(PLANNER_CP)
  v2 = 10. ** 2
  baseline = planner_step(planner, NS(centerToFrontRatio=0.0))
  default_factor2 = default.center_to_front * PLANNER_CP.mass / (default.wheelbase * default.stiffness_rear)
  np.testing.assert_allclose(baseline, max(default.wheelbase - default.center_to_front - default_factor2 * v2, 0.))

  moved = planner_step(planner, NS(centerToFrontRatio=0.6))
  geometry = LateralGeometry(PLANNER_CP)
  assert geometry.update(0.6)
  factor2 = geometry.center_to_front * PLANNER_CP.mass / (geometry.wheelbase * geometry.stiffness_rear)
  assert planner.geometry.ratio == pytest.approx(0.6)
  np.testing.assert_allclose(moved, max(geometry.wheelbase * 0.4 - factor2 * v2, 0.))

  # Legacy zero, front/rear-axle values and NaN keep the last applied geometry.
  for ratio in (0.0, 0.2, 0.75, float('nan')):
    np.testing.assert_allclose(planner_step(planner, NS(centerToFrontRatio=ratio)), moved)
  # A message without the field (older producer) is the same as zero.
  np.testing.assert_allclose(planner_step(planner, NS()), moved)

  restored = planner_step(planner, NS(centerToFrontRatio=default.default_ratio))
  np.testing.assert_allclose(restored, baseline)


def test_controls_keep_geometry_when_lateral_is_not_ready():
  cp = car_params()
  control, step_control = controls_vehicle_model_prefix(cp)
  control.lateral_startup = NS(update=lambda *_args: False)
  # An invalid estimate is not used: controlsd falls back to the nominal vehicle parameters.
  control.sm['liveParameters'] = NS(stiffnessFactor=1.0, steerRatio=15.0, angleOffsetDeg=0.0, roll=0.0,
                                    centerToFrontRatio=0.6, valid=False, sensorValid=True, posenetValid=True)
  step_control()
  # The startup fallback has no applied ratio, so the vehicle default stays.
  assert control.VM.aF == pytest.approx(cp.centerToFront)


def test_startup_override_is_published_without_a_startup_ramp():
  cp = car_params()
  learner = production_learner(cp, 0.6)
  assert learner.get_msg(True).liveParameters.centerToFrontRatio == pytest.approx(0.6)
  assert learner.kf.globals['center_to_front'] == pytest.approx(cp.wheelbase * 0.6)


@pytest.mark.parametrize('dt', [float('nan'), float('inf'), -1, 0])
def test_invalid_timing_cannot_change_applied_geometry(dt):
  learner = production_learner(car_params())
  ratio = learner.geometry.ratio
  learner.update_geometry(0.6, dt)
  assert learner.geometry.ratio == ratio
  assert learner.kf.filter.rewinds == 0


def test_delayed_cycle_does_not_catch_up_with_a_large_geometry_jump():
  learner = production_learner(car_params())
  ratio = learner.geometry.ratio
  learner.update_geometry(0.6, 10)
  assert learner.geometry.ratio == pytest.approx(ratio + 0.005)


def test_production_wiring_matches_carrot_wip():
  controls = (CONTROLS / "controlsd.py").read_text(encoding="utf-8")
  planner = (CONTROLS / "lib/lateral_planner.py").read_text(encoding="utf-8")
  plannerd = (CONTROLS / "plannerd.py").read_text(encoding="utf-8")
  assert 'self.VM.update_geometry(getattr(lp, "centerToFrontRatio", 0.0))' in controls
  assert controls.index("self.VM.update_geometry(") < controls.index("self.VM.update_params(x, sr)")
  assert "self.geometry.update(getattr(sm['liveParameters'], 'centerToFrontRatio', 0.0))" in planner
  assert "'liveParameters'" in plannerd
