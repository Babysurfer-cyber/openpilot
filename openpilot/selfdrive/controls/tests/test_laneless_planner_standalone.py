"""Exercise production laneless planning without the generated acados library.

Only imports, Params, IPC and the optimizer are substituted. The production
planner and lane-geometry/filter calculations run unchanged; these tests check
optimizer inputs and published output, not acados or vehicle steering behavior.
"""
import ast
import math
import time
import unittest
from enum import IntEnum
from pathlib import Path
from types import SimpleNamespace as NS
from typing import SupportsFloat

import numpy as np

from opendbc.car.lateral_geometry import LateralGeometry
from openpilot.selfdrive.selfdrived.vehicle_faults import inhibit_faulted_controls
from openpilot.selfdrive.controls.lib.lateral_readiness import LateralStartupGate, lateral_vehicle_parameters
from openpilot.selfdrive.controls.lib.steer_ratio import resolve_vehicle_model_steer_ratio
from openpilot.selfdrive.controls.lib.drive_helpers import laneless_curvature_smooth_tau


REPO = Path(__file__).resolve().parents[3]


class Desire(IntEnum):
  none = 0
  turnLeft = 1
  turnRight = 2
  laneChangeLeft = 3
  laneChangeRight = 4


class Settings:
  def __init__(self, **values):
    self.values = dict(PathOffset=12, AdjustLaneOffset=0, LatMpcPathCost=100,
                       LatMpcMotionCost=11, LatMpcAccelCost=0,
                       LatMpcJerkCost=4, LatMpcSteeringRateCost=700)
    self.values.update(values)

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def get_float(self, key):
    return float(self.values.get(key, 0))

  def get_bool(self, key):
    return bool(self.values.get(key, 0))


class RecordingMpc:
  def __init__(self):
    self.x_sol = np.zeros((33, 4))
    self.u_sol = np.zeros((32, 1))
    self.solution_status = 0
    self.cost = 0.0
    self.solve_time = 0.001

  def reset(self, x0):
    self.x_sol.fill(0)

  def set_weights(self, *weights):
    self.weights = weights

  def run(self, x0, p, y, heading, yaw_rate):
    self.inputs = tuple(np.array(value, copy=True) for value in (x0, p, y, heading, yaw_rate))
    self.x_sol[:, 0] = np.arange(33) * p[:, 0] * .05
    self.x_sol[:, 1] = y
    self.x_sol[:, 2] = heading
    self.x_sol[:, 3] = yaw_rate


def load_definitions(source, path, namespace):
  tree = ast.parse(source, filename=str(path))
  tree.body = [node for node in tree.body if not isinstance(node, (ast.Import, ast.ImportFrom))]
  exec(compile(tree, str(path), "exec"), namespace)


def planner_namespace(settings, sources=None):
  """Also usable by the external before/after equivalence probe."""
  namespace = dict(np=np, math=math, time=time, DT_MDL=.05, LAT_MPC_N=32,
                   CONTROL_N=17, MIN_SPEED=1., Params=lambda: settings,
                   LateralMpc=RecordingMpc, get_speed_error=lambda md, speed: 0.,
                   # ms-xy1.0: carrot-wip f5e4f8b8a live center-of-gravity geometry.
                   LateralGeometry=LateralGeometry,
                   log=NS(Desire=Desire), cloudlog=NS(warning=lambda *args: None),
                   messaging=NS(new_message=lambda *_: NS(lateralPlan=NS(position=NS()))))
  paths = ("common/filter_simple.py", "selfdrive/controls/lib/lane_planner_2.py",
           "selfdrive/controls/lib/lateral_planner.py")
  # Keep module globals separate: the original planner and lane geometry had
  # different CAMERA_OFFSET constants. Merging their namespaces changes paths.
  for path in paths:
    module = dict(namespace)
    load_definitions((REPO / path).read_text() if sources is None else sources[path], path, module)
    exported = "FirstOrderFilter" if path.endswith("filter_simple.py") else "LanePlanner" if path.endswith("lane_planner_2.py") else None
    if exported is not None:
      namespace[exported] = module[exported]
    else:
      namespace = module
  return namespace


class Inputs(dict):
  def __init__(self, *, speed=15., desire=Desire.none, line_prob=.9, width=3.6, curvature=.001):
    t = np.linspace(0., 10., 33)
    x = np.arange(33) * 4.
    y = curvature * x ** 2 + .4
    def line(lateral):
      return NS(t=t, x=x, y=curvature * x ** 2 + lateral)
    model = NS(position=NS(x=x, y=y, z=np.zeros(33), t=t),
               orientation=NS(x=np.zeros(33), z=np.linspace(.1, .3, 33)),
               orientationRate=NS(z=np.linspace(.01, .03, 33)),
               velocity=NS(x=np.full(33, speed), y=np.zeros(33), z=np.zeros(33)),
               acceleration=NS(x=np.zeros(33)),
               laneLines=[line(-1.5*width), line(-.5*width), line(.5*width), line(1.5*width)],
               roadEdges=[line(-2*width), line(2*width)],
               roadEdgeStds=[.1, .1], laneLineProbs=[line_prob]*4, laneLineStds=[.1]*4,
               meta=NS(desire=desire, desireState=[0.]*5, laneWidthLeft=3.6, laneWidthRight=3.6))
    super().__init__(modelV2=model, controlsState=NS(curvature=curvature),
                     carState=NS(vEgo=speed), carrotMan=NS(vTurnSpeed=200.),
                     liveParameters=NS(centerToFrontRatio=0.))
    self.logMonoTime = {"modelV2": 123456789}

  def all_checks(self, service_list):
    return True


def create_planner(settings=None, sources=None):
  namespace = planner_namespace(settings or Settings(), sources)
  car = NS(wheelbase=2.9, centerToFront=1.2, mass=2000., tireStiffnessFront=100000., tireStiffnessRear=100000.)
  return namespace["LateralPlanner"](car)


def create_controls(settings=None, source=None):
  """Run the complete state_control method with actual curvature clipping."""
  namespace = dict(np=np, math=math, DT_CTRL=.01, ACCELERATION_DUE_TO_GRAVITY=9.8, SupportsFloat=SupportsFloat,
                   MIN_LATERAL_CONTROL_SPEED=.3, CV=NS(MS_TO_KPH=3.6, KPH_TO_MS=1/3.6),
                   cloudlog=NS(error=lambda *_: None), ACTUATOR_FIELDS=("accel", "aTarget", "jerk", "curvature", "torque", "steeringAngleDeg"),
                   LaneChangeState=NS(off=0), LaneChangeDirection=NS(left=1, right=2),
                   # ms-xy1.0: controlsd keeps the carrot-wip vehicle-fault guard
                   inhibit_faulted_controls=inhibit_faulted_controls,
                   resolve_vehicle_model_steer_ratio=resolve_vehicle_model_steer_ratio,
                   lateral_vehicle_parameters=lateral_vehicle_parameters,
                   laneless_curvature_smooth_tau=laneless_curvature_smooth_tau,
                   car=NS(CarControl=NS(new_message=lambda: NS(actuators=NS())),
                          CarState=NS(GearShifter=NS(neutral="neutral", park="park", reverse="reverse", unknown="unknown"))))
  helpers_path = REPO / "selfdrive/controls/lib/drive_helpers.py"
  helpers = ast.parse(helpers_path.read_text())
  constants = {"MIN_SPEED", "MAX_CURVATURE", "MAX_LATERAL_JERK", "MAX_LATERAL_ACCEL_NO_ROLL", "MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED"}
  helpers.body = [node for node in helpers.body if
                  isinstance(node, ast.FunctionDef) and node.name in ("clip_curvature", "clamp") or
                  isinstance(node, ast.Assign) and any(isinstance(target, ast.Name) and target.id in constants for target in node.targets)]
  exec(compile(helpers, str(helpers_path), "exec"), namespace)
  path = "selfdrive/controls/controlsd.py"
  tree = ast.parse((REPO / path).read_text() if source is None else source)
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "Controls")
  cls.body = [node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == "state_control"]
  exec(compile(ast.Module(body=[cls], type_ignores=[]), path, "exec"), namespace)
  control = namespace["Controls"]()
  control.params = settings or Settings(SteerRatioRate=100)
  control.CP = NS(minSteerSpeed=0., openpilotLongitudinalControl=True, lateralTuning=NS(which=lambda: "pid"))
  control.CI = NS(get_pid_accel_limits=lambda *_: (-2., 2.))
  control.VM = NS(update_geometry=lambda *_: None, update_params=lambda *_: None, calc_curvature=lambda angle, speed, roll: angle / 100.)
  control.LoC = NS(long_control_state=1, reset=lambda: None, update=lambda *_: (.1, .2, .3))
  control.LaC = NS(reset=lambda: None, update=lambda active, cs, vm, lp, limited, curvature, *args, **kwargs: (curvature, curvature*10., None))
  control.carrot_controls = NS(lat_suspend_control=lambda cs, active: active)
  control.steer_limited_by_controls = False
  control.desired_curvature = 0.
  # ms-xy1.0: carrot-wip startup gate and steer-ratio guard (lateral_readiness / steer_ratio).
  control.lateral_startup = LateralStartupGate(ready=True)
  # Lateral already running: the first-engagement latch is covered by test_wip_lateral_ports.
  control.lateral_started = True
  return control, namespace["clip_curvature"]


def control_inputs(*, speed=15., active=True, roll=0.):
  sm = Inputs(speed=speed)
  sm["carState"].__dict__.update(steeringAngleDeg=3., gearShifter="drive", standstill=False,
                               latEnabled=active, steerFaultTemporary=False, steerFaultPermanent=False,
                               vCruise=80.)
  sm["liveParameters"] = NS(stiffnessFactor=1., steerRatio=14., angleOffsetDeg=0., roll=roll, centerToFrontRatio=0.)
  sm["modelV2"].meta.__dict__.update(laneChangeState=0, laneChangeDirection=0)
  sm["modelV2"].action = NS(desiredCurvature=.02)
  sm["selfdriveState"] = NS(active=active, enabled=active)
  sm["onroadEvents"] = []
  sm["longitudinalPlan"] = NS()
  sm["radarState"] = NS()
  sm.frame = 100
  sm.recv_frame = {"longitudinalPlan": 100}
  return sm


class LanelessPlannerStandalone(unittest.TestCase):
  def test_controller_uses_model_smoothing_and_curvature_limits(self):
    for speed in (0., 1., 15., 35.):
      for active in (False, True):
        for roll in (-.1, 0., .1):
          with self.subTest(speed=speed, active=active, roll=roll):
            control, clip = create_controls(Settings(SteerRatioRate=100, LatSmoothSec=999, SteerActuatorDelay=999, UseLaneLineCurveSpeed=-999))
            sm = control_inputs(speed=speed, active=active, roll=roll)
            control.sm = sm
            expected = 0.
            for frame in range(50):
              target = .02 if frame < 25 else -.01
              sm["modelV2"].action.desiredCurvature = target
              # carrot-wip 4e9f9869a: low-speed straight-road damping lengthens the 0.1 s time constant.
              tau = laneless_curvature_smooth_tau(speed, target, expected)
              command = expected + (1 - np.exp(-.01/tau)) * (target - expected) if active and speed > .3 else -math.radians(3.)/100.
              expected, _ = clip(speed, expected, command, roll)
              cc, _ = control.state_control()
              self.assertAlmostEqual(cc.actuators.curvature, expected, places=15)
              self.assertEqual(cc.latActive, active and speed > .3)

  def test_geometry_and_stale_lane_settings_cannot_replace_model_path_or_yaw(self):
    settings = Settings(UseLaneLineSpeed=1, UseLaneLineCurveSpeed=1, LatMpcInputOffset=10000)
    for speed in (0., 1., 5., 15., 35.):
      for desire in (Desire.none, Desire.laneChangeLeft, Desire.laneChangeRight, Desire.turnLeft):
        for line_prob, width in ((0., 3.6), (.9, 2.2), (.99, 6.5)):
          with self.subTest(speed=speed, desire=desire, probability=line_prob, width=width):
            planner = create_planner(settings)
            sm = Inputs(speed=speed, desire=desire, line_prob=line_prob, width=width)
            original = sm["modelV2"].position.y.copy()
            for _ in range(24):
              planner.update(sm, NS(atc_active=desire != Desire.none))
            _, parameters, path, heading, yaw_rate = planner.lat_mpc.inputs
            np.testing.assert_array_equal(path, original + .12)
            np.testing.assert_array_equal(heading, sm["modelV2"].orientation.z)
            np.testing.assert_array_equal(yaw_rate, sm["modelV2"].orientationRate.z)
            np.testing.assert_array_equal(parameters[:, 0], np.full(33, max(speed, 1.)))
            np.testing.assert_array_equal(sm["modelV2"].position.y, original)
            messages = []
            planner.publish(sm, NS(send=lambda name, message, output=messages: output.append((name, message))), None)
            name, message = messages[0]
            self.assertEqual(name, "lateralPlan")
            self.assertFalse(hasattr(message.lateralPlan, "useLaneLines"))
            self.assertEqual(message.lateralPlan.modelMonoTime, 123456789)
            self.assertTrue(message.lateralPlan.mpcSolutionValid)
            np.testing.assert_array_equal(message.lateralPlan.dPathPoints, path)

  def test_active_path_offset_and_mpc_settings_still_refresh(self):
    settings = Settings()
    planner = create_planner(settings)
    sm = Inputs()
    planner.update(sm, NS(atc_active=False))
    self.assertEqual(planner.lat_mpc.weights, (1., .11, 0., .04, 700.))
    settings.values.update(PathOffset=-17, LatMpcPathCost=125, LatMpcMotionCost=20,
                           LatMpcAccelCost=5, LatMpcJerkCost=7, LatMpcSteeringRateCost=800)
    for _ in range(100):
      planner.update(sm, NS(atc_active=False))
    np.testing.assert_array_equal(planner.lat_mpc.inputs[2], sm["modelV2"].position.y - .17)
    self.assertEqual(planner.lat_mpc.weights, (1.25, .2, .05, .07, 800.))

  def test_existing_curve_offset_is_retained_and_frozen_during_lane_change(self):
    planner = create_planner(Settings(PathOffset=0, AdjustLaneOffset=20))
    sm = Inputs()
    sm["carrotMan"].vTurnSpeed = 50.
    planner.update(sm, NS(atc_active=False))
    offset = planner.LP.offset_total
    self.assertGreater(offset, 0.)
    sm["modelV2"].meta.desire = Desire.laneChangeRight
    sm["carrotMan"].vTurnSpeed = -50.
    for _ in range(24):
      planner.update(sm, NS(atc_active=True))
      np.testing.assert_array_equal(planner.lat_mpc.inputs[2], sm["modelV2"].position.y + offset)


if __name__ == "__main__":
  unittest.main()
