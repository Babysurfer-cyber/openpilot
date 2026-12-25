"""LaneChangeStrength: only the lane-change part of the model's steering, only while the change runs, never without limits."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.lane_change_strength import (GAIN_RATE, MAX_LAT_ACCEL, MAX_STRENGTH, ROAD_WEIGHTS,
                                                                   LaneChangeStrength, road_curvature)
from openpilot.selfdrive.controls.lib.laneless_centering import LanelessCentering
from openpilot.selfdrive.modeld.constants import ModelConstants

STARTING = log.LaneChangeState.laneChangeStarting
X = np.array(ModelConstants.X_IDXS)
V = 20.   # m/s
SIDES = {'left': (log.Desire.laneChangeLeft, -1.), 'right': (log.Desire.laneChangeRight, 1.)}


@pytest.fixture(params=SIDES)
def side(request):
  return SIDES[request.param]


def model(curvature, desire=log.Desire.laneChangeRight, state=STARTING, road=0., heading=0., offsets=(-5.1, -1.7, 1.7, 5.1), edges=(-7., 7.)):
  """A real modelV2: road is the bend of the road (1/m), heading the car's angle to it, offsets the lines beside the car."""
  message = log.ModelDataV2.new_message()
  message.action.desiredCurvature = curvature
  message.meta.laneChangeState = state
  message.meta.desire = desire
  for name, values in (('laneLines', offsets), ('roadEdges', edges)):
    lines = message.init(name, len(values))
    for line, y in zip(lines, values, strict=True):
      line.x = X.tolist()
      line.y = (y + heading * X + road * X ** 2 / 2).tolist()
  return message.as_reader()


def settle(strength, modeldata, seconds=1., v=V, steering=False, tool=None):
  tool = tool or LaneChangeStrength()
  for frame in range(round(seconds * 100)):
    output = tool.update(modeldata, frame % 5 == 0, v, steering, strength)
  return output, tool


@pytest.mark.parametrize("road", (0., .004, -.004))
def test_only_the_lane_change_part_is_stronger(side, road):
  desire, sign = side
  part = sign * .5 / V ** 2
  output, _ = settle(1.3, model(road + part, desire, road=road, heading=.03 * sign))
  assert output == pytest.approx(road + 1.3 * part, abs=1e-6)
  # Straightening up in the new lane is stronger as well, or the car would run wide.
  output, _ = settle(1.3, model(road - part, desire, road=road))
  assert output == pytest.approx(road - 1.3 * part, abs=1e-6)


def test_a_bend_alone_is_not_made_stronger(side):
  output, _ = settle(1.5, model(.006, side[0], road=.006))
  assert output == pytest.approx(.006, abs=1e-6)


@pytest.mark.parametrize("strength", (1., .5, 0., -1., math.nan))
def test_100_percent_or_a_bad_value_is_the_model_itself(side, strength):
  data = model(.0021, side[0])
  assert settle(strength, data)[0] == data.action.desiredCurvature


@pytest.mark.parametrize("state, desire", [
  (log.LaneChangeState.off, log.Desire.none), (log.LaneChangeState.preLaneChange, log.Desire.keepRight),
  (log.LaneChangeState.laneChangeFinishing, log.Desire.none), (log.LaneChangeState.off, log.Desire.turnRight),
  (STARTING, log.Desire.none)])
def test_nothing_changes_without_a_running_lane_change(state, desire):
  data = model(.0021, desire, state)
  assert settle(MAX_STRENGTH, data)[0] == data.action.desiredCurvature


def test_the_driver_steering_ends_the_extra_and_release_brings_it_back(side):
  desire, sign = side
  part = sign * .5 / V ** 2
  data = model(part, desire)
  _, tool = settle(1.5, data)
  assert settle(1.5, data, steering=True, tool=tool)[0] == data.action.desiredCurvature
  assert settle(1.5, data, tool=tool)[0] == pytest.approx(1.5 * part, abs=1e-6)


def test_the_extra_comes_and_goes_smoothly(side):
  desire, sign = side
  part = sign * .5 / V ** 2
  tool, change, after = LaneChangeStrength(), model(part, desire), model(part, log.Desire.none, log.LaneChangeState.off)
  outputs = [tool.update(change, i % 5 == 0, V, False, 1.5) for i in range(100)] + \
            [tool.update(after, i % 5 == 0, V, False, 1.5) for i in range(100)]
  steps = np.abs(np.diff([part, *outputs])) * V ** 2
  assert steps.max() <= .5 * GAIN_RATE * .01 + 1e-6
  assert outputs[99] == pytest.approx(1.5 * part, abs=1e-6) and outputs[-1] == after.action.desiredCurvature


@pytest.mark.parametrize("part", (.5, .9, 1.4, -1.4))
@pytest.mark.parametrize("v", (9., 20., 33.))
def test_the_lane_change_part_stays_within_its_limit(part, v):
  output, _ = settle(9., model(part / v ** 2), v=v)
  assert abs(output) * v ** 2 == pytest.approx(min(max(abs(part), MAX_LAT_ACCEL), abs(part) * MAX_STRENGTH), abs=1e-4)
  assert output * part > 0


def test_a_wrong_road_estimate_can_add_little():
  """Whatever the lines look like, the output never moves further than this from the model."""
  rng = np.random.default_rng(3)
  worst = MAX_LAT_ACCEL * (1 - 1 / MAX_STRENGTH)
  for _ in range(60):
    curvature = rng.uniform(-3, 3) / V ** 2
    output, _ = settle(MAX_STRENGTH, model(curvature, road=rng.uniform(-.02, .02)), .5)
    assert abs(output - curvature) * V ** 2 <= worst + 1e-4


def test_one_wrong_line_does_not_bend_the_road():
  data = model(.001, road=.002).as_builder()
  data.laneLines[2].y = (1.7 - .03 * X ** 2 / 2).tolist()
  assert road_curvature(data.as_reader()) == pytest.approx(.002, abs=1e-5)


@pytest.mark.parametrize("broken", ("missing", "short", "nan"))
def test_without_usable_lines_the_model_is_followed(broken):
  data = model(.0021).as_builder()
  if broken == "missing":
    data.init('laneLines', 0)
    data.init('roadEdges', 0)
  else:
    for line in (*data.laneLines, *data.roadEdges):
      line.y = [1.] * (len(ROAD_WEIGHTS) - 1) if broken == "short" else [math.nan] * len(X)
  data = data.as_reader()
  assert road_curvature(data) is None
  assert settle(MAX_STRENGTH, data)[0] == data.action.desiredCurvature
  # Lost during a change: the extra fades out against the last good road, without a step.
  before, tool = settle(MAX_STRENGTH, model(.0021))
  assert before > .0024
  outputs = [tool.update(data, i % 5 == 0, V, False, MAX_STRENGTH) for i in range(100)]
  assert np.abs(np.diff([before, *outputs])).max() * V ** 2 < .03
  assert outputs[-1] == pytest.approx(.0021, abs=1e-7)


def run_controlsd(setting, *, lat_active=True, steering=False, frames=100, part=.5, stored=None, messages=None):
  """The production state_control with real messages; everything around the lateral target is replaced."""
  path = Path(__file__).parents[1] / "controlsd.py"
  tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
  tree.body = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.ClassDef))]
  from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, laneless_curvature_smooth_tau
  from openpilot.common.realtime import DT_CTRL
  from openpilot.common.constants import CV
  from typing import SupportsFloat
  namespace = {
    "math": math, "np": np, "car": car, "CV": CV, "DT_CTRL": DT_CTRL, "MIN_LATERAL_CONTROL_SPEED": .3, "ACTUATOR_FIELDS": (),
    "SupportsFloat": SupportsFloat, "clip_curvature": clip_curvature, "laneless_curvature_smooth_tau": laneless_curvature_smooth_tau,
    "LaneChangeState": log.LaneChangeState, "LaneChangeDirection": log.LaneChangeDirection, "LaneChangeStrength": LaneChangeStrength,
    "resolve_vehicle_model_steer_ratio": lambda *_: 15., "lateral_vehicle_parameters": lambda sm, _: sm["liveParameters"],
    "inhibit_faulted_controls": lambda *_: None,
  }
  exec(compile(tree, str(path), "exec"), namespace)
  controls = namespace["Controls"].__new__(namespace["Controls"])
  stored = {"LaneChangeStrength": setting, **(stored or {})}
  controls.params = SimpleNamespace(get_float=lambda _: 0., get_bool=lambda _: False, get_int=lambda key: stored.get(key, 0))
  controls.CP = SimpleNamespace(brand="hyundai", minSteerSpeed=0., openpilotLongitudinalControl=True,
                                lateralTuning=SimpleNamespace(which=lambda: "none"))
  controls.CI = SimpleNamespace(get_pid_accel_limits=lambda *_: (-3., 2.))
  controls.VM = SimpleNamespace(update_geometry=lambda *_: None, update_params=lambda *_: None, calc_curvature=lambda *_: 0.)
  controls.LoC = SimpleNamespace(update=lambda *_: (0., 0., 0.), reset=lambda: None, long_control_state="off")
  followed = []
  controls.LaC = SimpleNamespace(reset=lambda: None, update=lambda *args, **_: (followed.append(args[5]), (0., 0., None))[1])
  controls.lateral_startup = SimpleNamespace(update=lambda *_: True)
  controls.carrot_controls = SimpleNamespace(lat_suspend_control=lambda _, active: active)
  controls.steer_limited_by_controls, controls.lateral_started = False, True
  controls.curvature = controls.desired_curvature = 0.
  controls.lane_change_strength, controls.lane_change_strength_setting = LaneChangeStrength(), 1.
  controls.laneless_centering = LanelessCentering(controls.params)

  class SubMaster(dict):
    frame, updated, recv_frame = 0, {"modelV2": True}, {"longitudinalPlan": 0, "modelV2": 0, "radarState": 0}
  controls.sm = SubMaster(
    carState=car.CarState.new_message(vEgo=V, gearShifter="drive", latEnabled=lat_active, steeringPressed=steering),
    liveParameters=SimpleNamespace(stiffnessFactor=1., steerRatio=15., angleOffsetDeg=0., roll=0.), longitudinalPlan=None,
    modelV2=model(part / V ** 2), selfdriveState=SimpleNamespace(enabled=True, active=True), onroadEvents=[], radarState=None)
  controls.sm.update(messages or {})
  for frame in range(frames):
    controls.sm.frame, controls.sm.updated = frame, {"modelV2": frame % 5 == 0}
    if frame % 5 == 0:
      controls.sm.recv_frame.update(modelV2=frame, radarState=frame)
    controls.state_control()
  return followed[-1] * V ** 2


def test_controlsd_follows_the_setting():
  assert run_controlsd(100) == pytest.approx(.5, abs=1e-3)
  assert run_controlsd(130) == pytest.approx(.65, abs=1e-3)
  assert run_controlsd(130, steering=True) == pytest.approx(.5, abs=1e-3)
  assert run_controlsd(0) == pytest.approx(.5, abs=1e-3)
  assert run_controlsd(150, lat_active=False) == 0.
