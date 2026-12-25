"""LanelessCentering: the port of bin9208's centring gives the original's numbers, and it lets go whenever it must not act."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.laneless_centering import (ACCEL_MAX, DT, LEARNT_DEFAULT, Centering, LanelessCentering,
                                                                 Road, Strength, keeping_lane, road_from_model)
from openpilot.selfdrive.controls.tests.test_lane_change_strength import run_controlsd
from openpilot.selfdrive.modeld.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)
V = 70. / 3.6


def lane(centre=0., path=0., bend=0., width=3.5, probs=(.9, .9)):
  """centre and path: m to the right of the car; bend: 1/m of the road."""
  road = bend * X ** 2 / 2
  return Road(X.tolist(), (road + centre - width / 2).tolist(), (road + centre + width / 2).tolist(), *probs, X.tolist(), (road + path).tolist())


def settle(road, seconds=6., strength=1., allowed=True, v=V, curvature=0., tool=None, limit=None):
  tool = tool or Centering()
  for _ in range(round(seconds / DT)):
    tool.update(road, strength, strength if limit is None else limit, allowed, v, curvature)
  return tool.accel, tool


def original_input(step):
  """The drive behind ORIGINAL: speed, curvature, lane offset, width, line probabilities and permission all change."""
  t = step * DT
  v = 16. + 6. * math.sin(t / 7.)
  curvature = .004 * math.sin(t / 5.)
  road = lane(.45 * math.sin(t / 4.) + (.7 if 17. < t < 19. else 0.), .3 * math.sin(t / 3.), curvature, 3.4 + .5 * math.sin(t / 6.),
              (.55 + .4 * math.sin(t / 2.), .9))
  return road, (1. if t < 20. else .7), (1. if t < 20. else 1.5), 12. < t % 14. or t % 14. < 11., v, curvature


# Curvature, lateral acceleration and `clear` every 2.5 s, from the compiled Rust code.
ORIGINAL = (
  (1.3856913615389e-05, 0.0045344281, True),
  (1.2229862114001e-04, 0.0485483043, False),
  (3.3096638269385e-04, 0.1496377796, False),
  (5.1047485598393e-04, 0.2456836392, False),
  (6.9394174151266e-05, 0.0331721578, False),
  (2.1126852754056e-05, 0.0093607901, False),
  (-1.1055564784069e-04, -0.0424610739, False),
  (2.6300737025749e-04, 0.0823231277, False),
  (-1.4576046301429e-03, -0.3534856200, False),
  (-8.7707214402168e-04, -0.1600232102, False),
  (1.4213798469003e-04, 0.0196463593, True),
  (1.8954400076249e-03, 0.2106262486, True),
  (2.3414970806944e-03, 0.2348573647, False),
  (2.7605204140566e-03, 0.2896893621, False),
  (1.0161688366636e-03, 0.1274538150, False),
  (0.0000000000000e+00, 0.0000000000, False),
)


def test_the_numbers_are_those_of_the_original():
  tool, seen = Centering(), []
  for step in range(4000):
    correction = tool.update(*original_input(step))
    if step % 250 == 249:
      seen.append((correction, tool.accel, tool.clear))
  assert len(seen) == len(ORIGINAL)
  for (correction, accel, clear), expected in zip(seen, ORIGINAL, strict=True):
    assert correction == pytest.approx(expected[0], abs=1e-12) and accel == pytest.approx(expected[1], abs=1e-9) and clear == expected[2]


@pytest.mark.parametrize("sign", (-1., 1.))
def test_pushes_toward_the_centre_within_the_cap(sign):
  accel, _ = settle(lane(.4 * sign))
  assert .05 < accel * sign <= ACCEL_MAX
  assert abs(settle(lane(.8 * sign), 10., 2.)[0]) == pytest.approx(2 * ACCEL_MAX, abs=1e-3)
  assert settle(lane(0.))[0] == 0. and settle(lane(.04 * sign, .01 * sign))[0] == pytest.approx(0., abs=.01)


def test_never_pushes_past_the_centre():
  # The car is 0.3 m right of the centre, the model's path 0.5 m left of it: no help from here.
  assert settle(lane(-.3, -.8))[0] == pytest.approx(0., abs=1e-6)


@pytest.mark.parametrize("change", ({"allowed": False}, {"v": 25. / 3.6}, {"curvature": 1. / 35.}, {"strength": 0.}))
def test_nothing_without_permission_speed_a_gentle_road_or_a_setting(change):
  assert settle(lane(.5), **change)[0] == 0.


@pytest.mark.parametrize("road", (lane(.5, probs=(.1, .1)), lane(.5, width=2.2), lane(.5, width=4.8), Road(),
                                  lane(math.nan), lane(.5, math.nan), lane(.5, probs=(math.nan, 2.))))
def test_nothing_without_a_believable_lane(road):
  assert settle(road)[0] == 0.


def test_a_bad_number_starts_over_and_leaves_nothing_behind():
  accel, tool = settle(lane(.4))
  assert accel > .05
  for v, curvature in ((math.nan, 0.), (V, math.nan), (-1., 0.)):
    assert tool.update(lane(.4), 1., 1., True, v, curvature) == 0. and tool.accel == 0. and tool.integral == 0.


def test_comes_in_slowly_and_is_gone_within_a_second():
  tool, road, last = Centering(), lane(.5), 0.
  for _ in range(400):
    tool.update(road, 1., 1., True, V, 0.)
    assert abs(tool.accel - last) <= .25 * DT + 1e-12
    last = tool.accel
  assert last > .1
  for step in range(100):
    tool.update(road, 1., 1., False, V, 0.)
    assert abs(tool.accel - last) <= 1. * DT + 1e-12
    last = tool.accel
    if step == 49:
      assert last < .05
  assert last == 0.


def test_a_swapped_lane_is_not_followed():
  _, tool = settle(lane(.1))
  before = tool.accel
  assert settle(lane(.9), .9, tool=tool)[0] <= before + 1e-9


def test_a_model_that_holds_to_one_side_is_brought_to_the_centre():
  """The car follows a model that aims for a line 19 cm right of the centre."""
  def drive(strength):
    preferred, ahead, y, heading, curvature, tool, lowest = .19, V * 2.5, .19, 0., 0., Centering(), 0.
    for _ in range(4000):
      part = np.minimum(X / ahead, 1.)
      lines = -y - heading * X
      road = Road(X.tolist(), (lines - 1.75).tolist(), (lines + 1.75).tolist(), .9, .9, X.tolist(),
                  ((preferred - y) * part - heading * X * (1. - part)).tolist())
      model = 2. * (preferred - y - heading * ahead) / ahead ** 2
      curvature += (model + tool.update(road, strength, strength, True, V, model) - curvature) * DT / .25
      heading += V * curvature * DT
      y += V * heading * DT
      lowest = min(lowest, y)
    return y, lowest
  assert drive(0.)[0] == pytest.approx(.19, abs=.01)
  end, lowest = drive(1.)
  assert abs(end) < .09 and lowest > -.05


# ---- automatic strength

def shake_drive(tool, setting, stored, shake, response=1., minutes=60):
  strength = 0.
  for step in range(minutes * 6000):
    strength = tool.apply(setting, stored)
    wave = math.sin(step * DT * 1.1 * math.tau) * math.sqrt(2.)
    accel = wave * shake * strength / .67
    command = accel + wave * .02
    saved = tool.learn(True, strength, accel, command, command * response)
    stored = stored if saved is None else saved
  return strength, stored


def test_a_car_that_shakes_more_gets_less():
  assert shake_drive(Strength(), 150, 80, 2.9e-3, minutes=30)[0] > .95
  assert .55 < shake_drive(Strength(), 150, 80, 5.4e-3, minutes=30)[0] < .75
  assert shake_drive(Strength(), 150, 80, 20e-3, minutes=40)[0] == pytest.approx(.5, abs=.01)


def test_one_minute_moves_it_a_little():
  tool = Strength()
  assert shake_drive(tool, 150, 80, 20e-3, minutes=1) == (.8, 80)
  strength, stored = shake_drive(tool, 150, 80, 20e-3, minutes=1)
  assert .75 < strength < .8 and stored == 77


def test_the_setting_and_the_limits_hold():
  assert [Strength().apply(setting, LEARNT_DEFAULT) for setting in (60, 30, 150, 0)] == [.6, .3, .8, 0.]
  assert all(.5 <= Strength().apply(200, stored) <= 1. for stored in (-5, 0, 10, 900))


def test_its_own_save_is_not_a_change_by_hand():
  tool = Strength()
  tool.apply(150, 80)
  tool.learnt, tool.saved = 76.6, 77
  assert tool.apply(150, 80) == tool.apply(150, 77) == pytest.approx(.766)   # before and after the write has landed
  assert tool.apply(150, 95) == pytest.approx(.95)


def test_breaks_and_bad_values_are_not_measured():
  tool = Strength()
  strength = tool.apply(100, 80)
  for _ in range(500):
    tool.learn(False, strength, .1, .1, .1)
    tool.learn(True, strength, math.nan, .1, .1)
  assert tool.window[0] == 0.
  for _ in range(205):
    tool.learn(True, strength, .15, .15, .15)
  assert tool.window[0] > 0. and tool.window[1] < 1e-9


# ---- when it may act, with real messages

def model(centre=.5, state=log.LaneChangeState.off, desire=(1., 0., 0., 0., 0., 0., 0., 0.)):
  message = log.ModelDataV2.new_message()
  message.meta.laneChangeState = state
  message.meta.desireState = list(desire)
  for line, y in zip(message.init('laneLines', 4), (-5.25, -1.75, 1.75, 5.25), strict=True):
    line.x, line.y = X.tolist(), [y + centre] * len(X)
  message.laneLineProbs = [.9] * 4
  message.position.x, message.position.y = X.tolist(), [0.] * len(X)
  return message.as_reader()


def radar(left=False, right=False, left_seen=True, right_seen=True):
  message = log.RadarState.new_message()
  message.lineObjectLeft = {"valid": left_seen, "status": left}
  message.lineObjectRight = {"valid": right_seen, "status": right}
  return message.as_reader()


class Params(dict):
  def __init__(self, setting=100, auto=0, learnt=80):
    super().__init__(LanelessCentering=setting, LanelessCenteringAuto=auto, LanelessCenteringLearned=learnt)

  def get_int(self, key):
    return self[key]

  put_int_nonblocking = dict.__setitem__


class SM(dict):
  def __init__(self, model_message=None, radar_state=None, atc="none"):
    super().__init__(modelV2=model_message or model(), radarState=radar_state or radar(), carrotMan=NS(atcType=atc))
    self.frame, self.recv_frame, self.updated = 0, {"modelV2": 0, "radarState": 0}, {}

  def step(self, services=("modelV2", "radarState")):
    self.frame += 1
    new = self.frame % 5 == 1
    self.updated = {name: new and name in services for name in self.recv_frame}
    self.recv_frame.update({name: self.frame for name, updated in self.updated.items() if updated})


def run(tool, sm, seconds=6., services=("modelV2", "radarState"), **car_state):
  state = NS(**{"vEgo": V, "steeringPressed": False, "leftBlinker": False, "rightBlinker": False, **car_state})
  for _ in range(round(seconds / DT)):
    sm.step(services)
    correction = tool.update(sm, state, 0., 0.)
  assert correction == pytest.approx(tool.accel / V ** 2)
  return tool.accel


def test_acts_in_its_lane():
  assert run(LanelessCentering(Params()), SM()) > .1
  assert run(LanelessCentering(Params()), SM(model(-.5))) < -.1


@pytest.mark.parametrize("sm, car_state", [
  (SM(atc="atc left"), {}), (SM(atc="turn right"), {}), (SM(atc="fork left"), {}),
  (SM(model(state=log.LaneChangeState.preLaneChange)), {}), (SM(model(state=log.LaneChangeState.laneChangeStarting)), {}),
  (SM(model(desire=(.7, 0., 0., .15, .1, 0., 0., 0.))), {}), (SM(model(desire=())), {}),
  (SM(), {"steeringPressed": True}), (SM(), {"leftBlinker": True}), (SM(), {"rightBlinker": True})])
def test_something_else_has_the_wheel(sm, car_state):
  assert run(LanelessCentering(Params()), sm, **car_state) == 0.


@pytest.mark.parametrize("atc", ("", "none", "straight", "atc left prepare", "atc right canceled", "turn left done"))
def test_a_maneuver_that_is_not_running_leaves_it_on(atc):
  assert keeping_lane(model(), atc)
  assert run(LanelessCentering(Params()), SM(atc=atc)) > .1


def test_no_push_toward_a_line_with_something_on_it():
  for centre, sides in ((.5, {"right": True}), (.5, {"right_seen": False}), (-.5, {"left": True}), (-.5, {"left_seen": False}),
                        (.5, {"left_seen": False, "right_seen": False})):
    assert run(LanelessCentering(Params()), SM(model(centre), radar(**sides))) == 0.
  # The other side does not matter.
  assert run(LanelessCentering(Params()), SM(model(.5), radar(left=True, left_seen=False))) > .1
  assert run(LanelessCentering(Params()), SM(model(-.5), radar(right=True, right_seen=False))) < -.1


def test_an_object_that_appears_ends_the_push_quickly():
  tool, sm = LanelessCentering(Params()), SM()
  assert run(tool, sm) > .1
  sm["radarState"] = radar(right=True)
  assert run(tool, sm, .5) < .05
  assert run(tool, sm, .5) == 0.
  sm["radarState"] = radar()
  assert run(tool, sm, 4.) > .1


def test_old_data_ends_the_push():
  tool, sm = LanelessCentering(Params()), SM()
  assert run(tool, sm) > .1
  assert run(tool, sm, 1.2, services=("modelV2",)) == 0.
  assert run(tool, sm) > .1
  assert run(tool, sm, .3, services=("radarState",)) == 0.


def test_the_setting_is_read_while_driving():
  params, sm = Params(0), SM()
  tool = LanelessCentering(params)
  assert run(tool, sm) == 0. and tool.centering.last_car is None
  params["LanelessCentering"] = 100
  tool.read_settings()
  assert run(tool, sm) > .1
  params["LanelessCentering"] = 0
  tool.read_settings()
  assert run(tool, sm, .1) > 0. and run(tool, sm, 1.) == 0.


def test_the_automatic_strength_is_used_and_stored():
  params = Params(150, auto=1)
  tool, sm = LanelessCentering(params), SM(model(.2))
  automatic = run(tool, sm)
  assert automatic < run(LanelessCentering(Params(150)), SM(model(.2)))
  # A smooth ride: one clear minute raises the learnt strength a tenth of the way to 100 %.
  run(tool, sm, 61.)
  assert params["LanelessCenteringLearned"] == 82


def test_controlsd_adds_it_to_the_model_and_nothing_at_zero():
  sm = SM(model(.5))
  kept = {"modelV2": sm["modelV2"], "radarState": radar(), "carrotMan": sm["carrotMan"]}
  off = run_controlsd(100, stored=Params(0), messages=kept, frames=600)
  assert off == 0.
  assert ACCEL_MAX * .8 < run_controlsd(100, stored=Params(), messages=kept, frames=600) <= ACCEL_MAX + 1e-6
  assert run_controlsd(100, stored=Params(), messages=kept, frames=600, lat_active=False) == 0.
  assert run_controlsd(100, stored=Params(), messages=kept, frames=600, steering=True) == 0.


def test_a_model_without_lines_gives_no_road():
  assert road_from_model(log.ModelDataV2.new_message().as_reader()) == Road()
