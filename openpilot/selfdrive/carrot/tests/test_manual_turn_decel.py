"""The fully latched turn-signal lever's deceleration (carrot_serv source "turn") and what cancels it."""
import pytest

from openpilot.selfdrive.carrot.tests.test_vehicle_navi_atc import make_drive

DT = 0.05
KPH = 3.6


class Lever:
  def __init__(self, drive, v_kph=60.):
    self.drive, self.cs = drive, drive.cs
    drive.params.bools = {}
    self.cs.vEgo = self.cs.vEgoCluster = v_kph / KPH
    self.cs.blinkerLever, self.cs.leftBlinker, self.cs.rightBlinker = 0, True, False
    self.cs.gasPressed, self.cs.steeringAngleDeg = False, 0.
    self.step()

  def step(self, seconds=DT, *, gas=None, lever=None, v_kph=None):
    if gas is not None:
      self.cs.gasPressed = gas
    if lever is not None:
      self.cs.blinkerLever = lever
    if v_kph is not None:
      self.cs.vEgo = self.cs.vEgoCluster = v_kph / KPH
    for _ in range(round(seconds / DT)):
      self.result = self.drive.update(dt=DT, move=self.cs.vEgo * DT)
    return self.speed

  @property
  def speed(self):
    """The turn target in km/h, None when another source (no limit) is chosen."""
    return self.result.desiredSpeed if self.result.desiredSource == 'turn' else None


@pytest.fixture
def lever(monkeypatch):
  return Lever(make_drive(monkeypatch))


def test_full_latch_decelerates_from_the_current_speed(lever):
  assert lever.step(lever=1) is None
  assert lever.step(lever=2) == pytest.approx(55, abs=1)
  assert lever.step(4.) == pytest.approx(55 - 4 * 0.7 * KPH, abs=1)


@pytest.mark.parametrize("held,cancelled", [(0.05, False), (0.5, False), (0.95, False), (1.1, True), (3., True)])
def test_gas_cancels_only_after_one_second(lever, held, cancelled):
  lever.step(2., lever=2)
  lever.step(held, gas=True)
  assert (lever.speed is None) == cancelled
  lever.step(1., gas=False)
  assert (lever.speed is None) == cancelled


def test_gas_held_since_before_the_latch_counts_from_the_latch(lever):
  lever.step(5., gas=True)
  assert lever.step(0.95, lever=2) is not None
  assert lever.step(0.1) is None


def test_short_presses_do_not_add_up(lever):
  lever.step(1., lever=2)
  for _ in range(4):
    assert lever.step(0.6, gas=True) is not None
    assert lever.step(0.2, gas=False) is not None


def test_deceleration_continues_from_the_speed_at_the_release(lever):
  lever.step(3., lever=2)
  lever.step(0.8, gas=True, v_kph=58.)
  assert lever.step(gas=False) == pytest.approx(53, abs=1)  # not further down for the time on the pedal
  assert lever.step(2.) == pytest.approx(53 - 2 * 0.7 * KPH, abs=1)


def test_cancel_holds_until_the_lever_leaves_the_latch(lever):
  lever.step(1., lever=2)
  lever.step(1.2, gas=True)
  assert lever.step(3., gas=False) is None
  lever.step(lever=0)
  assert lever.step(lever=2) == pytest.approx(55, abs=1)


@pytest.mark.parametrize("cancel", [{"steeringAngleDeg": 70.}, {"steeringAngleDeg": -75.}])
def test_steering_still_cancels_at_once(lever, cancel):
  lever.step(1., lever=2)
  for name, value in cancel.items():
    setattr(lever.cs, name, value)
  assert lever.step() is None


def test_intersection_entry_still_cancels_at_once(lever):
  lever.step(1., lever=2)
  lever.drive.serv.left_side.edge_far = True
  assert lever.step() is None
