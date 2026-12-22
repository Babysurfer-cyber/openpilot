from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.model_decel import ModelDecel


class Messages(dict):
  def __init__(self):
    self.action = SimpleNamespace(desiredAcceleration=-2., desiredVelocity=100., shouldStop=False)
    self.lead = SimpleNamespace(status=False)
    self.car, self.control = SimpleNamespace(vEgo=60 / 3.6, vCluRatio=1.), SimpleNamespace(longActive=True)
    super().__init__(modelV2=SimpleNamespace(timestampEof=10_000_000_000, action=self.action),
                     carState=self.car, carControl=self.control, radarState=SimpleNamespace(leadOne=self.lead))
    self.alive = dict.fromkeys(self, True)
    self.valid = dict.fromkeys(self, True)
    self.recv_time = dict.fromkeys(self, 10.)
    self.decel = ModelDecel()

  def target(self, ratio=100, speed=None, now=10.1, accel=None, stop=None):
    if speed is not None:
      self.car.vEgo = speed / 3.6
    if accel is not None:
      self.action.desiredAcceleration = accel
    if stop is not None:
      self.action.shouldStop = stop
    return self.decel.update(self, now, ratio)


@pytest.fixture
def sm():
  return Messages()


def test_ratio_scales_the_target_speed(sm):
  # 60 km/h with -2 m/s^2 for 2.5 s -> 42 km/h, then the ratio.
  assert sm.target() == pytest.approx(42.)
  assert sm.target(80) == pytest.approx(33.6)
  assert sm.target(120) == pytest.approx(50.4)
  assert sm.target(150) is None


def test_target_is_in_the_planners_cluster_units(sm):
  # The planner multiplies the cap by vCluRatio, so the car must end up aiming at the model's own speed.
  for ratio in (0.93, 1., 1.05):
    sm.car.vCluRatio = ratio
    assert sm.target() * ratio == pytest.approx(42.)
  sm.car.vCluRatio = 0.  # unknown: the planner does not scale either
  assert sm.target() == pytest.approx(42.)


def test_a_light_request_does_not_become_a_hard_one(sm):
  sm.car.vCluRatio = 0.93
  assert sm.target(speed=100., accel=-0.3) * 0.93 == pytest.approx(97.3)


def test_disabled_or_invalid(sm):
  for ratio in (-1, 0, 201):
    assert sm.target(ratio) is None
  for speed in (0, -1, float('nan'), float('inf')):
    assert sm.target(speed=speed) is None


def test_no_acceleration_or_coasting(sm):
  for a in (1., 0., float('nan'), float('-inf')):
    assert sm.target(50, accel=a) is None


def test_noise_around_zero_does_not_switch_it(sm):
  assert [sm.target(accel=a) is not None for a in (-0.05, -0.2, -0.29, 0.1, -0.2)] == [False] * 5
  assert [sm.target(accel=a) is not None for a in (-0.3, -0.2, -0.11, -0.1, -0.2)] == [True, True, True, False, False]


def test_only_while_openpilot_controls_the_speed(sm):
  assert sm.target() is not None
  sm.control.longActive = False
  assert sm.target() is None
  sm.control.longActive = True
  assert sm.target(accel=-0.2) is None  # the released request has to be made again
  sm.alive['carControl'] = False
  assert sm.target(accel=-2.) is None


def test_freshness_and_validity(sm):
  assert sm.target(now=10.26) is None
  assert sm.target(now=9.99) is None
  sm.recv_time['modelV2'] = 10.3
  assert sm.target(now=10.31) is None
  sm.recv_time['modelV2'] = 10.
  for service in ('modelV2', 'carState'):
    for flags in (sm.valid, sm.alive):
      flags[service] = False
      assert sm.target() is None
      flags[service] = True


def test_only_a_stop_at_walking_pace_is_a_zero_cap(sm):
  assert sm.target(speed=8) == 1
  assert sm.target(speed=60, stop=True) == pytest.approx(42.)
  assert sm.target(speed=8) == 0


def test_the_stop_holds_until_the_model_wants_to_go(sm):
  # The request fades before the standstill; the cruise speed must not come back while the model still stops.
  assert [sm.target(speed=v, accel=a, stop=True) for v, a in ((5, -0.5), (2, -0.03), (0, -0.02), (0, 0.))] == [0.] * 4
  assert sm.target(speed=0, accel=0.5, stop=False) is None


def test_a_stop_behind_a_lead_stays_with_the_radar(sm):
  sm.lead.status = True
  assert sm.target(speed=0, accel=-0.02, stop=True) is None
  assert sm.target(speed=8, accel=-0.5, stop=True) == pytest.approx(3.5)
