from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.model_decel import model_decel_target


class Messages(dict):
  def __init__(self):
    super().__init__()
    self.action = SimpleNamespace(desiredAcceleration=-2., desiredVelocity=100., shouldStop=False)
    self.alive = {'modelV2': True}
    self.valid = {'modelV2': True}
    self.recv_time = {'modelV2': 10.}
    self['modelV2'] = SimpleNamespace(timestampEof=10_000_000_000, action=self.action)

  def target(self, ratio=100, speed=60., now=10.1):
    return model_decel_target(self, now, speed, ratio)


@pytest.fixture
def sm():
  return Messages()


def test_scale_speed_not_acceleration(sm):
  assert sm.target() == 49
  assert sm.target(80) == 39
  assert sm.target(120) == 59
  assert sm.target(150) is None


def test_disabled_or_invalid(sm):
  for ratio in (-1, 0, 201):
    assert sm.target(ratio) is None
  for speed in (0, -1, float('nan'), float('inf')):
    assert sm.target(speed=speed) is None


def test_no_acceleration_or_coasting(sm):
  for a in (1., 0., float('nan'), float('-inf')):
    sm.action.desiredAcceleration = a
    assert sm.target(50) is None


def test_freshness_and_validity(sm):
  assert sm.target(now=10.26) is None
  assert sm.target(now=9.99) is None
  sm.recv_time['modelV2'] = 10.3
  assert sm.target(now=10.31) is None
  sm.recv_time['modelV2'] = 10.
  for flags in (sm.valid, sm.alive):
    flags['modelV2'] = False
    assert sm.target() is None
    flags['modelV2'] = True


def test_stop_requires_confirmation_and_low_projection(sm):
  assert sm.target(speed=8) == 1
  sm.action.shouldStop = True
  assert sm.target(speed=8) == 0
  assert sm.target(speed=60) == 49
