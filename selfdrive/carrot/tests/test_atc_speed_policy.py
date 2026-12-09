"""carrot_serv ATC speed: what the driver's cancel releases, and what it does not.

Ported from carrot-wip update_auto_turn: a fork the driver canceled (torque against it inside the ATC window) is not
taken, so its ATC deceleration ends with the cancel. The maneuver after it (atc2) lies behind the canceled fork on
the route the car is not taking and is released too, until navigation sends a new current item. The cancel stays
with its guidance item (atc_guidance.AtcActivationWindow): a distance correction does not bring the deceleration
back, a new item does. Camera, bump, road limit, curve, lead and the planner's limits are separate sources and stay.
"""
import pytest

from openpilot.selfdrive.carrot.atc_speed_policy import (ATC_HIGHWAY_MODE_ADAPTIVE, ATC_HIGHWAY_MODE_EXISTING,
                                                         ATC_HIGHWAY_MODE_FIXED, AtcApproach, highway_maneuver_speed,
                                                         road_class)
from openpilot.selfdrive.carrot.tests.test_atc_guidance_validity import DT, Route
from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import metadata, navi_drive  # noqa: F401

FORK_RIGHT = 6  # nTBTTurnType -> xTurnInfo 4
U_TURN = 14  # nTBTTurnType -> xTurnInfo 7 (stop speed)


@pytest.fixture
def drive(navi_drive):  # noqa: F811
  navi_drive.sm.data['carState'].vEgo = navi_drive.sm.data['carState'].vEgoCluster = 20.
  return navi_drive


class NextRoute(Route):
  """Route with an optional next maneuver (distance from the current point) and an optional speed camera."""

  def __init__(self, drive, *, next_turn_type=None, next_after=0., camera=None, **kwargs):
    self.next_turn_type = next_turn_type
    self.next_after = next_after
    self.next_seq = 1
    self.camera = camera  # (distance m, limit kph) or None
    super().__init__(drive, **kwargs)

  def message(self):
    msg = super().message()
    received = int(self.now * 1e9)
    present = self.next_turn_type is not None and self.guidance_present
    msg.guidanceNext = {'meta': metadata(self.next_seq, present=present, received_ns=received),
                        'turnType': self.next_turn_type or 0, 'distanceM': int(round(self.next_after))}
    if self.camera is not None:
      distance, limit = self.camera
      msg.speed.sdiPresent = True
      msg.speed.sdiType = 1
      msg.speed.sdiDistanceM = int(distance)
      msg.speed.sdiSpeedLimitKph = int(limit)
    return msg


def cancel_against_fork_right(drive, route):
  car_state = drive.sm.data['carState']
  car_state.steeringPressed, car_state.steeringTorque = True, 1.  # left torque against a fork right
  out = route.tick()
  car_state.steeringPressed, car_state.steeringTorque = False, 0.
  return out


# ───────────────────── 3-1: cancel releases the canceled point's ATC deceleration ─────────────────────

def test_cancel_releases_atc_deceleration_for_the_item(drive):
  route = Route(drive, point=300., limit=50)
  route.drive_to(150.)
  out = route.tick()
  assert (out.atcType, out.desiredSource) == ('fork right', 'atc')
  assert out.desiredSpeed < 65
  out = cancel_against_fork_right(drive, route)
  assert out.atcType == 'fork right canceled'
  assert out.desiredSource != 'atc' and out.desiredSpeed >= 200


def test_same_point_received_again_stays_canceled_without_deceleration(drive):
  route = Route(drive, point=300., limit=50)
  route.drive_to(150.)
  cancel_against_fork_right(drive, route)
  # The navigation app resends the same item with GPS corrections; the window reopens around the boundary.
  for correction in (40., -20., 70., 0.):
    route.report(route.point - route.true_odometer + correction)
    for _ in range(5):
      out = route.tick()
      assert out.atcType == 'fork right canceled'
      assert out.desiredSource not in ('atc', 'atc2')
  types = route.drive_to(-30.)
  assert set(types) == {'fork right canceled'}


def test_the_next_valid_point_decelerates_again(drive):
  route = Route(drive, point=300., limit=50)
  route.drive_to(150.)
  cancel_against_fork_right(drive, route)
  route.drive_to(-55., report_every=100.)
  # Consecutive exits: the next fork right 250 m later is a new item.
  route.point = route.true_odometer + 250.
  route.report()
  route.drive_to(150.)
  out = route.tick()
  assert (out.atcType, out.desiredSource) == ('fork right', 'atc')
  assert out.desiredSpeed < 65


def test_reroute_clears_the_cancel(drive):
  route = Route(drive, point=300., limit=50)
  route.drive_to(150.)
  cancel_against_fork_right(drive, route)
  # Reroute after staying on the mainline: a new fork right 400 m ahead (> 100 m from the canceled point).
  route.point = route.true_odometer + 400.
  route.report()
  out = route.tick()
  assert out.atcType == 'fork right prepare'
  route.drive_to(150.)
  out = route.tick()
  assert (out.atcType, out.desiredSource) == ('fork right', 'atc')


def test_cancel_releases_the_next_maneuver_behind_the_canceled_fork(drive):
  # A U-turn 40 m after the fork governs (atc2) from 380 m on; it lies behind the fork.
  route = NextRoute(drive, point=420., limit=100, next_turn_type=U_TURN, next_after=40.)
  route.drive_to(300.)
  out = route.tick()
  assert (out.atcType, out.desiredSource) == ('fork right', 'atc2')
  assert out.desiredSpeed < 95
  out = cancel_against_fork_right(drive, route)
  assert out.atcType == 'fork right canceled'
  assert out.desiredSource not in ('atc', 'atc2')
  assert out.desiredSpeed >= 200
  # Still released while the same fork stays canceled.
  for _ in range(int(2. / DT)):
    out = route.tick()
    assert out.desiredSource not in ('atc', 'atc2')


def test_next_maneuver_still_decelerates_without_a_cancel(drive):
  route = NextRoute(drive, point=420., limit=100, next_turn_type=U_TURN, next_after=40.)
  route.drive_to(300.)
  for _ in range(int(2. / DT)):
    out = route.tick()
    assert out.desiredSource == 'atc2' and out.desiredSpeed < 95


def test_reroute_after_a_cancel_judges_the_new_next_maneuver(drive):
  route = NextRoute(drive, point=420., limit=100, next_turn_type=U_TURN, next_after=40.)
  route.drive_to(300.)
  cancel_against_fork_right(drive, route)
  # New route: a fork right 500 m ahead with a U-turn 40 m after it (a new current item).
  route.point = route.true_odometer + 500.
  route.report()
  route.next_seq += 1
  route.drive_to(380.)
  out = route.tick()
  assert out.atcType == 'fork right prepare'
  assert out.desiredSource == 'atc2'


def test_cancel_keeps_the_speed_camera_deceleration(drive):
  route = NextRoute(drive, point=300., limit=50, camera=(180., 40))
  route.drive_to(150.)
  out = cancel_against_fork_right(drive, route)
  assert out.atcType == 'fork right canceled'
  assert out.desiredSource == 'CAM'
  assert out.desiredSpeed < 72


def test_atc_disabled_has_no_atc_deceleration_or_cancel_state(drive, monkeypatch):
  monkeypatch.setattr(drive.serv.params, 'get_bool', lambda key: key == 'IsMetric')
  route = Route(drive, point=300., limit=50)
  route.drive_to(150.)
  out = route.tick()
  assert out.atcType == 'none'
  assert out.desiredSource not in ('atc', 'atc2')



# ───────────────────── 3-4: freeway ATC speed (existing / fixed / adaptive) ─────────────────────

class HighwayRoute(NextRoute):
  """A route on a road whose navigation class is fresh (0/1 freeway, 2 national road), with a ramp sign option."""

  def __init__(self, drive, *, category=0, category_age=0., **kwargs):
    self.category = category
    self.category_age = category_age
    super().__init__(drive, **kwargs)

  def message(self):
    msg = super().message()
    if self.category is not None:
      received = int((self.now - self.category_age) * 1e9)
      msg.laneCurrent = {'meta': metadata(1, received_ns=received), 'roadCategory': self.category,
                         'roadCategoryValid': True}
    return msg


def set_highway_mode(drive, monkeypatch, mode, speed=0):
  original = drive.serv.params.get_int
  values = {'AutoTurnControlHighwayMode': mode, 'AutoTurnControlHighwaySpeed': speed}
  monkeypatch.setattr(drive.serv.params, 'get_int', lambda key: values.get(key, original(key)))


def fork_target(drive, route, at=200.):
  route.drive_to(at)
  out = route.tick()
  assert out.atcType == 'fork right'
  return drive.serv.atcSpeed, out


def test_default_mode_keeps_the_existing_fork_target_on_a_freeway(drive):
  speed = 100. / 3.6
  drive.sm.data['carState'].vEgo = drive.sm.data['carState'].vEgoCluster = speed
  route = HighwayRoute(drive, point=420., limit=100, speed=speed)
  target, _ = fork_target(drive, route)
  assert target == 100  # fork = road limit, as before


def test_fixed_mode_applies_the_fixed_speed_on_a_confirmed_freeway(drive, monkeypatch):
  set_highway_mode(drive, monkeypatch, 1, 60)
  route = HighwayRoute(drive, point=420., limit=100)
  target, out = fork_target(drive, route)
  assert target == 60
  assert out.desiredSource == 'atc'


@pytest.mark.parametrize('category,age', ((2, 0.), (None, 0.), (0, 11.)))
def test_fixed_mode_keeps_the_existing_target_off_a_confirmed_freeway(drive, monkeypatch, category, age):
  set_highway_mode(drive, monkeypatch, 1, 60)
  route = HighwayRoute(drive, point=420., limit=100, category=category, category_age=age)
  target, _ = fork_target(drive, route)
  assert target == 100


def test_fixed_mode_with_zero_speed_keeps_the_existing_target(drive, monkeypatch):
  set_highway_mode(drive, monkeypatch, 1, 0)
  route = HighwayRoute(drive, point=420., limit=100)
  target, _ = fork_target(drive, route)
  assert target == 100


def test_adaptive_mode_keeps_most_of_the_approach_speed_when_the_ramp_sign_appears(drive, monkeypatch):
  set_highway_mode(drive, monkeypatch, 2)
  speed = 100. / 3.6
  drive.sm.data['carState'].vEgo = drive.sm.data['carState'].vEgoCluster = speed
  route = HighwayRoute(drive, point=600., limit=100, speed=speed)
  route.drive_to(450.)
  route.set_limit(40)  # the ramp's 40 km/h sign before the fork
  route.drive_to(300.)
  out = route.tick()
  assert out.atcType.startswith('fork right')  # the 40 km/h sign moves the window start to 180 m
  # max(road 40, max(50, 0.6 * 100), 0.8 * 100) = 80
  assert drive.serv.atcSpeed == pytest.approx(80.)


def test_adaptive_target_is_not_lowered_by_the_cars_own_deceleration(drive, monkeypatch):
  set_highway_mode(drive, monkeypatch, 2)
  speed = 100. / 3.6
  drive.sm.data['carState'].vEgo = speed
  route = HighwayRoute(drive, point=600., limit=40, speed=speed)
  route.drive_to(390.)  # inside the 400 m latch at 100 km/h
  targets = []
  for v_kph in (95., 85., 75., 65.):  # braking inside the 400 m latch
    drive.sm.data['carState'].vEgo = v_kph / 3.6
    route.speed = v_kph / 3.6
    route.drive_to(route.point - route.true_odometer - 50.)
    route.tick()
    targets.append(drive.serv.atcSpeed)
  assert targets == [pytest.approx(80.)] * 4


def test_adaptive_mode_does_not_apply_to_a_city_fork(drive, monkeypatch):
  set_highway_mode(drive, monkeypatch, 2)
  route = HighwayRoute(drive, point=300., limit=50, category=2)
  target, _ = fork_target(drive, route, at=150.)
  assert target == 50


def test_freeway_mode_leaves_the_tollgate_target_alone(drive, monkeypatch):
  set_highway_mode(drive, monkeypatch, 1, 60)
  route = HighwayRoute(drive, point=300., limit=100, turn_type=153)  # tollgate -> xTurnInfo 6
  route.drive_to(200.)
  route.tick()
  assert drive.serv.xTurnInfo == 6
  assert drive.serv.atcSpeed == 100  # the tollgate keeps its road-limit target


def test_road_class_rules():
  now = 100.
  fresh = int(99. * 1e9)
  assert road_class(0, True, fresh, now, 0, False) == (True, True)
  assert road_class(1, True, fresh, now, 0, False) == (True, True)
  assert road_class(2, True, fresh, now, 1, True) == (False, False)  # navigation decides first
  assert road_class(2, True, fresh, now, 2, True) == (False, True)   # IC ramp is controlled access
  assert road_class(0, True, int(80e9), now, 0, False) == (False, False)  # stale: unknown
  assert road_class(0, False, fresh, now, 1, True) == (True, True)   # unknown navigation: the car's link class
  assert road_class(0, False, fresh, now, 1, False) == (False, False)  # car data not valid
  assert road_class(0, True, 0, now, 0, False) == (False, False)


def test_highway_maneuver_speed_rules():
  kw = {'highway': True, 'controlled_access': True, 'approach_kph': 100., 'main_limit_kph': 110., 'road_kph': 40.}
  assert highway_maneuver_speed(ATC_HIGHWAY_MODE_EXISTING, 60, **kw) is None
  assert highway_maneuver_speed(ATC_HIGHWAY_MODE_FIXED, 60, **kw) == 60.
  assert highway_maneuver_speed(ATC_HIGHWAY_MODE_ADAPTIVE, 0, **kw) == pytest.approx(80.)
  slow = dict(kw, approach_kph=50.)
  assert highway_maneuver_speed(ATC_HIGHWAY_MODE_ADAPTIVE, 0, **slow) == pytest.approx(66.)  # 0.6 * 110
  low_limit = dict(kw, approach_kph=40., main_limit_kph=70.)
  assert highway_maneuver_speed(ATC_HIGHWAY_MODE_ADAPTIVE, 0, **low_limit) == pytest.approx(50.)
  ramp_only = dict(kw, highway=False)
  assert highway_maneuver_speed(ATC_HIGHWAY_MODE_FIXED, 60, **ramp_only) is None
  assert highway_maneuver_speed(ATC_HIGHWAY_MODE_ADAPTIVE, 0, **ramp_only) == pytest.approx(80.)


def test_approach_latch():
  latch = AtcApproach()
  assert latch.update(4, 800., 100., 100.) == (100., 100.)
  assert latch.update(4, 500., 105., 100.) == (105., 100.)   # outside 400 m it follows the car
  assert latch.update(4, 390., 90., 40.) == (105., 100.)     # inside: not lowered, limit kept
  assert latch.update(4, 300., 110., 40.) == (110., 100.)    # acceleration is still followed
  assert latch.update(4, 380., 70., 40.) == (70., 40.)       # moved back > 50 m: a new maneuver
  assert latch.update(3, 370., 60., 40.) == (60., 40.)       # another maneuver
