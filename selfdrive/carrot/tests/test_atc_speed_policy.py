"""carrot_serv ATC speed: what the driver's cancel releases, and what it does not.

Ported from carrot-wip update_auto_turn: a fork the driver canceled (torque against it inside the ATC window) is not
taken, so its ATC deceleration ends with the cancel. The maneuver after it (atc2) lies behind the canceled fork on
the route the car is not taking and is released too, until navigation sends a new current item. The cancel stays
with its guidance item (atc_guidance.AtcActivationWindow): a distance correction does not bring the deceleration
back, a new item does. Camera, bump, road limit, curve, lead and the planner's limits are separate sources and stay.
"""
import pytest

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

