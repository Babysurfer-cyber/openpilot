"""carrot_serv: the ATC window per guidance item and the guidance distance on a checked odometer.

The ATC window opens at CarrotServ.atc_guide_start_distance (30 km/h -> 160 m, 50 -> 200, 100 -> 350, unchanged).
Near that boundary a GPS correction, a navigation distance update or a speed limit change used to close and reopen
the window for the same item ("fork right" <-> "fork right prepare"), each time restarting the lamp, the lane change
request and the announcement, and clearing the driver's cancel. selfdriveState.distanceTraveled restarts at 0 with
selfdrived and carrot_serv started its own count at 0, so a restart moved the guidance point by the whole odometer.
"""
import pytest

from openpilot.cereal import custom
from openpilot.selfdrive.carrot.atc_guidance import (ATC_HOLD_DISTANCE_UNVERIFIED, ATC_HOLD_NONE, ATC_ITEM_MATCH_M,
                                                     ATC_WINDOW_HYSTERESIS_M, AtcActivationWindow, GuidanceOdometer)
from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import metadata, navi_drive  # noqa: F401

DT = 0.05  # carrot_serv runs at 20 Hz


@pytest.fixture
def drive(navi_drive):  # noqa: F811  (test_carrot_navi_atc's CarrotServ rig)
  return navi_drive
FORK_RIGHT = 6  # nTBTTurnType -> xTurnInfo 4, "fork right"


class Route:
  """A car driving toward a guidance point, with the navigation app sending its distance now and then."""

  def __init__(self, drive, *, point=400., limit=50, turn_type=FORK_RIGHT, speed=20., odometer=1000., warm_up=True):
    self.drive = drive
    self.now = 100.
    self.odometer = odometer  # selfdriveState.distanceTraveled
    self.true_odometer = 0.  # where the car really is, independent of selfdrived restarts
    self.point = point  # true_odometer of the guidance point
    self.speed = speed
    self.limit = limit
    self.turn_type = turn_type
    self.guidance_seq = 1
    self.speed_seq = 1
    self.navi_distance = point
    self.session = 'navigation-session'
    self.off_route = False
    self.guidance_present = True
    if warm_up:
      # carrot_serv already running: one frame on this odometer before the guidance arrives
      self.guidance_present = False
      self.drive.update(self.now, distance=self.odometer, message=self.message())
      self.guidance_present = True

  def message(self):
    received = int(self.now * 1e9)
    return custom.CarrotNaviState.new_message(
      schemaVersion=1, connected=True, sessionId=self.session,
      navigationStatus={'meta': metadata(1, received_ns=received), 'mode': 'guidance', 'guidanceActive': True,
                        'routePresent': True, 'offRoute': self.off_route},
      speed={'meta': metadata(self.speed_seq, received_ns=received), 'roadLimitValid': True,
             'roadLimitKph': self.limit},
      guidanceCurrent={'meta': metadata(self.guidance_seq, present=self.guidance_present, received_ns=received),
                       'turnType': self.turn_type,
                       'distanceM': int(round(self.navi_distance))},
      guidanceNext={'meta': metadata(present=False)},
    )

  def report(self, distance=None):
    """The navigation app sends a new distance (a new sequence): the true one unless a corrected one is given."""
    self.navi_distance = self.point - self.true_odometer if distance is None else distance
    self.guidance_seq += 1

  def set_limit(self, limit):
    self.limit = limit
    self.speed_seq += 1

  def tick(self, n=1, *, odometer_alive=True):
    out = None
    for _ in range(n):
      self.now += DT
      self.odometer += self.speed * DT
      self.true_odometer += self.speed * DT
      self.drive.sm.alive['selfdriveState'] = odometer_alive
      out = self.drive.update(self.now, distance=self.odometer, message=self.message())
    return out

  def drive_to(self, distance, report_every=1.0):
    """Drive until the true distance to the point is <= distance, reporting it every report_every seconds."""
    types = []
    elapsed = 0.
    while self.point - self.true_odometer > distance:
      elapsed += DT
      if elapsed >= report_every:
        elapsed = 0.
        self.report()
      out = self.tick()
      types.append(out.atcType)
    return types


def transitions(types):
  return [(a, b) for a, b in zip(types, types[1:], strict=False) if a != b]


# ───────────────────── the start distance stays 160-350 m ─────────────────────

@pytest.mark.parametrize(('limit', 'start'), ((30, 160.), (50, 200.), (100, 350.)))
def test_window_opens_at_the_unchanged_start_distance(drive, limit, start):
  route = Route(drive, point=start + 60., limit=limit)
  out = route.tick()
  assert out.atcType == 'fork right prepare'
  while (out := route.tick()).atcType == 'fork right prepare':
    assert out.xDistToTurn > start - 1
  assert out.atcType == 'fork right'
  assert start - 2 <= out.xDistToTurn <= start
  assert out.atcGuideStartDistanceM == start


# ───────────────────── boundary: corrections, speed limit, items ─────────────────────

def test_distance_corrections_at_the_boundary_do_not_close_the_window(drive):
  route = Route(drive, point=230.)
  types = [route.tick().atcType]
  types += route.drive_to(195.)
  assert types[-1] == 'fork right'
  # GPS / navigation corrections around the 200 m boundary, the same guidance item
  for correction in (15., 25., 8., 30., 12.):
    route.report(route.point - route.true_odometer + correction)
    types += [route.tick().atcType for _ in range(10)]
  assert transitions(types) == [('fork right prepare', 'fork right')]


def test_window_does_not_stay_open_for_a_real_move_back(drive):
  route = Route(drive, point=230.)
  route.drive_to(195.)
  assert route.tick().atcType == 'fork right'
  # Still the same item (< 100 m), but well beyond start + hysteresis: back to prepare.
  route.report(200. + ATC_WINDOW_HYSTERESIS_M + 20.)
  assert route.tick().atcType == 'fork right prepare'


def test_speed_limit_drop_does_not_close_an_open_window(drive):
  route = Route(drive, point=380., limit=100)
  route.drive_to(300.)
  assert route.tick().atcType == 'fork right'  # 100 km/h: opens at 350 m
  route.set_limit(50)  # 200 m now, the item is at ~300 m
  types = [route.tick().atcType for _ in range(40)]
  assert set(types) == {'fork right'}


def test_speed_limit_change_before_the_window_opens_moves_the_start_as_before(drive):
  route = Route(drive, point=320., limit=50)
  assert route.tick().atcType == 'fork right prepare'  # 200 m
  route.set_limit(100)
  assert route.tick().atcType == 'fork right'  # 350 m


def test_new_item_is_judged_on_its_own_distance(drive):
  route = Route(drive, point=230.)
  route.drive_to(180.)
  assert route.tick().atcType == 'fork right'
  # Reroute: the next fork right is 600 m away (a different item, > 100 m from the old point).
  route.point = route.true_odometer + 600.
  route.report()
  assert route.tick().atcType == 'fork right prepare'
  types = route.drive_to(150.)
  assert transitions(types) == [('fork right prepare', 'fork right')]


def test_driver_cancel_lasts_for_the_item(drive):
  route = Route(drive, point=230.)
  route.drive_to(150.)
  car_state = drive.sm.data['carState']
  car_state.steeringPressed, car_state.steeringTorque = True, 1.  # against the fork right
  assert route.tick().atcType == 'fork right canceled'
  car_state.steeringPressed, car_state.steeringTorque = False, 0.
  # A correction at the boundary or passing the point no longer clears the cancel.
  route.report(route.point - route.true_odometer + 70.)
  assert route.tick().atcType == 'fork right canceled'
  types = route.drive_to(-30.)
  assert set(types) == {'fork right canceled'}
  # The next item is a new request.
  route.point = route.true_odometer + 150.
  route.report()
  assert route.tick().atcType == 'fork right'


# ───────────────────── the point: HUD retention is unchanged ─────────────────────

def test_guidance_stays_for_the_hud_until_50_m_past_the_point(drive):
  route = Route(drive, point=100.)
  types = route.drive_to(-45., report_every=100.)
  assert types[-1] == 'fork right'
  out = route.tick()
  assert out.xDistToTurn < 0 and out.atcType == 'fork right'  # desire_helper does not start on it
  assert out.atcHoldReason == ATC_HOLD_NONE
  route.drive_to(-55., report_every=100.)
  assert route.tick().atcType == 'none'


# ───────────────────── odometer: restarts, jumps, gaps ─────────────────────

def test_carrot_serv_start_keeps_the_first_guidance_item(drive):
  # selfdriveState.distanceTraveled is already 50 km when carrot_serv (re)starts.
  route = Route(drive, point=150., odometer=50_000., warm_up=False)
  out = route.tick()
  assert out.atcType == 'fork right'
  assert 145 <= out.xDistToTurn <= 150
  assert out.atcHoldReason == ATC_HOLD_NONE


def test_selfdrived_restart_holds_atc_until_the_navigation_distance_returns(drive):
  route = Route(drive, point=230.)
  route.drive_to(180.)
  before = route.tick()
  assert before.atcType == 'fork right' and before.atcHoldReason == ATC_HOLD_NONE
  route.odometer = 0.  # selfdrived restarted
  out = route.tick()
  # The point does not jump back by the whole odometer, and the travel lost in the restart is not guessed.
  assert out.xDistToTurn <= before.xDistToTurn
  assert out.atcHoldReason == ATC_HOLD_DISTANCE_UNVERIFIED
  out = route.tick(20)
  assert out.atcHoldReason == ATC_HOLD_DISTANCE_UNVERIFIED
  assert out.xDistToTurn == pytest.approx(before.xDistToTurn - 21 * route.speed * DT, abs=2)
  route.report()
  out = route.tick()
  assert out.atcHoldReason == ATC_HOLD_NONE
  assert out.xDistToTurn == pytest.approx(route.point - route.true_odometer, abs=2)


def test_odometer_jump_holds_atc_and_keeps_the_item(drive):
  route = Route(drive, point=230.)
  route.drive_to(180.)
  before = route.tick()
  route.odometer += 5000.  # not a distance a car drives in 50 ms
  out = route.tick()
  assert out.atcHoldReason == ATC_HOLD_DISTANCE_UNVERIFIED
  assert out.xDistToTurn == pytest.approx(before.xDistToTurn, abs=1)
  assert out.atcType == 'fork right'
  route.report()
  assert route.tick().atcHoldReason == ATC_HOLD_NONE


def test_odometer_gap_holds_atc_and_then_catches_up(drive):
  route = Route(drive, point=230.)
  route.drive_to(180.)
  before = route.tick()
  during = route.tick(20, odometer_alive=False)  # 1 s without selfdriveState: the distance is frozen
  assert during.atcHoldReason == ATC_HOLD_DISTANCE_UNVERIFIED
  assert during.xDistToTurn == before.xDistToTurn
  after = route.tick()
  # The same odometer comes back: its 21 frames of travel are applied, no navigation update needed.
  assert after.atcHoldReason == ATC_HOLD_NONE
  assert after.xDistToTurn == pytest.approx(before.xDistToTurn - 21 * route.speed * DT, abs=2)


def test_no_guidance_has_no_hold(drive):
  route = Route(drive, point=230.)
  route.odometer = 0.
  route.turn_type = 51  # notification only: no ATC item
  route.report()
  out = route.tick()
  assert out.xTurnInfo <= 0 and out.atcHoldReason == ATC_HOLD_NONE


# ───────────────────── units ─────────────────────

def test_guidance_odometer_rules():
  odometer = GuidanceOdometer()
  assert odometer.update(1000., 0., True) == (0., True)  # base
  assert odometer.update(1001., 0.05, True) == (pytest.approx(1.), True)
  assert odometer.update(None, 0.10, False) == (0., False)  # gap keeps the base
  delta, known = odometer.update(1041., 1.05, True)  # 40 m in 1 s: caught up
  assert known and delta == pytest.approx(40.)
  assert odometer.update(0., 1.10, True) == (0., False)  # reset
  assert odometer.update(1., 1.15, True) == (pytest.approx(1.), True)
  assert odometer.update(5000., 1.20, True) == (0., False)  # jump
  assert odometer.update(float('nan'), 1.25, True) == (0., False)
  assert odometer.update(5001., 1.30, True) == (pytest.approx(1.), True)
  assert odometer.total == pytest.approx(43.)


def test_activation_window_rules():
  window = AtcActivationWindow()
  assert not window.update(4, 210., 200., 0.)
  assert window.update(4, 199., 200., 11.)
  assert window.update(4, 199. + ATC_WINDOW_HYSTERESIS_M, 200., 11.)  # correction within the hysteresis
  assert not window.update(4, 200. + ATC_WINDOW_HYSTERESIS_M + 1., 200., 11.)
  assert window.update(4, 300., 350., 0.)
  assert window.update(4, 300., 200., 0.)  # the start distance it opened with is kept
  assert not window.update(3, 300., 200., 0.)  # a different maneuver is a new item
  assert window.update(4, 150., 200., 0.)
  assert not window.update(4, 150. + ATC_ITEM_MATCH_M + 60., 200., 0.)  # a different point is a new item
  assert window.update(-1, 0., 1000., 0.) and window.item is None  # no item: the plain comparison
  assert not window.update(4, float('nan'), 200., 0.)
