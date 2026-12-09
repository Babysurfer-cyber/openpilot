"""ATC junction angle and ramp curves from the navigation route path (atc_route_geometry.py, AtcRouteGeometrySpeed).

Synthetic route paths in carrot_man's format: (forward, right) meters from the car every 10 m.
"""
import math

import pytest

from openpilot.selfdrive.carrot.atc_route_geometry import (RAMP_MIN_KPH, AtcRouteGeometry, route_curves_after,
                                                           route_turn_angle)
from openpilot.selfdrive.carrot.atc_speed_policy import ATC_TURN_MODERATE_KPH, atc_city_turn_speed
from openpilot.selfdrive.carrot.tests.test_atc_guidance_validity import Route
from openpilot.selfdrive.carrot.tests.test_atc_speed_policy import HighwayRoute
from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import navi_drive  # noqa: F401

STEP = 10.0


def path(segments, length=300.):
  """segments: [(start_m, heading change deg spread over arc_m, arc_m)]; right positive. Resampled every 10 m."""
  points, distances = [], []
  x = y = heading = 0.
  d = 0.
  ds = 1.0
  bends = sorted(segments)
  samples = 0
  while d <= length + 1e-6:
    if samples % int(STEP / ds) == 0:
      points.append((x, y))
      distances.append(round(d, 6))
    for start, change, arc in bends:
      if start <= d < start + max(arc, ds):
        heading += change * ds / max(arc, ds)
    x += ds * math.cos(math.radians(heading))
    y += ds * math.sin(math.radians(heading))
    d += ds
    samples += 1
  return points, distances


def arc(start, radius, angle_deg, right=True):
  return (start, angle_deg if right else -angle_deg, math.radians(angle_deg) * radius)


# ───────────────────── 3-6: junction angle ─────────────────────

@pytest.mark.parametrize('angle', (20., 45., 90., 120.))
def test_turn_angle_at_the_guidance_point(angle):
  points, distances = path([(150., angle, 4.)])
  assert route_turn_angle(points, distances, 150., True) == pytest.approx(angle, abs=6.)  # 30 m arms
  assert route_turn_angle(points, distances, 150., False) is None  # opposite direction conflicts


def test_left_turn_angle():
  points, distances = path([(120., -60., 4.)])
  assert route_turn_angle(points, distances, 120., False) == pytest.approx(60., abs=4.)


@pytest.mark.parametrize('segments', ([], [(150., 8., 4.)]))
def test_straight_or_tiny_bend_is_not_an_angle(segments):
  points, distances = path(segments)
  assert route_turn_angle(points, distances, 150., True) is None


def test_bend_away_from_the_guidance_point_is_not_the_junction():
  points, distances = path([(240., 60., 4.)])
  assert route_turn_angle(points, distances, 150., True) is None


def test_point_beyond_the_path_or_too_close_is_not_measured():
  points, distances = path([(150., 60., 4.)])
  assert route_turn_angle(points, distances, 285., True) is None
  assert route_turn_angle(points, distances, 20., True) is None


@pytest.mark.parametrize('broken', ('empty', 'nan', 'unsorted', 'mismatch'))
def test_broken_paths_are_not_an_angle(broken):
  points, distances = path([(150., 60., 4.)])
  if broken == 'empty':
    points, distances = [], []
  elif broken == 'nan':
    points[3] = (math.nan, 0.)
  elif broken == 'unsorted':
    distances[5], distances[6] = distances[6], distances[5]
  else:
    distances = distances[:-1]
  assert route_turn_angle(points, distances, 150., True) is None
  assert route_curves_after(points, distances, 100.) == []


@pytest.mark.parametrize(('angle', 'expected'), (
  (None, 20.), (90., 20.), (70., 20.), (50., 30.), (30., ATC_TURN_MODERATE_KPH), (15., 60.)))
def test_city_turn_speed_table(angle, expected):
  # configured 20 km/h, road 60 km/h, approach 75 km/h
  assert atc_city_turn_speed(angle, 20., 60., 75.) == pytest.approx(expected, abs=0.5)


def test_city_turn_speed_never_exceeds_the_road_limit_or_drops_below_the_turn_speed():
  assert atc_city_turn_speed(10., 20., 30., 80.) == pytest.approx(30.)
  assert atc_city_turn_speed(10., 35., 30., 80.) == pytest.approx(35.)


# ───────────────────── 3-5: ramp curves after a fork ─────────────────────

def speed_at(dist, kph, decel=1.0, safe_time=2.0):
  safe = kph / 3.6
  d = dist - safe * safe_time
  return kph if d <= 0 else min(250., math.sqrt(safe ** 2 + 2 * decel * d) * 3.6)


def test_sharp_ramp_after_the_fork_slows_the_fork():
  points, distances = path([arc(140., 60., 120.)])  # a loop ramp right after the fork at 120 m
  geometry = AtcRouteGeometry()
  fork = geometry.ramp_fork_speed(4, 120., points, distances, 100., 30., speed_at)
  assert fork is not None and fork < 75.
  curves = route_curves_after(points, distances, 120.)
  assert min(kph for _, kph in curves) <= 60.


def test_gentle_ramp_keeps_the_approach_speed():
  points, distances = path([arc(140., 600., 15.)])
  geometry = AtcRouteGeometry()
  assert geometry.ramp_fork_speed(4, 120., points, distances, 90., 30., speed_at) >= 90.


def test_junction_vertex_is_not_a_ramp_and_targets_have_a_floor():
  points, distances = path([(120., 90., 2.)])  # a polyline corner exactly at the fork
  curves = route_curves_after(points, distances, 120.)
  assert all(d >= 140. for d, _ in curves)
  geometry = AtcRouteGeometry()
  assert geometry.ramp_fork_speed(4, 120., points, distances, 100., 30., speed_at) >= RAMP_MIN_KPH


def test_ramp_speed_is_kept_through_a_path_dropout_and_reset_for_a_new_item():
  points, distances = path([arc(140., 60., 120.)])
  geometry = AtcRouteGeometry()
  first = geometry.ramp_fork_speed(4, 120., points, distances, 100., 30., speed_at)
  assert geometry.ramp_fork_speed(4, 110., (), (), 100., 30., speed_at) == first  # no jump back
  assert geometry.ramp_fork_speed(4, 400., (), (), 100., 30., speed_at) is None  # rerouted: a new item
  assert geometry.ramp_fork_speed(3, 100., (), (), 100., 30., speed_at) is None  # another maneuver


def test_turn_angle_is_kept_through_a_dropout_and_dropped_when_the_path_disagrees():
  geometry = AtcRouteGeometry()
  points, distances = path([(150., 45., 4.)])
  assert geometry.turn_angle(2, 150., points, distances) == pytest.approx(45., abs=4.)
  assert geometry.turn_angle(2, 145., (), ()) == pytest.approx(45., abs=4.)
  straight = path([])
  assert geometry.turn_angle(2, 140., *straight) is None


# ───────────────────── carrot_serv wiring (AtcRouteGeometrySpeed) ─────────────────────

@pytest.fixture
def drive(navi_drive, monkeypatch):  # noqa: F811
  navi_drive.sm.data['carState'].vEgo = navi_drive.sm.data['carState'].vEgoCluster = 15.
  return navi_drive


def with_path(drive, monkeypatch, segments_for):
  """Feed carrot_serv a route path built from the current distance to the guidance point."""
  serv = drive.serv
  original = serv.update_navi

  def update_navi(remote_ip, sm, pm, vturn_speed, coords, distances, route_speed, gps_service):
    points, dists = path(segments_for(serv.xDistToTurn)) if serv.xDistToTurn > 0 else ((), ())
    return original(remote_ip, sm, pm, vturn_speed, points, dists, route_speed, gps_service)
  monkeypatch.setattr(serv, 'update_navi', update_navi)


def enable(drive, monkeypatch, on=True):
  original = drive.serv.params.get_bool
  monkeypatch.setattr(drive.serv.params, 'get_bool',
                      lambda key: on if key == 'AtcRouteGeometrySpeed' else original(key))


TURN_RIGHT = 13


@pytest.mark.parametrize(('on', 'expected'), ((False, 30.), (True, 40.)))
def test_city_turn_angle_eases_a_shallow_turn_only_when_enabled(drive, monkeypatch, on, expected):
  enable(drive, monkeypatch, on)
  with_path(drive, monkeypatch, lambda d: [(d, 30., 4.)])
  route = Route(drive, point=180., limit=60, turn_type=TURN_RIGHT, speed=15.)
  route.drive_to(120.)
  route.tick()
  assert drive.serv.atcSpeed == pytest.approx(expected, abs=1.)  # MemoryParams turn speed 30


def test_city_turn_without_a_matching_path_keeps_the_turn_speed(drive, monkeypatch):
  enable(drive, monkeypatch)
  with_path(drive, monkeypatch, lambda d: [(d + 100., 30., 4.)])  # the bend is 100 m past the point
  route = Route(drive, point=180., limit=60, turn_type=TURN_RIGHT, speed=15.)
  route.drive_to(120.)
  route.tick()
  assert drive.serv.atcSpeed == 30.


def test_sharp_turn_keeps_the_turn_speed(drive, monkeypatch):
  enable(drive, monkeypatch)
  with_path(drive, monkeypatch, lambda d: [(d, 90., 4.)])
  route = Route(drive, point=180., limit=60, turn_type=TURN_RIGHT, speed=15.)
  route.drive_to(120.)
  route.tick()
  assert drive.serv.atcSpeed == 30.


@pytest.mark.parametrize('on', (False, True))
def test_freeway_fork_with_a_loop_ramp_slows_the_fork_only_when_enabled(drive, monkeypatch, on):
  enable(drive, monkeypatch, on)
  speed = 100. / 3.6
  drive.sm.data['carState'].vEgo = speed
  with_path(drive, monkeypatch, lambda d: [arc(d + 20., 60., 120.)])
  route = HighwayRoute(drive, point=420., limit=100, speed=speed)
  route.drive_to(200.)
  route.tick()
  if on:
    assert drive.serv.atcSpeed < 80.
  else:
    assert drive.serv.atcSpeed == 100.  # existing: the road limit


def test_freeway_fork_with_a_straight_path_keeps_the_existing_target(drive, monkeypatch):
  enable(drive, monkeypatch)
  speed = 100. / 3.6
  drive.sm.data['carState'].vEgo = speed
  with_path(drive, monkeypatch, lambda d: [])
  route = HighwayRoute(drive, point=420., limit=100, speed=speed)
  route.drive_to(200.)
  route.tick()
  assert drive.serv.atcSpeed == 100.


def test_broken_path_never_breaks_the_atc_target(drive, monkeypatch):
  enable(drive, monkeypatch)
  monkeypatch.setattr(drive.serv.atc_route_geometry, 'ramp_fork_speed',
                      lambda *a, **k: (_ for _ in ()).throw(ValueError('broken')))
  route = HighwayRoute(drive, point=420., limit=100)
  route.drive_to(200.)
  out = route.tick()
  assert out.atcType == 'fork right'
  assert drive.serv.atcSpeed == 100.
