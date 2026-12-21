"""Stock-route curve speed (VehicleNaviRouteCurve, wip): carState curves -> the "route" speed source.

carState.vehicleNaviCurve* comes from opendbc's NaviTurn (the 0x4BA curvature profile of the selected route on
the EV6). These tests cover what carrot_serv does with it: target speeds, the approach, the modes and gates,
the shadow log and the settings.
"""

import json
import re
from pathlib import Path

import numpy as np
import pytest

from openpilot.cereal import car
from openpilot.selfdrive.carrot.atc_route_geometry import CURVE_LOOKUP_BP, CURVE_LOOKUP_VALS
from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import navigation_message
from openpilot.selfdrive.carrot.tests.test_vehicle_navi_atc import VehicleNaviParams, make_drive
from openpilot.selfdrive.carrot.vehicle_navi_curve import (PLANNER_DECEL_JERK, ROUTE_CURVE_SHADOW, RouteCurveLimit,
                                                           curve_target_kph, ramp_reserve_s, route_curve_gate,
                                                           route_curve_limit, target_bucket)

REPO = Path(__file__).resolve().parents[3]
MOTORWAY, CITY = 1, 5


def stock_curves(cs, pairs, *, valid=True):
  cs.vehicleNaviCurveValid = valid
  cs.vehicleNaviCurveDistances = [d for d, _ in pairs]
  cs.vehicleNaviCurveRadii = [r for _, r in pairs]


def curve_drive(monkeypatch, mode, *, arrival=None, factor=100, link=MOTORWAY, speed_kph=100., cruise_kph=110.,
                reserve=None, a_ego=0.):
  drive = make_drive(monkeypatch)
  drive.params.bools = {}
  drive.params.ints = {} if mode is None else {'VehicleNaviRouteCurve': mode}
  if mode is None:
    drive.params.unknown = {'VehicleNaviRouteCurve', 'VehicleNaviRouteCurveTime', 'VehicleNaviRouteCurveReserve'}
  if mode is not None:
    # The registered default (2 s) unless the test sets one; MemoryParams answers 0 for other keys.
    drive.params.ints['VehicleNaviRouteCurveTime'] = 2 if arrival is None else arrival
  if reserve is not None:
    drive.params.ints['VehicleNaviRouteCurveReserve'] = reserve
  monkeypatch.setattr(VehicleNaviParams, 'get_float',
                      lambda self, key: float(factor) if key == 'MapTurnSpeedFactor' else float(self.get_int(key)))
  drive.events = []
  drive.serv.navi_owner_log = drive.events.append
  drive.cs.vEgo = drive.cs.vEgoCluster = speed_kph / 3.6
  drive.cs.aEgo = a_ego
  drive.cs.vCruiseCluster = cruise_kph
  drive.cs.navDataValid = True
  drive.cs.navLinkClass = link
  return drive


def table_kph(radius):
  return float(np.interp(1.0 / radius, CURVE_LOOKUP_BP, CURVE_LOOKUP_VALS))


def approach_kph(drive, distance, target):
  return drive.serv.calculate_current_speed(distance, target, drive.serv.vehicleNaviRouteCurveTime,
                                            drive.serv.autoNaviSpeedDecelRate)


# --- target speeds ---

@pytest.mark.parametrize(('radius', 'factor', 'expected'), [
  (440., 1.0, 100.), (440., 0.9, 90.), (-440., 0.9, 90.),  # the side never matters
  (115.2, 1.0, 57.08), (115.2, 0.9, 51.37), (86.4, 0.9, 45.4), (460.8, 0.9, 91.9),
  (25., 1.0, 30.), (3.6, 0.9, 30.),  # never below AutoCurveSpeedLowerLimit
])
def test_curve_target_is_the_carrot_navi_route_table_times_the_factor(radius, factor, expected):
  assert curve_target_kph(radius, factor, 30) == pytest.approx(expected, abs=0.05)


def test_limit_inside_a_curve_is_its_target_and_ahead_the_approach_speed():
  def approach(distance, target):
    return target + distance  # any increasing approach

  cs = car.CarState.new_message()
  stock_curves(cs, [(-5., 460.8), (200., 115.2)])
  limit = route_curve_limit(cs, 1.0, 30, approach)
  assert limit == RouteCurveLimit(pytest.approx(table_kph(460.8)), pytest.approx(table_kph(460.8)), -5.,
                                  pytest.approx(460.8))
  stock_curves(cs, [(-5., 1800.), (20., 115.2)])
  limit = route_curve_limit(cs, 1.0, 30, approach)
  assert (limit.distance, limit.radius) == (20., pytest.approx(115.2))
  assert limit.speed == pytest.approx(table_kph(115.2) + 20.)


@pytest.mark.parametrize('pairs', [[], [(float('nan'), 100.)], [(100., float('inf'))], [(100., 0.)]])
def test_no_usable_curve_gives_no_limit(pairs):
  cs = car.CarState.new_message()
  stock_curves(cs, pairs)
  assert route_curve_limit(cs, 1.0, 30, lambda d, t: t) is None


def test_invalid_curve_list_gives_no_limit():
  cs = car.CarState.new_message()
  stock_curves(cs, [(100., 60.)], valid=False)
  assert route_curve_limit(cs, 1.0, 30, lambda d, t: t) is None


def test_target_bucket_only_while_limiting():
  limit = RouteCurveLimit(80., 57.1, 200., 115.2)
  assert target_bucket(limit, 110.) == 50
  assert target_bucket(limit, 80.) == -1
  assert target_bucket(None, 110.) == -1


@pytest.mark.parametrize(('mode', 'blocker', 'link', 'valid', 'expected'), [
  (0, None, MOTORWAY, True, 'off'),
  (1, None, CITY, True, ''),  # shadow judges every road for the log
  (2, None, MOTORWAY, True, ''), (2, None, 2, True, ''), (2, None, 3, True, ''),
  (2, None, CITY, True, 'link'), (2, None, MOTORWAY, False, 'link'),
  (3, None, CITY, True, ''),
  (2, 'carrot_navi', MOTORWAY, True, 'carrot_navi'), (3, 'kisa', CITY, True, 'kisa'),
])
def test_gate(mode, blocker, link, valid, expected):
  cs = car.CarState.new_message(navDataValid=valid, navLinkClass=link)
  assert route_curve_gate(mode, cs, blocker) == expected
  assert route_curve_gate(mode, None, None) == ('off' if mode == 0 else 'no_car_state')


# --- response reserve (VehicleNaviRouteCurveReserve) ---

DECEL = 1.6  # AutoNaviSpeedDecelRate of the drives the reserve was fitted on
FULL_S = DECEL / PLANNER_DECEL_JERK / 2  # half the build-up from cruising: 1.6 s


@pytest.mark.parametrize(('gap_kph', 'expected_s'), [
  (40., FULL_S), (25., FULL_S), (18.432, FULL_S),  # the allowed speed falls for the whole build-up
  (10., 0.47), (5., 0.12),  # a small gap fades out quadratically
  (0., 0.), (-10., 0.),  # already at or below the curve's target
])
def test_reserve_grows_with_the_gap_between_speed_and_curve_target(gap_kph, expected_s):
  v = 70. / 3.6
  assert ramp_reserve_s(v, 70. - gap_kph, 0., DECEL) == pytest.approx(expected_s, abs=0.01)


@pytest.mark.parametrize(('a_ego', 'expected_s'), [
  (0.5, 2.1), (1.0, 2.6), (3.0, 2.6),  # accelerating needs a longer build-up, counted up to 1 m/s^2
  (-0.7, 0.9), (-1.6, 0.), (-3.0, 0.),  # already braking: less or nothing left to build up
])
def test_reserve_follows_the_current_acceleration(a_ego, expected_s):
  assert ramp_reserve_s(100. / 3.6, 40., a_ego, DECEL) == pytest.approx(expected_s, abs=0.01)


@pytest.mark.parametrize('args', [
  (float('nan'), 40., 0., DECEL), (20., float('inf'), 0., DECEL), (20., 40., float('nan'), DECEL),
  (20., 40., 0., 0.), (20., 40., 0., -1.), (20., 40., 0., None), ('fast', 40., 0., DECEL),
])
def test_reserve_ignores_unusable_inputs(args):
  assert ramp_reserve_s(*args) == 0.


def test_reserve_counts_each_curve_ahead_as_nearer():
  def approach(distance, target):
    return target + distance  # any increasing approach

  cs = car.CarState.new_message(vEgo=90. / 3.6, aEgo=0.)
  stock_curves(cs, [(200., 86.4), (400., 460.8)])
  off = route_curve_limit(cs, 1.0, 30, approach)
  on = route_curve_limit(cs, 1.0, 30, approach, reserve_decel=DECEL)
  tight = table_kph(86.4)
  reserve = 90. / 3.6 * ramp_reserve_s(90. / 3.6, tight, 0., DECEL)
  assert off.reserve == 0. and off.speed == pytest.approx(tight + 200.)
  assert reserve == pytest.approx(90. / 3.6 * FULL_S)
  assert on == RouteCurveLimit(pytest.approx(tight + 200. - reserve), pytest.approx(tight), 200., pytest.approx(86.4),
                               pytest.approx(reserve))
  # Never past the curve: a reserve longer than the distance holds the curve's target.
  stock_curves(cs, [(10., 86.4)])
  assert route_curve_limit(cs, 1.0, 30, approach, reserve_decel=DECEL).speed == pytest.approx(tight)


def test_reserve_never_changes_a_curve_already_entered_or_a_slow_approach():
  cs = car.CarState.new_message(vEgo=40. / 3.6, aEgo=0.5)
  stock_curves(cs, [(-5., 86.4)])
  inside = route_curve_limit(cs, 1.0, 30, lambda d, t: t + d, reserve_decel=DECEL)
  assert inside.reserve == 0. and inside.speed == pytest.approx(table_kph(86.4))
  stock_curves(cs, [(150., 86.4)])  # 40 km/h toward a 50 km/h curve: nothing to build up
  slow = route_curve_limit(cs, 1.0, 30, lambda d, t: t + d, reserve_decel=DECEL)
  assert slow.reserve == 0. and slow.speed == pytest.approx(table_kph(86.4) + 150.)


@pytest.mark.parametrize(('mode', 'link'), [(2, MOTORWAY), (2, 2), (3, CITY), (3, MOTORWAY)])
def test_reserve_setting_starts_the_slowdown_earlier_on_every_road_the_mode_allows(monkeypatch, mode, link):
  results = {}
  for reserve in (0, 1):
    drive = curve_drive(monkeypatch, mode, link=link, speed_kph=90., cruise_kph=110., reserve=reserve)
    stock_curves(drive.cs, [(180., 86.4)])
    result = drive.update()
    assert drive.serv.vehicleNaviRouteCurveReserve == reserve
    results[reserve] = (result.desiredSource, result.desiredSpeed, drive.serv.vehicle_navi_curve.reserve)
    event = drive.events[-1]
    assert event['vnavi_curve_reserve'] == reserve
    assert event['vnavi_curve_reserve_m'] == round(drive.serv.vehicle_navi_curve.reserve)
    decel = drive.serv.autoNaviSpeedDecelRate
  # 90 km/h toward a 50 km/h curve while cruising: the whole build-up, half of it as lead (1 s at 1.0 m/s^2 here).
  assert results[0][2] == 0.
  assert results[1][2] == pytest.approx(90. / 3.6 * decel / PLANNER_DECEL_JERK / 2)
  assert results[1][0] == 'route' and results[1][1] < results[0][1] - 3.
  # The same approach, as if the curve were the reserve nearer.
  assert results[1][1] == pytest.approx(approach_kph(drive, 180. - results[1][2], table_kph(86.4)), abs=1.0)


def test_reserve_is_off_by_default_and_on_older_params(monkeypatch):
  for mode in (None, 3):
    drive = curve_drive(monkeypatch, mode, link=CITY, speed_kph=90.)
    stock_curves(drive.cs, [(180., 86.4)])
    drive.update()
    assert drive.serv.vehicleNaviRouteCurveReserve == 0
    assert drive.serv.vehicle_navi_curve.reserve == 0.


@pytest.mark.parametrize(('value', 'expected'), ((5, 1), (-1, 0), (1, 1)))
def test_reserve_setting_is_clamped(monkeypatch, value, expected):
  drive = curve_drive(monkeypatch, 3, reserve=value)
  drive.update()
  assert drive.serv.vehicleNaviRouteCurveReserve == expected


def test_reserve_in_shadow_only_moves_the_logged_speed(monkeypatch):
  runs = []
  for reserve in (0, 1):
    drive = curve_drive(monkeypatch, 1, speed_kph=90., reserve=reserve)
    stock_curves(drive.cs, [(180., 86.4)])
    result = drive.update()
    runs.append((result.desiredSource, round(result.desiredSpeed, 4), drive.serv.vehicle_navi_curve.speed))
  assert runs[0][:2] == runs[1][:2] and runs[0][0] != 'route'
  assert runs[1][2] < runs[0][2]


# --- carrot_serv ---

def test_motorway_curve_ahead_becomes_the_route_source(monkeypatch):
  drive = curve_drive(monkeypatch, 2)
  stock_curves(drive.cs, [(300., 115.2)])
  result = drive.update()
  target = table_kph(115.2)
  assert result.desiredSource == 'route'
  assert result.desiredSpeed == pytest.approx(approach_kph(drive, 300., target), abs=1.0)
  # Default arrival time 2 s at AutoNaviSpeedDecelRate (1.0 m/s^2 here): v^2 = vt^2 + 2 a (d - vt * 2 s).
  vt = target / 3.6
  assert result.desiredSpeed == pytest.approx(3.6 * (vt ** 2 + 2 * 1.0 * (300. - 2 * vt)) ** 0.5, abs=1.0)
  stock_curves(drive.cs, [(-10., 115.2)])
  result = drive.update()
  assert result.desiredSource == 'route' and result.desiredSpeed == pytest.approx(target, abs=1.0)


def test_gentle_curve_ahead_does_not_limit(monkeypatch):
  drive = curve_drive(monkeypatch, 2)
  stock_curves(drive.cs, [(100., 1800.)])
  assert drive.update().desiredSource != 'route'


def test_map_turn_speed_factor_scales_the_target(monkeypatch):
  drive = curve_drive(monkeypatch, 2, factor=90)
  stock_curves(drive.cs, [(-1., 115.2)])
  result = drive.update()
  assert result.desiredSource == 'route' and result.desiredSpeed == pytest.approx(0.9 * table_kph(115.2), abs=1.0)


@pytest.mark.parametrize(('arrival', 'expected'), ((0, 0.), (5, 5.), (11, 10.), (-1, 0.)))
def test_arrival_time_setting_moves_the_approach_and_is_clamped(monkeypatch, arrival, expected):
  drive = curve_drive(monkeypatch, 2, arrival=arrival)
  stock_curves(drive.cs, [(300., 115.2)])
  result = drive.update()
  assert drive.serv.vehicleNaviRouteCurveTime == expected
  vt = table_kph(115.2) / 3.6
  allowed = 3.6 * max(vt ** 2, vt ** 2 + 2 * 1.0 * (300. - expected * vt)) ** 0.5
  assert result.desiredSpeed == pytest.approx(min(allowed, 250.), abs=1.0)


def test_longer_arrival_time_slows_down_earlier(monkeypatch):
  speeds = []
  for arrival in (1, 4):
    drive = curve_drive(monkeypatch, 2, arrival=arrival)
    stock_curves(drive.cs, [(250., 86.4)])
    speeds.append(drive.update().desiredSpeed)
  assert speeds[1] < speeds[0]


@pytest.mark.parametrize(('mode', 'link', 'limited'), [
  (2, MOTORWAY, True), (2, 2, True), (2, 3, True), (2, CITY, False), (3, CITY, True), (3, MOTORWAY, True), (0, MOTORWAY, False),
])
def test_modes_and_road_classes(monkeypatch, mode, link, limited):
  drive = curve_drive(monkeypatch, mode, link=link)
  stock_curves(drive.cs, [(-1., 86.4)])
  assert (drive.update().desiredSource == 'route') is limited


def test_shadow_is_the_default_logs_and_never_changes_control(monkeypatch):
  runs = []
  for with_curves in (False, True):
    drive = curve_drive(monkeypatch, None)
    run = []
    for step in range(8):
      if with_curves:
        stock_curves(drive.cs, [(400. - 50. * step, 86.4)])
      r = drive.update(dt=0.1, move=5.)
      run.append((r.desiredSource, round(r.desiredSpeed, 4), r.xTurnInfo, r.atcType))
    runs.append(run)
    assert drive.serv.vehicleNaviRouteCurve == ROUTE_CURVE_SHADOW
    if with_curves:
      limited = [event for event in drive.events if event['vnavi_curve'] != -1]
      # 86.4 m -> 50.4 km/h with MapTurnSpeedFactor 100 %: the 50 km/h step.
      assert limited and limited[0]['vnavi_curve'] == 50 and limited[0]['vnavi_curve_mode'] == 1
      assert limited[0]['vnavi_curve_radius_m'] == 86 and limited[0]['vnavi_curve_link'] == MOTORWAY
      assert 'vnavi_curve' in limited[0]['changed'] and limited[0]['vnavi_curve_gate'] == ''
      # Logged on changes only: the approaching distance is no new event.
      assert len(limited) == 1
  assert runs[0] == runs[1]
  assert all(source != 'route' for source, *_ in runs[1])


def test_shadow_log_releases_when_the_curve_is_gone(monkeypatch):
  drive = curve_drive(monkeypatch, 1)
  stock_curves(drive.cs, [(-1., 86.4)])
  drive.update()
  stock_curves(drive.cs, [], valid=True)
  drive.update()
  assert [event['vnavi_curve'] for event in drive.events if 'vnavi_curve' in event['changed']] == [50, -1]


def test_carrot_navi_destination_guidance_keeps_its_own_route(monkeypatch):
  drive = curve_drive(monkeypatch, 3)
  stock_curves(drive.cs, [(-1., 86.4)])
  result = drive.update(message=navigation_message(turn_type=13, distance=600))
  assert drive.serv.vehicle_navi_curve_gate == 'carrot_navi' and drive.serv.vehicle_navi_curve is None
  assert result.desiredSource != 'route'


def test_invalid_stock_curves_never_limit(monkeypatch):
  drive = curve_drive(monkeypatch, 3)
  stock_curves(drive.cs, [(-1., 86.4)], valid=False)
  assert drive.update().desiredSource != 'route'


@pytest.mark.parametrize(('value', 'expected'), ((9, 3), (-1, 0), (3, 3)))
def test_route_curve_mode_is_clamped(monkeypatch, value, expected):
  drive = curve_drive(monkeypatch, value)
  drive.update()
  assert drive.serv.vehicleNaviRouteCurve == expected


# --- settings ---

def settings_item(name):
  settings = json.loads((REPO / 'selfdrive/carrot_settings.json').read_text(encoding='utf-8'))
  return next(item for item in settings['params'] if item['name'] == name)


def test_route_curve_settings_live_in_the_wip_category():
  mode, arrival = settings_item('VehicleNaviRouteCurve'), settings_item('VehicleNaviRouteCurveTime')
  reserve = settings_item('VehicleNaviRouteCurveReserve')
  for item in (mode, arrival, reserve):
    assert (item['group'], item['egroup'], item['cgroup']) == ('wip', 'wip', 'wip')
  assert (mode['min'], mode['max'], mode['default']) == (0, 3, 1)
  assert (arrival['min'], arrival['max'], arrival['default'], arrival['unit']) == (0, 10, 2, 1)
  assert (reserve['min'], reserve['max'], reserve['default'], reserve['unit']) == (0, 1, 0, 1)
  assert 'route' in mode['descr'] and 'MapTurnSpeedFactor' in mode['descr']
  assert 'VehicleNaviRouteCurve' in reserve['descr'] and '1.6' in reserve['descr'] and '1.6' in reserve['edescr']
  source = (REPO / 'common/params_keys.h').read_text(encoding='utf-8')
  assert re.search(r'\{"VehicleNaviRouteCurve", \{PERSISTENT, INT, "1"\}\}', source)
  assert re.search(r'\{"VehicleNaviRouteCurveTime", \{PERSISTENT, INT, "2"\}\}', source)
  assert re.search(r'\{"VehicleNaviRouteCurveReserve", \{PERSISTENT, INT, "0"\}\}', source)


def test_map_turn_speed_factor_stays_in_its_menu_and_names_the_stock_route():
  item = settings_item('MapTurnSpeedFactor')
  assert item['group'] == '감속제어'
  for key in ('descr', 'edescr', 'cdescr'):
    assert 'wip' in item[key]


def test_car_state_curve_fields_default_to_none():
  cs = car.CarState.new_message()
  assert cs.vehicleNaviCurveValid is False
  assert len(cs.vehicleNaviCurveDistances) == 0 and len(cs.vehicleNaviCurveRadii) == 0
