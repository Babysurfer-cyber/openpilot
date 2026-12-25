"""VehicleNaviAtcReserve: the stock navigation's ATC slowdown starts earlier the larger the speed gap is.

The car's deceleration builds up over seconds, so a fast approach falls behind the allowed speed. The reserve only moves
the approach: the ATC speed, the point it is reached at, the activation window and other navigation stay as they are.
"""

import json
import re
from pathlib import Path

import pytest

from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import navigation_message
from openpilot.selfdrive.carrot.tests.test_vehicle_navi_atc import make_drive, stock_turn
from openpilot.selfdrive.carrot.vehicle_navi_curve import ATC_RESERVE_GAIN, AtcReserve, ramp_reserve_s

REPO = Path(__file__).resolve().parents[3]
DT = 0.05
SEPARATE = {'VehicleNaviRouteDrive': True, 'VehicleNaviAtcSeparateSettings': True}


def reserve_m(v_ego, target_kph, a_ego, decel):
  return AtcReserve().update(1., v_ego, target_kph, a_ego, decel)


def atc_drive(monkeypatch, reserve, *, kph=50., turn_speed=20, turn_end=4, mode=2, a_ego=0., **ints):
  drive = make_drive(monkeypatch)
  drive.params.bools = dict(SEPARATE)
  drive.params.ints = {'VehicleNaviAtcMode': mode, 'VehicleNaviAtcTurnSpeed': turn_speed, 'VehicleNaviAtcTurnEnd': turn_end,
                       'AutoNaviSpeedDecelRate': 160, **ints}
  if reserve is None:
    drive.params.unknown = {'VehicleNaviAtcReserve'}
  else:
    drive.params.ints['VehicleNaviAtcReserve'] = reserve
  drive.cs.vEgo = drive.cs.vEgoCluster = kph / 3.6
  drive.cs.aEgo = a_ego
  return drive


def approach(drive, start, *, info=2, stop=-10.):
  """Drive at the constant speed up to the turn: (distance, result) of every frame."""
  frames, distance, step = [], start, drive.cs.vEgo * DT
  while distance > stop:
    stock_turn(drive.cs, info=info, distance=distance)
    frames.append((distance, drive.update(dt=DT, move=step)))
    distance -= step
  return frames


def first_slowdown(frames, kph):
  """Where ATC first asks for less than the car's speed."""
  return next(distance for distance, result in frames if result.desiredSource == 'atc' and result.desiredSpeed < int(kph))


# --- the amount ---

@pytest.mark.parametrize(('gap_kph', 'seconds'), ((40., 2.4), (18.5, 2.4), (10., 0.71), (5., 0.18), (0., 0.), (-10., 0.)))
def test_reserve_grows_with_the_speed_gap(gap_kph, seconds):
  v_ego = 60. / 3.6
  assert reserve_m(v_ego, 60. - gap_kph, 0., 1.6) == pytest.approx(v_ego * seconds, abs=0.2)


def test_reserve_is_the_curve_reserve_times_the_gain():
  assert ATC_RESERVE_GAIN == 1.5
  for v_ego, target, a_ego in ((20., 20., 0.), (12., 30., 0.5), (15., 20., -0.8), (15., 20., -1.6)):
    assert reserve_m(v_ego, target, a_ego, 1.6) == pytest.approx(1.5 * v_ego * ramp_reserve_s(v_ego, target, a_ego, 1.6))


@pytest.mark.parametrize('args', ((float('nan'), 20., 0., 1.6), (15., float('inf'), 0., 1.6), (15., 20., float('nan'), 1.6),
                                  (15., 20., 0., 0.), (None, 20., 0., 1.6), (-3., 20., 0., 1.6)))
def test_reserve_ignores_unusable_inputs(args):
  assert reserve_m(*args) == 0.


# --- the approach ---

@pytest.mark.parametrize(('kph', 'low', 'high'), ((50., 25., 40.), (70., 40., 55.), (30., 1., 9.)))
def test_a_fast_approach_starts_earlier_and_a_slow_one_hardly(monkeypatch, kph, low, high):
  starts = [first_slowdown(approach(atc_drive(monkeypatch, reserve, kph=kph), 220.), kph) for reserve in (0, 1)]
  assert low <= starts[1] - starts[0] <= high


def test_target_speed_and_everything_but_the_speed_stay(monkeypatch):
  off, on = (approach(atc_drive(monkeypatch, reserve), 220.) for reserve in (0, 1))
  lower = 0
  for (distance, a), (same_distance, b) in zip(off, on, strict=True):
    assert distance == same_distance
    # Never faster than without the reserve, never below the ATC speed.
    assert 20 <= b.desiredSpeed <= a.desiredSpeed
    lower += b.desiredSpeed < a.desiredSpeed
    for field in ('atcType', 'xTurnInfo', 'xDistToTurn', 'xTurnCountDown', 'atcGuideStartDistanceM', 'atcHoldReason',
                  'vehicleNaviAtcActive'):
      assert getattr(a, field) == getattr(b, field), (distance, field)
  assert lower > 10
  # Both hold the ATC speed from the same point (turn end 4 s + 2 s at 20 km/h) to the turn.
  for frames in (off, on):
    assert {result.desiredSpeed for distance, result in frames if 0. < distance < 33.} == {20}
    assert all(result.desiredSpeed >= 200 for distance, result in frames if distance <= 0.)


@pytest.mark.parametrize('info', (1, 2))
def test_both_turn_directions_use_it(monkeypatch, info):
  assert first_slowdown(approach(atc_drive(monkeypatch, 1), 220., info=info), 50.) > 85.


def test_stock_highway_fork_uses_it(monkeypatch):
  speeds = []
  for reserve in (0, 1):
    drive = atc_drive(monkeypatch, reserve, kph=100., VehicleNaviHighwayFork=2, AutoTurnControlHighwayMode=1,
                      AutoTurnControlHighwaySpeed=50)
    drive.cs.navLinkClass, drive.cs.navDataValid = 1, True
    drive.cs.vehicleNaviForkInfo, drive.cs.vehicleNaviForkDistance = 4, 200.
    result = drive.update()
    assert (result.xTurnInfo, drive.serv.atcSpeed, result.desiredSource) == (4, 50, 'atc')
    speeds.append(result.desiredSpeed)
  assert 50 <= speeds[1] < speeds[0]


def test_braking_shortens_and_accelerating_lengthens_it(monkeypatch):
  reserves = []
  for a_ego in (-1.6, -0.8, 0., 0.8):
    drive = atc_drive(monkeypatch, 1, a_ego=a_ego)
    stock_turn(drive.cs, info=2, distance=120.)
    drive.update()
    reserves.append(drive.serv.vehicle_navi_atc_reserve_m)
  assert reserves[0] == 0. and reserves == sorted(reserves) and reserves[2] < reserves[3]


def test_acceleration_noise_does_not_shake_the_atc_speed(monkeypatch):
  # Jumps of 0.6 m/s^2 every frame, more than the recorded aEgo noise.
  speeds = []
  for noise in (0., 0.3):
    drive = atc_drive(monkeypatch, 1)
    distance = 120.
    for i in range(30):
      drive.cs.aEgo = noise if i % 2 else -noise
      stock_turn(drive.cs, info=2, distance=distance)
      speeds.append(drive.update(dt=DT, move=drive.cs.vEgo * DT).desiredSpeed)
      distance -= drive.cs.vEgo * DT
  clean, noisy = speeds[10:30], speeds[40:]
  assert max(abs(a - b) for a, b in zip(clean, noisy, strict=True)) <= 1


def test_the_filter_starts_over_after_a_gap_and_for_bad_input():
  state = AtcReserve()
  braking = state.update(1., 15., 20., -1.6, 1.6)
  assert braking == 0.
  # 0.05 s later the acceleration is still mostly the old one; after a pause the current one counts at once.
  assert 0. < state.update(1.05, 15., 20., 0., 1.6) < 0.25 * reserve_m(15., 20., 0., 1.6)
  assert state.update(1.5, 15., 20., 0., 1.6) == pytest.approx(reserve_m(15., 20., 0., 1.6))
  assert state.update(1.55, 15., 20., float('nan'), 1.6) == 0.
  assert state.update(1.6, 15., 20., 0., 1.6) == pytest.approx(reserve_m(15., 20., 0., 1.6))
  assert state.update(0.5, 15., 20., 0.8, 1.6) == pytest.approx(reserve_m(15., 20., 0.8, 1.6))  # clock went back


# --- where it does not apply ---

@pytest.mark.parametrize('reserve', (0, None))
def test_off_by_default_and_on_older_params(monkeypatch, reserve):
  drive = atc_drive(monkeypatch, reserve)
  stock_turn(drive.cs, info=2, distance=90.)
  result = drive.update()
  assert drive.serv.vehicleNaviAtcReserve == 0 and drive.serv.vehicle_navi_atc_reserve_m == 0.
  # v^2 = target^2 + 2 * decel * (distance - turn end - 2 s at the target)
  assert result.desiredSpeed == int(((20 / 3.6) ** 2 + 3.2 * (90. - 6 * 20 / 3.6)) ** 0.5 * 3.6)


@pytest.mark.parametrize(('value', 'expected'), ((5, 1), (-1, 0), (1, 1)))
def test_setting_is_clamped(monkeypatch, value, expected):
  drive = atc_drive(monkeypatch, value)
  drive.update()
  assert drive.serv.vehicleNaviAtcReserve == expected


def test_other_navigation_keeps_its_own_approach(monkeypatch):
  results = []
  for reserve in (0, 1):
    drive = atc_drive(monkeypatch, reserve)
    stock_turn(drive.cs, info=1, distance=90.)
    result = drive.update(message=navigation_message(turn_type=13, distance=90))
    assert not result.vehicleNaviAtcActive and result.xTurnInfo == 2
    assert drive.serv.vehicle_navi_atc_reserve_m == 0.
    results.append((result.desiredSource, result.desiredSpeed))
  assert results[0] == results[1]


def test_reserve_ends_with_the_item(monkeypatch):
  drive = atc_drive(monkeypatch, 1)
  stock_turn(drive.cs, info=2, distance=90.)
  drive.update()
  assert drive.serv.vehicle_navi_atc_reserve_m > 0.
  stock_turn(drive.cs, info=0, distance=0., source=0)
  result = drive.update()
  assert drive.serv.vehicle_navi_atc_reserve_m == 0. and result.desiredSpeed >= 200


def test_mode_without_atc_speed_control_stays_without_it(monkeypatch):
  drive = atc_drive(monkeypatch, 1, mode=1)
  assert all(result.desiredSource != 'atc' for _, result in approach(drive, 150.))


def test_acceleration_preview_sees_the_same_point(monkeypatch):
  points = []
  for reserve in (0, 1):
    drive = atc_drive(monkeypatch, reserve, FarLeadAccelSuppress=3)
    drive.serv.preview_enabled = True
    stock_turn(drive.cs, info=2, distance=150.)
    drive.update()
    result = drive.update()
    [point] = [item for item in result.accelPreview if item.source == 'atc']
    assert point.speedKph == 20.
    points.append(point.distance + drive.serv.vehicle_navi_atc_reserve_m)
  assert points[0] == pytest.approx(points[1], abs=0.01)


# --- settings ---

def test_setting_is_registered_in_the_wip_category():
  settings = json.loads((REPO / 'selfdrive/carrot_settings.json').read_text(encoding='utf-8'))
  item = next(item for item in settings['params'] if item['name'] == 'VehicleNaviAtcReserve')
  assert (item['group'], item['egroup'], item['cgroup']) == ('wip', 'wip', 'wip')
  assert (item['min'], item['max'], item['default'], item['unit']) == (0, 1, 0, 1)
  assert all('2.4' in item[key] and 'AutoNaviSpeedDecelRate' in item[key] for key in ('descr', 'edescr', 'cdescr'))
  source = (REPO / 'common/params_keys.h').read_text(encoding='utf-8')
  assert re.search(r'\{"VehicleNaviAtcReserve", \{PERSISTENT, INT, "0"\}\}', source)
