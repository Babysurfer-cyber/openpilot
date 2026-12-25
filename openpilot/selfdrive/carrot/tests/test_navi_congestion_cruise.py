"""Auto Mode on the stock navigation's congestion while CarrotNavi gives none, and back to CarrotNavi."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot.navi_congestion_cruise import (
  STOCK_CONFIRM_S, STOCK_DELAY_S, NaviCongestionCruiseCap, StockCongestion,
)

DT = 0.1
SPEED_KPH = 72.  # 20 m/s


class Drive:
  """A straight road in odometer metres with one congestion map per navigation, driven at 20 m/s."""
  def __init__(self, stock=None, carrot=None):
    self.now, self.x, self.seq = 100., 0., 0
    self.stock, self.carrot = stock, carrot  # [(start, end, level)] in road metres, None = nothing received
    self.origin = 0.
    self.session = 'a'
    self.connected = True
    self.speed, self.clear = 110., 110.
    self.actions, self.events = [], []
    self.cap = NaviCongestionCruiseCap(self.events.append)
    self.nav = None
    self.seen = self.alive = self.valid = {'carrotNavi': True}
    self.recv_time = {'carrotNavi': 0.}

  def __getitem__(self, name):
    assert name == 'carrotNavi'
    return self.nav

  def car_state(self):
    ahead = [(max(a, self.x), b, c) for a, b, c in self.stock or [] if b > self.x][:2]
    if not ahead:
      return NS(vehicleNaviTrafficValid=False)
    level, end = ahead[0][2], ahead[0][1] - self.x
    next_level, next_end = (ahead[1][2], ahead[1][1] - self.x) if len(ahead) > 1 else (0, 0.)
    return NS(vehicleNaviTrafficValid=True, vehicleNaviTrafficLevel=level, vehicleNaviTrafficLevelEnd=end,
              vehicleNaviTrafficNextLevel=next_level, vehicleNaviTrafficNextEnd=next_end)

  def publish(self):
    self.seq += 1
    meta = NS(present=True, sequence=self.seq, receivedMonoTimeNanos=int((self.now - 0.05) * 1e9))
    active = self.carrot is not None
    self.nav = NS(
      connected=self.connected, sessionId=self.session,
      navigationStatus=NS(meta=meta, guidanceActive=active, offRoute=False, routePresent=active),
      route=NS(meta=meta, totalDistanceM=20000, remainingDistanceM=round(20000 - (self.x - self.origin)), trafficPresent=active,
               trafficSections=[NS(startDistanceM=round(a - self.origin), lengthM=round(b - a), congestionCode=c)
                                for a, b, c in self.carrot or []]))
    self.recv_time['carrotNavi'] = self.now

  def step(self, **kwargs):
    self.now += DT
    self.x += SPEED_KPH / 3.6 * DT
    if self.nav is None or round(self.now / DT) % 10 == 0:
      self.publish()
    inputs = {'engaged': True, 'clear_target_kph': self.clear} | kwargs
    before = self.speed
    self.speed, action = self.cap.update(before, SPEED_KPH, self, car_state=self.car_state(), now_s=self.now, **inputs)
    if action:
      self.actions.append((action, before, self.speed))
    return action

  def to(self, x, **kwargs):
    while self.x < x - 1e-6:
      self.step(**kwargs)
    return self.speed

  @property
  def names(self):
    return [action for action, *_ in self.actions]

  @property
  def on_stock(self):
    return self.cap.active is self.cap.stock


ROAD = [(0, 1000, 1), (1000, 1600, 2), (1600, 2400, 3), (2400, 9000, 1)]
SLOW_JAM_CLEAR = [('slow', 110., 90.), ('jam', 90., 70.), ('clear', 70., 110.)]


def test_stock_congestion_acts_as_carrotnavi_congestion_does():
  positions = {}
  for name in ('stock', 'carrot'):
    drive = Drive(**{name: ROAD})
    positions[name] = []
    while drive.x < 4000:
      if drive.step():
        positions[name].append(drive.x)
    assert drive.actions == SLOW_JAM_CLEAR
    assert drive.on_stock == (name == 'stock')
  # Slow from 100 m, jam from 200 m, and the return from the boundary on, each after its confirmation.
  for x, start, end in zip(positions['stock'], (900, 1400, 2400), (1000, 1600, 2500), strict=True):
    assert start <= x <= end
  assert positions['stock'] == pytest.approx(positions['carrot'], abs=SPEED_KPH / 3.6 * 2 * STOCK_CONFIRM_S)


def test_slow_road_after_a_jam_restores_to_90():
  drive = Drive(stock=[(0, 1000, 1), (1000, 1500, 3), (1500, 4000, 2), (4000, 9000, 1)])
  assert drive.to(5000) == 110.
  assert drive.actions == [('jam', 110., 70.), ('slow_restore', 70., 90.), ('clear', 90., 110.)]


def test_every_update_stays_one_shot_and_the_driver_keeps_the_choice():
  drive = Drive(stock=[(0, 6000, 3), (6000, 9000, 1)])
  assert drive.to(300) == 70.
  drive.speed = 100.  # the driver's choice inside the same jam
  drive.step(manual_speed_change=True)
  assert drive.to(5900) == 100.
  assert drive.names == ['jam']
  assert drive.cap.automatic_cap_kph == 70.
  assert drive.cap.limit_automatic_increase(110., 70., manual=False, limit_4a3=100., limit_4be=100.) == 70.
  assert drive.cap.limit_automatic_increase(110., 100., manual=False, limit_4a3=100., limit_4be=100.) == 100.
  assert drive.cap.limit_automatic_increase(110., 100., manual=True, limit_4a3=100., limit_4be=100.) == 110.


@pytest.mark.parametrize('blocked', [{'engaged': False}, {'manual_speed_change': True}, {'gas_pressed': True}])
def test_no_action_while_the_policy_is_not_allowed_to_act(blocked):
  drive = Drive(stock=[(0, 9000, 3)])
  assert drive.to(1000, **blocked) == 110.
  assert not drive.actions


def test_no_return_without_a_trusted_target():
  drive = Drive(stock=[(0, 1000, 3), (1000, 9000, 1)])
  drive.clear = None
  assert drive.to(3000) == 70.
  drive.clear = 80.
  assert drive.to(3200) == 80.
  assert drive.names == ['jam', 'clear']


def test_unknown_stock_congestion_is_never_a_free_road():
  drive = Drive(stock=[(0, 1000, 3), (1000, 2000, 0), (2000, 3000, 1)])
  assert drive.to(1950) == 70.
  assert drive.to(2500) == 110.  # free again
  assert drive.names == ['jam', 'clear']


@pytest.mark.parametrize('gap', [120, 280, 400])
def test_no_return_into_a_free_gap_too_short_for_the_stock_data(gap):
  """Two known sections only: at the end of the first jam the next one is not announced before the car enters the gap."""
  drive = Drive(stock=[(0, 1000, 3), (1000, 1000 + gap, 1), (1000 + gap, 3000, 3), (3000, 9000, 1)])
  assert drive.to(2900) == 70.
  changes = [name for name, before, after in drive.actions if before != after]
  assert changes == (['jam'] if gap < 300 else ['jam', 'clear', 'jam'])
  assert drive.to(3200) == 110.


def test_no_return_before_the_road_behind_the_described_metres_is_known():
  drive = Drive(stock=[(0, 1000, 3), (1000, 1150, 1)])  # the last frame described only this much
  assert drive.to(1100) == 70.
  drive.stock = [(0, 1000, 3), (1000, 5000, 1)]  # the next frame
  assert drive.to(1130) == 110.
  assert drive.names == ['jam', 'clear']

  drive = Drive(stock=[(0, 1000, 3), (1000, 1150, 2)])
  assert drive.to(1100) == 70.
  drive.stock = [(0, 1000, 3), (1000, 5000, 2)]
  assert drive.to(1130) == 90.
  assert drive.names == ['jam', 'slow_restore']


def test_the_wait_for_a_known_road_is_for_the_stock_data_only():
  drive = Drive(carrot=[(0, 1000, 3), (1000, 1250, 1), (1250, 3000, 0)])
  assert drive.to(1100) == 110.  # CarrotNavi as before
  assert drive.names == ['jam', 'clear']


def test_a_stock_horizon_rebuild_repeats_nothing():
  drive = Drive(stock=[(0, 5000, 3)])
  assert drive.to(300) == 70.
  drive.speed = 90.
  for start in (300, 900, 1500):
    drive.to(start)
    drive.stock = None  # the car resets the road ahead for a few hundred metres
    drive.to(start + 240)
    drive.stock = [(0, 5000, 3)]
  assert drive.to(4950) == 90.
  assert drive.names == ['jam']


@pytest.mark.parametrize('levels', [
  {'vehicleNaviTrafficLevel': 7}, {'vehicleNaviTrafficNextLevel': -1}, {'vehicleNaviTrafficLevelEnd': float('nan')},
  {'vehicleNaviTrafficNextEnd': float('inf')}, {'vehicleNaviTrafficLevelEnd': -5.}, {'vehicleNaviTrafficValid': False},
  {'vehicleNaviTrafficLevel': 0, 'vehicleNaviTrafficNextLevel': 0}])
def test_unusable_stock_values_give_no_route(levels):
  state = {'vehicleNaviTrafficValid': True, 'vehicleNaviTrafficLevel': 3, 'vehicleNaviTrafficLevelEnd': 500.,
               'vehicleNaviTrafficNextLevel': 1, 'vehicleNaviTrafficNextEnd': 900.}
  source = StockCongestion()
  assert source.update(NS(**state), 0., 1.) is not None
  assert source.update(NS(**(state | levels)), 0., 1.) is None
  assert source.update(None, 0., 1.) is None
  assert source.update(NS(), 0., 1.) is None


def test_stock_updates_come_at_the_pace_of_route_updates():
  source = StockCongestion()
  sequences = []
  for tick in range(300):
    x = tick * 0.2  # 100 Hz at 20 m/s: only the odometer moves inside one frame
    level = 2 if tick < 250 else 3
    snapshot = source.update(NS(vehicleNaviTrafficValid=True, vehicleNaviTrafficLevel=level, vehicleNaviTrafficLevelEnd=800. - x,
                                vehicleNaviTrafficNextLevel=1, vehicleNaviTrafficNextEnd=2000. - x), x, 50. + tick * 0.01)
    sequences.append(snapshot.sequence)
  assert sequences[0] == 1
  assert [i for i in range(1, 300) if sequences[i] != sequences[i - 1]] == pytest.approx([100, 200, 250], abs=2)


# --- change of source ---------------------------------------------------

def test_carrotnavi_congestion_always_comes_first():
  drive = Drive(stock=[(0, 9000, 3)], carrot=[(0, 9000, 1)])
  assert drive.to(3000) == 110.
  assert not drive.actions and not drive.on_stock


@pytest.mark.parametrize('silence', ['disconnected', 'no guidance', 'all levels unknown'])
def test_stock_takes_over_after_the_delay_for_every_silence_of_carrotnavi(silence):
  drive = Drive(stock=[(0, 9000, 3)], carrot=[(0, 9000, 1)])
  drive.to(400)
  if silence == 'disconnected':
    drive.connected = False
  else:
    drive.carrot = None if silence == 'no guidance' else [(0, 9000, 0)]
  start = drive.now
  while not drive.on_stock:
    drive.step()
    assert drive.now - start < 10.
    assert not drive.actions
  assert STOCK_DELAY_S <= drive.now - start <= STOCK_DELAY_S + 1.2
  drive.to(drive.x + 100)
  assert drive.actions == [('jam', 110., 70.)]


def test_a_short_pause_of_carrotnavi_does_not_change_the_source():
  drive = Drive(stock=[(0, 9000, 3)], carrot=[(0, 9000, 1)])
  for start in (400, 800, 1200):
    drive.to(start)
    drive.carrot = None
    drive.to(start + 36)
    drive.carrot = [(0, 9000, 1)]
  assert drive.to(2000) == 110.
  assert not drive.actions
  assert not any(e['kind'] == 'source' for e in drive.events)


def test_carrotnavi_takes_back_with_its_first_update():
  drive = Drive(stock=[(0, 9000, 3)])
  assert drive.to(500) == 70.
  assert drive.on_stock
  drive.carrot = [(0, 2000, 3), (2000, 9000, 1)]
  drive.publish()
  drive.step()
  assert not drive.on_stock
  assert drive.cap.automatic_cap_kph == 70.  # still the same jam
  assert drive.to(1900) == 70.
  assert drive.names == ['jam']
  assert drive.to(2200) == 110.
  assert drive.names == ['jam', 'clear']


def test_carrotnavi_reporting_a_free_road_ends_the_stock_reduction():
  drive = Drive(stock=[(0, 9000, 3)])
  assert drive.to(500) == 70.
  drive.carrot = [(0, 9000, 1)]
  assert drive.to(600) == 110.
  assert drive.to(3000) == 110.
  assert drive.names == ['jam', 'clear']


def test_carrotnavi_jam_in_a_stock_slow_area_is_reduced_further():
  drive = Drive(stock=[(0, 9000, 2)])
  assert drive.to(500) == 90.
  drive.carrot = [(0, 9000, 3)]
  assert drive.to(600) == 70.
  assert drive.names == ['slow', 'jam']


@pytest.mark.parametrize('silence', ['disconnected', 'no guidance'])
def test_the_same_jam_is_not_reduced_twice_when_stock_takes_over(silence):
  drive = Drive(stock=[(0, 4000, 3), (4000, 9000, 1)], carrot=[(0, 4200, 3), (4200, 9000, 1)])
  assert drive.to(500) == 70.
  drive.speed = 90.  # the driver's choice
  if silence == 'disconnected':
    drive.connected = False
  else:
    drive.carrot = None
  assert drive.to(3900) == 90.
  assert drive.on_stock
  assert drive.names == ['jam']
  assert drive.cap.automatic_cap_kph == 70.
  assert drive.to(4100) == 110.  # stock reported the same jam itself, so it may also end it
  assert drive.names == ['jam', 'clear']


@pytest.mark.parametrize('stock_level', [1, 2])
def test_stock_never_raises_in_a_worse_carrotnavi_area(stock_level):
  drive = Drive(stock=[(0, 9000, stock_level)], carrot=[(0, 2000, 3), (2000, 9000, 1)])
  assert drive.to(500) == 70.
  drive.connected = False
  assert drive.to(1950) == 70.
  assert drive.on_stock
  assert drive.names == ['jam']
  assert drive.cap.automatic_cap_kph == 70.
  drive.to(3000)
  assert drive.cap.automatic_cap_kph == (None if stock_level == 1 else 90.)  # passed: no raise, no lasting limit
  assert drive.speed == 70.


def test_back_and_forth_in_one_jam_acts_once():
  drive = Drive(stock=[(0, 8000, 3), (8000, 9000, 1)], carrot=[(0, 8100, 3), (8100, 9000, 1)])
  assert drive.to(400) == 70.
  drive.speed = 80.
  for start in range(500, 7000, 1000):
    drive.connected = False
    drive.to(start + 300)
    assert drive.on_stock
    drive.connected = True
    drive.to(start + 800)
    assert not drive.on_stock
  assert drive.speed == 80.
  assert drive.names == ['jam']
  assert drive.to(8300) == 110.
  assert drive.names == ['jam', 'clear']


def test_a_stock_jam_is_not_repeated_by_carrotnavi_or_by_the_next_stock_period():
  drive = Drive(stock=[(0, 6000, 3), (6000, 9000, 1)])
  assert drive.to(300) == 70.
  drive.speed = 85.
  drive.carrot = [(0, 6100, 3), (6100, 9000, 1)]
  assert drive.to(1500) == 85.
  assert not drive.on_stock
  drive.carrot = None
  assert drive.to(5500) == 85.
  assert drive.on_stock
  assert drive.names == ['jam']


def test_guidance_that_ended_releases_the_limit_when_stock_has_no_such_area():
  drive = Drive(stock=[(0, 9000, 1)], carrot=[(0, 9000, 3)])
  assert drive.to(500) == 70.
  drive.carrot = None
  drive.to(700)
  assert drive.on_stock
  assert drive.cap.automatic_cap_kph is None
  assert drive.speed == 70.
  assert drive.names == ['jam']


def test_release_covers_both_sources():
  for sources in ({'stock': [(0, 9000, 3)]}, {'carrot': [(0, 9000, 3)]}):
    drive = Drive(**sources)
    assert drive.to(400) == 70.
    assert drive.cap.automatic_cap_kph == 70.
    drive.cap.release_restriction('auto_mode_ended')
    assert drive.cap.automatic_cap_kph is None
    assert drive.cap.carrot.automatic_cap_kph is None and drive.cap.stock.automatic_cap_kph is None


def test_without_stock_data_carrotnavi_behaves_as_on_its_own():
  from openpilot.selfdrive.carrot.route_congestion_cruise import RouteCongestionCruiseCap
  for carrot in (ROAD, None):
    drive = Drive(carrot=carrot)
    alone, speed = RouteCongestionCruiseCap(), 110.
    while drive.x < 4000:
      drive.connected = not 1200 < drive.x < 1500
      drive.step()
      speed, _ = alone.update(speed, SPEED_KPH, drive, engaged=True, clear_target_kph=110., now_s=drive.now)
      assert (drive.speed, drive.cap.automatic_cap_kph) == (speed, alone.automatic_cap_kph)
    assert not drive.on_stock


def test_the_log_names_the_source():
  drive = Drive(stock=[(0, 9000, 3)])
  drive.to(300)
  drive.carrot = [(0, 9000, 3)]
  drive.to(500)
  assert [e['reason'] for e in drive.events if e['kind'] == 'source'] == ['stock', 'carrot']
  assert next(e for e in drive.events if e['kind'] == 'action')['session'] == 'stock'


def test_the_stock_navigations_reduction_waits_for_the_car_ahead_too():
  drive = Drive(stock=[(0, 1000, 1), (1000, 2000, 3), (2000, 9000, 1)])
  assert drive.to(1200, lead_recognized=True) == 110.
  assert drive.names == []
  assert drive.cap.automatic_cap_kph == 70.
  assert drive.to(1300, lead_recognized=False) == 70.
  assert drive.names == ['jam']
  assert drive.to(2300, lead_recognized=True) == 110.
  assert drive.names == ['jam', 'clear']


@pytest.mark.parametrize('lead', (True, False))
def test_a_waiting_area_survives_a_change_of_source(lead):
  jam = [(0, 1000, 1), (1000, 4000, 3), (4000, 9000, 1)]
  drive = Drive(stock=jam, carrot=jam)
  drive.to(1200, lead_recognized=True)
  drive.connected = False
  drive.to(1500, lead_recognized=True)
  assert drive.on_stock
  assert drive.speed == 110. and drive.cap.automatic_cap_kph == 70.
  drive.connected = True
  drive.to(1800, lead_recognized=True)
  assert not drive.on_stock
  assert drive.to(1900, lead_recognized=lead) == (110. if lead else 70.)
  assert drive.names == ([] if lead else ['jam'])


@pytest.mark.parametrize('level', (2, 3))
def test_the_end_of_guidance_while_waiting_leaves_the_area_to_the_stock_navigation(level):
  # Nothing was lowered for CarrotNavi's jam, so it must not count as handled for the stock navigation.
  drive = Drive(stock=[(0, 1000, 1), (1000, 4000, level), (4000, 9000, 1)], carrot=[(0, 1000, 1), (1000, 4000, 3), (4000, 9000, 1)])
  drive.to(1200, lead_recognized=True)
  drive.carrot = None
  drive.to(1500, lead_recognized=True)
  assert drive.on_stock and drive.speed == 110.
  assert drive.to(1600, lead_recognized=False) == {2: 90., 3: 70.}[level]
