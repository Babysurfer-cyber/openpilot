"""SafeGuiding congestion actions across horizon rebases, late updates and current-road changes.

A synthetic straight road (no recorded coordinates or road names) is
published as a moving SafeGuiding horizon, the way the navigation app does:
about 1 Hz, a ~2 km window whose origin jumps forward every few hundred
meters. Traffic is defined in road coordinates and re-expressed per horizon.
"""
import math
import unittest  # noqa: TID251 -- standalone CI intentionally uses the standard library.
from types import SimpleNamespace as NS

from openpilot.selfdrive.carrot.route_congestion_cruise import (
  JAM_MAX_SET_SPEED_KPH, JAM_TRIGGER_DISTANCE_M, SLOW_MAX_SET_SPEED_KPH, SLOW_TRIGGER_DISTANCE_M,
  RouteCongestionCruiseCap,
)

T0 = 5000.0
HORIZON_M = 2000
LAT0, LON0 = 10.0, 20.0           # synthetic origin, not a recorded position
M_PER_DEG_LAT = 6_371_000 * math.pi / 180


class SafeRoad:
  """The navigation app's SafeGuiding output for a vehicle on a straight road."""
  def __init__(self, traffic, *, speed_kph=72., position_m=0., session='safe'):
    self.traffic = list(traffic)  # (road start, length, code) in road meters
    self.speed_kph = speed_kph
    self.position_m = position_m
    self.origin_m = 0.
    self.now = T0
    self.sequence = 0
    self.gps_error_m = 0.
    self.road_name = 'road-a'
    self.seen = {'carrotNavi': True}
    self.alive = {'carrotNavi': True}
    self.valid = {'carrotNavi': True}
    self.recv_time = {'carrotNavi': T0}
    self.nav = NS(
      connected=True, sessionId=session,
      navigationStatus=NS(meta=self._meta(), mode='guidance', guidanceActive=True, offRoute=False, routePresent=False),
      route=NS(meta=self._meta(), totalDistanceM=HORIZON_M, remainingDistanceM=HORIZON_M, movedDistanceM=0,
               trafficPresent=True, safeGuidanceAhead=True, trafficSections=[]),
      vehicle=NS(meta=self._meta(), virtualGps=False, latitude=LAT0, longitude=LON0, roadName=self.road_name),
    )
    self.publish()

  def __getitem__(self, name):
    assert name == 'carrotNavi'
    return self.nav

  def _meta(self):
    return NS(present=True, sequence=self.sequence, receivedMonoTimeNanos=int((self.now - 0.05) * 1e9))

  def horizon_sections(self):
    sections, cursor = [], 0
    for start, length, code in sorted(self.traffic):
      a = max(0, round(start - self.origin_m))
      b = min(HORIZON_M, round(start + length - self.origin_m))
      if b <= a or a < cursor:
        continue
      sections.append(NS(startDistanceM=a, lengthM=b - a, congestionCode=code))
      cursor = b
    return sections or [NS(startDistanceM=0, lengthM=HORIZON_M, congestionCode=0)]

  def publish(self, *, off_route=False):
    self.sequence += 10
    progress = round(self.position_m - self.origin_m)
    assert 0 <= progress < HORIZON_M
    route, status, vehicle = self.nav.route, self.nav.navigationStatus, self.nav.vehicle
    route.meta = self._meta()
    route.remainingDistanceM = HORIZON_M - progress
    route.movedDistanceM = progress
    route.trafficSections = self.horizon_sections()
    status.meta = self._meta()
    status.offRoute = off_route
    vehicle.meta = self._meta()
    vehicle.latitude = LAT0 + (self.position_m + self.gps_error_m) / M_PER_DEG_LAT
    vehicle.longitude = LON0
    vehicle.roadName = self.road_name
    self.recv_time['carrotNavi'] = self.now

  def advance(self, seconds=1.0):
    self.now += seconds
    self.position_m += self.speed_kph / 3.6 * seconds

  def rebase(self, behind_m=20.):
    """The app restarts its horizon just behind the vehicle."""
    self.origin_m = self.position_m - behind_m


class Driver:
  """Cruise control around the cap: the setpoint follows applied actions only."""
  def __init__(self, road, target=110., clear=110.):
    self.road = road
    self.events = []
    # Same call shape as the car's logger, cloudlog.event("route_congestion", **fields).
    self.cap = RouteCongestionCruiseCap(debug_log=lambda fields: self.record("route_congestion", **fields))
    self.target = target
    self.clear = clear
    self.actions = []

  def update(self, *, manual=False, gas=False, engaged=True, clear=..., ego=None):
    out, action = self.cap.update(self.target, self.road.speed_kph if ego is None else ego, self.road, engaged=engaged,
                                  manual_speed_change=manual, gas_pressed=gas,
                                  clear_target_kph=self.clear if clear is ... else clear, now_s=self.road.now)
    if action:
      self.actions.append((round(self.road.position_m), action, self.target, out))
    self.target = out
    return out, action

  def drive(self, seconds, *, publish=True, off_route=False, **kwargs):
    """1 Hz route updates with cruise updates in between."""
    for _ in range(int(seconds)):
      self.road.advance(0.5)
      self.update(**kwargs)
      self.road.advance(0.5)
      if publish:
        self.road.publish(off_route=off_route)
      self.update(**kwargs)

  def drive_to(self, road_m, **kwargs):
    while self.road.position_m < road_m:
      self.drive(1, **kwargs)

  def record(self, event, **fields):
    assert event == "route_congestion" and 'error' not in fields and 'debug' not in fields
    self.events.append(fields)

  def reasons(self, event):
    return [e['reason'] for e in self.events if e['kind'] == event]

  def action_events(self):
    return [e for e in self.events if e['kind'] == 'action']


class TestPreviewAndLateUpdates(unittest.TestCase):
  def test_slow_preview_at_100m(self):
    road = SafeRoad([(0, 1000, 1), (1000, 600, 2), (1600, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(1000 - SLOW_TRIGGER_DISTANCE_M - 25)
    self.assertEqual(driver.actions, [])
    driver.drive_to(1000)
    self.assertEqual(len(driver.actions), 1)
    position, action, before, after = driver.actions[0]
    self.assertEqual((action, before, after), ('slow', 110., SLOW_MAX_SET_SPEED_KPH))
    self.assertGreaterEqual(position, 1000 - SLOW_TRIGGER_DISTANCE_M)
    self.assertEqual(driver.action_events()[0]['reason'], 'preview')

  def test_jam_preview_at_200m(self):
    road = SafeRoad([(0, 1000, 1), (1000, 400, 3), (1400, 4000, 1)], position_m=600)
    driver = Driver(road)
    driver.drive_to(1000 - JAM_TRIGGER_DISTANCE_M - 25)
    self.assertEqual(driver.actions, [])
    driver.drive_to(1000)
    self.assertEqual([a[1:] for a in driver.actions], [('jam', 110., JAM_MAX_SET_SPEED_KPH)])
    self.assertGreaterEqual(driver.actions[0][0], 1000 - JAM_TRIGGER_DISTANCE_M)
    self.assertEqual(driver.action_events()[0]['reason'], 'preview')

  def test_slow_received_late_at_70m(self):
    road = SafeRoad([(0, 5000, 1)], position_m=710)
    driver = Driver(road)
    driver.drive_to(910)  # still reported good
    self.assertEqual(driver.actions, [])
    road.traffic = [(0, 1000, 1), (1000, 500, 2), (1500, 4000, 1)]
    driver.drive(3)  # first reported 70 m before the area
    self.assertEqual([a[1:] for a in driver.actions], [('slow', 110., SLOW_MAX_SET_SPEED_KPH)])
    self.assertLess(driver.actions[0][0], 1000)
    self.assertEqual(driver.action_events()[0]['reason'], 'late_update')

  def test_jam_received_late_at_120m(self):
    # Slow is shown beyond its 100 m range, then reported as jam 120 m before it.
    road = SafeRoad([(0, 1000, 1), (1000, 500, 2), (1500, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(860)
    self.assertEqual(driver.actions, [])
    road.traffic = [(0, 1000, 1), (1000, 500, 3), (1500, 4000, 1)]
    driver.drive(3)
    self.assertEqual([a[1:] for a in driver.actions], [('jam', 110., JAM_MAX_SET_SPEED_KPH)])
    self.assertLess(driver.actions[0][0], 1000)
    self.assertEqual(driver.action_events()[0]['reason'], 'late_update')

  def test_first_reception_inside_a_section(self):
    road = SafeRoad([(0, 500, 1), (500, 800, 2), (1300, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive(3)
    self.assertEqual([a[1:] for a in driver.actions], [('slow', 110., SLOW_MAX_SET_SPEED_KPH)])
    self.assertEqual(driver.action_events()[0]['reason'], 'first_received')


class TestCurrentSectionTransitions(unittest.TestCase):
  def start(self, code, target=110.):
    road = SafeRoad([(0, 5000, code)], position_m=300)
    driver = Driver(road, target=target)
    driver.drive(3)
    return road, driver

  def change(self, road, driver, code, seconds=3):
    road.traffic = [(0, 5000, code)]
    driver.drive(seconds)

  def test_good_to_slow(self):
    road, driver = self.start(1)
    self.change(road, driver, 2)
    self.assertEqual([a[1:] for a in driver.actions], [('slow', 110., SLOW_MAX_SET_SPEED_KPH)])
    self.assertEqual(driver.action_events()[-1]['reason'], 'current_worsened')

  def test_good_to_jam(self):
    road, driver = self.start(1)
    self.change(road, driver, 3)
    self.assertEqual([a[1:] for a in driver.actions], [('jam', 110., JAM_MAX_SET_SPEED_KPH)])
    self.assertEqual(driver.action_events()[-1]['reason'], 'current_worsened')

  def test_slow_to_jam_reduces_further(self):
    road, driver = self.start(2)
    self.assertEqual([a[1] for a in driver.actions], ['slow'])
    self.change(road, driver, 3)
    self.assertEqual([a[1:] for a in driver.actions][1:], [('jam', SLOW_MAX_SET_SPEED_KPH, JAM_MAX_SET_SPEED_KPH)])
    self.assertEqual(driver.action_events()[-1]['reason'], 'current_worsened')

  def test_jam_to_slow_restores_capped_slow_target(self):
    road, driver = self.start(3)
    self.change(road, driver, 2)
    self.assertEqual([a[1:] for a in driver.actions],
                     [('jam', 110., JAM_MAX_SET_SPEED_KPH), ('slow_restore', JAM_MAX_SET_SPEED_KPH, SLOW_MAX_SET_SPEED_KPH)])
    self.assertEqual(driver.action_events()[-1]['reason'], 'current_improved')

  def test_jam_to_slow_restore_uses_a_lower_trusted_target(self):
    road, driver = self.start(3)
    driver.clear = 80.
    self.change(road, driver, 2)
    self.assertEqual(driver.actions[-1][1:], ('slow_restore', JAM_MAX_SET_SPEED_KPH, 80.))

  def test_jam_to_good_restores_once(self):
    road, driver = self.start(3)
    self.change(road, driver, 1, seconds=10)
    self.assertEqual([a[1:] for a in driver.actions], [('jam', 110., 70.), ('clear', 70., 110.)])
    self.assertEqual(driver.action_events()[-1]['reason'], 'updated_to_good')

  def test_slow_to_good_restores_once(self):
    road, driver = self.start(2)
    self.change(road, driver, 1, seconds=10)
    self.assertEqual([a[1:] for a in driver.actions], [('slow', 110., 90.), ('clear', 90., 110.)])
    self.assertEqual(driver.action_events()[-1]['reason'], 'updated_to_good')

  def test_entering_good_restores_once(self):
    road = SafeRoad([(0, 400, 3), (400, 5000, 1)], position_m=300)
    driver = Driver(road)
    driver.drive_to(600)
    self.assertEqual([a[1:] for a in driver.actions], [('jam', 110., 70.), ('clear', 70., 110.)])
    self.assertEqual(driver.action_events()[-1]['reason'], 'entered_good')

  def test_identical_updates_do_not_repeat(self):
    road, driver = self.start(2)
    driver.target = 100.  # the driver raised it inside the same area
    driver.drive(30)
    self.assertEqual([a[1] for a in driver.actions], ['slow'])
    self.assertEqual(driver.target, 100.)
    # Reading the same route update again is not a new update either.
    for _ in range(5):
      road.now += 0.1
      driver.update()
    self.assertEqual(len(driver.actions), 1)

  def test_gray_or_lost_traffic_never_restores(self):
    road, driver = self.start(3)
    self.change(road, driver, 0, seconds=10)  # gray is unknown, not good
    road.nav.route.trafficPresent = False
    driver.drive(5)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    self.assertEqual(driver.target, JAM_MAX_SET_SPEED_KPH)
    road.nav.route.trafficPresent = True
    self.change(road, driver, 1)
    self.assertEqual([a[1] for a in driver.actions], ['jam', 'clear'])

  def test_single_update_flicker_is_ignored(self):
    road, driver = self.start(3)
    road.traffic = [(0, 5000, 1)]
    driver.drive(1)  # one good update inside the jam
    road.traffic = [(0, 5000, 3)]
    driver.drive(5)
    road.traffic = [(0, 5000, 2)]
    driver.drive(1)
    road.traffic = [(0, 5000, 3)]
    driver.drive(5)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])

  def test_restore_waits_for_a_jam_just_ahead(self):
    road = SafeRoad([(0, 600, 3), (600, 150, 2), (750, 450, 3), (1200, 4000, 1)], position_m=300)
    driver = Driver(road)
    driver.drive_to(740)
    # The next jam is its own area (70 -> 70); inside the slow gap it is within 200 m: no increase.
    self.assertEqual([a[1:] for a in driver.actions], [('jam', 110., 70.), ('jam', 70., 70.)])
    self.assertIn('restore_hold_jam_ahead', driver.reasons('hold'))
    driver.drive_to(1300)
    self.assertEqual([a[1] for a in driver.actions], ['jam', 'jam', 'clear'])

  def test_restore_waits_for_a_restriction_just_ahead(self):
    road = SafeRoad([(0, 600, 3), (600, 60, 1), (660, 400, 2), (1060, 4000, 1)], position_m=300)
    driver = Driver(road)
    driver.drive_to(655)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    self.assertIn('restore_hold_restriction_ahead', driver.reasons('hold'))
    driver.drive_to(720)
    self.assertEqual([a[1:] for a in driver.actions][1:], [('slow_restore', 70., 90.)])

  def test_restore_without_a_trusted_target_is_held(self):
    road, driver = self.start(3)
    driver.clear = None  # e.g. a camera or section limit owns the target
    self.change(road, driver, 1, seconds=5)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    self.assertIn('restore_hold_safety', driver.reasons('hold'))
    driver.clear = 100.
    driver.drive(3)
    self.assertEqual(driver.actions[-1][1:], ('clear', 70., 100.))

  def test_driver_change_is_not_overridden(self):
    road = SafeRoad([(0, 1000, 1), (1000, 600, 3), (1600, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(790)  # the jam 200 m ahead is a pending candidate
    driver.drive(2, manual=True)  # the driver acts first
    self.assertEqual(driver.actions, [])
    self.assertIn('driver_override', driver.reasons('hold'))
    driver.drive(2)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    driver.target = 95.  # the driver raises it again inside the same jam
    driver.drive_to(1500)
    self.assertEqual(driver.target, 95.)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])

  def test_gas_holds_the_action(self):
    road, driver = self.start(1)
    road.traffic = [(0, 5000, 3)]
    driver.drive(5, gas=True)
    self.assertEqual(driver.actions, [])
    driver.drive(2)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])

  def test_a_new_area_is_judged_independently(self):
    road = SafeRoad([(0, 500, 2), (500, 700, 1), (1200, 300, 2), (1500, 4000, 1)], position_m=300)
    driver = Driver(road)
    driver.drive_to(1300)
    self.assertEqual([a[1] for a in driver.actions], ['slow', 'clear', 'slow'])


class TestRebase(unittest.TestCase):
  def test_verified_rebase_inside_a_jam_neither_repeats_nor_blocks_restore(self):
    road = SafeRoad([(0, 1000, 1), (1000, 1500, 3), (2500, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(1200)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    for _ in range(3):
      road.rebase()
      driver.drive(8)
    self.assertEqual(driver.reasons('frame').count('rebase_verified'), 3)
    self.assertFalse(driver.cap.safe_coordinate_uncertain)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    road.rebase()
    driver.drive_to(2700)
    self.assertEqual([a[1:] for a in driver.actions], [('jam', 110., 70.), ('clear', 70., 110.)])

  def test_verified_rebase_keeps_current_road_change_detection(self):
    # The recorded case: good everywhere, then the rebased horizon reports slow around the vehicle.
    road = SafeRoad([(0, 5000, 1)], position_m=300)
    driver = Driver(road, target=100.)
    driver.drive(5)
    road.rebase()
    road.traffic = [(0, 5000, 2)]
    driver.drive(3)
    self.assertEqual([a[1:] for a in driver.actions], [('slow', 100., 90.)])
    event = driver.action_events()[0]
    self.assertEqual((event['reason'], event['coordinates']), ('current_worsened', 'verified'))

  def test_rebase_with_nothing_to_carry_starts_fresh(self):
    road = SafeRoad([(0, 5000, 1)], position_m=300)
    driver = Driver(road)
    driver.drive(3)
    driver.drive(10, publish=False)  # data lost
    road.rebase()
    road.traffic = [(0, 5000, 3)]
    driver.drive(3)
    self.assertIn('rebase_no_history', driver.reasons('frame'))
    self.assertEqual([a[1] for a in driver.actions], ['jam'])

  def test_unverified_rebase_suppresses_repeats_and_never_restores(self):
    road = SafeRoad([(0, 1000, 1), (1000, 600, 3), (1600, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(1100)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    driver.drive(10, publish=False)  # navigation data lost for 10 s
    road.rebase()
    driver.drive_to(1550)
    self.assertIn('rebase_unverified', driver.reasons('frame'))
    self.assertTrue(driver.cap.safe_coordinate_uncertain)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    self.assertIn('duplicate_unverified_zone', driver.reasons('hold'))
    driver.drive_to(1900)  # good road, but the jam's position could not be verified
    self.assertEqual([a[1] for a in driver.actions], ['jam'])
    self.assertEqual(driver.target, JAM_MAX_SET_SPEED_KPH)
    self.assertIn('restore_abandoned_unverified', driver.reasons('frame'))
    self.assertFalse(driver.cap.safe_coordinate_uncertain)
    # A later area is judged independently again.
    road.traffic = [(0, 1000, 1), (1000, 600, 3), (1600, 500, 1), (2100, 400, 2), (2500, 4000, 1)]
    driver.drive_to(2050)
    self.assertEqual([a[1] for a in driver.actions], ['jam', 'slow'])

  def test_off_route_gap_is_unverified(self):
    road = SafeRoad([(0, 1000, 1), (1000, 800, 3), (1800, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(1100)
    driver.drive(3, off_route=True)
    road.rebase()
    driver.drive(3)
    self.assertIn('no_data:off_route', driver.reasons('hold'))
    self.assertIn('rebase_unverified', driver.reasons('frame'))
    self.assertEqual([a[1] for a in driver.actions], ['jam'])

  def test_gps_jump_across_rebase_is_unverified(self):
    road = SafeRoad([(0, 1000, 1), (1000, 800, 3), (1800, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(1100)
    road.gps_error_m = 150.
    road.rebase()
    driver.drive(3)
    self.assertIn('rebase_unverified', driver.reasons('frame'))
    driver.drive_to(2050)
    self.assertEqual([a[1] for a in driver.actions], ['jam'])

  def test_road_name_change_across_rebase_is_unverified(self):
    road = SafeRoad([(0, 1000, 1), (1000, 800, 3), (1800, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(1100)
    road.road_name = 'road-b'
    road.rebase()
    driver.drive(3)
    self.assertIn('rebase_unverified', driver.reasons('frame'))
    self.assertTrue(driver.cap.safe_coordinate_uncertain)

  def test_gap_without_rebase_keeps_the_same_horizon(self):
    road = SafeRoad([(0, 1000, 1), (1000, 400, 3), (1400, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(1100)
    driver.drive(8, publish=False)
    driver.drive(2)
    self.assertIn('same_frame', driver.reasons('frame'))
    self.assertFalse(driver.cap.safe_coordinate_uncertain)
    driver.drive_to(1550)
    self.assertEqual([a[1] for a in driver.actions], ['jam', 'clear'])

  def test_out_of_order_update_is_ignored(self):
    road = SafeRoad([(0, 5000, 1)], position_m=300)
    driver = Driver(road)
    driver.drive(3)
    road.traffic = [(0, 5000, 3)]
    road.advance(1)
    road.publish()
    road.nav.route.meta.sequence -= 100
    driver.update()
    road.advance(1)
    road.publish()
    road.nav.route.meta.sequence -= 100
    driver.update()
    self.assertEqual(driver.actions, [])
    self.assertIn('out_of_order', driver.reasons('hold'))

  def test_virtual_gps_is_not_used(self):
    road = SafeRoad([(0, 5000, 3)], position_m=300)
    road.nav.vehicle.virtualGps = True
    driver = Driver(road)
    driver.drive(5)
    self.assertEqual(driver.actions, [])
    self.assertIn('no_data:virtual_gps', driver.reasons('hold'))


class TestDebugLog(unittest.TestCase):
  def test_events_only_on_state_changes(self):
    road = SafeRoad([(0, 1000, 1), (1000, 2000, 3), (3000, 4000, 1)], position_m=700)
    driver = Driver(road)
    driver.drive_to(1100)
    before = len(driver.events)
    driver.drive(40)  # steady inside the handled jam, across several verified rebases
    for _ in range(3):
      road.rebase()
      driver.drive(10)
    steady = driver.events[before:]
    self.assertEqual([e['reason'] for e in steady if e['kind'] != 'frame'], [])
    self.assertEqual([e['reason'] for e in steady], ['rebase_verified'] * 3)

  def test_action_event_fields(self):
    road = SafeRoad([(0, 5000, 1)], position_m=300)
    driver = Driver(road)
    driver.drive(3)
    road.traffic = [(0, 5000, 3)]
    driver.drive(3)
    event = driver.action_events()[0]
    for field in ('mode', 'session', 'seq', 'age_s', 'progress_m', 'previous_code', 'current_code', 'ahead_m',
                  'ahead_code', 'zones', 'coordinates', 'set_before', 'set_after', 'zone_code', 'zone_anchored'):
      self.assertIn(field, event)
    self.assertEqual((event['mode'], event['previous_code'], event['current_code']), ('safe', 1, 3))
    self.assertEqual((event['set_before'], event['set_after']), (110., 70.))

  def test_a_failing_logger_never_interrupts_the_policy(self):
    def broken(_fields):
      raise TypeError("logger")
    road = SafeRoad([(0, 5000, 3)], position_m=300)
    cap = RouteCongestionCruiseCap(debug_log=broken)
    results = []
    for _ in range(3):
      road.advance(1)
      road.publish()
      results.append(cap.update(110., road.speed_kph, road, engaged=True, clear_target_kph=110., now_s=road.now))
    self.assertIn((70., 'jam'), results)

  def test_rebase_event_fields(self):
    road = SafeRoad([(0, 5000, 1)], position_m=300)
    driver = Driver(road)
    driver.drive(3)
    road.rebase()
    driver.drive(1)
    event = next(e for e in driver.events if e['reason'] == 'rebase_verified')
    for field in ('previous_progress_m', 'progress_m', 'offset_m', 'travel_m', 'gps_m', 'gap_s', 'carried'):
      self.assertIn(field, event)


class TestRecordedSafeGuidingTrace(unittest.TestCase):
  """Route updates reduced from a recorded SafeGuiding drive (relative values only).

  Each row: seconds since start, sequence, progress, sections, GPS displacement
  since the previous row (m), vehicle speed (km/h), off route. The horizon is
  always 1999 m. GPS is rebuilt on a synthetic straight line.
  """
  GOOD = ((0, 1999, 1),)
  SLOW = ((0, 1647, 2), (1647, 352, 0))
  TRACE = (
    (0.00, 5903, 866, GOOD, 0.0, 55.2, False),
    (0.36, 5918, 879, GOOD, 12.5, 52.4, False),
    (1.36, 5928, 892, GOOD, 12.6, 50.7, False),
    (2.38, 5940, 903, GOOD, 11.4, 48.2, False),
    (3.42, 5950, 9, SLOW, 9.2, 42.4, False),     # horizon rebased: the road is now slow
    (4.49, 5960, 19, SLOW, 10.6, 39.6, False),
    (5.40, 5969, 0, (), 0.0, 38.2, True),        # off route, then no route for ~2 s
    (7.39, 5989, 10, ((0, 142, 2), (142, 277, 0)), 43.9, 36.9, False),
    (8.37, 5998, 20, ((0, 142, 2), (142, 277, 0)), 10.0, 36.9, False),
  )

  def test_trace(self):
    events, actions = [], []
    cap = RouteCongestionCruiseCap(debug_log=events.append)
    road = SafeRoad([(0, 5000, 1)])
    nav = road.nav
    target, distance = 90., 0.
    rows = iter(self.TRACE)
    row = next(rows)
    t = 0.
    while row is not None:
      now = T0 + t
      if t >= row[0]:
        t_row, seq, progress, sections, gps_step, speed, off_route = row
        distance += gps_step
        meta = NS(present=True, sequence=seq, receivedMonoTimeNanos=int((T0 + t_row) * 1e9))
        nav.navigationStatus.meta = nav.vehicle.meta = nav.route.meta = meta
        nav.navigationStatus.offRoute = off_route
        nav.route.totalDistanceM = 1999 if sections else 0
        nav.route.remainingDistanceM = 1999 - progress if sections else 0
        nav.route.movedDistanceM = progress
        nav.route.safeGuidanceAhead = bool(sections)
        nav.route.trafficSections = [NS(startDistanceM=a, lengthM=b, congestionCode=c) for a, b, c in sections]
        nav.vehicle.latitude = LAT0 + distance / M_PER_DEG_LAT
        road.recv_time['carrotNavi'] = T0 + t_row
        row = next(rows, None)
      road.recv_time['carrotNavi'] = now  # the app re-publishes its last state between updates
      target, action = cap.update(target, speed, road, engaged=True, clear_target_kph=100., now_s=now)
      if action:
        actions.append(action)
      t = round(t + 0.05, 2)
    frames = [e['reason'] for e in events if e['kind'] == 'frame']
    self.assertEqual(frames[:2], ['new_route', 'rebase_verified'])
    self.assertIn('rebase_unverified', frames)  # across the off-route gap
    acts = [e for e in events if e['kind'] == 'action']
    self.assertEqual(actions, ['slow'])
    self.assertEqual((acts[0]['reason'], acts[0]['previous_code'], acts[0]['current_code']),
                     ('current_worsened', 1, 2))
    self.assertEqual(target, SLOW_MAX_SET_SPEED_KPH)


if __name__ == '__main__':
  unittest.main()
