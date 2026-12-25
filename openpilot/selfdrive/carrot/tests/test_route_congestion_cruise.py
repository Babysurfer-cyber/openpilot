"""Route traffic is a one-shot event per section, not a sticky speed clamp."""
import unittest  # noqa: TID251 -- standalone CI intentionally uses the standard library.
from types import SimpleNamespace as NS

from openpilot.selfdrive.carrot.route_congestion_cruise import (
  LeadRecognition, RouteCongestionCruiseCap, imminent_route_jam, imminent_route_traffic,
)

NOW = 1000.0


class NaviSM:
  def __init__(self):
    self.seen = {'carrotNavi': True}
    self.alive = {'carrotNavi': True}
    self.valid = {'carrotNavi': True}
    self.recv_time = {'carrotNavi': NOW}
    def meta(seq=1):
      return NS(present=True, sequence=seq, receivedMonoTimeNanos=int((NOW - 0.1) * 1e9))
    self.nav = NS(
      connected=True, sessionId='test',
      navigationStatus=NS(meta=meta(), guidanceActive=True, offRoute=False, routePresent=True),
      route=NS(meta=meta(), totalDistanceM=2000, remainingDistanceM=1400,
               trafficPresent=True, trafficSections=[]),
    )

  def __getitem__(self, name):
    assert name == 'carrotNavi'
    return self.nav

  def move(self, progress, seq, sections=None, session=None):
    self.nav.route.remainingDistanceM = 2000 - progress
    self.nav.route.meta.sequence = seq
    if sections is not None:
      self.nav.route.trafficSections = [NS(startDistanceM=s, lengthM=l, congestionCode=c)
                                        for s, l, c in sections]
    if session is not None:
      self.nav.sessionId = session


class TestTrafficZoneOneShot(unittest.TestCase):
  def setUp(self):
    self.sm = NaviSM()
    self.cap = RouteCongestionCruiseCap()
    self.sm.move(600, 1, [(0, 1000, 1), (1000, 400, 2), (1400, 200, 3), (1600, 400, 1)])

  def act(self, seq, progress=600, target=110., clear=None, manual=False, gas=False, engaged=True):
    self.sm.move(progress, seq)
    return self.cap.update(target, 100., self.sm, engaged=engaged, manual_speed_change=manual,
                           gas_pressed=gas, clear_target_kph=clear, now_s=NOW)

  def test_slow_100m_then_jam_200m_then_good_once(self):
    self.assertEqual(self.act(1, 901), (110., ''))
    self.assertEqual(self.act(2, 920), (90., 'slow'))
    self.assertEqual(self.act(3, 950, 120.), (120., ''))
    self.assertEqual(self.act(4, 1000, 120., manual=True), (120., ''))
    self.assertEqual(self.act(5, 1040, 120.), (120., ''))
    self.assertEqual(self.act(6, 1200, 120.), (120., ''))
    self.assertEqual(self.act(7, 1220, 120.), (70., 'jam'))
    self.assertEqual(self.act(8, 1500, 120.), (120., ''))
    self.assertEqual(self.act(9, 1601, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(10, 1620, 70., clear=110.), (110., 'clear'))
    self.assertEqual(self.act(11, 1680, 90., clear=110.), (90., ''))

  def test_manual_change_before_zone_does_not_suppress_it(self):
    self.assertEqual(self.act(1, 1195, manual=True), (110., ''))
    self.assertEqual(self.act(2, 1200), (110., ''))
    self.assertEqual(self.act(3, 1210), (70., 'jam'))

  def test_entering_already_inside_jam_still_applies_once(self):
    self.assertEqual(self.act(1, 1420), (110., ''))
    self.assertEqual(self.act(2, 1440), (70., 'jam'))
    self.assertEqual(self.act(3, 1500, 110.), (110., ''))

  def test_never_raise_a_lower_speed_on_slow_or_jam(self):
    self.assertEqual(self.act(1, 1410, 60.), (60., ''))
    self.assertEqual(self.act(2, 1420, 60.), (60., 'jam'))
    self.assertEqual(self.act(3, 1500, 90.), (90., ''))

  def set_safe_preview(self):
    self.sm.nav.navigationStatus.mode = "guidance"
    self.sm.nav.navigationStatus.routePresent = False
    self.sm.nav.vehicle = NS(meta=self.sm.nav.navigationStatus.meta, virtualGps=False)
    self.sm.nav.route.safeGuidanceAhead = True

  def safe_act(self, seq, progress, target=110., clear=110.):
    self.sm.nav.route.movedDistanceM = progress
    return self.act(seq, progress, target, clear)

  def test_safe_preview_slow_jam_and_clear_restoration(self):
    self.set_safe_preview()
    self.assertEqual(self.safe_act(1, 900), (110., ''))
    self.assertEqual(self.safe_act(2, 910), (90., 'slow'))
    self.assertEqual(self.safe_act(3, 920, 100.), (100., ''))
    # Move in small verified steps through the preview coordinate system.
    seq = 4
    for progress in range(930, 1200, 10):
      self.assertEqual(self.safe_act(seq, progress, 100.), (100., ''))
      seq += 1
    self.assertEqual(self.safe_act(seq, 1200, 100.), (100., ''))
    self.assertEqual(self.safe_act(seq + 1, 1210, 100.), (70., 'jam'))
    seq += 2
    target = 70.
    for progress in range(1220, 1640, 10):
      expected = (110., 'clear') if progress == 1610 else (target, '')
      self.assertEqual(self.safe_act(seq, progress, target), expected)
      target = expected[0]
      seq += 1

  def test_safe_preview_horizon_growth_preserves_processed_zone(self):
    self.set_safe_preview()
    self.assertEqual(self.safe_act(1, 1200), (110., ''))
    self.assertEqual(self.safe_act(2, 1210), (70., 'jam'))
    route = self.sm.nav.route
    for seq, progress, total in ((3, 1220, 2010), (4, 1230, 2010),
                                 (5, 1240, 2000), (6, 1250, 2000)):
      route.totalDistanceM = total
      route.remainingDistanceM = total - progress
      route.movedDistanceM = progress
      route.meta.sequence = seq
      self.assertEqual(self.cap.update(100., 100., self.sm, engaged=True, now_s=NOW), (100., ''))

  def test_safe_preview_coordinate_rebase_blocks_ambiguous_actions(self):
    self.set_safe_preview()
    self.assertEqual(self.safe_act(1, 1200), (110., ''))
    self.assertEqual(self.safe_act(2, 1210), (70., 'jam'))
    # Forward horizon is rebased at the vehicle; same road cannot be proven.
    self.sm.move(0, 3, [(0, 100, 1), (100, 200, 3), (300, 1700, 1)])
    for seq, progress in ((3, 0), (4, 10), (5, 20), (6, 30)):
      self.assertEqual(self.safe_act(seq, progress, 100.), (100., ''))
    self.assertTrue(self.cap.safe_coordinate_uncertain)
    self.sm.nav.sessionId = 'new-session'
    self.assertEqual(self.safe_act(7, 40, 100.), (100., ''))
    self.assertEqual(self.safe_act(8, 50, 100.), (70., 'jam'))

  def test_safe_preview_rejects_virtual_gps_and_bad_distance(self):
    self.set_safe_preview()
    self.sm.nav.vehicle.virtualGps = True
    self.assertEqual(self.safe_act(1, 1200), (110., ''))
    self.assertEqual(self.safe_act(2, 1210), (110., ''))
    self.sm.nav.vehicle.virtualGps = False
    self.sm.nav.route.movedDistanceM = 0
    self.assertEqual(self.act(3, 1220), (110., ''))
    self.assertEqual(self.safe_act(4, 1230), (110., ''))
    self.assertEqual(self.safe_act(5, 1240), (70., 'jam'))

  def test_safe_preview_jam_to_slow_and_clear_restore_once(self):
    self.set_safe_preview()
    self.sm.move(800, 1, [(0, 1000, 1), (1000, 200, 3),
                          (1200, 400, 2), (1600, 400, 1)])
    self.assertEqual(self.safe_act(1, 800), (110., ''))
    self.assertEqual(self.safe_act(2, 810), (70., 'jam'))
    target = 70.
    for seq, progress in enumerate(range(820, 1640, 10), 3):
      expected = ((90., 'slow_restore') if progress == 1210 else
                  (110., 'clear') if progress == 1610 else (target, ''))
      self.assertEqual(self.safe_act(seq, progress, target, clear=110.), expected)
      target = expected[0]

  def test_safe_preview_recovery_waits_for_a_trusted_target(self):
    self.set_safe_preview()
    self.sm.move(800, 1, [(0, 1000, 1), (1000, 200, 3),
                          (1200, 400, 2), (1600, 400, 1)])
    self.assertEqual(self.safe_act(1, 800), (110., ''))
    self.assertEqual(self.safe_act(2, 810), (70., 'jam'))
    seq = 3
    for progress in range(820, 1220, 10):
      self.assertEqual(self.safe_act(seq, progress, 70., clear=None), (70., ''))
      seq += 1
    self.assertEqual(self.safe_act(seq, 1220, 70., clear=80.), (70., ''))
    self.assertEqual(self.safe_act(seq + 1, 1230, 70., clear=80.), (80., 'slow_restore'))
    self.assertEqual(self.safe_act(seq + 2, 1240, 80., clear=80.), (80., ''))

  def test_safe_and_guided_routes_use_identical_traffic_actions(self):
    for clear_target, slow_target in ((110., 90.), (80., 80.)):
      with self.subTest(clear_target=clear_target):
        normal, safe = NaviSM(), NaviSM()
        safe.nav.navigationStatus.mode = 'guidance'
        safe.nav.navigationStatus.routePresent = False
        safe.nav.vehicle = NS(meta=safe.nav.navigationStatus.meta, virtualGps=False)
        safe.nav.route.safeGuidanceAhead = True
        normal_cap, safe_cap = RouteCongestionCruiseCap(), RouteCongestionCruiseCap()
        sections = [(0, 900, 1), (900, 300, 3), (1200, 400, 2), (1600, 400, 1)]
        targets = [110., 110.]
        actions = []
        for seq, progress in enumerate(range(700, 1640, 10), 1):
          results = []
          for index, (sm, cap) in enumerate(((normal, normal_cap), (safe, safe_cap))):
            sm.move(progress, seq, sections)
            sm.nav.route.movedDistanceM = progress
            result = cap.update(targets[index], 100., sm, engaged=True,
                                clear_target_kph=clear_target, now_s=NOW)
            targets[index] = result[0]
            results.append(result)
          self.assertEqual(results[0], results[1])
          if results[0][1]:
            actions.append((progress, *results[0]))
        self.assertEqual(actions, [(710, 70., 'jam'), (1210, slow_target, 'slow_restore'),
                                   (1610, clear_target, 'clear')])

  def test_two_different_route_sequences_required(self):
    for _ in range(10):
      self.assertEqual(self.act(1, 1410), (110., ''))
    self.assertEqual(self.act(2, 1410), (70., 'jam'))

  def test_boundary_and_validation(self):
    self.sm.move(1199, 1)
    self.assertIsNone(imminent_route_jam(self.sm, now_s=NOW))
    self.sm.move(1200, 2)
    self.assertEqual(imminent_route_jam(self.sm, now_s=NOW).distance_m, 200)
    self.sm.move(900, 3)
    self.assertEqual(imminent_route_traffic(self.sm, now_s=NOW).distance_m, 100)
    self.sm.move(850, 4, [(0, 1000, 1), (900, 400, 3)])
    self.assertIsNone(imminent_route_traffic(self.sm, now_s=NOW))

  def test_stale_data_or_off_route_cannot_trigger(self):
    self.sm.nav.navigationStatus.offRoute = True
    self.assertEqual(self.act(1, 1410), (110., ''))
    self.sm.nav.navigationStatus.offRoute = False
    self.sm.nav.route.meta.receivedMonoTimeNanos = int((NOW - 4) * 1e9)
    self.assertEqual(self.act(2, 1420), (110., ''))
    self.sm.nav.route.meta.receivedMonoTimeNanos = int((NOW - 0.1) * 1e9)
    self.assertEqual(self.act(3, 1420), (110., ''))
    self.assertEqual(self.act(4, 1430), (70., 'jam'))

  def test_clear_waits_for_trusted_limit(self):
    self.act(1, 1410)
    self.act(2, 1420)
    self.assertEqual(self.act(3, 1610), (110., ''))
    self.assertEqual(self.act(4, 1615), (110., ''))
    self.assertEqual(self.act(5, 1620, clear=105.), (110., ''))
    self.assertEqual(self.act(6, 1630, clear=105.), (105., 'clear'))

  def test_future_metadata_does_not_confirm_or_consume_an_action(self):
    for item in ('navigationStatus', 'route'):
      with self.subTest(item=item):
        self.setUp()
        meta = getattr(self.sm.nav, item).meta
        meta.receivedMonoTimeNanos = int((NOW + 0.01) * 1e9)
        self.assertEqual(self.act(1, 1410), (110., ''))
        self.assertEqual(self.act(2, 1420), (110., ''))
        meta.receivedMonoTimeNanos = int((NOW - 0.01) * 1e9)
        self.assertEqual(self.act(3, 1430), (110., ''))
        self.assertEqual(self.act(4, 1440), (70., 'jam'))

  def test_short_good_between_jams_does_not_reaccelerate(self):
    self.act(1, 1410)
    self.act(2, 1420)
    self.sm.move(1620, 3, [(0, 1400, 1), (1400, 200, 3),
                            (1600, 100, 1), (1700, 300, 3)])
    self.assertEqual(self.act(3, 1620, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(4, 1640, 70., clear=110.), (70., 'jam'))
    self.assertEqual(self.act(5, 1650, 70., clear=110.), (70., ''))

  def test_disengaging_does_not_repeat_but_new_route_rearms(self):
    self.act(1, 1410)
    self.act(2, 1420)
    self.assertEqual(self.act(3, 1430, engaged=False), (110., ''))
    self.assertEqual(self.act(4, 1440), (110., ''))
    self.sm.move(1440, 5, session='new-route')
    self.assertEqual(self.act(5, 1440), (110., ''))
    self.assertEqual(self.act(6, 1450), (70., 'jam'))

  def test_gas_pedal_does_not_consume_new_section(self):
    self.assertEqual(self.act(1, 1410, gas=True), (110., ''))
    self.assertEqual(self.act(2, 1420), (110., ''))
    self.assertEqual(self.act(3, 1440), (70., 'jam'))

  def test_replay_like_265m_before_jam(self):
    # The vehicle is already inside the preceding slow section. That section
    # must still apply once, independently of the new 200 m jam threshold.
    self.assertEqual(self.act(29873, 1106), (110., ''))
    self.assertEqual(self.act(29883, 1135), (90., 'slow'))
    self.assertEqual(self.act(29884, 1199, 90.), (90., ''))
    self.assertEqual(self.act(29885, 1200, 90.), (90., ''))
    self.assertEqual(self.act(29886, 1210, 90.), (70., 'jam'))

  def test_clear_approach_to_jam_does_not_trigger_above_200m(self):
    self.sm.move(1106, 1, [(0, 1400, 1), (1400, 200, 3), (1600, 400, 1)])
    self.assertEqual(self.act(1, 1106), (110., ''))
    self.assertEqual(self.act(2, 1135), (110., ''))
    self.assertEqual(self.act(3, 1199), (110., ''))
    self.assertEqual(self.act(4, 1200), (110., ''))
    self.assertEqual(self.act(5, 1210), (70., 'jam'))


  def test_refresh_moves_jam_boundary_without_repeating(self):
    self.act(1, 1200)
    self.assertEqual(self.act(2, 1220), (70., 'jam'))
    for seq, progress, start, length in ((3, 1230, 1370, 260),
                                         (4, 1250, 1350, 300),
                                         (5, 1270, 1330, 300)):
      self.sm.move(progress, seq, [(0, start, 1), (start, length, 3),
                                   (start + length, 2000 - start - length, 1)])
      self.assertEqual(self.act(seq, progress, 103.), (103., ''))

  def test_refresh_between_two_messages_still_confirms_jam(self):
    self.assertEqual(self.act(1, 1200), (110., ''))
    self.sm.move(1220, 2, [(0, 1380, 1), (1380, 240, 3), (1620, 380, 1)])
    self.assertEqual(self.act(2, 1220), (70., 'jam'))
    self.assertEqual(self.act(3, 1240, 100.), (100., ''))

  def test_jam_improving_to_slow_restores_only_on_entry(self):
    self.act(1, 1200)
    self.assertEqual(self.act(2, 1210), (70., 'jam'))
    self.sm.move(1300, 3, [(0, 1390, 1), (1390, 200, 2), (1590, 410, 1)])
    self.assertEqual(self.act(3, 1300, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(4, 1380, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(5, 1390, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(5, 1400, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(6, 1410, 70., clear=110.), (90., 'slow_restore'))
    self.assertEqual(self.act(7, 1470, 85., clear=110.), (85., ''))
    self.sm.move(1591, 8, [(0, 2000, 1)])
    self.assertEqual(self.act(8, 1591, 90., clear=110.), (90., ''))
    self.assertEqual(self.act(9, 1600, 90., clear=110.), (110., 'clear'))

  def test_adjacent_jam_to_slow_uses_lower_offset_and_waits_for_entry(self):
    self.sm.move(600, 1, [(0, 1000, 1), (1000, 200, 3), (1200, 400, 2), (1600, 400, 1)])
    self.assertEqual(self.act(1, 800), (110., ''))
    self.assertEqual(self.act(2, 810), (70., 'jam'))
    self.assertEqual(self.act(3, 1130, 70., clear=80.), (70., ''))
    self.assertEqual(self.act(4, 1199, 70., clear=80.), (70., ''))
    self.assertEqual(self.act(5, 1200, 70., clear=80.), (70., ''))
    self.assertEqual(self.act(6, 1210, 70., clear=80.), (80., 'slow_restore'))
    self.assertEqual(self.act(7, 1220, 75., clear=80.), (75., ''))

  def test_slow_restore_requires_trusted_target_and_new_sequences(self):
    self.sm.move(800, 1, [(0, 1000, 1), (1000, 200, 3), (1200, 400, 2), (1600, 400, 1)])
    self.act(1, 800)
    self.assertEqual(self.act(2, 810), (70., 'jam'))
    self.assertEqual(self.act(3, 1210, 70.), (70., ''))
    self.assertEqual(self.act(4, 1220, 70., clear=80.), (70., ''))
    self.assertEqual(self.act(5, 1230, 70., clear=80., gas=True), (70., ''))
    self.assertEqual(self.act(6, 1240, 70., clear=80.), (70., ''))
    self.assertEqual(self.act(7, 1250, 70., clear=80.), (80., 'slow_restore'))

  def test_nearby_jam_blocks_slow_recovery(self):
    self.sm.move(800, 1, [(0, 1000, 1), (1000, 200, 3), (1200, 100, 2), (1300, 300, 3), (1600, 400, 1)])
    self.act(1, 800)
    self.assertEqual(self.act(2, 810), (70., 'jam'))
    self.assertEqual(self.act(3, 1200, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(4, 1210, 70., clear=110.), (70., 'jam'))
    self.assertEqual(self.act(5, 1220, 70., clear=110.), (70., ''))

  def test_recovered_area_can_worsen_back_to_jam(self):
    self.act(1, 1400)
    self.assertEqual(self.act(2, 1410), (70., 'jam'))
    self.sm.move(1420, 3, [(0, 1400, 1), (1400, 200, 2), (1600, 400, 1)])
    self.assertEqual(self.act(3, 1420, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(4, 1430, 70., clear=110.), (90., 'slow_restore'))
    self.sm.move(1440, 5, [(0, 1400, 1), (1400, 200, 3), (1600, 400, 1)])
    self.assertEqual(self.act(5, 1440, 90., clear=110.), (90., ''))
    self.assertEqual(self.act(6, 1450, 90., clear=110.), (70., 'jam'))

  def test_same_slow_area_worsening_to_jam_reduces_once_again(self):
    self.assertEqual(self.act(1, 900), (110., ''))
    self.assertEqual(self.act(2, 920), (90., 'slow'))
    self.sm.move(930, 3, [(0, 980, 1), (980, 440, 3),
                           (1420, 180, 3), (1600, 400, 1)])
    self.assertEqual(self.act(3, 930), (110., ''))
    self.assertEqual(self.act(4, 940), (70., 'jam'))
    self.assertEqual(self.act(5, 960, 100.), (100., ''))

  def test_two_physically_separate_jams_both_trigger(self):
    self.sm.move(900, 1, [(0, 1000, 1), (1000, 200, 3), (1200, 90, 1),
                           (1290, 260, 3), (1550, 450, 1)])
    self.assertEqual(self.act(1, 900), (110., ''))
    self.assertEqual(self.act(2, 930), (70., 'jam'))
    self.assertEqual(self.act(3, 1110, 100.), (100., ''))
    self.assertEqual(self.act(4, 1120, 100.), (70., 'jam'))
    self.assertEqual(self.act(5, 1140, 110.), (110., ''))

  def test_traffic_section_split_does_not_repeat_jam(self):
    self.act(1, 1200)
    self.assertEqual(self.act(2, 1210), (70., 'jam'))
    self.sm.move(1250, 3, [(0, 1400, 1), (1400, 100, 3),
                            (1500, 100, 3), (1600, 400, 1)])
    self.assertEqual(self.act(3, 1250, 105.), (105., ''))
    self.assertEqual(self.act(4, 1260, 105.), (105., ''))
    self.assertEqual(self.act(5, 1505, 105.), (105., ''))

  def test_tiny_overlap_does_not_join_distinct_jams(self):
    self.sm.move(1000, 1, [(0, 1100, 1), (1100, 180, 3), (1280, 180, 1),
                            (1460, 180, 3), (1640, 360, 1)])
    self.assertEqual(self.act(1, 1000), (110., ''))
    self.assertEqual(self.act(2, 1020), (70., 'jam'))
    self.sm.move(1330, 3, [(0, 1100, 1), (1100, 181, 3), (1281, 178, 1),
                            (1459, 181, 3), (1640, 360, 1)])
    self.assertEqual(self.act(3, 1330, 110.), (110., ''))
    self.assertEqual(self.act(4, 1340, 110.), (70., 'jam'))

  def test_good_restores_at_updated_jam_end(self):
    self.act(1, 1200)
    self.assertEqual(self.act(2, 1210), (70., 'jam'))
    self.sm.move(1500, 3, [(0, 1370, 1), (1370, 250, 3), (1620, 380, 1)])
    self.assertEqual(self.act(3, 1500, 70., clear=100.), (70., ''))
    self.assertEqual(self.act(4, 1630, 70., clear=100.), (70., ''))
    self.assertEqual(self.act(5, 1650, 70., clear=100.), (100., 'clear'))


  def test_adjacent_same_status_segments_form_one_zone(self):
    self.act(1, 1200)
    self.assertEqual(self.act(2, 1210), (70., 'jam'))
    self.sm.move(1200, 3, [(0, 1400, 1), (1400, 150, 3),
                            (1550, 250, 3), (1800, 200, 1)])
    self.assertEqual(self.act(3, 1200, 110.), (110., ''))
    self.assertEqual(self.act(4, 1350, 110.), (110., ''))
    self.assertEqual(self.act(5, 1600, 110.), (110., ''))


  def test_good_section_absorbing_previous_jam_restores_once(self):
    self.act(1, 1200)
    self.assertEqual(self.act(2, 1210), (70., 'jam'))
    self.sm.move(1500, 3, [(0, 2000, 1)])
    self.assertEqual(self.act(3, 1500, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(4, 1520, 70., clear=110.), (110., 'clear'))
    self.assertEqual(self.act(5, 1530, 100., clear=110.), (100., ''))

  def test_good_section_cannot_restore_before_former_jam_start(self):
    self.act(1, 1200)
    self.assertEqual(self.act(2, 1210), (70., 'jam'))
    self.sm.move(1300, 3, [(0, 2000, 1)])
    self.assertEqual(self.act(3, 1300, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(4, 1310, 70., clear=110.), (70., ''))


class TestLeadRecognition(unittest.TestCase):
  def run_lead(self, spans):
    """[(seconds, dRel, radar)], dRel None = no car: the state at the end of every span, updated at 20 Hz."""
    recognition, now, states = LeadRecognition(), 0., []
    for seconds, distance, radar in spans:
      for _ in range(round(seconds * 20)):
        now += .05
        state = recognition.update(NS(status=distance is not None, dRel=distance or 0., radar=radar), now)
      states.append(state)
    return states

  def test_recognized_after_a_second_and_lost_after_four(self):
    self.assertEqual(self.run_lead([(.9, 40., True), (.3, 40., True), (3.9, None, False), (.3, None, False)]),
                     [False, True, True, False])

  def test_distance_limits(self):
    self.assertEqual(self.run_lead([(3, 149., True)]), [True])
    self.assertEqual(self.run_lead([(3, 151., True)]), [False])
    self.assertEqual(self.run_lead([(3, 99., False)]), [True])
    self.assertEqual(self.run_lead([(3, 101., False)]), [False])

  def test_one_radar_measurement_keeps_the_car(self):
    self.assertEqual(self.run_lead([(2, 90., True), (3, None, False), (.05, 112., True), (3, None, False)]), [True] * 4)

  def test_a_flickering_camera_car_does_not(self):
    self.assertEqual(self.run_lead([(2, 90., False)] + [(1, None, False), (.5, 95., False)] * 3)[-1], False)

  def test_unusable_lead_data_is_no_car(self):
    recognition = LeadRecognition()
    for index in range(40):
      recognition.update(NS(status=True, dRel=30., radar=True), index * .05)
    self.assertTrue(recognition.update(None, 2.))
    self.assertFalse(recognition.update(None, 6.1))


class TestReductionWaitsForTheLead(unittest.TestCase):
  """Slow/jam lowers the set speed only while no car ahead is recognized; the rest of the section stays as it was."""
  def setUp(self):
    self.sm = NaviSM()
    self.events = []
    self.cap = RouteCongestionCruiseCap(debug_log=self.events.append)
    self.set(1, [(0, 1000, 1), (1000, 400, 3), (1400, 200, 2), (1600, 400, 1)])
    self.seq, self.speed = 0, 110.

  def set(self, seq, sections):
    self.sm.move(600, seq, sections)

  def act(self, progress, lead, clear=110., **kwargs):
    self.seq += 1
    self.sm.move(progress, self.seq)
    inputs = {'engaged': True} | kwargs
    self.speed, action = self.cap.update(self.speed, 100., self.sm, lead_recognized=lead, clear_target_kph=clear,
                                         now_s=NOW, **inputs)
    return self.speed, action

  def test_no_reduction_behind_a_recognized_car(self):
    for progress in (810, 830, 1000, 1200, 1390):
      self.assertEqual(self.act(progress, True), (110., ''))
    self.assertEqual([e['action'] for e in self.events if e['kind'] == 'lead_wait'], ['jam'])
    self.assertFalse([e for e in self.events if e['kind'] == 'action'])

  def test_reduction_once_the_car_is_lost_in_the_jam(self):
    self.act(810, True)
    self.act(830, True)
    self.assertEqual(self.act(1100, True), (110., ''))
    self.assertEqual(self.act(1110, False), (70., 'jam'))
    self.assertEqual(self.events[-1]['reason'], 'lead_lost')
    # Once per area, as ever: the driver's own speed stands.
    self.speed = 100.
    self.assertEqual(self.act(1120, False), (100., ''))
    self.assertEqual(self.act(1130, True), (100., ''))

  def test_the_car_is_lost_before_the_jam_starts(self):
    self.act(810, True)
    self.act(830, True)
    self.assertEqual(self.act(850, False), (70., 'jam'))

  def test_no_late_reduction_where_the_road_is_free(self):
    self.act(810, True)
    self.act(830, True)
    self.sm.move(1000, 3, [(0, 2000, 1)])  # the jam has gone, and the return is held: no trusted limit
    self.assertEqual(self.act(1010, False, clear=None), (110., ''))
    self.assertEqual(self.act(1020, False, clear=None), (110., ''))

  def test_no_reduction_while_the_driver_is_on_the_gas_or_presses_a_button(self):
    self.act(810, True)
    self.act(830, True)
    self.assertEqual(self.act(1100, False, gas_pressed=True), (110., ''))
    self.assertEqual(self.act(1110, False, manual_speed_change=True), (110., ''))
    self.assertEqual(self.act(1120, False, engaged=False), (110., ''))
    self.assertEqual(self.act(1130, False), (70., 'jam'))

  def test_a_recognized_car_does_not_undo_a_reduction(self):
    self.act(810, False)
    self.assertEqual(self.act(830, False), (70., 'jam'))
    self.assertEqual(self.act(840, True), (70., ''))
    self.assertEqual(self.act(850, False), (70., ''))

  def test_automatic_increases_stay_blocked_while_waiting(self):
    self.speed = 80.
    self.act(810, True)
    self.act(830, True)
    limits = {'limit_4a3': 100., 'limit_4be': 100.}
    self.assertEqual(self.cap.automatic_cap_kph, 70.)
    self.assertEqual(self.cap.limit_automatic_increase(110., 80., manual=False, **limits), 80.)
    self.assertEqual(self.cap.limit_automatic_increase(110., 80., manual=True, **limits), 110.)

  def test_the_return_is_the_same_as_after_a_reduction(self):
    for clear in (110., 50.):  # the posted limit plus offset, also where that is lower
      with self.subTest(clear=clear):
        self.setUp()
        self.act(810, True)
        self.act(830, True)
        self.sm.move(1000, 3, [(0, 1000, 1), (1000, 400, 3), (1400, 600, 1)])
        self.assertEqual(self.act(1410, True, clear=clear), (110., ''))
        self.assertEqual(self.act(1420, True, clear=clear), (clear, 'clear'))
        self.assertIsNone(self.cap.automatic_cap_kph)

  def test_jam_to_slow_behind_a_car(self):
    for speed, clear, expected in ((110., 110., 110.), (110., 100., 100.), (110., 80., 80.), (75., 110., 90.)):
      with self.subTest(speed=speed, clear=clear):
        self.setUp()
        self.speed = speed
        self.act(810, True)
        self.act(830, True)
        self.act(1410, True, clear=clear)
        self.assertEqual(self.act(1420, True, clear=clear), (expected, 'slow_restore'))
        self.assertEqual(self.cap.automatic_cap_kph, 90.)
        # The slow section's own cap waits too.
        self.assertEqual(self.act(1430, False, clear=clear), (90., 'slow') if expected > 90. else (expected, ''))

  def test_jam_to_slow_after_a_reduction_is_unchanged_behind_a_car(self):
    self.act(810, False)
    self.assertEqual(self.act(830, False), (70., 'jam'))
    self.act(1410, True)
    self.assertEqual(self.act(1420, True), (90., 'slow_restore'))

  def test_a_slow_section_that_turns_into_a_jam_while_waiting(self):
    self.set(1, [(0, 1000, 1), (1000, 1000, 2)])
    self.act(910, True)
    self.act(920, True)
    self.assertEqual(self.act(1000, False), (90., 'slow'))
    self.sm.move(1000, 3, [(0, 1000, 1), (1000, 1000, 3)])
    self.act(1010, True)
    self.assertEqual(self.act(1020, True), (90., ''))
    self.assertEqual(self.act(1100, False), (70., 'jam'))

  def test_a_jam_reported_as_slow_and_back_while_waiting(self):
    self.act(810, True)
    self.act(830, True)
    self.sm.move(1000, 3, [(0, 1000, 1), (1000, 1000, 2)])
    self.assertEqual(self.act(1010, False, clear=None), (90., 'slow'))
    self.sm.move(1000, 3, [(0, 1000, 1), (1000, 1000, 3)])
    self.assertEqual(self.act(1020, False, clear=None), (70., 'jam'))

  def test_an_area_is_judged_anew_after_a_cancel_while_waiting(self):
    self.act(810, True)
    self.act(830, True)
    self.cap.release_restriction('cruise_canceled')
    self.act(1100, False)
    self.assertEqual(self.act(1110, False), (70., 'jam'))
    # After a reduction it stays handled, as before.
    self.cap.release_restriction('cruise_canceled')
    self.speed = 110.
    self.act(1120, False)
    self.assertEqual(self.act(1130, False), (110., ''))


if __name__ == '__main__':
  unittest.main()
