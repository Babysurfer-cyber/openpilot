"""Route traffic is a one-shot event per section, not a sticky speed clamp."""
import unittest
from types import SimpleNamespace as NS

from openpilot.selfdrive.carrot.route_congestion_cruise import (
  RouteCongestionCruiseCap, imminent_route_jam, imminent_route_traffic,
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

  def test_slow_200m_then_jam_300m_then_good_once(self):
    self.assertEqual(self.act(1, 801), (110., ''))
    self.assertEqual(self.act(2, 820), (90., 'slow'))
    self.assertEqual(self.act(3, 950, 120.), (120., ''))
    self.assertEqual(self.act(4, 1000, 120., manual=True), (120., ''))
    self.assertEqual(self.act(5, 1040, 120.), (120., ''))
    self.assertEqual(self.act(6, 1130, 120.), (120., ''))
    self.assertEqual(self.act(7, 1150, 120.), (70., 'jam'))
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

  def test_safe_preview_slow_jam_and_no_clear_acceleration(self):
    self.set_safe_preview()
    self.assertEqual(self.safe_act(1, 800), (110., ''))
    self.assertEqual(self.safe_act(2, 810), (90., 'slow'))
    self.assertEqual(self.safe_act(3, 820, 100.), (100., ''))
    # Move in small verified steps through the preview coordinate system.
    seq = 4
    for progress in range(830, 1100, 10):
      self.assertEqual(self.safe_act(seq, progress, 100.), (100., ''))
      seq += 1
    self.assertEqual(self.safe_act(seq, 1100, 100.), (100., ''))
    self.assertEqual(self.safe_act(seq + 1, 1110, 100.), (70., 'jam'))
    seq += 2
    for progress in range(1120, 1640, 10):
      self.assertEqual(self.safe_act(seq, progress, 70.), (70., ''))
      seq += 1

  def test_safe_preview_horizon_growth_preserves_processed_zone(self):
    self.set_safe_preview()
    self.assertEqual(self.safe_act(1, 1150), (110., ''))
    self.assertEqual(self.safe_act(2, 1160), (70., 'jam'))
    route = self.sm.nav.route
    for seq, progress, total in ((3, 1170, 2010), (4, 1180, 2010),
                                 (5, 1190, 2000), (6, 1200, 2000)):
      route.totalDistanceM = total
      route.remainingDistanceM = total - progress
      route.movedDistanceM = progress
      route.meta.sequence = seq
      self.assertEqual(self.cap.update(100., 100., self.sm, engaged=True, now_s=NOW), (100., ''))

  def test_safe_preview_coordinate_rebase_blocks_ambiguous_actions(self):
    self.set_safe_preview()
    self.assertEqual(self.safe_act(1, 1150), (110., ''))
    self.assertEqual(self.safe_act(2, 1160), (70., 'jam'))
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
    self.assertEqual(self.safe_act(1, 1150), (110., ''))
    self.assertEqual(self.safe_act(2, 1160), (110., ''))
    self.sm.nav.vehicle.virtualGps = False
    self.sm.nav.route.movedDistanceM = 0
    self.assertEqual(self.act(3, 1170), (110., ''))
    self.assertEqual(self.safe_act(4, 1180), (110., ''))
    self.assertEqual(self.safe_act(5, 1190), (70., 'jam'))

  def test_two_different_route_sequences_required(self):
    for _ in range(10):
      self.assertEqual(self.act(1, 1410), (110., ''))
    self.assertEqual(self.act(2, 1410), (70., 'jam'))

  def test_boundary_and_validation(self):
    self.sm.move(1099, 1)
    self.assertIsNone(imminent_route_jam(self.sm, now_s=NOW))
    self.sm.move(1100, 2)
    self.assertEqual(imminent_route_jam(self.sm, now_s=NOW).distance_m, 300)
    self.sm.move(800, 3)
    self.assertEqual(imminent_route_traffic(self.sm, now_s=NOW).distance_m, 200)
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
    self.assertEqual(self.act(29873, 1106), (110., ''))
    self.assertEqual(self.act(29883, 1135), (70., 'jam'))


  def test_refresh_moves_jam_boundary_without_repeating(self):
    self.act(1, 1150)
    self.assertEqual(self.act(2, 1180), (70., 'jam'))
    for seq, progress, start, length in ((3, 1190, 1370, 260),
                                         (4, 1210, 1350, 300),
                                         (5, 1250, 1330, 300)):
      self.sm.move(progress, seq, [(0, start, 1), (start, length, 3),
                                   (start + length, 2000 - start - length, 1)])
      self.assertEqual(self.act(seq, progress, 103.), (103., ''))

  def test_refresh_between_two_messages_still_confirms_jam(self):
    self.assertEqual(self.act(1, 1100), (110., ''))
    self.sm.move(1120, 2, [(0, 1380, 1), (1380, 240, 3), (1620, 380, 1)])
    self.assertEqual(self.act(2, 1120), (70., 'jam'))
    self.assertEqual(self.act(3, 1140, 100.), (100., ''))

  def test_jam_improving_to_slow_does_not_restore(self):
    self.act(1, 1150)
    self.assertEqual(self.act(2, 1160), (70., 'jam'))
    self.sm.move(1200, 3, [(0, 1390, 1), (1390, 200, 2), (1590, 410, 1)])
    self.assertEqual(self.act(3, 1200, 100.), (100., ''))
    self.assertEqual(self.act(4, 1210, 100.), (100., ''))
    self.sm.move(1470, 5, [(0, 1390, 1), (1390, 200, 1), (1590, 410, 1)])
    self.assertEqual(self.act(5, 1470, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(6, 1475, 70., clear=110.), (110., 'clear'))
    self.assertEqual(self.act(7, 1480, 95., clear=110.), (95., ''))

  def test_same_slow_area_worsening_to_jam_reduces_once_again(self):
    self.assertEqual(self.act(1, 820), (110., ''))
    self.assertEqual(self.act(2, 840), (90., 'slow'))
    self.sm.move(850, 3, [(0, 980, 1), (980, 440, 3),
                           (1420, 180, 3), (1600, 400, 1)])
    self.assertEqual(self.act(3, 850), (110., ''))
    self.assertEqual(self.act(4, 860), (70., 'jam'))
    self.assertEqual(self.act(5, 880, 100.), (100., ''))

  def test_two_physically_separate_jams_both_trigger(self):
    self.sm.move(900, 1, [(0, 1000, 1), (1000, 200, 3), (1200, 90, 1),
                           (1290, 260, 3), (1550, 450, 1)])
    self.assertEqual(self.act(1, 900), (110., ''))
    self.assertEqual(self.act(2, 930), (70., 'jam'))
    self.assertEqual(self.act(3, 1110, 100.), (100., ''))
    self.assertEqual(self.act(4, 1120, 100.), (70., 'jam'))
    self.assertEqual(self.act(5, 1140, 110.), (110., ''))

  def test_traffic_section_split_does_not_repeat_jam(self):
    self.act(1, 1150)
    self.assertEqual(self.act(2, 1160), (70., 'jam'))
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
    self.act(1, 1150)
    self.assertEqual(self.act(2, 1160), (70., 'jam'))
    self.sm.move(1500, 3, [(0, 1370, 1), (1370, 250, 3), (1620, 380, 1)])
    self.assertEqual(self.act(3, 1500, 70., clear=100.), (70., ''))
    self.assertEqual(self.act(4, 1630, 70., clear=100.), (70., ''))
    self.assertEqual(self.act(5, 1650, 70., clear=100.), (100., 'clear'))


  def test_adjacent_same_status_segments_form_one_zone(self):
    self.act(1, 1150)
    self.assertEqual(self.act(2, 1160), (70., 'jam'))
    self.sm.move(1200, 3, [(0, 1400, 1), (1400, 150, 3),
                            (1550, 250, 3), (1800, 200, 1)])
    self.assertEqual(self.act(3, 1200, 110.), (110., ''))
    self.assertEqual(self.act(4, 1350, 110.), (110., ''))
    self.assertEqual(self.act(5, 1600, 110.), (110., ''))


  def test_good_section_absorbing_previous_jam_restores_once(self):
    self.act(1, 1150)
    self.assertEqual(self.act(2, 1160), (70., 'jam'))
    self.sm.move(1500, 3, [(0, 2000, 1)])
    self.assertEqual(self.act(3, 1500, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(4, 1520, 70., clear=110.), (110., 'clear'))
    self.assertEqual(self.act(5, 1530, 100., clear=110.), (100., ''))

  def test_good_section_cannot_restore_before_former_jam_start(self):
    self.act(1, 1150)
    self.assertEqual(self.act(2, 1160), (70., 'jam'))
    self.sm.move(1300, 3, [(0, 2000, 1)])
    self.assertEqual(self.act(3, 1300, 70., clear=110.), (70., ''))
    self.assertEqual(self.act(4, 1310, 70., clear=110.), (70., ''))


if __name__ == '__main__':
  unittest.main()
