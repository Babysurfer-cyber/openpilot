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
    meta = lambda seq=1: NS(present=True, sequence=seq, receivedMonoTimeNanos=int((NOW - 0.1) * 1e9))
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


if __name__ == '__main__':
  unittest.main()
