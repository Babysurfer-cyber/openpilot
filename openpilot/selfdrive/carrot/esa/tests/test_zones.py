"""frwinfo, TollExist and TunnelExist are judged one by one; losing a signal is never passing its zone."""
from openpilot.selfdrive.carrot.esa.const import CLEARANCE_M, HIGHWAY_CONFIRM_S, ZONE_END_CONFIRM_S, Zone
from openpilot.selfdrive.carrot.esa.zones import RoadZones

DT, V = 0.2, 25.0


class Drive:
  def __init__(self):
    self.zones, self.now, self.odo, self.status = RoadZones(), 0.0, 0.0, None
    self.run(1100)

  def run(self, metres, valid=True, link=1, frwinfo=0, toll=0, tunnel=0):
    for _ in range(max(1, round(metres / (V * DT)))):
      self.now += DT
      self.odo += V * DT
      self.status = self.zones.update(self.now, self.odo, valid, link, frwinfo, toll, tunnel)
    return self.status


def test_plain_highway_is_free():
  d = Drive()
  assert d.status.active == Zone.none and d.status.clearance == Zone.none and d.status.reason == ''
  assert d.status.highway


def test_every_exit_value_of_frwinfo_is_a_fork():
  # 3 is a junction, but the logs show ordinary exits as 1 and 2 with the same 500 m lead.
  for value in (1, 2, 3):
    d = Drive()
    assert d.run(500, frwinfo=value).active == Zone.fork
    assert d.run(10).active == Zone.fork, "not yet confirmed as passed"
    s = d.run(V * ZONE_END_CONFIRM_S)
    assert s.active == Zone.none and s.clearance == Zone.fork and s.reason == 'zoneClearance'
    assert d.run(CLEARANCE_M[Zone.fork] - 150).clearance == Zone.fork
    assert d.run(150).reason == ''


def test_rest_area_toll_and_tunnel():
  for signal, value, zone in (('frwinfo', 4, Zone.rest), ('toll', 1, Zone.toll), ('tunnel', 1, Zone.tunnel)):
    d = Drive()
    assert d.run(300, **{signal: value}).active == zone
    assert d.run(50).clearance == zone
    assert d.run(CLEARANCE_M[zone]).clearance == Zone.none


def test_unknown_value_is_not_guessed():
  d = Drive()
  assert d.run(100, frwinfo=5).active == Zone.unknown
  assert d.run(100, toll=2).active == Zone.unknown


def test_overlapping_zones_end_one_by_one():
  d = Drive()
  assert d.run(200, frwinfo=4).active == Zone.rest
  assert d.run(200, frwinfo=4, toll=1).active == Zone.toll
  s = d.run(200, frwinfo=4)                 # the toll gate is behind, the rest area is not
  assert s.active == Zone.rest
  s = d.run(60)
  assert s.active == Zone.none and s.clearance == Zone.rest


def test_consecutive_zones_leave_no_gap():
  d = Drive()
  d.run(500, frwinfo=3)
  d.run(50)
  assert d.run(500, frwinfo=3).active == Zone.fork
  d.run(50)
  assert d.run(50, toll=1).active == Zone.toll
  assert d.run(50).reason == 'zoneClearance'


def test_signal_loss_is_not_passing():
  d = Drive()
  d.run(200, frwinfo=3)
  s = d.run(1500, valid=False, link=0)
  assert s.active == Zone.fork and s.lost and not s.nav_valid and not s.highway
  s = d.run(10, frwinfo=3)
  assert s.active == Zone.fork and not s.lost
  s = d.run(50)
  assert s.active == Zone.none and s.clearance == Zone.fork


def test_long_gap_may_have_hidden_a_zone():
  d = Drive()
  d.run(200, valid=False)
  assert d.run(20).clearance == Zone.none, "shorter than any zone"
  d.run(600, valid=False)
  s = d.run(60)
  assert s.clearance == Zone.unknown and s.reason == 'zoneClearance'
  assert d.run(CLEARANCE_M[Zone.unknown]).reason == ''


def test_no_data_values_are_a_loss():
  d = Drive()
  d.run(100, toll=1)
  s = d.run(100, link=7, frwinfo=7, toll=3, tunnel=3)
  assert s.active == Zone.toll and s.lost and not s.highway


def test_highway_needs_confirmation_and_link_class_1():
  d = Drive()
  assert not d.run(50, link=2).highway      # interchange ramp
  assert not d.run(V * HIGHWAY_CONFIRM_S / 2, link=1).highway
  assert d.run(V * HIGHWAY_CONFIRM_S, link=1).highway


def test_first_data_starts_with_a_clearance():
  z = RoadZones()
  assert z.update(0.0, 0.0, True, 1, 0, 0, 0).clearance == Zone.unknown
