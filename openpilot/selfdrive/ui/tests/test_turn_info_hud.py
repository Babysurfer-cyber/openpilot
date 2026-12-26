"""ms-xy TurnInfoDrawer port (selfdrive/ui/onroad/turn_info_hud.py): the compact CarrotNavi HUD at the top left,
the SafeGuiding 1 km bar, the stock-navigation ATC box and the cluster lane blink they feed (uiDebug)."""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.carrot_hud import atc_icon, nav_hud_hold, traffic_event_hud, vehicle_navi_hud
from openpilot.selfdrive.ui.carrot_hud.atc_icon import AtcLaneBlink
from openpilot.selfdrive.ui.carrot_hud.route_progress import Snapshot
from openpilot.selfdrive.ui.onroad import turn_info_hud as hud

WIDTH = 2160.0


def meta(present=True, received_s=0.0):
  return SimpleNamespace(present=present, receivedMonoTimeNanos=int(received_s * 1e9))


def section(start, length, code):
  return SimpleNamespace(startDistanceM=start, lengthM=length, congestionCode=code)


def carrot_navi(*, session="s1", connected=True, total=20000, remaining=12000, guidance=True, off_route=False,
                route_present=True, traffic=None, safe=False, turn_type=0, turn_dist=0, received_s=0.0,
                virtual_gps=False):
  return SimpleNamespace(
    sessionId=session, connected=connected,
    vehicle=SimpleNamespace(meta=meta(True, received_s), virtualGps=virtual_gps),
    guidanceCurrent=SimpleNamespace(meta=meta(turn_type != 0, received_s), distanceM=turn_dist, turnType=turn_type),
    route=SimpleNamespace(meta=meta(True, received_s), remainingDistanceM=remaining, totalDistanceM=total,
                          trafficPresent=traffic is not None, trafficSections=traffic or [],
                          safeGuidanceAhead=safe),
    navigationStatus=SimpleNamespace(meta=meta(True, received_s), guidanceActive=guidance, offRoute=off_route,
                                     routePresent=route_present),
  )


def carrot_man(*, dist=12000, time_s=900, turn=1, turn_dist=350, atc_type="", guide_start=400.0, vnavi=False):
  return SimpleNamespace(nGoPosDist=dist, nGoPosTime=time_s, xTurnInfo=turn, xDistToTurn=turn_dist,
                         atcGuideStartDistanceM=guide_start, atcType=atc_type, vehicleNaviAtcActive=vnavi)


class FakeSM:
  def __init__(self, navi=None, man=None, v_ego=30.0, navi_valid=True):
    self.msgs = {"carrotNavi": navi, "carrotMan": man, "carState": SimpleNamespace(vEgo=v_ego)}
    self.alive = {k: v is not None for k, v in self.msgs.items()}
    self.valid = {**self.alive, "carrotNavi": navi is not None and navi_valid}

  def __getitem__(self, key):
    return self.msgs[key]


def pulse_times(on: bool) -> float:
  for k in range(14):
    t = 100.0 + k / 20.0 + 0.001
    if atc_icon.blinker_pulse(t) == on:
      return t
  raise AssertionError


# ---- state ---------------------------------------------------------------------------------------------------------

def test_blinker_pulse_is_msxy_14_frame_period_with_6_on():
  pattern = [atc_icon.blinker_pulse(k / 20.0 + 0.001) for k in range(28)]
  assert pattern == [k % 14 < 6 for k in range(28)]
  assert atc_icon.blinker_pulse(float("nan")) is False
  assert atc_icon.blinker_pulse(float("inf")) is False


def test_compact_panel_from_fresh_carrot_man_and_live_route():
  turn_info = hud.TurnInfoHud()
  frame = turn_info.update(FakeSM(carrot_navi(), carrot_man()), 10.0, WIDTH)

  panel = frame.panel
  assert (panel.turn, panel.show_icon, panel.turn_distance_m) == (1, True, 350)
  assert (panel.go_pos_dist_m, panel.go_pos_time_s) == (12000, 900)
  assert panel.bar.state == Snapshot(True, 20000, 8000, 12000, 0.4)
  assert panel.bar.segments is None and panel.bar.atc_fraction is None and not panel.bar.safe_marks
  # The traffic event box sits next to the drawn panel (ms-xy anchor).
  assert frame.traffic_event_anchor == traffic_event_hud.Rect(20, 24, 640, 253)
  # No ATC intent: a steady icon and no cluster lane blink.
  assert frame.lane_blink == AtcLaneBlink()
  assert frame.safe_bar is None and frame.vnavi is None


@pytest.mark.parametrize("turn,atc_type,direction", [(1, "turn left", 1), (2, "atc right", 2), (3, "fork left", 1),
                                                     (4, "fork right", 2)])
def test_lane_blink_and_icon_follow_the_shared_pulse(turn, atc_type, direction):
  sm = FakeSM(carrot_navi(), carrot_man(turn=turn, atc_type=atc_type), v_ego=30.0)
  for on in (True, False):
    frame = hud.TurnInfoHud().update(sm, pulse_times(on), WIDTH)
    assert frame.pulse is on
    assert frame.panel.show_icon is on
    assert frame.lane_blink == AtcLaneBlink(direction, on)


@pytest.mark.parametrize("atc_type,turn_dist,guide_start,v_ego", [
  ("turn left canceled", 350, 400.0, 30.0),  # canceled: steady
  ("turn left prepare", 350, 400.0, 30.0),   # preparation: steady
  ("turn left", 450, 400.0, 30.0),           # beyond the guide start
  ("turn left", 350, 400.0, 5.0),            # beyond the speed display window (50 m)
])
def test_no_blink_outside_an_active_in_range_intent(atc_type, turn_dist, guide_start, v_ego):
  sm = FakeSM(carrot_navi(), carrot_man(atc_type=atc_type, turn_dist=turn_dist, guide_start=guide_start), v_ego=v_ego)
  frame = hud.TurnInfoHud().update(sm, pulse_times(False), WIDTH)
  assert frame.panel.show_icon is True
  assert frame.lane_blink == AtcLaneBlink()


def test_held_picture_for_two_seconds_without_a_blink_request_then_hidden():
  turn_info = hud.TurnInfoHud()
  live = FakeSM(carrot_navi(), carrot_man(atc_type="turn left"), v_ego=30.0)
  assert turn_info.update(live, 10.0, WIDTH).panel is not None

  lost = FakeSM(carrot_navi(), None, v_ego=30.0)
  held = turn_info.update(lost, 11.9, WIDTH)
  assert (held.panel.turn, held.panel.turn_distance_m, held.panel.go_pos_dist_m) == (1, 350, 12000)
  # Never repeat a stale blink request on the held picture.
  assert held.panel.show_icon is True and held.lane_blink == AtcLaneBlink()

  hidden = turn_info.update(lost, 12.01, WIDTH)
  assert hidden.panel is None
  assert hidden.traffic_event_anchor == traffic_event_hud.STOCK_BOX
  assert nav_hud_hold.MAX_HOLD_S == 2.0


@pytest.mark.parametrize("ended", [
  {"connected": False}, {"off_route": True}, {"guidance": False}, {"route_present": False}, {"remaining": 0},
  {"total": 1000, "remaining": 1100},
])
def test_explicit_route_end_hides_at_once(ended):
  turn_info = hud.TurnInfoHud()
  assert turn_info.update(FakeSM(carrot_navi(), carrot_man()), 10.0, WIDTH).panel is not None
  assert turn_info.update(FakeSM(carrot_navi(**ended), carrot_man()), 10.05, WIDTH).panel is None


def test_session_or_route_switch_drops_the_old_hud_for_one_frame():
  turn_info = hud.TurnInfoHud()
  turn_info.update(FakeSM(carrot_navi(session="a"), carrot_man()), 10.0, WIDTH)
  assert turn_info.update(FakeSM(carrot_navi(session="b"), carrot_man()), 10.05, WIDTH).panel is None
  assert turn_info.update(FakeSM(carrot_navi(session="b"), carrot_man()), 10.10, WIDTH).panel is not None
  assert turn_info.update(FakeSM(carrot_navi(session="b", total=25000), carrot_man()), 10.15, WIDTH).panel is None
  assert turn_info.update(FakeSM(carrot_navi(session="b", total=25000), carrot_man()), 10.20, WIDTH).panel is not None


def test_carrot_man_counters_refresh_only_with_the_live_carrot_navi_route_once_a_session_was_seen():
  # Another navigation source without CarrotNavi drives the HUD through carrotMan alone (no route bar).
  frame = hud.TurnInfoHud().update(FakeSM(None, carrot_man()), 10.0, WIDTH)
  assert frame.panel is not None and frame.panel.bar.state == Snapshot()

  turn_info = hud.TurnInfoHud()
  turn_info.update(FakeSM(carrot_navi(), carrot_man()), 10.0, WIDTH)
  # CarrotNavi invalid: carrotMan alone no longer refreshes; the picture is only held, then hidden.
  assert turn_info.update(FakeSM(carrot_navi(), carrot_man(dist=9000), navi_valid=False), 10.5, WIDTH).panel.go_pos_dist_m == 12000
  assert turn_info.update(FakeSM(carrot_navi(), carrot_man(dist=9000), navi_valid=False), 12.6, WIDTH).panel is None


def test_narrow_view_or_missing_counters_draw_no_panel():
  assert hud.TurnInfoHud().update(FakeSM(carrot_navi(), carrot_man()), 10.0, 1199.0).panel is None
  assert hud.TurnInfoHud().update(FakeSM(carrot_navi(), carrot_man(dist=0)), 10.0, WIDTH).panel is None
  assert hud.TurnInfoHud().update(FakeSM(carrot_navi(), carrot_man(time_s=0)), 10.0, WIDTH).panel is None


def test_a_finished_turn_ends_its_icon_distance_and_route_marker():
  navi = carrot_navi(turn_type=12, turn_dist=350)
  frame = hud.TurnInfoHud().update(FakeSM(navi, carrot_man(atc_type="turn left done")), 10.0, WIDTH)
  assert (frame.panel.turn, frame.panel.turn_distance_m) == (-1, 0)
  assert frame.panel.bar.atc_fraction is None
  assert frame.lane_blink == AtcLaneBlink()


def test_route_bar_traffic_sections_and_atc_marker():
  traffic = [section(0, 5000, 1), section(5000, 3000, 2), section(9000, 2000, 3), section(15000, 5000, 0)]
  navi = carrot_navi(traffic=traffic, turn_type=12, turn_dist=2000)
  bar = hud.TurnInfoHud().update(FakeSM(navi, carrot_man()), 10.0, WIDTH).panel.bar
  assert [(s.start_m, s.length_m, s.code) for s in bar.segments] == [(0, 5000, 1), (5000, 3000, 2), (9000, 2000, 3),
                                                                    (15000, 5000, 0)]
  assert bar.atc_fraction == pytest.approx((8000 + 2000) / 20000)

  # A canceled ATC or an informational guidance keeps no marker.
  canceled = hud.TurnInfoHud().update(FakeSM(navi, carrot_man(atc_type="atc left canceled")), 10.0, WIDTH).panel.bar
  assert canceled.atc_fraction is None
  tollgate = carrot_navi(traffic=traffic, turn_type=999, turn_dist=2000)
  assert hud.TurnInfoHud().update(FakeSM(tollgate, carrot_man()), 10.0, WIDTH).panel.bar.atc_fraction is None


@pytest.mark.parametrize("traffic", [
  [section(0, 5000, 1), section(4000, 3000, 2)],  # overlap
  [section(0, 0, 1)],                              # empty section
  [section(0, 5000, 4)],                           # unknown code
  [section(19000, 2000, 1)],                       # past the route end
  [section(i, 1, 1) for i in range(129)],          # more than 128 sections
])
def test_invalid_traffic_never_guesses_congestion(traffic):
  bar = hud.TurnInfoHud().update(FakeSM(carrot_navi(traffic=traffic), carrot_man()), 10.0, WIDTH).panel.bar
  assert bar.state.visible and bar.segments is None


def test_safe_guiding_draws_a_fresh_1km_bar_with_clipped_sections_and_marks():
  now = 50.0
  traffic = [section(100, 300, 2), section(900, 600, 3)]
  navi = carrot_navi(total=3000, remaining=2800, traffic=traffic, safe=True, received_s=now - 0.5)
  turn_info = hud.TurnInfoHud()
  # A compact panel shown before is dropped at once: SafeGuiding has no destination.
  turn_info.update(FakeSM(carrot_navi(), carrot_man()), now - 0.1, WIDTH)
  frame = turn_info.update(FakeSM(navi, carrot_man(), v_ego=0.0), now, WIDTH)

  assert frame.panel is None
  bar = frame.safe_bar
  assert bar.safe_marks and bar.atc_fraction is None
  assert bar.state == Snapshot(True, 1000, 0, 1000, 0.0)
  # The car is at 200 m of the received road: sections are clipped to the 1 km window from the car.
  assert [(s.start_m, s.length_m, s.code) for s in bar.segments] == [(0.0, 200.0, 2), (700.0, 300.0, 3)]
  assert frame.traffic_event_anchor == traffic_event_hud.STOCK_BOX


@pytest.mark.parametrize("change", ["stale", "virtual_gps", "no_traffic", "narrow"])
def test_safe_guiding_bar_needs_fresh_real_gps_traffic(change):
  now = 50.0
  kwargs = {"total": 3000, "remaining": 2800, "traffic": [section(100, 300, 2)], "safe": True, "received_s": now - 0.5}
  width = WIDTH
  if change == "stale":
    kwargs["received_s"] = now - hud.SAFE_FRESH_S - 0.1
  elif change == "virtual_gps":
    kwargs["virtual_gps"] = True
  elif change == "no_traffic":
    kwargs["traffic"] = None
  else:
    width = 1000.0
  frame = hud.TurnInfoHud().update(FakeSM(carrot_navi(**kwargs), carrot_man(dist=0, vnavi=True, turn=2, turn_dist=800,
                                                                             atc_type="turn right")), now, width)
  assert frame.safe_bar is None and frame.panel is None
  # The stock-navigation box still shows where it also is with the bar (not on a narrow view).
  assert (frame.vnavi is None) == (change == "narrow")


def test_stock_navigation_box_icon_blink_alpha_and_lane_blink():
  def box(atc_type, turn=2, on=True, active=True):
    sm = FakeSM(None, carrot_man(dist=0, time_s=0, turn=turn, turn_dist=800, atc_type=atc_type, vnavi=active))
    return hud.TurnInfoHud().update(sm, pulse_times(on), WIDTH)

  for on in (True, False):
    frame = box("atc right", on=on)
    assert frame.vnavi == hud.VehicleNaviBox(vehicle_navi_hud.Icon.LANE_CHANGE_R, on, 1.0, 800)
    assert frame.lane_blink == AtcLaneBlink(2, on)
    assert frame.panel is None and frame.traffic_event_anchor == traffic_event_hud.STOCK_BOX

  canceled = box("atc right canceled", on=False)
  assert canceled.vnavi == hud.VehicleNaviBox(vehicle_navi_hud.Icon.LANE_CHANGE_R, True, 0.35, 800)
  assert canceled.lane_blink == AtcLaneBlink()
  assert box("turn right prepare", on=False).vnavi.icon == vehicle_navi_hud.Icon.TURN_R
  assert box("fork left", turn=3).vnavi.icon == vehicle_navi_hud.Icon.LANE_CHANGE_L
  # A roundabout ahead: its own image, steady (no signal belongs to it).
  for on in (True, False):
    frame = box("straight", on=on, turn=5)
    assert frame.vnavi == hud.VehicleNaviBox(vehicle_navi_hud.Icon.ROUNDABOUT, True, 1.0, 800)
    assert not frame.lane_blink.direction
  assert box("turn right done").vnavi is None
  assert box("atc right", active=False).vnavi is None
  assert box("", turn=6).vnavi is None


def test_frame_key_tracks_drawn_state_only():
  turn_info = hud.TurnInfoHud()
  sm = FakeSM(carrot_navi(), carrot_man(time_s=900))
  key = turn_info.update(sm, 10.0, WIDTH).key()
  # The arrival clock moves by minutes.
  assert turn_info.update(FakeSM(carrot_navi(), carrot_man(time_s=959)), 10.05, WIDTH).key() == key
  assert turn_info.update(FakeSM(carrot_navi(), carrot_man(time_s=960)), 10.10, WIDTH).key() != key
  blink = FakeSM(carrot_navi(), carrot_man(atc_type="turn left"))
  assert turn_info.update(blink, pulse_times(True), WIDTH).key() != hud.TurnInfoHud().update(blink, pulse_times(False),
                                                                                             WIDTH).key()
  assert hud.Frame().key() == (None, None, None)


def test_update_failure_yields_an_empty_frame_with_the_pulse():
  class BrokenSM(FakeSM):
    def __getitem__(self, key):
      raise RuntimeError(key)

  t = pulse_times(True)
  frame = hud.TurnInfoHud().update(BrokenSM(None, carrot_man()), t, WIDTH)
  assert frame == hud.Frame(pulse=True)


# ---- stock-navigation traffic in the place of the CarrotNavi bar --------------------------------------------------------

def with_stock(sm, level=1, level_end=1000.0, next_level=3, next_end=1500.0, valid=True):
  sm.msgs["carState"] = SimpleNamespace(
    vEgo=20.0, vehicleNaviTrafficValid=valid, vehicleNaviTrafficLevel=level, vehicleNaviTrafficLevelEnd=level_end,
    vehicleNaviTrafficNextLevel=next_level, vehicleNaviTrafficNextEnd=next_end)
  return sm


STOCK_SEGMENTS = [hud.Segment(0.0, 1000.0, 1), hud.Segment(1000.0, 500.0, 3)]
STOCK_BAR = hud.RouteBar(Snapshot(True, 2000, 0, 2000, 0.0), STOCK_SEGMENTS, stock=True)
SAFE = {"total": 3000, "remaining": 3000, "safe": True, "received_s": 10.0}


@pytest.mark.parametrize("navi", [
  None,  # carrotNavi not running
  carrot_navi(connected=False),
  carrot_navi(guidance=False, route_present=False),  # connected, neither SafeGuiding nor a destination
  carrot_navi(**SAFE),  # SafeGuiding without traffic
  carrot_navi(**{**SAFE, "received_s": 5.0}, traffic=[section(0, 1000, 1)]),  # its last record is stale
  carrot_navi(**SAFE, traffic=[section(0, 1000, 0)]),  # only unknown levels
])
def test_stock_traffic_takes_the_place_of_the_safe_bar_without_carrot_navi_congestion(navi):
  frame = hud.TurnInfoHud().update(with_stock(FakeSM(navi, carrot_man(dist=0, time_s=0))), 10.0, WIDTH)
  assert frame.panel is None and frame.safe_bar == STOCK_BAR


@pytest.mark.parametrize("traffic", [
  None, [section(0, 20000, 0)],
  [section(0, 8000, 2), section(8000, 12000, 0)],  # known levels only on the road already driven
])
def test_stock_traffic_takes_the_place_of_the_route_bar_without_known_levels_ahead(traffic):
  sm = FakeSM(carrot_navi(traffic=traffic), carrot_man())
  own = hud.TurnInfoHud().update(sm, 10.0, WIDTH).panel
  frame = hud.TurnInfoHud().update(with_stock(sm), 10.0, WIDTH)
  assert frame.safe_bar is None and frame.panel.bar == STOCK_BAR
  # Arrow, distance and texts of the panel stay.
  own.bar = STOCK_BAR
  assert frame.panel == own


@pytest.mark.parametrize("navi", [
  carrot_navi(**SAFE, traffic=[section(0, 1000, 1)]),
  carrot_navi(**SAFE, traffic=[section(500, 100, 3)]),
  carrot_navi(traffic=[section(0, 20000, 1)]),
  carrot_navi(traffic=[section(15000, 1000, 2)]),
])
def test_carrot_navi_congestion_is_never_replaced(navi):
  sm = FakeSM(navi, carrot_man(), v_ego=20.0)
  without = hud.TurnInfoHud().update(sm, 10.0, WIDTH)
  assert hud.TurnInfoHud().update(with_stock(sm), 10.0, WIDTH) == without


def test_a_short_carrot_navi_pause_does_not_show_the_stock_traffic():
  turn_info = hud.TurnInfoHud()
  man = carrot_man(dist=0, time_s=0)
  safe = with_stock(FakeSM(carrot_navi(**SAFE, traffic=[section(0, 1000, 1)]), man))
  paused = with_stock(FakeSM(carrot_navi(guidance=False, route_present=False), man))
  assert turn_info.update(safe, 10.0, WIDTH).safe_bar.safe_marks
  assert turn_info.update(paused, 10.0 + hud.STOCK_TRAFFIC_DELAY_S - 0.1, WIDTH).safe_bar is None
  assert turn_info.update(paused, 10.0 + hud.STOCK_TRAFFIC_DELAY_S, WIDTH).safe_bar == STOCK_BAR
  # CarrotNavi's bar returns at once, and a new pause waits again.
  assert not turn_info.update(safe, 10.0 + hud.STOCK_TRAFFIC_DELAY_S - 0.5, WIDTH).safe_bar.stock
  assert turn_info.update(paused, 10.0 + hud.STOCK_TRAFFIC_DELAY_S, WIDTH).safe_bar is None


def test_unknown_stock_traffic_leaves_the_route_progress_and_is_gray_alone():
  unknown = (0, 0.0, 0, 0.0)
  sm = FakeSM(carrot_navi(), carrot_man())
  assert hud.TurnInfoHud().update(with_stock(sm, *unknown), 10.0, WIDTH).panel.bar.state.total_m == 20000
  alone = hud.TurnInfoHud().update(with_stock(FakeSM(None, None), *unknown), 10.0, WIDTH).safe_bar
  assert alone.stock and alone.segments == []


def test_no_stock_traffic_without_live_data():
  def bar(sm, width=WIDTH):
    return hud.TurnInfoHud().update(sm, 10.0, width).safe_bar

  assert bar(with_stock(FakeSM(None, None), valid=False)) is None
  assert bar(with_stock(FakeSM(None, None)), hud.MIN_WIDTH - 1) is None
  for flags in ("alive", "valid"):
    sm = with_stock(FakeSM(None, None))
    getattr(sm, flags)["carState"] = False
    assert bar(sm) is None
  assert bar(FakeSM(None, None)) is None  # a carState without the fields (an old log)
  sm = FakeSM(carrot_navi(), carrot_man())
  assert hud.TurnInfoHud().update(sm, 10.0, WIDTH).panel.bar == hud.RouteBar(Snapshot(True, 20000, 8000, 12000, 0.4), None)


def test_stock_traffic_repaints_only_for_a_visible_change():
  def key(**stock):
    return hud.TurnInfoHud().update(with_stock(FakeSM(None, None), **stock), 10.0, WIDTH).key()

  assert key(level_end=999.0, next_end=1499.0) == key()
  assert key(level_end=990.0, next_end=1490.0) != key()
  assert key(level=2) != key()


def test_stock_traffic_leaves_the_stock_turn_box_and_the_lane_blink_alone():
  sm = FakeSM(None, carrot_man(dist=0, time_s=0, turn=2, turn_dist=800, atc_type="atc right", vnavi=True))
  t = pulse_times(True)
  without = hud.TurnInfoHud().update(sm, t, WIDTH)
  frame = hud.TurnInfoHud().update(with_stock(sm), t, WIDTH)
  assert frame.safe_bar == STOCK_BAR and without.vnavi is not None
  assert (frame.vnavi, frame.lane_blink, frame.traffic_event_anchor) == (without.vnavi, without.lane_blink,
                                                                         without.traffic_event_anchor)


def test_stock_traffic_fields_feed_the_display_and_the_auto_mode_set_speed_only():
  selfdrive = Path(hud.__file__).parents[2]
  users = {p.relative_to(selfdrive).as_posix() for p in selfdrive.rglob("*.py")
           if "tests" not in p.parts and "vehicleNaviTraffic" in p.read_text(encoding="utf-8")}
  assert users == {"ui/onroad/turn_info_hud.py", "carrot/navi_congestion_cruise.py"}


def test_the_bar_and_auto_mode_change_the_source_after_the_same_silence():
  from openpilot.selfdrive.carrot.navi_congestion_cruise import STOCK_DELAY_S
  assert hud.STOCK_TRAFFIC_DELAY_S == STOCK_DELAY_S


# ---- text -------------------------------------------------------------------------------------------------------------

def test_format_distance_metric_and_imperial():
  assert hud.format_distance(350, True) == "350 m"
  assert hud.format_distance(999, True) == "999 m"
  assert hud.format_distance(1000, True) == "1.0 km"
  assert hud.format_distance(2340, True) == "2.3 km"
  assert hud.format_distance(300, False) == "984 ft"
  assert hud.format_distance(1609, False) == "1.0 mi"


def test_remaining_and_arrival_texts(monkeypatch):
  assert hud.remaining_text(12000, True, True) == "남은거리  12.0km"
  assert hud.remaining_text(12000, False, False) == "Remaining  7.5mile"

  seen = []

  def localtime(value):
    seen.append(value)
    return SimpleNamespace(tm_hour=hours.pop(0), tm_min=5)

  hours = [0, 9, 12, 13, 23]
  monkeypatch.setattr(hud, "time", SimpleNamespace(localtime=localtime))
  assert hud.arrival_text(600, True, 1000.0) == "도착시간  12:05 am"
  assert hud.arrival_text(600, False, 1000.0) == "Arrival  9:05 am"
  assert hud.arrival_text(600, False, 1000.0) == "Arrival  12:05 pm"
  assert hud.arrival_text(600, False, 1000.0) == "Arrival  1:05 pm"
  assert hud.arrival_text(600, False, 1000.0) == "Arrival  11:05 pm"
  assert seen == [1600.0] * 5


def test_korean_ui_follows_the_ui_language(monkeypatch):
  module = "openpilot.system.ui.lib.multilang"
  monkeypatch.setitem(sys.modules, module, SimpleNamespace(multilang=SimpleNamespace(language="en")))
  assert hud.korean_ui() is False
  monkeypatch.setitem(sys.modules, module, SimpleNamespace(multilang=SimpleNamespace(language="ko")))
  assert hud.korean_ui() is True
  monkeypatch.setitem(sys.modules, module, SimpleNamespace())
  assert hud.korean_ui() is True


# ---- paint ------------------------------------------------------------------------------------------------------------

class Painter:
  def __init__(self):
    self.calls = []
    for name in ("_ic_turn_l", "_ic_turn_r", "_ic_turn_u", "_ic_lane_change_l", "_ic_lane_change_r", "_ic_navi_point",
                 "_ic_roundabout"):
      setattr(self, name, name)

  def _rbox(self, x, y, w, h, color, radius, stroke=0, stroke_color=None):
    self.calls.append(("rbox", x, y, w, h, color, radius, stroke))

  def _text(self, text, x, y, size, color, border=0.0, align="center_bottom", **kwargs):
    self.calls.append(("text", text, x, y, size, align, border))

  def _draw_texture_rect(self, texture, x, y, w, h, tint=None):
    self.calls.append(("texture", texture, x, y, w, h, None if tint is None else tint.a))


@pytest.fixture
def raylib_calls(monkeypatch):
  calls = []
  monkeypatch.setattr(hud.rl, "draw_rectangle", lambda x, y, w, h, color: calls.append(("rect", x, y, w, h, color)))
  monkeypatch.setattr(hud.rl, "draw_line_ex", lambda a, b, thick, color: calls.append(
    ("line", a.x, a.y, b.x, b.y, thick)))
  monkeypatch.setattr(hud.rl, "draw_triangle", lambda a, b, c, color: calls.append(
    ("triangle", (a.x, a.y), (b.x, b.y), (c.x, c.y))))
  monkeypatch.setattr(hud, "time", SimpleNamespace(time=lambda: 0.0, localtime=lambda value: SimpleNamespace(
    tm_hour=14, tm_min=7)))
  return calls


def rect(x=0, y=0):
  return SimpleNamespace(x=x, y=y, width=WIDTH, height=1080)


def same_color(a, b):
  return (a.r, a.g, a.b, a.a) == (b.r, b.g, b.b, b.a)


@pytest.mark.parametrize("turn,texture,offset", [(1, "_ic_turn_l", -60), (2, "_ic_turn_r", 60),
                                                 (3, "_ic_lane_change_l", -60), (4, "_ic_lane_change_r", 60),
                                                 (7, "_ic_turn_u", 0)])
def test_compact_panel_paints_msxy_layout_with_the_rect_offset(raylib_calls, turn, texture, offset):
  turn_info = hud.TurnInfoHud()
  turn_info.frame = hud.Frame(panel=hud.CompactPanel(turn, True, 350, 12000, 900, None))
  painter = Painter()
  turn_info.draw(painter, rect(10, 20), True, True)

  assert painter.calls[0][:5] == ("rbox", 30, 44, 640, 253) and painter.calls[0][6:] == (30, 2)
  assert painter.calls[1] == ("texture", texture, 130 - 128 + offset, 129 - 128, 256, 256, None)
  assert painter.calls[2] == ("text", "350 m", 130, 129 + 95, 40, "center_bottom", 0.0)
  assert painter.calls[3] == ("text", "도착시간  2:07 pm", 220, 132, 50, "left_bottom", 0.0)
  assert painter.calls[4] == ("text", "남은거리  12.0km", 220, 207, 50, "left_bottom", 0.0)
  assert len(painter.calls) == 5 and raylib_calls == []


def test_compact_panel_special_icons_and_hidden_phase(raylib_calls):
  def paint(turn, show=True):
    turn_info = hud.TurnInfoHud()
    turn_info.frame = hud.Frame(panel=hud.CompactPanel(turn, show, 1200, 12000, 900, None))
    painter = Painter()
    turn_info.draw(painter, rect(), False, False)
    return painter.calls[1:-2]

  assert paint(6) == [("text", "TG", 120, 129, 60, "center_bottom", 0.0),
                      ("text", "3937 ft", 120, 204, 40, "center_bottom", 0.0)]
  assert paint(8) == [("texture", "_ic_navi_point", 120 - 46, 109 - 105, 93, 145, None),
                      ("text", "3937 ft", 120, 204, 40, "center_bottom", 0.0)]
  # The distance stays legible in the off phase and for unknown maneuvers.
  assert paint(1, show=False) == [("text", "3937 ft", 120, 204, 40, "center_bottom", 0.0)]
  assert paint(5) == [("text", "3937 ft", 120, 204, 40, "center_bottom", 0.0)]
  assert paint(-1) == []


def test_route_bar_paints_congestion_traveled_gray_marker_and_triangle(raylib_calls):
  painter = Painter()
  bar = hud.RouteBar(Snapshot(True, 1000, 400, 600, 0.4),
                     [hud.Segment(0, 300, 1), hud.Segment(300, 200, 2), hud.Segment(500, 100, 0),
                      hud.Segment(600, 400, 3)], 0.75)
  hud.TurnInfoHud._draw_route_bar(painter, bar, 57, 247, 566)

  assert painter.calls[0][:5] == ("rbox", 57, 247, 566, 20) and same_color(painter.calls[0][5], hud.BAR_BASE)
  rects = [c for c in raylib_calls if c[0] == "rect"]
  assert [c[1:5] for c in rects[:3]] == [(57, 247, 170, 20), (227, 247, 113, 20), (397, 247, 226, 20)]
  for c, code in zip(rects[:3], (1, 2, 3), strict=True):
    assert same_color(c[5], hud.CONGESTION_COLORS[code])
  # Traveled part: rounded left end plus a straight moving edge, in gray.
  traveled = 226  # lround(566 * 0.4)
  assert painter.calls[1][:5] == ("rbox", 57, 247, traveled, 20) and same_color(painter.calls[1][5], hud.BAR_TRAVELED)
  assert rects[3][1:5] == (57 + traveled - 8, 247, 8, 20) and same_color(rects[3][5], hud.BAR_TRAVELED)
  assert [c for c in raylib_calls if c[0] == "line"] == [("line", 57 + 425, 222, 57 + 425, 269, 3.0)]
  triangle = raylib_calls[-1]
  assert triangle == ("triangle", (283, 238), (294, 222), (272, 222))
  (ax, ay), (bx, by), (cx, cy) = triangle[1:]
  assert (bx - ax) * (cy - ay) - (by - ay) * (cx - ax) < 0  # counter-clockwise on screen: raylib fills it


def test_route_bar_without_traffic_paints_cyan_progress_and_edge_cases(raylib_calls):
  painter = Painter()
  hud.TurnInfoHud._draw_route_bar(painter, hud.RouteBar(Snapshot(True, 1000, 400, 600, 0.4), None), 57, 247, 566)
  assert [c[:5] for c in painter.calls] == [("rbox", 57, 247, 566, 20), ("rbox", 57, 247, 226, 20),
                                            ("rbox", 57, 247, 226, 20)]
  assert same_color(painter.calls[1][5], hud.BAR_PROGRESS) and same_color(painter.calls[2][5], hud.BAR_TRAVELED)

  def paint(fraction, visible=True, safe=False):
    painter, raylib_calls[:] = Painter(), []
    state = Snapshot(visible, 1000, int(fraction * 1000), 1000 - int(fraction * 1000), fraction) if visible else Snapshot()
    hud.TurnInfoHud._draw_route_bar(painter, hud.RouteBar(state, [], None, safe), 0, 100, 500)
    return painter.calls, list(raylib_calls)

  calls, rl_calls = paint(0.02)  # 10 px: a plain rectangle
  assert len(calls) == 1 and rl_calls[0][:5] == ("rect", 0, 100, 10, 20)
  calls, rl_calls = paint(1.0)
  assert calls[1][:5] == ("rbox", 0, 100, 500, 20) and rl_calls == [("triangle", (500, 91), (511, 75), (489, 75))]
  calls, rl_calls = paint(0.0, safe=True)
  assert rl_calls == [("line", 50, 75, 50, 122, 3.0), ("line", 100, 75, 100, 122, 3.0),
                      ("triangle", (0, 91), (11, 75), (-11, 75))]
  calls, rl_calls = paint(0.5, visible=False)
  assert len(calls) == 1 and rl_calls == []


def test_safe_bar_and_stock_box_paint_with_the_rect_offset(raylib_calls):
  turn_info = hud.TurnInfoHud()
  bar = hud.RouteBar(Snapshot(True, 1000, 0, 1000, 0.0), [], None, True)
  box = hud.VehicleNaviBox(vehicle_navi_hud.Icon.LANE_CHANGE_R, True, 0.35, 800)
  turn_info.frame = hud.Frame(safe_bar=bar, vnavi=box)
  painter = Painter()
  turn_info.draw(painter, rect(10, 20), True, True)

  assert painter.calls[0][:5] == ("rbox", 30, 44, 640, 80)
  assert painter.calls[1][:5] == ("rbox", 67, 87, 566, 20)
  assert painter.calls[2] == ("text", "1km", 10 + 623, 20 + 56, 22, "right_bottom", 2.0)
  assert painter.calls[3][:5] == ("rbox", 30, 20 + vehicle_navi_hud.BOX_Y, 330, 150)
  icon_x = 10 + vehicle_navi_hud.icon_x(vehicle_navi_hud.Icon.LANE_CHANGE_R)
  assert painter.calls[4] == ("texture", "_ic_lane_change_r", icon_x, 20 + vehicle_navi_hud.BOX_Y + 11, 128, 128, 89)
  assert painter.calls[5] == ("text", "800 m", 10 + vehicle_navi_hud.TEXT_X, 20 + vehicle_navi_hud.BOX_Y + 75, 50,
                              "left_center", 0.0)

  turn_info.frame = hud.Frame(safe_bar=bar, vnavi=hud.VehicleNaviBox(vehicle_navi_hud.Icon.TURN_L, False, 1.0, 1609))
  painter = Painter()
  turn_info.draw(painter, rect(), False, False)
  assert painter.calls[2][1] == "0.6mi"
  assert [c[0] for c in painter.calls[3:]] == ["rbox", "text"] and painter.calls[-1][1] == "1.0 mi"


def test_stock_traffic_paints_in_the_place_of_the_carrot_navi_bar(raylib_calls):
  def paint(metric, korean, **drawn):
    raylib_calls.clear()
    turn_info = hud.TurnInfoHud()
    turn_info.frame = hud.Frame(**drawn)
    painter = Painter()
    turn_info.draw(painter, rect(10, 20), metric, korean)
    return painter.calls

  # Alone: the box of the SafeGuiding bar.
  calls = paint(True, True, safe_bar=STOCK_BAR)
  assert [c[:5] for c in calls[:2]] == [("rbox", 30, 44, 640, 80), ("rbox", 67, 87, 566, 20)]
  assert calls[2:] == [("text", "순정 2km", 10 + 623, 20 + 56, 22, "right_bottom", 2.0)]
  rects = [c for c in raylib_calls if c[0] == "rect"]
  assert [(c[1], c[3]) for c in rects] == [(67, 283), (350, 142)]
  assert same_color(rects[0][5], hud.CONGESTION_COLORS[1]) and same_color(rects[1][5], hud.CONGESTION_COLORS[3])
  assert [c[1] for c in raylib_calls if c[0] == "line"] == [95, 124]  # 100 m and 200 m
  # With a destination: the route bar of the panel, with the label between the texts and the bar.
  panel = hud.CompactPanel(go_pos_dist_m=12000, go_pos_time_s=900, bar=STOCK_BAR)
  calls = paint(False, False, panel=panel)
  assert calls[-2][:5] == ("rbox", 67, 20 + hud.BAR_Y, 566, 20)
  assert calls[-1] == ("text", "OEM 1.2mi", 10 + 623, 20 + hud.BAR_Y - 11, 22, "right_bottom", 2.0)
  assert hud.BAR_Y - 11 - 22 >= hud.REMAINING_Y
