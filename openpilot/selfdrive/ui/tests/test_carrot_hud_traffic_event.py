"""Port of ms-xy selfdrive/ui/tests/test_traffic_event_hud.cc (names, layout, distance text, tracker, icons).

The Qt carrot.cc wiring checks of that test are replaced by raylib renderer tests where the box is drawn.
"""
import math

from openpilot.selfdrive.ui.carrot_hud import traffic_event_hud as hud
from openpilot.selfdrive.ui.carrot_hud import vehicle_navi_hud
from openpilot.selfdrive.ui.carrot_hud.traffic_event_hud import Change, Input, Rect, Tracker


def overlap(a: Rect, b: Rect) -> bool:
  return a.x < b.x + b.w and b.x < a.x + a.w and a.y < b.y + b.h and b.y < a.y + a.h


def event(event_id, category, distance_m, received_s) -> Input:
  return Input(live=True, fresh=True, valid=True, has_event=True, id=event_id, category=category,
               distance_m=distance_m, received_s=received_s)


def no_list(received_s, *, transient) -> Input:
  return Input(live=True, fresh=True, valid=False, transient=transient, has_event=False, received_s=received_s)


def test_names_and_colors():
  assert [hud.name(c, True) for c in range(1, 7)] == ["사고", "공사", "행사", "통제", "재난", "기타"]
  assert hud.name(hud.ACCIDENT, False) == "Accident"
  red, orange, blue = hud.color(hud.ACCIDENT), hud.color(hud.CONSTRUCTION), hud.color(hud.CEREMONY)
  assert red.r == 255 and red.g < 100  # 사고 / 통제: red
  assert hud.color(hud.CONTROL) == red
  assert orange.r == 255 and orange.g > 100 and orange.b == 0  # 공사 / 재난: orange
  assert hud.color(hud.DISASTER).g == orange.g
  assert blue.b == 255 and blue.r == 0  # 행사: blue
  assert not hud.known(hud.NONE) and not hud.known(7) and hud.known(hud.OTHER)


def test_layout():
  fb_w = 2160
  # SafeGuiding / stock navigation: right of the stock box, same top and height.
  b = hud.box(hud.STOCK_BOX, fb_w)
  assert (b.x, b.y, b.w, b.h) == (20 + 330 + 12, 208, 270, 150)
  assert b.x == hud.STOCK_BOX.x + hud.STOCK_BOX.w + hud.GAP and b.y == hud.STOCK_BOX.y and b.h == hud.STOCK_BOX.h
  assert not overlap(b, hud.STOCK_BOX)
  safe_bar = Rect(vehicle_navi_hud.SAFE_BAR_X, vehicle_navi_hud.SAFE_BAR_Y, 640, vehicle_navi_hud.SAFE_BAR_H)
  assert not overlap(b, safe_bar)
  traffic_bar = Rect(vehicle_navi_hud.SAFE_BAR_X, vehicle_navi_hud.TRAFFIC_BAR_Y, 640, vehicle_navi_hud.SAFE_BAR_H)
  assert not overlap(b, traffic_bar) and not overlap(safe_bar, traffic_bar)
  assert b.x + b.w <= safe_bar.x + safe_bar.w  # within the bar's width
  # The three-digit current speed (283 px, centered) keeps clear of the box.
  speed = Rect(fb_w // 2 - 142, 60, 284, 150)
  assert not overlap(b, speed)
  # Destination guidance: right of the compact TBT panel, narrowed before the speed number.
  tbt = Rect(20, 24, 640, 253)
  g = hud.box(tbt, fb_w)
  assert g.x == 20 + 640 + 12 and g.y == 24 and hud.MIN_BOX_W <= g.w < hud.BOX_W
  assert not overlap(g, tbt) and not overlap(g, speed)
  # Full-height panel or a narrow / split screen: no room, nothing drawn.
  assert hud.box(Rect(20, 5, 790, 1065), fb_w).w == 0
  assert hud.box(hud.STOCK_BOX, 1100).w == 0
  # Contents stay inside the box; the text starts after the icon.
  for r in (b, g):
    icon = hud.icon_rect(r)
    assert icon.x >= r.x and icon.y >= r.y and icon.x + icon.w <= r.x + r.w and icon.y + icon.h <= r.y + r.h
    assert hud.text_x(r) >= icon.x + icon.w and hud.text_width(r) >= 120
    assert r.y < hud.name_y(r) < hud.distance_y(r) < r.y + r.h


def test_distance_text_and_fit():
  assert hud.distance_text(850, True) == "850 m"
  assert hud.distance_text(847, True) == "850 m"
  assert hud.distance_text(994, True) == "990 m"
  assert hud.distance_text(996, True) == "1.0 km"
  assert hud.distance_text(1500, True) == "1.5 km"
  assert hud.distance_text(12500, True) == "12.5 km"
  assert hud.distance_text(3, True) == "0 m"
  assert hud.distance_text(-40, True) == "0 m"
  assert hud.distance_text(5, True) == "10 m"  # C lround: half away from zero, not banker's rounding
  assert hud.distance_text(300, False) == "980 ft"
  assert hud.distance_text(3218.7, False) == "2.0 mi"
  assert hud.fit(46, 120, 130) == 46
  assert hud.fit(46, 179, 130) < 46 and hud.fit(46, 179, 130) * 179 / 46 <= 130.5
  assert hud.fit(46, 1000, 100) == hud.MIN_TEXT_SIZE


def test_tracker():
  t = Tracker()
  # Nothing from the phone: hidden, no change reported.
  assert not t.update(10.0, Input(), 20.0).visible and t.change == Change.none
  # A verified event appears.
  d = t.update(10.0, event(7, hud.ACCIDENT, 850, 10.0), 10.0)
  assert d.visible and d.id == 7 and d.category == hud.ACCIDENT and abs(d.distance_m - 850) < 0.01
  assert t.change == Change.shown
  # Between lists the distance counts down with vEgo.
  d = t.update(10.5, event(7, hud.ACCIDENT, 850, 10.0), 10.0)
  assert abs(d.distance_m - 845) < 0.01 and t.change == Change.none
  # A new list a little behind the extrapolation does not make the number rise (no flicker)...
  d = t.update(11.0, event(7, hud.ACCIDENT, 852, 11.0), 10.0)
  assert abs(d.distance_m - 845) < 0.01
  # ...a real correction does.
  d = t.update(11.1, event(7, hud.ACCIDENT, 900, 11.1), 10.0)
  assert abs(d.distance_m - 900) < 0.01
  # A nearer event replaces it.
  d = t.update(12.0, event(9, hud.CONSTRUCTION, 400, 12.0), 10.0)
  assert d.id == 9 and t.change == Change.switched and t.reason == "new_event"
  # A short position glitch holds the box up to 2 s, still counting down.
  glitch = no_list(12.5, transient=True)
  d = t.update(13.5, glitch, 10.0)
  assert d.visible and d.id == 9 and abs(d.distance_m - 385) < 0.01 and t.change == Change.none
  d = t.update(14.1, glitch, 10.0)
  assert not d.visible and t.change == Change.hidden and t.reason == "hold_expired"
  # Route off / not guiding ends it at once.
  t.update(20.0, event(11, hud.CONTROL, 1500, 20.0), 0.0)
  assert not t.update(20.1, no_list(12.5, transient=False), 0.0).visible and t.reason == "invalid"
  # Naver cleared it: a valid, empty list.
  t.update(21.0, event(12, hud.CEREMONY, 600, 21.0), 0.0)
  empty = Input(live=True, fresh=True, valid=True, has_event=False, received_s=21.5)
  assert not t.update(21.5, empty, 0.0).visible and t.reason == "cleared"
  # Stale record (no list for 3 s) and phone disconnect.
  t.update(30.0, event(13, hud.DISASTER, 600, 30.0), 0.0)
  stale = event(13, hud.DISASTER, 600, 30.0)
  stale.fresh = False
  assert not t.update(33.5, stale, 0.0).visible and t.reason == "timeout"
  t.update(40.0, event(14, hud.OTHER, 600, 40.0), 0.0)
  gone = event(14, hud.OTHER, 600, 40.0)
  gone.live = False
  assert not t.update(40.1, gone, 0.0).visible and t.reason == "disconnect"
  # Unknown category from a newer receiver: not drawn.
  assert not t.update(41.0, event(15, 9, 600, 41.0), 0.0).visible
  # A non-finite clock is treated as a disconnect.
  t.update(50.0, event(16, hud.OTHER, 600, 50.0), 0.0)
  assert not t.update(math.nan, event(16, hud.OTHER, 600, 50.0), 0.0).visible and t.reason == "disconnect"


def test_passed_event_does_not_come_back():
  t = Tracker()
  assert t.update(0.0, event(5, hud.ACCIDENT, 30, 0.0), 30.0).visible
  # 1.8 s at 30 m/s with no new list: 24 m past the event.
  assert not t.update(1.8, event(5, hud.ACCIDENT, 30, 0.0), 30.0).visible
  assert t.change == Change.hidden and t.reason == "passed"
  # A lagging list still lists it just ahead: stays hidden, no second "hidden" change.
  assert not t.update(1.9, event(5, hud.ACCIDENT, 4, 1.9), 30.0).visible and t.change == Change.none
  # The next event shows as soon as the list moves on.
  d = t.update(2.5, event(6, hud.CONSTRUCTION, 700, 2.5), 30.0)
  assert d.visible and d.id == 6
  # The same id far ahead again (a route through it twice) is shown.
  u = Tracker()
  u.update(0.0, event(5, hud.ACCIDENT, 10, 0.0), 30.0)
  u.update(1.5, event(5, hud.ACCIDENT, 10, 0.0), 30.0)
  assert u.update(2.0, event(5, hud.ACCIDENT, 2000, 2.0), 30.0).visible


def test_no_blinking_between_lists():
  # Lists arrive once a second, the UI draws at 20 Hz: visible on every frame.
  t = Tracker()
  last = 1e9
  for frame in range(200):
    now = frame * 0.05
    received = math.floor(now)
    list_distance = 1500 - int(received * 25.0)  # 25 m/s
    d = t.update(now, event(3, hud.CONSTRUCTION, list_distance, received), 25.0)
    assert d.visible and d.id == 3
    assert d.distance_m <= last + 0.01  # counts down monotonically
    last = d.distance_m


def test_icons():
  signatures = set()
  for category in range(hud.ACCIDENT, hud.OTHER + 1):
    primitives = hud.icon(category)
    assert primitives
    signature = ""
    uses_category_color = False
    for p in primitives:
      signature += f"{p.shape.value}:{len(p.v)},"
      uses_category_color |= p.paint == hud.Paint.category
      half = p.stroke / 2.0
      v = p.v
      if p.shape == hud.Shape.circle:
        assert len(v) == 3 and v[0] - v[2] >= 0 and v[0] + v[2] <= 100 and v[1] - v[2] >= 0 and v[1] + v[2] <= 100
      elif p.shape == hud.Shape.round_rect:
        assert len(v) == 5 and v[0] >= 0 and v[1] >= 0 and v[0] + v[2] <= 100 and v[1] + v[3] <= 100
      else:
        assert len(v) >= 4 and len(v) % 2 == 0
        assert all(x - half >= 0 and x + half <= 100 for x in v)
    assert uses_category_color
    signatures.add(signature)
  assert len(signatures) == 6  # six different icons
