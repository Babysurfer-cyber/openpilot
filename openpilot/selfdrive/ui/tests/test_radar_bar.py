"""ShowRadarInfo 0 on the raylib screen: bars under the cars, coloured by the radar that sees them."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ui.onroad import model_renderer as mr
from openpilot.selfdrive.ui.onroad import radar_bar


def car(**kwargs):
  return log.RadarState.LeadData.new_message(**{"status": True, "dRel": 40.0, "yRel": 3.0, "vLeadK": 20.0,
                                                "radar": True, "radarSource": "frontRadar", **kwargs})


def lead(**kwargs):
  return log.RadarState.LeadData.new_message(**kwargs)


def test_colors_tell_the_radar():
  assert radar_bar.bar_colors(False, False) == (radar_bar.FRONT, radar_bar.FRONT)
  assert radar_bar.bar_colors(True, False) == (radar_bar.CORNER, radar_bar.CORNER)
  assert radar_bar.bar_colors(True, True) == (radar_bar.CORNER, radar_bar.FRONT)


def test_two_tone_blends_without_a_step():
  ends, middle = radar_bar.bar_colors(True, True)
  colors = [radar_bar.blend(ends, middle, k / 100) for k in range(101)]
  assert colors[0] == middle
  assert colors[-1] == ends
  steps = [max(abs(a - b) for a, b in zip(c0, c1, strict=True)) for c0, c1 in zip(colors, colors[1:], strict=False)]
  assert max(steps) < 6.0
  assert colors == [radar_bar.blend(ends, middle, -k / 100) for k in range(101)]
  # One colour stays as it is, so these bars look like the ones under the speed numbers.
  assert radar_bar.blend(ends, ends, 0.4) == ends


def test_light_is_that_of_the_modern_bar():
  assert [radar_bar.bar_light(k) for k in (0.0, 0.56, -0.56, 1.0)] == pytest.approx([1.0, 0.55, 0.55, 0.0])


@pytest.mark.parametrize("changes, expected", [
  ({}, True),
  ({"vLeadK": -20.0}, True),               # oncoming
  ({"vLeadK": 0.5}, False),                # still
  ({"dRel": 2.0}, False),
  ({"dRel": 111.0}, False),
])
def test_only_driving_cars_in_range(changes, expected):
  assert radar_bar.has_bar(car(**changes), lead()) is expected


def test_the_car_in_the_lead_box_has_no_bar():
  ahead = car(dRel=42.0, yRel=0.5)
  assert not radar_bar.has_bar(ahead, lead(status=True, dRel=40.0, yRel=0.0))
  assert radar_bar.has_bar(ahead, lead(status=False, dRel=40.0, yRel=0.0))
  assert radar_bar.has_bar(ahead, lead(status=True, dRel=50.0, yRel=0.0))


class SM(dict):
  def __init__(self, cars, valid=True):
    line = SimpleNamespace(x=[0.0, 30.0, 60.0], z=[1.2, 1.3, 1.5])
    groups = {"leadsLeft": cars, "leadsRight": [], "leadsCenter": []}
    super().__init__(radarState=SimpleNamespace(leadOne=lead(), **groups), modelV2=SimpleNamespace(laneLines=[line] * 4))
    self.valid = {"radarState": valid, "modelV2": True}


class Renderer:
  _draw_radar_info_carrot = mr.ModelRenderer._draw_radar_info_carrot

  def __init__(self, level):
    self._carrot_show_radar_info = level
    self.asked = []

  def _map_to_screen(self, x, y, z):
    self.asked.append((x, y, pytest.approx(z)))
    # The road camera's focal length times the zoom of the screen.
    return (500.0 + 2648.0 * 1.1 * y / x, 600.0) if y > -10 else None


def test_level_zero_draws_bars_on_the_road(monkeypatch):
  drawn = []
  monkeypatch.setattr(radar_bar, "draw_bar", lambda *args: drawn.append(args))
  cars = [car(), car(radarSource="corner235"), car(radarSource="corner180", frontRadarSeen=True, yRel=-3.0), car(yRel=12.0)]
  renderer = Renderer(0)
  renderer._draw_radar_info_carrot(SM(cars))
  y, half = 600.0 + radar_bar.BAR_H, pytest.approx(69.18, abs=0.1)  # a car of 1.9 m at 40 m
  left, right = pytest.approx(281.5, abs=0.1), pytest.approx(718.5, abs=0.1)
  assert drawn == [(left, y, half, False, False), (left, y, half, True, False), (right, y, half, True, True)]
  assert renderer.asked[0] == (40.0, -3.0, 1.3)  # on the lane line, so on the road
  drawn.clear()
  Renderer(0)._draw_radar_info_carrot(SM(cars, valid=False))
  assert drawn == []


def test_a_bar_is_as_wide_as_the_car_on_the_screen(monkeypatch):
  halves = {}
  monkeypatch.setattr(radar_bar, "draw_bar", lambda x, y, half, *_: halves.setdefault(distance, half))
  for distance in (8.0, 20.0, 30.0, 60.0, 110.0):
    Renderer(0)._draw_radar_info_carrot(SM([car(dRel=distance)]))
  assert halves == {8.0: radar_bar.MAX_HALF, 20.0: pytest.approx(138.4, abs=0.1), 30.0: pytest.approx(92.2, abs=0.1),
                    60.0: pytest.approx(46.1, abs=0.1), 110.0: radar_bar.MIN_HALF}


@pytest.mark.parametrize("half", [30.0, 296.0])
@pytest.mark.parametrize("corner, front_seen", [(False, False), (True, False), (True, True)])
def test_draw_bar_stays_in_its_place(monkeypatch, corner, front_seen, half):
  boxes = []
  monkeypatch.setattr(radar_bar.rl, "draw_rectangle_gradient_ex", lambda box, *colors: boxes.append(box))
  radar_bar.draw_bar(500.0, 600.0, half, corner, front_seen)
  assert min(x for x, *_ in boxes) == pytest.approx(500.0 - half, abs=0.01)
  assert max(x + width for x, _, width, _ in boxes) == pytest.approx(500.0 + half, abs=0.01)
  assert all(590.0 < y and y + height < 610.0 and width > 0 for _, y, width, height in boxes)
  assert len(boxes) < 120  # cheap enough for every car in every frame
