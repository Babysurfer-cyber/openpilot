from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.ui.onroad import slow_object_mark as M


def slow(**kwargs):
  return NS(**{"status": True, "objectId": 1, "dRel": 30.0, "yRel": -1.0, "vLead": 24 / 3.6, "knownLead": False, "applied": False, **kwargs})


def project(x, y, z):
  """A plain pinhole camera at the height of the path + CAMERA_HEIGHT_M."""
  return (1000 + 2000 * y / x, 500 + 2000 * z / x)


@pytest.mark.parametrize("change, visible", (({}, True), ({"status": False}, False), ({"knownLead": True}, False)))
def test_only_an_object_without_a_lead_box_is_marked(change, visible):
  assert M.mark_visible(slow(**change)) == visible


def test_the_box_stands_on_the_road_at_the_object():
  box = M.mark_box(project, slow(), M.CAMERA_HEIGHT_M)
  center = 1000 + 2000 * 1.0 / 30.0  # yRel is left positive: this object is to the right
  assert box.x + box.width / 2 == pytest.approx(center)
  assert box.width == pytest.approx(2000 / 30.0)
  assert box.y + box.height == pytest.approx(500 + 2000 * M.CAMERA_HEIGHT_M / 30.0)
  assert box.height == pytest.approx(2000 * M.OBJECT_HEIGHT_M / 30.0)


def test_box_size_limits():
  far, near = (M.mark_box(project, slow(dRel=d), M.CAMERA_HEIGHT_M) for d in (70.0, 3.0))
  assert (far.width, far.height, near.height) == (M.MIN_WIDTH_PX, M.MIN_HEIGHT_PX, M.MAX_HEIGHT_PX)


@pytest.mark.parametrize("bad", (None, (float("nan"), 1.0)))
def test_nothing_is_drawn_for_a_point_off_the_screen(bad):
  assert M.mark_box(lambda x, y, z: bad, slow(), 1.2) is None


def test_speed_text():
  assert (M.speed_text(24 / 3.6, True), M.speed_text(10.0, False), M.speed_text(-1.0, True)) == ("24", "22", "0")


def renderer(calls):
  path = np.column_stack((np.arange(0, 100, 5.0), np.zeros(20), np.zeros(20)))
  return NS(_path=NS(raw_points=path), _get_path_length_idx=lambda xs, d: int(np.searchsorted(xs, d)), _map_to_screen=project,
            _draw_rect_fill_outline_carrot=lambda *args, **kwargs: calls.append(args))


class Messages(dict):
  valid = {"radarState": True}


@pytest.mark.parametrize("applied, fill", ((False, M.FILL), (True, M.FILL_BRAKING)))
def test_draw(monkeypatch, applied, fill):
  boxes, texts = [], []
  monkeypatch.setattr(M, "draw_text_ui_style", lambda text, *args, **kwargs: texts.append(text))
  monkeypatch.setattr(M, "ui_state", NS(is_metric=True))
  M.draw_slow_object(renderer(boxes), Messages(radarState=NS(slowObject=slow(applied=applied))))
  assert texts == ["24"] and len(boxes) == 1 and boxes[0][4] is fill and boxes[0][5] is M.AMBER


def test_draw_nothing_without_an_object_a_path_or_valid_radar(monkeypatch):
  monkeypatch.setattr(M, "draw_text_ui_style", lambda *args, **kwargs: pytest.fail("drawn"))
  boxes = []
  M.draw_slow_object(renderer(boxes), Messages(radarState=NS(slowObject=slow(status=False))))
  no_path = renderer(boxes)
  no_path._path.raw_points = np.empty((0, 3))
  M.draw_slow_object(no_path, Messages(radarState=NS(slowObject=slow())))
  invalid = Messages(radarState=NS(slowObject=slow()))
  invalid.valid = {"radarState": False}
  M.draw_slow_object(renderer(boxes), invalid)
  assert boxes == []
