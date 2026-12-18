"""EV6 city fork HUD regression tests, independent of the CAN parser."""
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.navi_turn import POSITION, SEGMENT, STUB, NaviTurn


def preview(*, angles=(14.0625, 7.03125), second=660, path=8, route=1, code=0x13, bend=False, link=5):
  nav = NaviTurn()

  def tick(t, address=None, payload=None, distance=0, live=True, reverse=False):
    now = int(t * 1e9)
    state = SimpleNamespace(timestamps=[now])
    cp = SimpleNamespace(_last_update_nanos=now, message_states={POSITION: state, address: state},
                         vl={POSITION: {"POS_OFFSET": 0, "POS_RANGE_AVG_SPEED": 0}},
                         vl_all={address: {k: [v] for k, v in (payload or {}).items()}})
    assert nav.update(cp, distance, hda_fresh=live, link_class=link, reverse=reverse) is None
    assert nav.output.fork_info == nav.output.turn_info == 0
    return nav.output

  def segment(offset, lane_fow, status):
    raw = offset | (8 << 13) | (status << 22) | (lane_fow << 32)
    return {f"BYTE_{i + 1}": b for i, b in enumerate(raw.to_bytes(8, "little"))}

  tick(1, SEGMENT, segment(400, 0x25, route))
  tick(2, SEGMENT, segment(660, 0x13, route))
  for i, (offset, angle, lanes) in enumerate(((400, angles[0], 0x25), (second, angles[1], code))):
    tick(3 + i, STUB, dict(STUB_OFFSET=offset, STUB_PATH_INDEX=path, STUB_SUB_PATH_FLAGS=0,
                           STUB_BRANCH_TYPE=0xA9, STUB_ROAD_ATTR=0x8D, STUB_TURN_ANGLE=angle, STUB_LANE_FOW=lanes))
  if bend:
    nav.curves.append({"target": 350, "span": 100, "radius": 90})
  return tick, segment


@pytest.mark.parametrize("sign,side", [(1, 4), (-1, 3)])
def test_preview_only(sign, side):
  tick, _ = preview(angles=(sign * 14, sign * 7))
  assert not tick(4.5).city_fork_info
  out = tick(6, distance=50)
  assert (out.city_fork_info, out.city_fork_distance) == (side, 350)
  assert not tick(7, distance=400).city_fork_info


@pytest.mark.parametrize("kwargs", [
  {"angles": (14, -7)}, {"angles": (0, 7)}, {"second": 680}, {"path": 9}, {"route": 0},
  {"code": 0x25}, {"link": 1}, {"bend": True},
])
def test_reject_unmatched_or_ambiguous(kwargs):
  tick, _ = preview(**kwargs)
  assert not tick(6).city_fork_info


@pytest.mark.parametrize("event", ["reroute", "reverse", "stale"])
def test_drop_preview(event):
  tick, segment = preview()
  assert tick(6).city_fork_info
  if event == "reroute":
    out = tick(7, SEGMENT, segment(0, 0x25, 2))
  else:
    out = tick(7, live=event != "stale", reverse=event == "reverse")
  assert not out.city_fork_info
  assert not tick(8).city_fork_info
