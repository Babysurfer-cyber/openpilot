"""ms-xy1.0: carrot-wip fc3d9d146. carrot_serv reports a fork as canceled from the driver's countersteer; an ATC
lane change in progress in that direction ends on the cue even when DesireHelper's frame no longer sees the torque."""
import pytest

from openpilot.selfdrive.controls.tests.test_atc_bsd_safety import Rig
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def start_fork(rig):
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.step(30)
  rig.carrot.atcType = f"fork {rig.side}"
  rig.step(10)
  rig.outer_lane_open = True
  rig.shift(0.)
  for _ in range(frames(1.)):
    rig.torque(1 if rig.side == 'left' else 0)
    if rig.step() == LCS.laneChangeStarting:
      break
  rig.torque(0)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.helper.lane_change_atc_request
  return rig


def test_fork_cancel_cue_ends_the_executing_atc_lane_change(monkeypatch, side):
  rig = start_fork(Rig(side, monkeypatch))
  rig.step(5)
  rig.carrot.atcType = f"fork {side} canceled"
  assert rig.step() == LCS.off
  assert rig.helper.atc_canceled.active
  assert rig.helper.atc_canceled.reason == "Driver steering canceled the ATC fork"
  for _ in range(frames(2.)):
    assert rig.step() == LCS.off


def test_other_side_cancel_cue_does_not_end_the_lane_change(monkeypatch, side):
  rig = start_fork(Rig(side, monkeypatch))
  other = 'right' if side == 'left' else 'left'
  rig.carrot.atcType = f"fork {other} canceled"
  assert rig.step() in (LCS.laneChangeStarting, LCS.laneChangeFinishing)


def test_stale_guidance_does_not_cancel(monkeypatch, side):
  rig = start_fork(Rig(side, monkeypatch))
  rig.carrot.atcType = f"fork {side} canceled"
  rig.clock_ns += 50_000_000
  rig.model.timestampEof = rig.clock_ns
  rig.helper.update(rig.state, rig.model, rig.active, rig.probability, rig.carrot, rig.radar,
                    bsd_car_state_fresh=rig.bsd_fresh, carrot_man_fresh=False)
  assert rig.helper.lane_change_state in (LCS.laneChangeStarting, LCS.laneChangeFinishing)
  assert not rig.helper.atc_canceled.active
