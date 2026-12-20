"""DesireHelper uses the lane change settings from its first frame (modeld start or restart).

The settings were only read every 100 frames (frame 100 first): for 5 s after modeld started, LaneChangeBsd,
LaneChangeNeedTorque, LaneChangeDelay and LaneLineCheck were 0. With LaneChangeBsd=1 the driver's torque could start
a lane change into a BSD warning, and an ATC request skipped its LaneChangeDelay.
"""
import pytest

from openpilot.selfdrive.controls.lib import desire_helper
from openpilot.selfdrive.controls.tests.test_atc_bsd_safety import Rig
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames

EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def restart(rig):
  """modeld restarts: a new DesireHelper, the guidance and the car as they were."""
  rig.helper = desire_helper.DesireHelper()


def fork(rig):
  rig.carrot.atcType = f"fork {rig.side}"


@pytest.mark.parametrize("atc_mode", (0, 2))
@pytest.mark.parametrize("atc_master_enabled", (False, True))
def test_settings_are_read_at_construction(monkeypatch, atc_mode, atc_master_enabled):
  rig = Rig('right', monkeypatch, LaneChangeBsd=1, LaneChangeNeedTorque=1, LaneChangeDelay=10,
            LaneLineCheck=2, AutoOvertake=1, AutoTurnControl=atc_mode, AutoTurnControlEnabled=atc_master_enabled)
  restart(rig)
  helper = rig.helper
  assert helper.laneChangeBsd == 1
  assert helper.laneChangeNeedTorque == 1
  assert helper.laneChangeDelay == pytest.approx(1.0)
  assert helper.laneLineCheck == 2
  assert helper.autoOvertake == 1
  assert helper.autoTurnControlEnabled is atc_master_enabled


def test_bsd_setting_holds_right_after_a_restart(monkeypatch, side):
  rig = Rig(side, monkeypatch)  # LaneChangeBsd=1
  fork(rig)
  rig.blindspot()
  restart(rig)
  for _ in range(frames(6.)):
    rig.torque(1)
    assert rig.step() not in EXECUTING


def test_lane_change_delay_holds_right_after_a_restart(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeDelay=10)  # 1.0 s
  fork(rig)
  restart(rig)
  n = 0
  while rig.helper.lane_change_state != LCS.laneChangeStarting:
    n += 1
    assert n <= frames(3.), "did not start"
    rig.torque(1)
    rig.step()
  assert n * 0.05 >= 1.0
