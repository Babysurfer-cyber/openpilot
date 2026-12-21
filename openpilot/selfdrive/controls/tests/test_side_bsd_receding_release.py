"""ms-xy1.0: carrot-wip 759cb3f37. A corner-radar track pulling away after the blind spot releases the BSD hold early.

ms-xy keeps its own side-object model (leadLeft/leadRight); only the BSD hold release is added.
"""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState

NO_LEAD = SimpleNamespace(status=False)


def lead(d_rel, v_rel, v_ego=25.0, track_id=1661, source=None):
  obj = SimpleNamespace(status=True, dRel=d_rel, vRel=v_rel, vLead=v_ego + v_rel, dPath=2.0, radarTrackId=track_id)
  if source is not None:
    obj.radarSource = source
  return obj


def after_bsd(hold_sec=1.0):
  side = SideState("left")
  side.update_obstacles(25.0, NO_LEAD, True, False, bsd_hold_sec=hold_sec)
  assert side.bsd_hold_counter > 0
  return side


@pytest.mark.parametrize('kwargs', [{'track_id': 1661}, {'track_id': 205}, {'track_id': 7, 'source': 'corner235'}])
def test_receding_corner_track_releases_bsd_hold_early(kwargs):
  side = after_bsd()
  for frame in range(6):
    side.update_obstacles(25.0, NO_LEAD, False, False, bsd_hold_sec=1.0,
                          radar_objects=(lead(4.0 + frame * 0.45, 9.0, **kwargs),))
    if frame < 5:
      assert side.bsd_hold_counter > 0
  assert side.bsd_hold_counter == 0
  side.compute_lane_change_available(True, False)
  assert side.bsd_hold_counter == 0


def test_far_receding_track_does_not_release():
  side = after_bsd()
  for frame in range(10):
    side.update_obstacles(25.0, NO_LEAD, False, False, bsd_hold_sec=1.0,
                          radar_objects=(lead(40.0 + frame * 0.5, 5.0, track_id=1662),))
  assert side.bsd_hold_counter > 0


def test_changing_track_ids_do_not_release():
  side = after_bsd()
  for frame in range(10):
    side.update_obstacles(25.0, NO_LEAD, False, False, bsd_hold_sec=1.0,
                          radar_objects=(lead(4.0 + frame * 0.1, 9.0, track_id=1700 + frame),))
  assert side.bsd_hold_counter > 0


def test_other_unsafe_track_prevents_release():
  side = after_bsd()
  for frame in range(10):
    side.update_obstacles(25.0, NO_LEAD, False, False, bsd_hold_sec=1.0,
                          radar_objects=(lead(4.0 + frame * 0.45, 9.0), lead(8.0, -5.0, track_id=1777)))
  assert side.bsd_hold_counter > 0


def test_front_radar_track_does_not_release():
  side = after_bsd()
  for frame in range(10):
    side.update_obstacles(25.0, NO_LEAD, False, False, bsd_hold_sec=1.0,
                          radar_objects=(lead(4.0 + frame * 0.45, 9.0, track_id=46, source='frontRadar'),))
  assert side.bsd_hold_counter > 0


def test_blind_spot_again_restarts_the_hold_and_the_evidence():
  side = after_bsd()
  for frame in range(4):
    side.update_obstacles(25.0, NO_LEAD, False, False, bsd_hold_sec=1.0,
                          radar_objects=(lead(4.0 + frame * 0.45, 9.0),))
  side.update_obstacles(25.0, NO_LEAD, True, False, bsd_hold_sec=1.0, radar_objects=(lead(6.0, 9.0),))
  assert side.bsd_hold_counter == 20
  assert side.bsd_receding_frames == 0


def test_without_radar_lists_the_hold_counts_down_as_before():
  side = after_bsd()
  for _ in range(19):
    side.update_obstacles(25.0, NO_LEAD, False, False, bsd_hold_sec=1.0)
  assert side.bsd_hold_counter == 1
  side.update_obstacles(25.0, NO_LEAD, False, False, bsd_hold_sec=1.0)
  assert side.bsd_hold_counter == 0
