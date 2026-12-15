"""AtcTurnBlinkerOff 1 ends the ATC turn with its turn signal: DesireHelper publishes the completed side
(modelV2.meta.atcTurnDone) and carrot_serv turns the current turn item of that side into "turn left/right done"
(no ATC turn state, no turn deceleration). carrot_serv runs in another process: it sees DesireHelper's value one
frame late, which the rig below reproduces.

The turn profiles are the synthetic ones of test_atc_turn_tracker.py (no recorded ATC turn is replayed here).
"""
import pytest

from openpilot.selfdrive.carrot.atc_guidance import atc_turn_done_type
from openpilot.selfdrive.controls.lib.desire_lib import atc_turn_tracker as tt
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import AtcPhase, atc_acting, atc_phase
from openpilot.selfdrive.controls.lib.desire_lib.atc_turn_tracker import TurnState
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.tests.test_atc_turn_tracker import (STOCK_HOLD_M, TURN_INFO, Drive, approach,
                                                                      completed_drive, turn_rig)
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import frames
from openpilot.selfdrive.selfdrived.atc_announce import atc_turn_audio

NAME = {BLINKER_LEFT: "left", BLINKER_RIGHT: "right"}


@pytest.fixture(params=(BLINKER_LEFT, BLINKER_RIGHT), ids=("left", "right"))
def side(request):
  return request.param


# ───────────────────────── tracker: the published side ─────────────────────────

def test_completed_side_follows_the_completed_record(side):
  d = Drive(side)
  approach(d)
  d.turn(side)
  assert d.tracker.completed_side == BLINKER_NONE, "nothing before completion"
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert d.tracker.state == TurnState.COMPLETED and d.tracker.completed_side == side
  d.navi_online = False                   # the guidance drops out: the record (and the side) stays
  d.hold(1.0)
  assert d.tracker.completed_side == side
  d.navi_online = True
  d.drive_to(d.odo + tt.RELEASE_TRAVEL_M + 5.0, v=10.0)
  assert d.tracker.completed_side == BLINKER_NONE and d.has("released: after")


def test_completed_side_released_by_a_new_maneuver():
  d = completed_drive()
  d.points = [(d.odo + 30.0, BLINKER_LEFT)]
  d.step()
  assert d.tracker.completed_side == BLINKER_NONE


def test_completed_side_kept_for_a_reroute_announcing_the_turn_just_made():
  d = completed_drive()
  d.points = [(d.odo + 8.0, BLINKER_RIGHT)]
  d.step()
  assert d.tracker.completed_side == BLINKER_RIGHT


# ───────────────────────── carrot_serv: which item ends ─────────────────────────

@pytest.mark.parametrize(("atc_type", "x_turn_info", "done_side", "expected"), (
  ("turn left", 1, BLINKER_LEFT, "turn left done"),
  ("turn right", 2, BLINKER_RIGHT, "turn right done"),
  ("atc right", 2, BLINKER_RIGHT, "turn right done"),    # the navigation distance still says > 43..60 m
  ("turn right", 2, BLINKER_LEFT, ""),                   # another side
  ("turn left", 1, BLINKER_NONE, ""),                    # nothing completed (or shadow)
  ("turn right prepare", 2, BLINKER_RIGHT, ""),          # outside the window: not the turn just made
  ("fork right", 4, BLINKER_RIGHT, ""),                  # a fork is never ended here
  ("atc right", 4, BLINKER_RIGHT, ""),                   # ... nor its lane change
  ("straight", 5, BLINKER_RIGHT, ""),
  ("none", -1, BLINKER_RIGHT, ""),
  ("turn right done", 2, BLINKER_RIGHT, ""),             # already ended
))
def test_atc_turn_done_type(atc_type, x_turn_info, done_side, expected):
  assert atc_turn_done_type(atc_type, x_turn_info, done_side) == expected


def test_a_finished_turn_is_not_acting_for_the_overtake():
  for name in ("turn left done", "turn right done"):
    assert atc_phase(name) == AtcPhase.NONE and not atc_acting(name)
  assert atc_phase("turn right") == AtcPhase.ACTIVE


@pytest.mark.parametrize(("atc_type", "last", "plays"), (
  ("turn right", "atc right", True),         # unchanged: the turn guidance begins
  ("turn right", "none", True),
  ("turn left", "turn right", False),        # unchanged: turn -> turn is silent
  ("turn right done", "turn right", False),  # ending the turn is silent
  ("none", "turn right done", False),
  ("turn left", "turn left done", True),     # the next turn right behind a finished one plays
))
def test_turn_voice(atc_type, last, plays):
  assert atc_turn_audio(atc_type, last) == plays


# ───────────────────────── DesireHelper + carrot_serv (one frame late) ─────────────────────────

def serv_rig(monkeypatch, mode=1, side='right', **kw):
  """turn_rig whose guidance goes through carrot_serv's ending with DesireHelper's previous-frame atcTurnDone."""
  rig, d = turn_rig(monkeypatch, mode=mode, side=side, **kw)
  plain = d.guidance
  rig.published = []

  def guidance():
    atc_type, item = plain()
    if atc_type != "none":
      done = atc_turn_done_type(atc_type, TURN_INFO[d.points[0][1]], int(rig.helper.atc_turn_done_side))
      atc_type = done or atc_type
    rig.published.append(atc_type)
    return atc_type, item

  d.guidance = guidance
  return rig, d


def finish_turn(d, side):
  approach(d)
  d.turn(side)
  d.ramp(1.0, v=6.0)
  d.hold(1.0)


def test_apply_ends_the_turn_with_its_signal(monkeypatch, side):
  rig, d = serv_rig(monkeypatch, side=NAME[side])
  approach(d)
  assert rig.carrot.atcType == f"turn {NAME[side]}" and rig.helper.atc_blinker == side
  d.turn(side)
  assert rig.helper.atc_turn_done_side == BLINKER_NONE, "nothing ends mid-turn"
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert rig.helper.atc_turn_tracker.state == TurnState.COMPLETED
  assert rig.helper.atc_turn_done_side == side
  assert rig.carrot.atcType == f"turn {NAME[side]} done", "carrot_serv follows within a frame"
  assert rig.helper.atc_blinker == 0
  done_at = rig.published.index(f"turn {NAME[side]} done")
  # the rest of the guidance (GPS correction included) stays ended: no flapping back to "turn ..."
  d.dist_error = 15.0
  while d.points[0][0] - d.odo + d.dist_error > -STOCK_HOLD_M:
    rig.step()
    assert rig.helper.atc_turn_done_side == side
    assert rig.helper.atc_blinker == 0 and rig.car_lamp == BLINKER_NONE
  assert f"turn {NAME[side]}" not in rig.published[done_at:]
  assert rig.helper.turn_direction == 0, "no turn desire for the ended turn"


def test_shadow_keeps_the_turn_until_the_guidance_ends(monkeypatch):
  rig, d = serv_rig(monkeypatch, mode=0)
  finish_turn(d, BLINKER_RIGHT)
  assert rig.helper.atc_turn_tracker.state == TurnState.COMPLETED
  assert rig.helper.atc_turn_done_side == BLINKER_NONE
  assert rig.carrot.atcType == "turn right" and rig.helper.atc_blinker == BLINKER_RIGHT
  assert not any(t.endswith(" done") for t in rig.published)


def test_reroute_announcing_the_turn_just_made_stays_ended(monkeypatch):
  rig, d = serv_rig(monkeypatch)
  finish_turn(d, BLINKER_RIGHT)
  assert rig.carrot.atcType == "turn right done"
  d.points = [(d.odo + 8.0, BLINKER_RIGHT)]   # the new route re-anchors the turn just made 8 m ahead
  start = len(rig.published)
  rig.step(frames(2.0))
  assert "turn right" not in rig.published[start:]
  assert rig.helper.atc_blinker == 0


def test_next_same_side_turn_after_a_finished_one_runs_normally(monkeypatch):
  rig, d = serv_rig(monkeypatch)
  finish_turn(d, BLINKER_RIGHT)
  d.drive_to(d.points[0][0] + STOCK_HOLD_M + 5.0, v=8.0)   # the finished item's guidance is over
  d.points = [(d.odo + 90.0, BLINKER_RIGHT)]
  d.drive_to(d.points[0][0] - 55.0)
  appeared = next(i for i, t in enumerate(rig.published) if t.startswith("turn right") and i > 0
                  and rig.published[i - 1] == "none")
  ended_frames = sum(1 for t in rig.published[appeared:appeared + 5] if t == "turn right done")
  assert ended_frames <= 1, "at most carrot_serv's one stale frame before DesireHelper releases the record"
  assert rig.carrot.atcType == "turn right" and rig.helper.atc_turn_done_side == BLINKER_NONE
  approach(d)
  assert rig.helper.atc_blinker == BLINKER_RIGHT, "the new turn requests its signal again"


def test_opposite_turn_close_behind_is_not_ended(monkeypatch):
  rig, d = serv_rig(monkeypatch)
  finish_turn(d, BLINKER_RIGHT)
  d.points = [(d.odo + 30.0, BLINKER_LEFT)]
  rig.step(3)
  assert rig.carrot.atcType == "turn left" and rig.helper.atc_turn_done_side == BLINKER_NONE
