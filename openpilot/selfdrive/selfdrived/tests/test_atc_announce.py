"""The ATC lane change voice plays once, when an ATC lane change actually starts (selfdrived/atc_announce.py)."""
import ast
from pathlib import Path

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_lib.atc_line_hold import ATC_SOLID_HOLD_FRAMES
from openpilot.selfdrive.controls.tests.test_atc_right_admission import WHITE_DASHED, Rig
from openpilot.selfdrive.selfdrived.atc_announce import AtcLaneChangeAnnouncer

LCS = log.LaneChangeState
OFF, PRE, STARTING, FINISHING = LCS.off, LCS.preLaneChange, LCS.laneChangeStarting, LCS.laneChangeFinishing
BLINKER = {'none': 0, 'left': 1, 'right': 2}


def meta(state, direction='right', atc_blinker=None):
  """A received modelV2.meta (enums read back as _DynamicEnum, as selfdrived sees them)."""
  msg = log.ModelDataV2.new_message()
  msg.meta.laneChangeState = state
  msg.meta.laneChangeDirection = direction
  msg.meta.atcBlinker = BLINKER[direction] if atc_blinker is None else atc_blinker
  return msg.as_reader().meta


class Feed:
  def __init__(self, atc_type='atc right'):
    self.announcer = AtcLaneChangeAnnouncer()
    self.atc_type = atc_type

  def __call__(self, state, direction='right', atc_blinker=None, model_ok=True, updated=True, carrot_ok=True):
    return self.announcer.update(model_ok, updated, meta(state, direction, atc_blinker), carrot_ok, self.atc_type)


def test_announces_once_when_the_change_starts():
  feed = Feed()
  assert [feed(s) for s in (OFF, PRE, PRE, PRE)] == [False] * 4
  assert feed(STARTING)
  assert [feed(s) for s in (STARTING, STARTING, FINISHING, FINISHING, OFF)] == [False] * 5


def test_the_next_lane_is_announced_again():
  feed = Feed()
  assert [feed(s) for s in (PRE, STARTING, FINISHING, PRE, PRE, STARTING)] == [False, True, False, False, False, True]


def test_a_start_from_off_is_announced():
  feed = Feed()
  feed(OFF)
  assert feed(STARTING)


def test_a_navigation_phase_change_alone_is_not_announced():
  feed = Feed('fork right prepare')
  feed(PRE)
  feed.atc_type = 'fork right'
  assert [feed(PRE) for _ in range(20)] == [False] * 20


@pytest.mark.parametrize('atc_type,direction,announced', [
  ('fork right', 'right', True), ('atc right', 'right', True), ('turn right', 'right', True),
  ('fork right prepare', 'right', True), ('atc left', 'left', True), ('fork left', 'left', True),
  ('turn left prepare', 'left', True),
  ('atc left', 'right', False), ('fork right', 'left', False), ('turn left', 'right', False),
  ('', 'right', False), ('none', 'right', False), ('prepare', 'right', False), ('atc right ', 'right', False),
])
def test_only_a_navigation_request_in_the_direction_of_the_change(atc_type, direction, announced):
  feed = Feed(atc_type)
  feed(PRE, direction)
  assert feed(STARTING, direction) == announced


@pytest.mark.parametrize('atc_blinker', (0, 1))
def test_a_start_without_atcs_own_turn_signal_request_is_not_announced(atc_blinker):
  # 0: the driver's lever leads (one-touch while ATC is active); 1: the opposite request.
  feed = Feed()
  feed(PRE)
  assert not feed(STARTING, atc_blinker=atc_blinker)


def test_no_direction_is_not_announced():
  feed = Feed()
  feed(PRE, 'none')
  assert not feed(STARTING, 'none', atc_blinker=2)


def test_carrot_man_lost_on_the_start_frame_is_not_announced_later():
  feed = Feed()
  feed(PRE)
  assert not feed(STARTING, carrot_ok=False)
  assert not feed(STARTING)


def test_cycles_without_a_new_model_frame_are_ignored():
  feed = Feed()
  feed(PRE)
  assert not feed(STARTING, updated=False)  # selfdrived runs at 100 Hz; meta is the previous frame's
  assert feed(STARTING)
  assert not feed(STARTING, updated=False)


def test_a_change_running_when_the_model_comes_back_is_not_announced():
  feed = Feed()
  feed(PRE)
  assert not feed(STARTING, model_ok=False)
  assert not feed(STARTING)
  assert [feed(s) for s in (FINISHING, PRE, STARTING)] == [False, False, True]


# ───────────────────── with desire_helper ─────────────────────

def observe(rig, feed):
  """Feed what modeld publishes from desire_helper after the frame the rig just stepped."""
  h = rig.helper
  msg = log.ModelDataV2.new_message()
  msg.meta.laneChangeState = h.lane_change_state
  msg.meta.laneChangeDirection = h.lane_change_direction
  msg.meta.atcBlinker = h.atc_blinker
  return feed.announcer.update(True, True, msg.as_reader().meta, True, rig.carrot.atcType)


def test_announced_on_the_frame_desire_helper_starts_the_atc_change(monkeypatch):
  rig = Rig(monkeypatch)
  rig.atc()
  feed = Feed()
  observe(rig, feed)
  rig.solid(WHITE_DASHED)  # armed at once; starts after the dashed-line admission and the solid-line hold
  announced = []
  for n in range(1, 3 * ATC_SOLID_HOLD_FRAMES + 1):
    rig.step()
    if observe(rig, feed):
      announced.append((n, rig.helper.lane_change_state))
  assert announced == [(ATC_SOLID_HOLD_FRAMES, LCS.laneChangeStarting)]


def test_a_driver_one_touch_start_during_atc_is_not_announced(monkeypatch):
  rig = Rig(monkeypatch)
  rig.solid(WHITE_DASHED)
  rig.step(ATC_SOLID_HOLD_FRAMES)
  rig.carrot.atcType = 'atc right'
  feed = Feed()
  observe(rig, feed)
  states = [rig.press()]  # the lever leads: desire_helper publishes no ATC turn-signal request (atcBlinker 0)
  assert not observe(rig, feed)
  states.append(rig.release())
  assert not observe(rig, feed)
  for _ in range(20):
    states.append(rig.step())
    assert not observe(rig, feed)
  assert LCS.preLaneChange in states and LCS.laneChangeStarting in states
  assert not rig.helper.lane_change_atc_request


# ───────────────────── selfdrived wiring ─────────────────────

def test_selfdrived_adds_the_voice_only_from_the_announcer():
  # selfdrived itself needs the built messaging stack; check where it adds the voice instead.
  tree = ast.parse((Path(__file__).parents[1] / "selfdrived.py").read_text())
  adds = []
  for node in ast.walk(tree):
    if isinstance(node, ast.If):
      for call in ast.walk(ast.Module(body=node.body, type_ignores=[])):
        if (isinstance(call, ast.Call) and ast.unparse(call.func) == "self.events.add"
            and ast.unparse(call.args[0]) == "EventName.audioLaneChange"):
          adds.append(ast.unparse(node.test))
  # Every enclosing `if` of the single add: only the announcer's start decision.
  assert adds and all(test.startswith("self.atc_announcer.update(") for test in adds)
  source = (Path(__file__).parents[1] / "selfdrived.py").read_text()
  assert source.count("EventName.audioLaneChange") == 1
