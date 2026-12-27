"""AutoOvertake mode 2 torque-request prompt: once per request, never repeated, display/sound only."""
from types import SimpleNamespace

from openpilot.selfdrive.selfdrived.overtake_announce import REPEAT_MIN_S, OvertakeTorqueAnnouncer

DT = 0.01        # selfdrived cycle
MODEL_EVERY = 5  # modelV2 at 20 Hz


def run(announcer, states, model_ok=True):
  """Feed autoOvertakeState values (one per model frame); return how many prompts sounded."""
  count = 0
  for state in states:
    for i in range(MODEL_EVERY):
      count += announcer.update(model_ok, i == 0, SimpleNamespace(autoOvertakeState=state))
  return count


def frames(seconds):
  return int(round(seconds / (DT * MODEL_EVERY)))


def test_one_prompt_when_a_request_appears():
  announcer = OvertakeTorqueAnnouncer(dt=DT)
  assert run(announcer, [0, 1, 2]) == 0
  assert run(announcer, [4] * frames(5.0)) == 1


def test_no_prompt_for_other_states():
  announcer = OvertakeTorqueAnnouncer(dt=DT)
  assert run(announcer, [0, 1, 2, 3, 2, 3, 0] * 20) == 0


def test_a_request_that_drops_and_comes_back_does_not_repeat_within_the_interval():
  announcer = OvertakeTorqueAnnouncer(dt=DT)
  assert run(announcer, [5] + [3] * frames(2.0) + [5] + [3] * frames(2.0) + [5]) == 1
  # after REPEAT_MIN_S the same direction may sound again
  assert run(announcer, [3] * frames(REPEAT_MIN_S) + [5]) == 1


def test_left_and_right_are_counted_separately():
  announcer = OvertakeTorqueAnnouncer(dt=DT)
  assert run(announcer, [4, 2, 2, 3, 5]) == 2


def test_lost_model_forgets_the_state_but_keeps_the_interval():
  announcer = OvertakeTorqueAnnouncer(dt=DT)
  assert run(announcer, [4]) == 1
  assert run(announcer, [4] * 3, model_ok=False) == 0
  assert run(announcer, [4]) == 0                     # still within the interval
  assert run(announcer, [4] * frames(REPEAT_MIN_S), model_ok=False) == 0
  assert run(announcer, [4]) == 1                     # a request shown when the model comes back counts as new


def test_selfdrived_adds_the_dedicated_torque_event():
  from pathlib import Path
  src = (Path(__file__).resolve().parents[1] / "selfdrived.py").read_text()
  assert "self.overtake_announcer = OvertakeTorqueAnnouncer()" in src
  block = src.split("self.overtake_announcer.update(", 1)[1].split("\n\n", 1)[0]
  assert "self.events.add(EventName.audioLaneTorque)" in block


def test_torque_only_when_required_and_visible_once_per_pending_change():
  a = OvertakeTorqueAnnouncer()
  m = SimpleNamespace(laneChangeState=1, laneChangeDirection=1, laneChangeTorqueRequired=False)
  assert not a.update(True, True, m)  # automatic
  m.laneChangeTorqueRequired = True
  assert not a.update(True, True, m, False)  # blind spot
  assert not a.update(True, False, m)
  assert a.update(True, True, m)
  assert not any(a.update(True, True, m) for _ in range(1500))
  assert not a.update(True, True, m, False)
  assert not a.update(True, True, m)
  m.laneChangeDirection = 2
  assert a.update(True, True, m)
  m.laneChangeState = 2
  assert not a.update(True, True, m)
  m.laneChangeState = 1
  assert a.update(True, True, m)


def test_no_tap_on_advice_or_blocked_overtake():
  a = OvertakeTorqueAnnouncer()
  assert run(a, [6, 7]) == 0
  m = SimpleNamespace(autoOvertakeState=4)
  assert not a.update(True, True, m, False)
  assert a.update(True, True, m)
