"""Port of ms-xy selfdrive/ui/tests/test_nav_hud_hold.cc and the logic half of test_auto_overtake_hud.cc.

The drawing half of test_auto_overtake_hud.cc (where the Qt carrot.cc overrides the lane-change state for the
steer prompt) is covered by the raylib renderer tests once the prompt is drawn there.
"""
import math

from openpilot.selfdrive.ui.carrot_hud import auto_overtake_hud as hud
from openpilot.selfdrive.ui.carrot_hud.nav_hud_hold import Decision, NavHudHold


def test_nav_hud_hold():
  h = NavHudHold()
  assert h.update(100.0, False, False, False) == Decision.hidden
  assert h.update(100.0, True, False, False) == Decision.fresh
  assert h.update(100.1, False, False, False) == Decision.held
  assert h.update(102.0, False, False, False) == Decision.held
  assert h.update(102.001, False, False, False) == Decision.hidden
  assert h.update(102.1, False, False, False) == Decision.hidden

  # A temporary blank/zero route counter does not extend the freshness timer.
  assert h.update(200.0, True, False, False) == Decision.fresh
  t = 200.1
  while t < 202.0:
    assert h.update(t, False, False, False) == Decision.held
    t += .1
  assert h.update(202.1, False, False, False) == Decision.hidden

  # Once fresh data resumes, the window updates and the timer restarts.
  assert h.update(300.0, True, False, False) == Decision.fresh
  assert h.update(301.5, False, False, False) == Decision.held
  assert h.update(301.6, True, False, False) == Decision.fresh
  assert h.update(303.5, False, False, False) == Decision.held

  # Explicit route end, off-route, disconnect, and session/reroute changes always invalidate the cache.
  assert h.update(400.0, True, True, False) == Decision.hidden
  assert h.update(400.1, False, False, False) == Decision.hidden
  assert h.update(410.0, True, False, False) == Decision.fresh
  assert h.update(410.1, True, False, True) == Decision.hidden
  assert h.update(410.2, False, False, False) == Decision.hidden

  # Clock reset or bad monotonic timestamp must invalidate the old view.
  assert h.update(500.0, True, False, False) == Decision.fresh
  assert h.update(499.0, False, False, False) == Decision.hidden
  assert h.update(math.nan, True, False, False) == Decision.hidden


def test_waiting_steer_direction():
  # cereal LaneChangeState: 0 off, 1 preLaneChange, 2 laneChangeStarting, 3 laneChangeFinishing
  assert hud.waiting_steer_direction(hud.STEER_LEFT, 0) == 1   # LaneChangeDirection.left
  assert hud.waiting_steer_direction(hud.STEER_RIGHT, 0) == 2  # LaneChangeDirection.right
  for state in (0, 1, 2, 3, 6, -1):  # none, 추월 대기, 추월 중, 복귀 대기, out of range
    assert hud.waiting_steer_direction(state, 0) == 0
  for fsm in (1, 2, 3):  # a lane change the FSM runs keeps its own icon
    assert hud.waiting_steer_direction(hud.STEER_LEFT, fsm) == 0
    assert hud.waiting_steer_direction(hud.STEER_RIGHT, fsm) == 0
  assert hud.requests_torque(hud.STEER_LEFT) and hud.requests_torque(hud.STEER_RIGHT)
  assert not any(hud.requests_torque(s) for s in (hud.NONE, hud.WAITING, hud.OVERTAKING, hud.RETURNING))


def test_labels():
  assert hud.label(hud.NONE) is None
  assert hud.label(hud.WAITING) == "추월 대기"
  assert hud.label(hud.OVERTAKING) == "추월 중"
  assert hud.label(hud.RETURNING) == "복귀 대기"
  assert hud.label(hud.STEER_LEFT) == "추월: 좌측 조향"
  assert hud.label(hud.STEER_RIGHT) == "복귀: 우측 조향"
  assert hud.label(hud.ADVICE_LEFT) == "추월 가능: 왼쪽 차로"
  assert hud.label(hud.ADVICE_RIGHT) == "복귀 가능: 오른쪽 차로"
  assert hud.label(9) is None
