"""Display-only label for modelV2.meta.autoOvertakeState (ms-xy auto_overtake_hud.h).

Drawn in the navigation traffic-signal slot above the bottom-left HUD only while that slot has no
signal information (highways have no traffic lights). Never use this value for any vehicle control.
"""
NONE = 0
WAITING = 1       # 추월 대기: start conditions met, waiting for lane 1 to clear
OVERTAKING = 2    # 추월 중: left signal, lane change and passing in lane 1
RETURNING = 3     # 복귀 대기: passed, waiting for lane 2 / returning
# AutoOvertake mode 2 (driver approval): the request is shown and every check passed, with the turn signal
# still off; nothing is signaled or steered until the driver's torque toward that side approves it.
STEER_LEFT = 4    # 추월: 좌측 조향
STEER_RIGHT = 5   # 복귀: 우측 조향
# AutoOvertake mode 3 (message only): every check passed; the driver decides and changes lanes.
ADVICE_LEFT = 6   # 추월 가능: 왼쪽 차로
ADVICE_RIGHT = 7  # 복귀 가능: 오른쪽 차로

_LABELS = {
  WAITING: "추월 대기",
  OVERTAKING: "추월 중",
  RETURNING: "복귀 대기",
  STEER_LEFT: "추월: 좌측 조향",
  STEER_RIGHT: "복귀: 우측 조향",
  ADVICE_LEFT: "추월 가능: 왼쪽 차로",
  ADVICE_RIGHT: "복귀 가능: 오른쪽 차로",
}


def requests_torque(state: int) -> bool:
  return state in (STEER_LEFT, STEER_RIGHT)


def is_advice(state: int) -> bool:
  return state in (ADVICE_LEFT, ADVICE_RIGHT)


def waiting_steer_direction(state: int, lane_change_state: int) -> int:
  """Center steer prompt direction (cereal LaneChangeDirection: 1 left, 2 right) for a mode 2 request.

  The lane-change FSM and the turn signal stay off until the approval, so it is drawn as for a pending lane
  change only while the FSM is off (lane_change_state 0): a lane change the FSM already runs keeps its own icon.
  """
  if lane_change_state != 0:
    return 0
  return 1 if state == STEER_LEFT else 2 if state == STEER_RIGHT else 0


def label(state: int) -> str | None:
  return _LABELS.get(state)
