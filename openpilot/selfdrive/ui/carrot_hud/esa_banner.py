"""Emergency Stop Assist lines at the top centre of the driving screen, from emergencyStopAssist (selfdrive/carrot/esa).

The first line is always "EMERGENCY STOP". While real control is closed the last line says so on every screen, so that
nobody waits for a car that will not stop by itself. The HUD font has no middle dot.
"""
from dataclasses import dataclass

from openpilot.selfdrive.carrot.esa.const import ACTIVE, CANCEL_TEXT, REASON_TEXT, STATE_TEXT, STATE_TEXT_EN, TITLE, Cancel, State

STALE_S = 0.5
REASON_STATES = (State.laneWait, State.searching, State.hold, State.fault, State.rejected)


@dataclass(frozen=True)
class Banner:
  title: str = ""
  state: str = ""
  detail: str = ""
  simulation: str = ""
  warning: bool = False


NONE = Banner()


def banner(msg, *, fresh: bool, korean: bool = True) -> Banner:
  state = State[str(msg.state)] if fresh else State.off
  if state == State.off:
    return NONE
  details = []
  if korean:
    reason = REASON_TEXT.get(str(msg.reason), "")
    if state in REASON_STATES and msg.candidate and str(msg.reason) == 'obstacleUnverified':
      details.append("갓길 후보 있음, 사람/낙하물 확인 불가")
    elif state in REASON_STATES and reason:
      details.append(reason)
    if state == State.canceled:
      details.append(CANCEL_TEXT.get(Cancel[str(msg.cancelCause)], ""))
    if state in ACTIVE and not msg.navValid and str(msg.reason) != 'navLost':
      details.append("내비 신호 끊김")
    if state in ACTIVE and not msg.remoteConnected:
      details.append("리모컨 연결 끊김")
  simulation = ""
  if not msg.controlEnabled and state != State.canceled:
    simulation = "시뮬레이션: 차를 세우지 않음, 운전자가 직접 정차" if korean else "Simulation: the car will not stop by itself"
  return Banner(TITLE, (STATE_TEXT if korean else STATE_TEXT_EN)[state], ", ".join(d for d in details if d), simulation,
                state in (State.fault, State.rejected))
