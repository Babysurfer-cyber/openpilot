"""Emergency Stop Assist (ESA): states, zones, reasons and design constants.

A driver or passenger holds the mapped Bluetooth remote button for 3 s on an expressway; ESA then looks for a right
shoulder the car could stop on. Release stage 3: decisions, HUD, voice and log only. Every control output passes
output.ControlGate, which is closed by a source constant (not a setting).

The numbers below come from EV6 drives (raw 0x4A3 / 0x4B4 and modelV2, checked against the qcamera video):
  Frwinfo 1, 2, 3   exit or fork on the right: on for the last 500 m (483-508 m) before the gore, off at its nose.
                    3 is the junction (JC) kind only; ordinary exits (IC) report 2, a few 1.
  Frwinfo 4         rest area / drowsiness shelter, same 500 m before its entrance nose.
  TollExist 1       483-508 m before the toll gate until just past it.
  TunnelExist 1     0 to 1.5 s after the entrance until 0 to 1 s after the exit. There is no advance notice.
  7 / 3 / 3         "no data" of the three fields, together with LinkClass 7.
No signal announces a merge. After an exit or fork the striped gore reads as a 2.5 m or wider "shoulder" for the next
~100 m, and the merging ramp of the same interchange or rest area follows 450-800 m later: CLEARANCE_M.
"""
from enum import IntEnum

from openpilot.common.constants import CV

# ── shoulder ──
MIN_WIDTH_M = 2.5                # design minimum, never proof of safety on its own
MAX_WIDTH_M = 3.5                # wider: an exit / merging lane or a gore (seen: 3.6-7.8 m)
MAX_WIDTH_CHANGE_M = 0.6         # along the stop length
MAX_EDGE_STD_M = 0.5             # modelV2.roadEdgeStds; gores and merge areas mostly read 0.6-1.6
MAX_LINE_STD_M = 0.3
MIN_LINE_PROB = 0.5
MAX_FAR_LINE_PROB = 0.3          # a line right of the ego line: another lane
CONFIRM_DIST_M = 50.0            # every shoulder check must hold over this distance driven
WIDTH_NOISE_M = 0.15             # a dip this small and short holds the entry but does not restart the confirmation
STD_NOISE_M = 0.1
NOISE_DIST_M = 10.0
VEHICLE_WIDTH_M = 1.88           # EV6 body
MIRROR_MARGIN_M = 0.12           # per side
BARRIER_CLEARANCE_M = 0.25       # wanted between the mirror and the road edge
LINE_CLEARANCE_M = 0.05          # needed between the mirror and the lane line
MODEL_RANGE_M = 99.0             # lane lines / road edges are read up to here
MAX_CURVATURE = 0.003            # 1/m (R 333 m)

# ── speed ──
ENTRY_SPEED = 60.0 * CV.KPH_TO_MS
SEARCH_SPEED = 80.0 * CV.KPH_TO_MS
SEARCH_DECEL = 0.8               # m/s2, upper cap only: existing lead / curve / speed limits stay lower
ENTRY_DECEL = 1.2
STOP_DECEL = 2.0
STOP_REACTION_S = 1.0
STOP_MARGIN_M = 5.0
OBSTACLE_MARGIN_M = 10.0
OBSTACLE_AFTER_M = 25.0         # free space starts this far behind the rear end of an object: a truck, our own length, 8 m
ENTRY_LATERAL_S = 4.0            # time to move over by one shoulder width

# ── zones ──
ZONE_END_CONFIRM_S = 1.0         # a valid 0 this long: the zone was passed (5 frames of 0x4A3)
LOSS_CLEARANCE_M = 400.0         # a zone lasts about 500 m: a data gap this long may have hidden one
HIGHWAY_CONFIRM_S = 2.0
TRAFFIC_EVENT_AHEAD_M = 1500     # Naver accident / construction / closure ahead on the path

# ── request / cancel ──
START_SHOW_S = 2.0
CANCEL_SHOW_S = 3.0
REJECT_SHOW_S = 4.0
FAULT_SHOW_S = 12.0
STEER_OVERRIDE_S = 0.5
RESTORE_DELAY_S = 10.0           # ATC, overtake and auto mode stay suspended this long after ESA ends
SETTLE_S = 3.0                   # after a lane change, before the next decision
LANE_CLEAR_S = 1.0               # rear side and lines must be clear this long before a lane change request
ENTRY_TIMEOUT_S = 8.0            # no lateral progress: the entry is dropped
ENTRY_RETRY_S = 15.0
STOPPED_CONFIRM_S = 1.0
LABEL_DWELL_S = 1.0              # searching / waiting / holding labels change only after this long
DUPLICATE_PRESS_S = 2.5          # a press takes 3 s: anything sooner is the same press seen twice
VOICE_REPEAT_S = 20.0            # the same state is not announced again within this time
FAULT_VOICE_REPEAT_S = 5.0
STANDSTILL = 0.1                 # m/s


class State(IntEnum):
  off = 0
  requested = 1
  laneWait = 2
  laneChange = 3
  searching = 4
  zoneFork = 5
  zoneRest = 6
  zoneToll = 7
  zoneTunnel = 8
  hold = 9
  entering = 10
  stopped = 11
  canceled = 12
  fault = 13
  rejected = 14


# Request alive: everything between the accepted request and stop / cancel / fault.
ACTIVE = frozenset({State.requested, State.laneWait, State.laneChange, State.searching, State.zoneFork, State.zoneRest,
                    State.zoneToll, State.zoneTunnel, State.hold, State.entering, State.stopped})

TITLE = "EMERGENCY STOP"
STATE_TEXT = {
  State.requested: "비상 정차 모드 시작",
  State.laneWait: "우측 차로 안전 확인 중",
  State.laneChange: "우측 차로 이동 중",
  State.searching: "안전한 갓길 탐색 중",
  State.zoneFork: "분기점 통과 중",
  State.zoneRest: "휴게시설 통과 중",
  State.zoneToll: "톨게이트 통과 중",
  State.zoneTunnel: "터널 통과 중",
  State.hold: "갓길 진입 보류",
  State.entering: "갓길 진입 중",
  State.stopped: "비상 정차 완료",
  State.canceled: "비상 정차 모드 해제",
  State.fault: "비상 정차 불가, 운전자 제어 필요",
  State.rejected: "비상 정차 불가, 운전자 제어 필요",
}
STATE_TEXT_EN = {
  State.requested: "Emergency stop requested",
  State.laneWait: "Checking the right lane",
  State.laneChange: "Moving to the right lane",
  State.searching: "Looking for a safe shoulder",
  State.zoneFork: "Passing a fork",
  State.zoneRest: "Passing a rest area",
  State.zoneToll: "Passing a toll gate",
  State.zoneTunnel: "Passing a tunnel",
  State.hold: "Shoulder entry on hold",
  State.entering: "Entering the shoulder",
  State.stopped: "Emergency stop complete",
  State.canceled: "Emergency stop canceled",
  State.fault: "Unavailable: take control",
  State.rejected: "Unavailable: take control",
}


class Zone(IntEnum):
  none = 0
  fork = 1
  rest = 2
  toll = 3
  tunnel = 4
  unknown = 5       # a value the logs never showed: treated as "do not enter", never as a known zone


ZONE_STATE = {Zone.tunnel: State.zoneTunnel, Zone.toll: State.zoneToll, Zone.rest: State.zoneRest, Zone.fork: State.zoneFork}
ZONE_ORDER = (Zone.tunnel, Zone.toll, Zone.rest, Zone.fork, Zone.unknown)
CLEARANCE_M = {Zone.fork: 1000.0, Zone.rest: 1000.0, Zone.toll: 500.0, Zone.tunnel: 300.0, Zone.unknown: 1000.0}


class Cancel(IntEnum):
  none = 0
  remote = 1
  brake = 2
  gas = 3
  steering = 4
  cancelButton = 5
  disengaged = 6    # openpilot is no longer active: ESA never runs without it
  settingOff = 7


CANCEL_TEXT = {
  Cancel.remote: "리모컨 버튼", Cancel.brake: "브레이크 페달", Cancel.gas: "가속 페달", Cancel.steering: "운전자 조향",
  Cancel.cancelButton: "크루즈 CANCEL 버튼", Cancel.disengaged: "openpilot 해제", Cancel.settingOff: "설정 꺼짐",
}

# Reasons: stable keys in the log, Korean on the HUD.
REASON_TEXT = {
  # request refused
  'settingOff': "비상 정차 설정이 꺼져 있음", 'notActive': "openpilot 미작동", 'notHighway': "고속도로 본선 아님",
  'lateralOff': "조향 제어 비정상", 'longitudinalOff': "가감속 제어 비정상", 'driverInput': "운전자 조작 중", 'gear': "D단 아님",
  # sensors and vehicle
  'camera': "카메라 오류", 'can': "차량 통신 오류", 'steerFault': "조향 이상", 'brakeFault': "제동 이상", 'restarted': "비상 정차 기능 재시작",
  'steerTempFault': "조향 일시 이상", 'navLost': "내비 신호 끊김: 도로 구조 확인 불가", 'laneInfoLost': "차선 정보 상실",
  'bsdFault': "BSD 이상", 'cornerFault': "코너 레이더 이상", 'radarFault': "전방 레이더 이상",
  # zones
  'zoneFork': "분기점", 'zoneRest': "휴게시설", 'zoneToll': "톨게이트", 'zoneTunnel': "터널", 'zoneUnknown': "확인되지 않은 도로 구간",
  'zoneClearance': "구간 통과 직후: 안전지대/합류부 확인", 'trafficEvent': "전방 사고/공사",
  # lane change
  'lineSolid': "우측 실선", 'lineUnknown': "우측 차선 종류 미확인", 'rightWidth': "우측 차로 폭 미확인",
  'sideBlocked': "우측 차량", 'rearApproach': "우측 후방 접근 차량", 'settle': "차로 변경 직후 확인", 'laneChanging': "차로 변경 진행 중",
  'driverBlinker': "운전자 방향지시등 우선",
  'laneCount': "차로 수 불일치",
  # shoulder
  'notRightmost': "최우측 차로 아님", 'edgeUnknown': "갓길 폭 확인 불가", 'narrow': "갓길 폭 2.5 m 미만", 'tooWide': "차로/안전지대 의심",
  'widthChange': "갓길 폭 변화", 'confirming': "갓길 연속 확인 중", 'curve': "급커브", 'obstacle': "갓길 장애물",
  'obstacleUnverified': "갓길 장애물 확인 불가", 'stopSpace': "정차 공간 부족", 'speed': "진입 속도 초과", 'entryTimeout': "갓길 이동 확인 안 됨",
}
