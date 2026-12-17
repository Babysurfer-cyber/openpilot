#pragma once

// Display-only label for modelV2.meta.autoOvertakeState. It is drawn in the
// navigation traffic-signal slot above the bottom-left HUD only while that
// slot has no signal information (highways have no traffic lights).
// Never use this value for any vehicle control.
namespace auto_overtake_hud {

enum State : int {
  kNone = 0,
  kWaiting = 1,    // 추월 대기: start conditions met, waiting for lane 1 to clear
  kOvertaking = 2, // 추월 중: left signal, lane change and passing in lane 1
  kReturning = 3,  // 복귀 대기: passed, waiting for lane 2 / returning
  // AutoOvertake mode 2 (driver approval): the request is shown and every
  // check passed, with the turn signal still off; nothing is signaled or
  // steered until the driver's torque toward that side approves it.
  kSteerLeft = 4,  // 추월: 좌측 조향
  kSteerRight = 5, // 복귀: 우측 조향
};

inline bool requests_torque(int state) {
  return state == kSteerLeft || state == kSteerRight;
}

inline const char *label(int state) {
  switch (state) {
    case kWaiting: return "추월 대기";
    case kOvertaking: return "추월 중";
    case kReturning: return "복귀 대기";
    case kSteerLeft: return "추월: 좌측 조향";
    case kSteerRight: return "복귀: 우측 조향";
    default: return nullptr;
  }
}

}  // namespace auto_overtake_hud
