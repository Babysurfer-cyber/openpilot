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
};

inline const char *label(int state) {
  switch (state) {
    case kWaiting: return "추월 대기";
    case kOvertaking: return "추월 중";
    case kReturning: return "복귀 대기";
    default: return nullptr;
  }
}

}  // namespace auto_overtake_hud
