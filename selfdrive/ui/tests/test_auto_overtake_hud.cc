// AutoOvertake HUD: the labels, and the center steer prompt of a mode 2 request waiting for the driver's torque.
// The request waits with the lane-change FSM and the turn signal off, so carrot.cc draws the steer prompt from
// modelV2.meta.autoOvertakeState 4/5 as for a pending lane change. Run from the repository root:
//   g++ -std=c++17 -Wall -Wextra -Werror -I. selfdrive/ui/tests/test_auto_overtake_hud.cc -o /tmp/t && /tmp/t
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>

#include "selfdrive/ui/auto_overtake_hud.h"

namespace hud = auto_overtake_hud;

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

static std::string read(const char *path) {
  std::ifstream file(path, std::ios::binary);
  CHECK(file.good());
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

static void test_waiting_steer_direction() {
  // cereal LaneChangeState: 0 off, 1 preLaneChange, 2 laneChangeStarting, 3 laneChangeFinishing
  CHECK(hud::waiting_steer_direction(hud::kSteerLeft, 0) == 1);    // LaneChangeDirection.left
  CHECK(hud::waiting_steer_direction(hud::kSteerRight, 0) == 2);   // LaneChangeDirection.right
  for (int state : {0, 1, 2, 3, 6, -1}) {   // none, 추월 대기, 추월 중, 복귀 대기, out of range
    CHECK(hud::waiting_steer_direction(state, 0) == 0);
  }
  for (int fsm : {1, 2, 3}) {   // a lane change the FSM runs keeps its own icon
    CHECK(hud::waiting_steer_direction(hud::kSteerLeft, fsm) == 0);
    CHECK(hud::waiting_steer_direction(hud::kSteerRight, fsm) == 0);
  }
  CHECK(hud::requests_torque(hud::kSteerLeft) && hud::requests_torque(hud::kSteerRight));
}

static void test_carrot_draws_the_waiting_steer_prompt() {
  const std::string src = read("selfdrive/ui/carrot.cc");
  const size_t begin = src.find("class DesireDrawer : ModelDrawer {");
  const size_t end = src.find("class BlindSpotDrawer", begin);
  CHECK(begin != std::string::npos && end != std::string::npos);
  const std::string drawer = src.substr(begin, end - begin);
  const size_t hook = drawer.find("auto_overtake_hud::waiting_steer_direction(meta.getAutoOvertakeState(),");
  const size_t pre = drawer.find("laneChangeState = cereal::LaneChangeState::PRE_LANE_CHANGE;");
  const size_t unsafe = drawer.find("bool left_unsafe =");
  const size_t pre_lc = drawer.find("bool is_pre_lc =");
  CHECK(hook != std::string::npos && pre != std::string::npos && hook < pre);
  CHECK(pre < unsafe && pre < pre_lc);   // overridden before the BSD and prompt decisions read it
  // the request keeps its turn signal off on purpose: the prompt does not wait for a lit lamp
  CHECK(drawer.find("bool is_blinker_on = overtake_steer != 0;") != std::string::npos);
}

int main() {
  test_waiting_steer_direction();
  test_carrot_draws_the_waiting_steer_prompt();
  std::printf("auto overtake HUD tests passed\n");
  return 0;
}
