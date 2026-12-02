#include "catch2/catch.hpp"

#include "selfdrive/ui/qt/offroad/settings.h"

TEST_CASE("EV6 blinker diagnostics require a live parked vehicle", "[ev6-blinker]") {
  UIState state;
  state.scene.started = true;
  state.scene.started_frame = 1;
  Ev6BlinkerTestPanel panel;

  MessageBuilder params_msg;
  auto params = params_msg.initEvent().initCarParams();
  params.setCarFingerprint("KIA_EV6");

  MessageBuilder car_msg;
  auto car = car_msg.initEvent().initCarState();
  car.setCanValid(true);
  car.setStandstill(true);
  car.setGearShifter(cereal::CarState::GearShifter::PARK);
  car.setBlinkerLampMonitorAvailable(true);
  car.setBlinkerLampFeedbackValid(true);
  car.setLeftBlinkerLampRaw(true);
  car.setLeftBlinkerStalkCount(41);

  MessageBuilder selfdrive_msg;
  auto selfdrive = selfdrive_msg.initEvent().initSelfdriveState();

  const auto publish_state = [&] {
    state.sm->update_msgs(nanos_since_boot(), {
      {"carParams", params_msg.getRoot<cereal::Event>().asReader()},
      {"carState", car_msg.getRoot<cereal::Event>().asReader()},
      {"selfdriveState", selfdrive_msg.getRoot<cereal::Event>().asReader()},
    });
    return panel.updateState(state);
  };
  const auto has_lever_count = [&] {
    for (auto *label : panel.findChildren<QLabel *>()) {
      if (label->text() == QString::number(41)) return true;
    }
    return false;
  };

  REQUIRE_FALSE(panel.updateState(state));
  REQUIRE(publish_state());
  REQUIRE(has_lever_count());

  SECTION("Different platform") {
    params.setCarFingerprint("KIA_EV6_PE");
    CHECK_FALSE(publish_state());
  }
  SECTION("Out of Park") {
    car.setGearShifter(cereal::CarState::GearShifter::DRIVE);
    CHECK_FALSE(publish_state());
  }
  SECTION("Moving in Park") {
    car.setStandstill(false);
    CHECK_FALSE(publish_state());
  }
  SECTION("Vehicle data invalid") {
    car.setCanValid(false);
    CHECK_FALSE(publish_state());
  }
  SECTION("Vehicle data from a previous ignition session") {
    ++state.scene.started_frame;
    CHECK_FALSE(panel.updateState(state));
  }
  SECTION("openpilot enabled") {
    selfdrive.setEnabled(true);
    CHECK(publish_state());
    CHECK(has_lever_count());
    car.setGearShifter(cereal::CarState::GearShifter::DRIVE);
    CHECK_FALSE(publish_state());
  }
  SECTION("openpilot active") {
    selfdrive.setEnabled(true);
    selfdrive.setActive(true);
    CHECK(publish_state());
    CHECK(has_lever_count());
    car.setStandstill(false);
    CHECK_FALSE(publish_state());
  }
  SECTION("Urgent alert") {
    selfdrive.setAlertStatus(cereal::SelfdriveState::AlertStatus::CRITICAL);
    CHECK_FALSE(publish_state());
  }
  SECTION("Lamp feedback invalid") {
    car.setBlinkerLampFeedbackValid(false);
    CHECK(publish_state());
  }
  CHECK_FALSE(has_lever_count());
}
