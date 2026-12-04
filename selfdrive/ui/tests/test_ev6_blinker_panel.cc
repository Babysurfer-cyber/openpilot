#include "catch2/catch.hpp"

#include <QApplication>
#include <QTranslator>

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

TEST_CASE("EV6 blinker diagnostics show only fresh navigation ATC direction", "[ev6-blinker]") {
  // The runner's test catalog maps every translated string to the same placeholder.
  // Keep this panel's text distinct while checking what its rows display.
  class PanelTranslator : public QTranslator {
  public:
    bool isEmpty() const override { return false; }
    QString translate(const char *context, const char *source_text, const char *, int) const override {
      return qstrcmp(context, "Ev6BlinkerTestPanel") == 0 ? QString::fromUtf8(source_text) : QString{};
    }
  } translator;
  REQUIRE(QApplication::installTranslator(&translator));

  UIState state;
  state.scene.started = true;
  state.scene.started_frame = 1;
  Ev6BlinkerTestPanel panel;

  MessageBuilder params_msg;
  auto params = params_msg.initEvent();
  params.initCarParams().setCarFingerprint("KIA_EV6");

  MessageBuilder car_msg;
  auto car_event = car_msg.initEvent();
  auto car = car_event.initCarState();
  car.setCanValid(true);
  car.setStandstill(true);
  car.setGearShifter(cereal::CarState::GearShifter::PARK);

  MessageBuilder selfdrive_msg;
  auto selfdrive = selfdrive_msg.initEvent();
  selfdrive.initSelfdriveState();

  MessageBuilder carrot_msg;
  auto carrot_event = carrot_msg.initEvent();
  auto carrot = carrot_event.initCarrotMan();

  const auto publish_vehicle = [&] {
    state.sm->update_msgs(nanos_since_boot(), {
      {"carParams", params.asReader()},
      {"carState", car_event.asReader()},
      {"selfdriveState", selfdrive.asReader()},
    });
    return panel.updateState(state);
  };
  const auto publish_navigation = [&](uint64_t received_ns) {
    state.sm->update_msgs(received_ns, {{"carrotMan", carrot_event.asReader()}});
    return publish_vehicle();
  };
  const auto has_text = [&](const QString &text) {
    for (auto *label : panel.findChildren<QLabel *>()) {
      if (label->text() == text) return true;
    }
    return false;
  };

  REQUIRE(publish_vehicle());
  CHECK(has_text("ATC data unavailable"));
  CHECK(has_text("Automatic output unavailable"));

  SECTION("Active direction codes match the navigation input") {
    for (const auto *type : {"turn left", "fork left", "atc left"}) {
      carrot.setAtcType(type);
      REQUIRE(publish_navigation(nanos_since_boot()));
      CHECK(has_text("Left"));
    }
    for (const auto *type : {"turn right", "fork right", "atc right"}) {
      carrot.setAtcType(type);
      REQUIRE(publish_navigation(nanos_since_boot()));
      CHECK(has_text("Right"));
    }
  }

  SECTION("Preparation and cancellation do not indicate an active direction") {
    for (const auto *type : {"none", "straight", "turn left prepare", "fork right canceled"}) {
      carrot.setAtcType(type);
      REQUIRE(publish_navigation(nanos_since_boot()));
      CHECK(has_text("No active direction"));
    }
  }

  SECTION("A displayed direction clears when its data is unusable") {
    carrot.setAtcType("atc left");
    REQUIRE(publish_navigation(nanos_since_boot()));
    REQUIRE(has_text("Left"));

    SECTION("Invalid message") {
      carrot_event.setValid(false);
      REQUIRE(publish_navigation(nanos_since_boot()));
    }
    SECTION("Stale message") {
      REQUIRE(publish_navigation(nanos_since_boot() - 1'000'000'000));
    }
    SECTION("Previous ignition session") {
      state.scene.started_frame = state.sm->frame + 1;
      REQUIRE(publish_vehicle());
    }
    CHECK_FALSE(has_text("Left"));
    CHECK(has_text("ATC data unavailable"));
  }

  SECTION("Direction clears when the parked panel becomes unavailable") {
    carrot.setAtcType("turn right");
    REQUIRE(publish_navigation(nanos_since_boot()));
    REQUIRE(has_text("Right"));
    car.setGearShifter(cereal::CarState::GearShifter::DRIVE);
    CHECK_FALSE(publish_vehicle());
    CHECK_FALSE(has_text("Right"));
  }
}
