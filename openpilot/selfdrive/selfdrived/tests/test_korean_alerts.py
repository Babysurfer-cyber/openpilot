"""ms-xy1.0: the Korean alert settings the driver's ms-xy build used (scripts/add/events_ko.py)."""
import importlib.util

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived import events as events_module
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Events, KOREAN_ALERTS
from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME, StateMachine
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations, multilang

AlertSize = log.SelfdriveState.AlertSize
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
EventName = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState

# (event, type): size, sound, Korean text. Taken from events_ko.py; drives of that build show the same alerts.
CONTRACT = {
  (EventName.laneChangeBlocked, ET.PERMANENT): (AlertSize.small, AudibleAlert.none, "사각지대에 차량이 감지되니 대기하세요", ""),
  (EventName.steerSaturated, ET.PERMANENT): (AlertSize.mid, AudibleAlert.warningSoft, "회전이 조향 한도를 초과함", ""),
  (EventName.reverseGear, ET.PERMANENT): (AlertSize.full, AudibleAlert.reverseGear, "기어 [R] 상태", ""),
  (EventName.reverseGear, ET.USER_DISABLE): (AlertSize.full, AudibleAlert.warningSoft, "핸들을 즉시 잡아주세요", "기어 [R] 상태"),
  (EventName.fcw, ET.PERMANENT): (AlertSize.full, AudibleAlert.warningSoft, "브레이크!", "추돌 위험"),
  (EventName.stockAeb, ET.PERMANENT): (AlertSize.full, AudibleAlert.warningSoft, "브레이크!", "추돌 위험: 차량 AEB 작동"),
  (EventName.espActive, ET.SOFT_DISABLE): (AlertSize.full, AudibleAlert.warningImmediate, "핸들을 즉시 잡아주세요", "ESC 동작됨"),
  (EventName.steerUnavailable, ET.PERMANENT): (AlertSize.small, AudibleAlert.none, "LKAS 오류 : 차량을 재가동 하세요", ""),
  (EventName.brakeHold, ET.USER_DISABLE): (AlertSize.none, AudibleAlert.disengage, "", ""),
  (EventName.trafficSignGreen, ET.PERMANENT): (AlertSize.none, AudibleAlert.trafficSignGreen, "", ""),
  (EventName.trafficSignChanged, ET.PERMANENT): (AlertSize.none, AudibleAlert.trafficSignChanged, "", ""),
}


@pytest.fixture
def korean(monkeypatch):
  for name, alerts in KOREAN_ALERTS.items():
    monkeypatch.setitem(EVENTS, name, alerts)
  translations, _ = load_translations(TRANSLATIONS_DIR / "app_ko.po")
  monkeypatch.setattr(events_module, "tr", lambda text: translations.get(text, text) or text)


def load_events_with_language(monkeypatch, language):
  monkeypatch.setattr(multilang, "_language", language)
  spec = importlib.util.spec_from_file_location("events_language_probe", events_module.__file__)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


@pytest.mark.parametrize("language, applied", [("ko", True), ("en", False), ("zh-CHS", False)])
def test_settings_apply_to_the_korean_language_only(monkeypatch, language, applied):
  module = load_events_with_language(monkeypatch, language)
  for name, alerts in module.KOREAN_ALERTS.items():
    assert (module.EVENTS[name] is alerts) == applied


@pytest.mark.parametrize("key", CONTRACT)
def test_alert_matches_the_ms_xy_korean_build(korean, key):
  name, event_type = key
  events = Events()
  events.add(name)
  alert, = events.create_alerts([event_type])
  assert (alert.alert_size, alert.audible_alert, alert.alert_text_1, alert.alert_text_2) == CONTRACT[key]


@pytest.mark.parametrize("name", [EventName.laneChangeBlocked, EventName.steerSaturated,
                                  EventName.trafficSignGreen, EventName.trafficSignChanged])
def test_permanent_alerts_do_not_need_engagement(korean, name):
  events = Events()
  events.add(name)
  state_machine = StateMachine()
  state_machine.update(events)
  assert state_machine.state == State.disabled
  assert len(events.create_alerts(state_machine.current_alert_types)) == 1


def test_no_entry_and_fault_reasons_survive_the_override():
  for name, alerts in KOREAN_ALERTS.items():
    # EVENTS holds the general settings here (the test language is not Korean).
    for event_type in (ET.NO_ENTRY, ET.IMMEDIATE_DISABLE):
      assert (event_type in EVENTS[name]) == (event_type in alerts), (name, event_type)


@pytest.mark.parametrize("name", [EventName.reverseGear, EventName.brakeHold])
def test_reverse_and_autohold_disengage_at_once(korean, name):
  events = Events()
  events.add(name)
  state_machine = StateMachine()
  state_machine.state = State.enabled
  enabled, active = state_machine.update(events)
  assert (enabled, active, state_machine.state) == (False, False, State.disabled)
  assert ET.USER_DISABLE in state_machine.current_alert_types


def test_esp_active_keeps_the_soft_disable_time(korean):
  events = Events()
  events.add(EventName.espActive)
  state_machine = StateMachine()
  state_machine.state = State.enabled
  state_machine.update(events)
  assert state_machine.state == State.softDisabling
  assert state_machine.soft_disable_timer == int(SOFT_DISABLE_TIME * 100)
