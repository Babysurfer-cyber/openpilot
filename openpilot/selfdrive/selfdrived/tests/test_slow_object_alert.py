from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.events import ET, EVENTS
from openpilot.selfdrive.selfdrived.slow_object_alert import SlowObjectAlert
from openpilot.selfdrive.selfdrived.tests.test_cutin_sound_removed import raised_events
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations

EventName = log.OnroadEvent.EventName


class Messages(dict):
  def __init__(self, t=100.0, object_id=1, status=True, long_active=True, fcw=False):
    super().__init__(radarState=NS(slowObject=NS(status=status, objectId=object_id)), carControl=NS(longActive=long_active),
                     longitudinalPlan=NS(fcw=fcw))
    self.updated, self.valid = {"radarState": True}, {"radarState": True}
    self.logMonoTime = {"radarState": int(t * 1e9)}


NO_PEDAL = NS(brakePressed=False, gasPressed=False)


def test_one_alert_per_object():
  alert = SlowObjectAlert()
  assert [alert.update(NO_PEDAL, Messages(t=100 + i * 0.05), True) for i in range(5)] == [True, False, False, False, False]
  assert not alert.update(NO_PEDAL, Messages(t=200.0), True)  # the same object again
  assert alert.update(NO_PEDAL, Messages(t=201.0, object_id=2), True)


def test_an_object_soon_after_an_alert_sounds_when_the_interval_is_over():
  alert = SlowObjectAlert()
  assert alert.update(NO_PEDAL, Messages(t=100.0, object_id=1), True)
  assert not any(alert.update(NO_PEDAL, Messages(t=t, object_id=2), True) for t in (104.0, 107.0, 109.95))
  assert alert.update(NO_PEDAL, Messages(t=110.0, object_id=2), True)
  assert not any(alert.update(NO_PEDAL, Messages(t=t, object_id=2), True) for t in (110.05, 121.0))


def test_an_object_gone_before_the_interval_is_over_stays_silent():
  alert = SlowObjectAlert()
  assert alert.update(NO_PEDAL, Messages(t=100.0, object_id=1), True)
  assert not alert.update(NO_PEDAL, Messages(t=104.0, object_id=2), True)
  assert not alert.update(NO_PEDAL, Messages(t=111.0, object_id=2, status=False), True)
  assert alert.update(NO_PEDAL, Messages(t=112.0, object_id=3), True)


@pytest.mark.parametrize("cs, sm, enabled", (
  (NS(brakePressed=True, gasPressed=False), {}, True),
  (NS(brakePressed=False, gasPressed=True), {}, True),
  (NO_PEDAL, {"long_active": False}, True),
  (NO_PEDAL, {"fcw": True}, True),
  (NO_PEDAL, {"status": False}, True),
  (NO_PEDAL, {"object_id": 0}, True),
  (NO_PEDAL, {}, False),
))
def test_silent_cases_do_not_use_up_the_alert(cs, sm, enabled):
  alert = SlowObjectAlert()
  assert not alert.update(cs, Messages(**sm), enabled)
  assert alert.update(NO_PEDAL, Messages(t=101.0), True)


def test_old_or_invalid_radar_data_is_not_used():
  for name in ("updated", "valid"):
    sm = Messages()
    getattr(sm, name)["radarState"] = False
    assert not SlowObjectAlert().update(NO_PEDAL, sm, True)


def test_event_is_a_prompt_with_translations_and_selfdrived_raises_it():
  alert = EVENTS[EventName.radarSlowObject][ET.WARNING]
  assert list(EVENTS[EventName.radarSlowObject]) == [ET.WARNING]  # never disengages or blocks engaging
  assert alert.audible_alert == car.CarControl.HUDControl.AudibleAlert.prompt
  for language in ("ko", "zh-CHS"):
    translations, _ = load_translations(TRANSLATIONS_DIR / f"app_{language}.po")
    assert all(translations.get(text) for text in (alert.alert_text_1, alert.alert_text_2))
  assert "radarSlowObject" in raised_events("openpilot/selfdrive/selfdrived/selfdrived.py")
