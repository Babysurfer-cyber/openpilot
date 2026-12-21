"""Regression coverage for approved NNFF alert and steer-disengage fixes."""
from types import SimpleNamespace

from PIL import Image, ImageDraw
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived import events
from openpilot.selfdrive.selfdrived.state import StateMachine


@pytest.mark.parametrize("model_name", (None, "", "EV6 NNFF", "EV6 모델"))
def test_nnff_model_alert_remains_renderable_and_serializable(monkeypatch, model_name):
  def get_name(key):
    assert key == "NNFFModelName"
    return model_name

  monkeypatch.setattr(events, "Params", lambda: SimpleNamespace(get=get_name))
  alert = events.torque_nn_load_alert(
    car.CarParams.new_message(), car.CarState.new_message(), None, False, 100,
    log.LongitudinalPersonality.standard,
  )
  if model_name:
    assert alert.alert_text_1 == "NNFF Torque Controller loaded"
    assert alert.alert_text_2 == model_name
  else:
    assert alert.alert_text_1 == "NNFF Torque Controller not available"
    assert alert.alert_text_2 == "Donate logs to Twilsonco to get it added!"

  # Both actual consumers rejected the previous None detail.
  draw = ImageDraw.Draw(Image.new("RGB", (1, 1)))
  for value in (alert.alert_text_1, alert.alert_text_2):
    assert isinstance(value, str)
    draw.textbbox((0, 0), value)
  message = log.SelfdriveState.new_message(
    alertText1=alert.alert_text_1, alertText2=alert.alert_text_2,
  )
  with log.SelfdriveState.from_bytes(message.to_bytes()) as parsed:
    assert parsed.alertText1 == alert.alert_text_1
    assert parsed.alertText2 == alert.alert_text_2


@pytest.mark.parametrize("initial_state", (
  "disabled", "preEnabled", "enabled", "softDisabling", "overriding",
))
def test_received_steer_disengage_disables_control_and_retains_disengage_alert(initial_state):
  # Exercise an explicitly received event; this does not add an emitter.
  incoming = log.OnroadEvent.new_message(name=log.OnroadEvent.EventName.steerDisengage)
  received = events.Events()
  received.add_from_msg([incoming])
  assert received.contains(events.ET.USER_DISABLE)
  published = received.to_msg()
  assert len(published) == 1 and published[0].userDisable

  machine = StateMachine()
  state = log.SelfdriveState.OpenpilotState
  machine.state = getattr(state, initial_state)
  enabled, active = machine.update(received)
  assert machine.state == state.disabled
  assert not enabled and not active
  if initial_state != "disabled":
    assert events.ET.USER_DISABLE in machine.current_alert_types

  alerts = received.create_alerts([events.ET.USER_DISABLE])
  assert len(alerts) == 1
  assert alerts[0].event_type == events.ET.USER_DISABLE
  assert alerts[0].audible_alert == car.CarControl.HUDControl.AudibleAlert.disengage
