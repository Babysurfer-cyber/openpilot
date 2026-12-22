from types import SimpleNamespace

import pytest

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui import ui_state as module


@pytest.fixture
def device(monkeypatch):
  clock = SimpleNamespace(now=100.0)
  monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: clock.now))
  monkeypatch.setattr(module, "gui_app", SimpleNamespace(target_fps=20, big_ui=lambda: True, mouse_events=[]))
  state = SimpleNamespace(started=False, light_sensor=100.0, show_brightness_ratio=0.5, ignition=True, sm={})
  monkeypatch.setattr(module, "ui_state", state)
  device = object.__new__(module.Device)
  device.__dict__.update(_ignition=True, _interaction_time=0.0, _override_interactive_timeout=None, _prev_timed_out=True,
                         _interactive_timeout_callbacks=[], _awake=True, _offroad_brightness=50, _last_brightness=0,
                         _brightness_filter=FirstOrderFilter(50, 0.0, 0.05), _full_brightness_until=0.0,
                         _brightness_thread=SimpleNamespace(is_alive=lambda: True))

  def level(after=0.0, touch=False):
    clock.now += after
    module.gui_app.mouse_events = [SimpleNamespace(left_down=True)] if touch else []
    device._update_wakefulness()
    device._update_brightness()
    return round(device._brightness_filter.x)
  return SimpleNamespace(level=level, state=state)


def test_ratio_applies_ten_seconds_after_the_start_and_five_after_a_touch(device):
  assert device.level() == 50  # offroad
  device.state.started = True
  assert device.level(after=9.9) == 100
  assert device.level(after=0.2) == 50
  assert device.level(touch=True) == 100
  assert device.level(after=4.9) == 100
  assert device.level(after=0.2) == 50


def test_touch_does_not_shorten_the_start_period(device):
  device.level()
  device.state.started = True
  assert device.level(after=1.0, touch=True) == 100
  assert device.level(after=8.0) == 100
