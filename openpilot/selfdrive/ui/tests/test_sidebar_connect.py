"""The sidebar's connect box shows the network connection and opens the network settings."""
import time
from pathlib import Path

import pyray as rl
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ui.layouts.sidebar import CONNECT_BOX, HOME_BTN, SETTINGS_BTN, Colors, MetricData, Sidebar


def connect_status(network, last_ping=0):
  sidebar = Sidebar.__new__(Sidebar)
  sidebar._connect_status = MetricData("CONNECT", "OFFLINE", Colors.WARNING)
  state = log.DeviceState.new_message(networkType=network, lastAthenaPingTime=last_ping).as_reader()
  sidebar._update_connection_status(state)
  return sidebar._connect_status.value, sidebar._connect_status.color


@pytest.mark.parametrize("network, expected", [
  ("none", ("OFFLINE", Colors.WARNING)),
  ("wifi", ("ONLINE", Colors.GOOD)),
  ("cell4G", ("ONLINE", Colors.GOOD)),
])
def test_the_box_follows_the_network_without_comma_connect(monkeypatch, network, expected):
  monkeypatch.delenv("COMMA_CONNECT_ENABLED", raising=False)
  assert connect_status(network) == expected


def test_the_box_follows_the_athena_ping_with_comma_connect(monkeypatch):
  monkeypatch.setenv("COMMA_CONNECT_ENABLED", "1")
  assert connect_status("wifi") == ("OFFLINE", Colors.WARNING)
  assert connect_status("wifi", time.monotonic_ns()) == ("ONLINE", Colors.GOOD)
  assert connect_status("wifi", 1) == ("ERROR", Colors.DANGER)


def test_a_tap_on_the_box_opens_the_network_settings():
  sidebar, taps = Sidebar.__new__(Sidebar), []
  sidebar._recording_audio = False
  sidebar.set_callbacks(on_settings=lambda: taps.append("settings"), on_carrot_web=lambda: taps.append("web"),
                        on_connect=lambda: taps.append("network"))
  for box in (SETTINGS_BTN, CONNECT_BOX, HOME_BTN):
    sidebar._handle_mouse_release(rl.Vector2(box.x + box.width / 2, box.y + box.height / 2))
  sidebar._handle_mouse_release(rl.Vector2(CONNECT_BOX.x + 10, CONNECT_BOX.y - 10))  # between the boxes
  assert taps == ["settings", "network", "web"]

  main = (Path(__file__).parents[1] / "layouts" / "main.py").read_text()
  assert "on_connect=lambda: self.open_settings(PanelType.NETWORK)" in main
