"""WifiManager connects to a saved network when NetworkManager has given up on it."""
from types import SimpleNamespace

import pytest
from jeepney.low_level import HeaderFields, MessageType

from openpilot.system.ui.lib import wifi_manager
from openpilot.system.ui.lib.networkmanager import NMDeviceState
from openpilot.system.ui.lib.wifi_manager import (RECONNECT_CHECK_SECONDS, RECONNECT_DELAY_SECONDS, AccessPoint, ConnectStatus,
                                                  WifiManager, WifiState)


class Wifi:
  """A WifiManager over a fake NetworkManager; step() advances the clock and runs the scanner's check."""

  def __init__(self, monkeypatch, saved, in_range):
    self.now, self.state, self.activated = 1000., NMDeviceState.DISCONNECTED, []
    self.settings = {f'/{ssid}': {'connection': {}} for ssid in saved}
    self.on_request = lambda: None
    monkeypatch.setattr(wifi_manager.time, 'monotonic', lambda: self.now)
    self.wm = wm = WifiManager.__new__(WifiManager)
    wm._exit = True
    wm._wifi_device, wm._wifi_state, wm._user_epoch = '/wlan0', WifiState(), 0
    wm._nm = wifi_manager.DBusAddress(wifi_manager.NM_PATH, bus_name=wifi_manager.NM, interface=wifi_manager.NM_IFACE)
    wm._router_main = SimpleNamespace(send_and_get_reply=self.reply)
    wm._connections = {ssid: f'/{ssid}' for ssid in saved}
    wm._tethering_ssid = 'weedle-1234'
    wm._last_reconnect_check, wm._idle_since, wm._reconnecting, wm._reconnect_tried = 0., None, False, set()
    self.scans = []
    wm._record, wm._hidden_frequencies = SimpleNamespace(scan=lambda *args: self.scans.append(args)), []
    wm._get_access_points = lambda: {ssid: [AccessPoint(ssid, '', strength, 0, 0, 0, '')] for ssid, strength in in_range.items()}
    wm._get_connection_settings = lambda path: self.settings[path]

  def reply(self, msg):
    self.on_request()
    if msg.header.fields[HeaderFields.member] == 'ActivateConnection':
      assert msg.body[1:] == ('/wlan0', '/')
      self.activated.append(msg.body[0])
      return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.method_return), body=('/active',))
    return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.method_return), body=(('u', self.state),))

  def step(self, seconds):
    end = self.now + seconds
    while self.now < end:
      self.now += .5
      self.wm._reconnect_saved_network()
    return self.activated


def test_saved_network_in_range_is_activated_after_the_delay(monkeypatch):
  wifi = Wifi(monkeypatch, ['Home'], {'Home': 40, 'Neighbour': 90})
  assert wifi.step(RECONNECT_DELAY_SECONDS - 1) == []  # NetworkManager's own turn
  assert wifi.step(2 * RECONNECT_CHECK_SECONDS) == ['/Home'] and wifi.wm._reconnecting
  assert wifi.wm._user_epoch == 0 and wifi.wm._wifi_state == WifiState()  # the signals update the state
  assert wifi.step(RECONNECT_DELAY_SECONDS + RECONNECT_CHECK_SECONDS) == ['/Home', '/Home']  # keeps trying


def test_every_list_goes_into_the_record_without_our_own_hotspot(monkeypatch):
  wifi = Wifi(monkeypatch, ['Home', 'weedle-1234'], {'Neighbour': 90})
  wifi.wm._hidden_frequencies = [5745]
  assert wifi.step(RECONNECT_DELAY_SECONDS + RECONNECT_CHECK_SECONDS) == []
  aps, hidden, saved = wifi.scans[0]
  assert list(aps) == ['Neighbour'] and hidden == [5745] and saved == ['Home']


def test_no_record_when_networkmanager_gives_no_list(monkeypatch):
  wifi = Wifi(monkeypatch, ['Home'], {})
  wifi.wm._get_access_points = lambda: None
  assert wifi.step(60) == [] and wifi.scans == []


def test_strongest_first_then_the_others(monkeypatch):
  wifi = Wifi(monkeypatch, ['Weak', 'Strong', 'Away'], {'Weak': 30, 'Strong': 80})
  wifi.step(4 * (RECONNECT_DELAY_SECONDS + RECONNECT_CHECK_SECONDS))
  assert wifi.activated[:4] == ['/Strong', '/Weak', '/Strong', '/Weak']


def test_hotspot_and_networks_without_autoconnect_are_left_alone(monkeypatch):
  wifi = Wifi(monkeypatch, ['weedle-1234', 'Manual'], {'weedle-1234': 100, 'Manual': 90})
  wifi.settings['/Manual'] = {'connection': {'autoconnect': ('b', False)}}
  assert wifi.step(60) == []


@pytest.mark.parametrize('state', [NMDeviceState.ACTIVATED, NMDeviceState.PREPARE, NMDeviceState.CONFIG, NMDeviceState.NEED_AUTH,
                                   NMDeviceState.IP_CONFIG, NMDeviceState.UNAVAILABLE, NMDeviceState.DEACTIVATING])
def test_nothing_is_started_while_the_device_is_busy(monkeypatch, state):
  wifi = Wifi(monkeypatch, ['Home'], {'Home': 40})
  wifi.state = state
  assert wifi.step(60) == []
  wifi.state = NMDeviceState.DISCONNECTED
  assert wifi.step(RECONNECT_DELAY_SECONDS - 1) == []  # the delay starts over


def test_no_requests_while_connected(monkeypatch):
  wifi = Wifi(monkeypatch, ['Home'], {'Home': 40})
  wifi.wm._wifi_state = WifiState(ssid='Home', status=ConnectStatus.CONNECTED)
  wifi.on_request = lambda: pytest.fail('request while connected')
  assert wifi.step(60) == []


def test_a_choice_by_the_user_wins(monkeypatch):
  wifi = Wifi(monkeypatch, ['Home', 'Work'], {'Home': 80, 'Work': 40})
  settings = wifi.wm._get_connection_settings

  def user_taps(path):
    wifi.wm._set_connecting('Work')
    return settings(path)
  wifi.wm._get_connection_settings = user_taps
  assert wifi.step(RECONNECT_DELAY_SECONDS + RECONNECT_CHECK_SECONDS) == []
