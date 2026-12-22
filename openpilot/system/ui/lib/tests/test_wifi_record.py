"""The Wi-Fi record tells when a saved network came into range and on which channel, without naming it."""
from collections import deque
from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from jeepney.low_level import HeaderFields, MessageType

from openpilot.system.ui.lib import wifi_record
from openpilot.system.ui.lib.networkmanager import NMDeviceState
from openpilot.system.ui.lib.wifi_manager import AccessPoint, ConnectStatus, WifiManager, WifiState
from openpilot.system.ui.lib.wifi_record import MAX_BYTES, MAX_LINES, WifiRecord, channel_name, read_record


@pytest.fixture
def clock(monkeypatch, tmp_path):
  now = SimpleNamespace(value=40.)
  monkeypatch.setattr(wifi_record, 'record_path', lambda: str(tmp_path / 'wifi_record.txt'))
  monkeypatch.setattr(wifi_record, '_uptime', lambda: now.value)
  monkeypatch.setattr(wifi_record, '_boot_id', lambda: 'ab12')
  monkeypatch.setattr(wifi_record, 'system_time_valid', lambda: False)
  return now


def ap(ssid, frequency, strength=50):
  return AccessPoint(ssid, 'aa:bb:cc:dd:ee:ff', strength, 0, 0, 0, '/ap', frequency)


def test_channels():
  assert [channel_name(f) for f in (2412, 2462, 2472, 2484, 5180, 5500, 5745, 5825, 5955, 0)] == \
         ['1', '11', '13', '14', '36', '100', '149', '165', '5955MHz', '?']


def test_a_boot_that_misses_the_hotspot_until_it_is_switched_off_and_on(clock):
  record, saved = WifiRecord(), ['Hotspot', 'Home']
  others = {'Cafe': [ap('Cafe', 2412), ap('Cafe', 5180)], 'Shop': [ap('Shop', 2412)]}
  for clock.value in range(40, 130, 10):  # an unchanged list is written once a minute
    record.scan(others, [5500, 5500], saved)
  clock.value = 131
  record.scan(others | {'Hotspot': [ap('Hotspot', 5745, 80), ap('Hotspot', 2437, 40)]}, [], saved)
  clock.value = 133
  record.connected('Hotspot', 5745, saved)
  clock.value = 900
  record.state(NMDeviceState.FAILED, NMDeviceState.ACTIVATED, 8)
  assert read_record().splitlines() == [
    '== boot ab12 ==',
    '+40s not connected: no saved network in range (of 2 saved); channels 1x2 36; without a name 100x2',
    '+100s not connected: no saved network in range (of 2 saved); channels 1x2 36; without a name 100x2',
    '+131s not connected: saved 2 on channel 149 at 80% in range (of 2 saved); channels 1x2 6 36 149; without a name none',
    '+133s connected: saved 2 on channel 149; no saved network in range until +120s',
    '+900s connection ended: state 120, reason 8',
  ]


def test_no_names_or_addresses(clock):
  record = WifiRecord()
  record.scan({'Hotspot': [ap('Hotspot', 5745)], 'Cafe': [ap('Cafe', 2412)]}, [], ['Hotspot'])
  record.connected('Hotspot', 5745, ['Hotspot'])
  record.connected('Cafe', 2412, ['Hotspot'])
  text = read_record()
  assert not any(secret in text for secret in ('Hotspot', 'Cafe', 'aa:bb'))


def test_only_failures_and_lost_connections_are_states(clock):
  record = WifiRecord()
  record.state(NMDeviceState.PREPARE, NMDeviceState.DISCONNECTED, 0)
  record.state(NMDeviceState.DISCONNECTED, NMDeviceState.FAILED, 0)
  assert read_record() == ''
  record.state(NMDeviceState.FAILED, NMDeviceState.CONFIG, 7)
  assert read_record().endswith('+40s connection failed: from state 50, reason 7\n')


def test_size_is_limited(clock):
  path = wifi_record.record_path()
  with open(path, 'w') as f:
    f.write('old line\n' * MAX_BYTES)
  record = WifiRecord()
  for _ in range(2 * MAX_LINES):
    record.state(NMDeviceState.FAILED, NMDeviceState.CONFIG, 7)
  lines = read_record().splitlines()
  assert len(read_record()) < MAX_BYTES and lines[0] == 'old line'
  assert lines.count('+40s connection failed: from state 50, reason 7') == MAX_LINES and lines[-1].startswith('(no more lines')


def test_a_full_disk_does_not_stop_wifi(clock, monkeypatch):
  monkeypatch.setattr(wifi_record, 'record_path', lambda: '/nonexistent/wifi_record.txt')
  record = WifiRecord()
  record.scan({}, [], [])
  record.connected('Hotspot', 5745, ['Hotspot'])
  record.state(NMDeviceState.FAILED, NMDeviceState.CONFIG, 7)
  assert read_record() == ''


class Device:
  """NetworkManager's answers about the access points; a failed request is None."""

  def __init__(self, active='/ap/1'):
    self.active, self.requests = active, 0
    self.aps = {'/ap/1': (b'Hotspot', 5745), '/ap/2': (b'', 5500), '/ap/3': (b'Cafe', 2412)}
    self.wm = wm = WifiManager.__new__(WifiManager)
    wm._exit = True
    wm._wifi_device, wm._tethering_ssid, wm._connections = '/wlan0', 'weedle-1234', {'Hotspot': '/1', 'weedle-1234': '/2'}
    wm._router_main = SimpleNamespace(send_and_get_reply=self.reply)
    wm._recorded_ssid, wm._wifi_state, self.connected = None, WifiState(), []
    wm._record = SimpleNamespace(connected=lambda *args: self.connected.append(args))

  def reply(self, msg):
    self.requests += 1
    path, member = msg.header.fields[HeaderFields.path], msg.header.fields[HeaderFields.member]
    if path == '/wlan0':
      body = {'AccessPoints': ('ao', list(self.aps))} if member == 'GetAll' else ('o', self.active)
    elif member == 'Get':
      body = ('u', self.aps[path][1])
    else:
      body = {'Ssid': ('ay', self.aps[path][0]), 'HwAddress': ('s', 'aa:bb'), 'Strength': ('y', 60), 'Flags': ('u', 0),
              'WpaFlags': ('u', 0), 'RsnFlags': ('u', 0), 'Frequency': ('u', self.aps[path][1])}
    kind = MessageType.error if self.active is None else MessageType.method_return
    return SimpleNamespace(header=SimpleNamespace(message_type=kind), body=(body,))


def test_list_keeps_the_channels_and_the_access_points_without_a_name():
  device = Device()
  aps = device.wm._get_access_points()
  assert {ssid: [a.frequency for a in found] for ssid, found in aps.items()} == {'Hotspot': [5745], 'Cafe': [2412]}
  assert device.wm._hidden_frequencies == [5500]


@pytest.mark.parametrize('active, frequency', [('/ap/1', 5745), ('/', 0), (None, 0)])
def test_a_connection_is_recorded_once(active, frequency):
  device = Device(active)
  wm = device.wm
  wm._record_connection()
  assert device.requests == 0  # not connected
  wm._wifi_state = WifiState('Hotspot', ConnectStatus.CONNECTED)
  wm._record_connection()
  requests = device.requests
  wm._record_connection()
  assert device.connected == [('Hotspot', frequency, ['Hotspot'])] and device.requests == requests
  wm._wifi_state = WifiState('Hotspot', ConnectStatus.CONNECTING)
  wm._record_connection()
  wm._wifi_state = WifiState('Hotspot', ConnectStatus.CONNECTED)
  wm._record_connection()
  assert len(device.connected) == 2


def test_our_own_hotspot_is_not_recorded():
  device = Device()
  device.wm._wifi_state = WifiState('weedle-1234', ConnectStatus.CONNECTED)
  device.wm._record_connection()
  assert device.connected == [] and device.requests == 0


def test_states_reach_the_record_before_they_are_handled():
  device, seen = Device(), []
  wm, queues = device.wm, []

  def recv_messages(timeout):
    if wm._exit:
      pytest.fail('read again after the end')
    queues[0].append(SimpleNamespace(body=(NMDeviceState.FAILED, NMDeviceState.ACTIVATED, 8)))
    wm._exit = True

  def message_filter(rule, bufsize):
    queues.append(deque(maxlen=bufsize))
    return nullcontext(queues[-1])

  wm._exit = False
  wm._conn_monitor = SimpleNamespace(send_and_get_reply=lambda msg: None, filter=message_filter, recv_messages=recv_messages)
  wm._record.state = lambda *args: seen.append(('record', *args))
  wm._handle_state_change = lambda *args: seen.append(('handle', *args))
  wm._monitor_state()
  change = (NMDeviceState.FAILED, NMDeviceState.ACTIVATED, 8)
  assert seen == [('record', *change), ('handle', *change)]
