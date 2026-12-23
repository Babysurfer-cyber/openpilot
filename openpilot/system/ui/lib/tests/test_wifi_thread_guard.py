"""A failed D-Bus request must not end the monitor or scanner thread: nothing restarts them."""
from collections import deque
from contextlib import nullcontext
from types import SimpleNamespace

from openpilot.system.ui.lib import wifi_manager
from openpilot.system.ui.lib.wifi_manager import NM_WIRELESS_IFACE, ConnectStatus, WifiManager, WifiState


def test_scanner_keeps_running_after_a_failed_scan(mocker):
  wm = WifiManager.__new__(WifiManager)
  wm._exit, wm._active, wm._last_network_scan = False, True, 0.0
  wm._wifi_state = WifiState(status=ConnectStatus.DISCONNECTED)
  wm._request_scan = mocker.MagicMock(side_effect=OSError("D-Bus closed"))
  wm._reconnect_saved_network = mocker.MagicMock()
  wm._record_connection = mocker.MagicMock()
  clock = iter(range(1000, 100000, 1000))
  mocker.patch.object(wifi_manager.time, "monotonic", side_effect=lambda: float(next(clock)))

  def sleep(_seconds):
    wm._exit = wm._request_scan.call_count >= 3
  mocker.patch.object(wifi_manager.time, "sleep", side_effect=sleep)
  wm._network_scanner()
  assert wm._request_scan.call_count == 3
  assert wm._reconnect_saved_network.call_count == 3


def test_monitor_handles_every_signal_although_each_handler_fails():
  seen, queues = [], []
  wm = WifiManager.__new__(WifiManager)
  wm._exit, wm._wifi_device = False, "/device"

  def failing(name):
    def handler(*args):
      seen.append((name, *args))
      raise RuntimeError(name)
    return handler

  def recv_messages(timeout):
    state, added, removed, props = queues
    state.append(SimpleNamespace(body=(100, 70, 0)))
    added.append(SimpleNamespace(body=("/new",)))
    removed.append(SimpleNamespace(body=("/old",)))
    props.append(SimpleNamespace(body=(NM_WIRELESS_IFACE, {"LastScan": 1}, [])))
    wm._exit = len(seen) > 0  # one more round after the first set of errors

  def message_filter(_rule, bufsize):
    queues.append(deque(maxlen=bufsize))
    return nullcontext(queues[-1])

  wm._conn_monitor = SimpleNamespace(send_and_get_reply=lambda _msg: None, filter=message_filter, recv_messages=recv_messages)
  wm._record = SimpleNamespace(state=failing("record"))
  wm._connection_removed, wm._new_connection = failing("removed"), failing("new")
  wm._update_networks, wm._handle_state_change = failing("networks"), failing("state")
  wm._monitor_state()
  assert seen == 2 * [("removed", "/old"), ("new", "/new"), ("networks",), ("record", 100, 70, 0), ("state", 100, 70, 0)]
