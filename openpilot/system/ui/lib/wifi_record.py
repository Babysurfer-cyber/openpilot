"""Writes down when a saved network shows up after a boot and on which channel, to find out why one is missed.

The record has no network names, addresses or passwords: "saved 1" is the first of the saved names in alphabetical
order. Carrot Web adds the file to the tmux log it downloads.
"""
import datetime
import os
import threading
import time
from collections import Counter

from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import system_time_valid
from openpilot.system.hardware.hw import Paths
from openpilot.system.ui.lib.networkmanager import NMDeviceState

REPEAT_SECONDS = 60  # an unchanged list is written this often
MAX_LINES = 200  # per start of the UI
MAX_BYTES = 64 * 1024  # older lines go away at the next start


def record_path() -> str:
  return os.path.join(Paths.swaglog_root(), "wifi_record.txt")


def read_record() -> str:
  try:
    with open(record_path(), encoding='utf-8', errors='replace') as f:
      return f.read()
  except OSError:
    return ""


def channel_name(frequency: int) -> str:
  if frequency == 2484:
    return "14"
  if 2412 <= frequency <= 2472:
    return str((frequency - 2407) // 5)
  if 5160 <= frequency <= 5885:
    return str((frequency - 5000) // 5)
  return f"{frequency}MHz" if frequency else "?"


def channel_counts(frequencies) -> str:
  # "1x3 6 149x2": three access points on channel 1, one on 6, two on 149
  counts = Counter(frequencies)
  return " ".join(channel_name(f) + (f"x{counts[f]}" if counts[f] > 1 else "") for f in sorted(counts)) or "none"


def _uptime() -> float:
  return time.clock_gettime(time.CLOCK_BOOTTIME)


def _boot_id() -> str:
  try:
    with open('/proc/sys/kernel/random/boot_id') as f:
      return f.read()[:4]
  except OSError:
    return "?"


class WifiRecord:
  # Every method is safe to call from any thread and never raises: this must not get in the way of Wi-Fi.

  def __init__(self):
    self._lock = threading.Lock()
    self._lines = 0
    self._last_scan: tuple | None = None
    self._last_scan_time = 0.
    self._last_missing: float | None = None

  def scan(self, aps: dict, hidden: list[int], saved) -> None:
    """The access points in range while the device is not connected. hidden: frequencies of those without a name."""
    try:
      names = sorted(saved)
      found = {i: max(aps[name], key=lambda ap: ap.strength) for i, name in enumerate(names, 1) if name in aps}
      now = _uptime()
      if not found:
        self._last_missing = now
      if tuple(found) == self._last_scan and now - self._last_scan_time < REPEAT_SECONDS:
        return
      self._last_scan, self._last_scan_time = tuple(found), now
      in_range = ", ".join(f"saved {i} on channel {channel_name(ap.frequency)} at {ap.strength}%" for i, ap in found.items())
      channels = channel_counts(ap.frequency for ap_list in aps.values() for ap in ap_list)
      in_range = f"{in_range or 'no saved network'} in range (of {len(names)} saved)"
      self._write(f"not connected: {in_range}; channels {channels}; without a name {channel_counts(hidden)}")
    except Exception:
      cloudlog.exception("Failed to record a Wi-Fi scan")

  def connected(self, ssid: str, frequency: int, saved) -> None:
    try:
      names = sorted(saved)
      name = f"saved {names.index(ssid) + 1}" if ssid in names else "a new network"
      missing = "" if self._last_missing is None else f"; no saved network in range until +{self._last_missing:.0f}s"
      self._last_scan = self._last_missing = None
      self._write(f"connected: {name} on channel {channel_name(frequency)}{missing}")
    except Exception:
      cloudlog.exception("Failed to record a Wi-Fi connection")

  def state(self, new_state: int, prev_state: int, reason: int) -> None:
    """A state change of the Wi-Fi device. reason: NMDeviceStateReason"""
    try:
      if prev_state == NMDeviceState.ACTIVATED and new_state != NMDeviceState.ACTIVATED:
        self._write(f"connection ended: state {int(new_state)}, reason {int(reason)}")
      elif new_state == NMDeviceState.FAILED:
        self._write(f"connection failed: from state {int(prev_state)}, reason {int(reason)}")
    except Exception:
      cloudlog.exception("Failed to record a Wi-Fi state")

  def _write(self, line: str) -> None:
    with self._lock:
      if self._lines >= MAX_LINES:
        return
      path, text = record_path(), f"+{_uptime():.0f}s {line}\n"
      if self._lines == 0:
        self._trim(path)
        clock = datetime.datetime.now().strftime(' %Y-%m-%d %H:%M') if system_time_valid() else ""
        text = f"== boot {_boot_id()}{clock} ==\n{text}"
      self._lines += 1
      if self._lines == MAX_LINES:
        text += "(no more lines for this start)\n"
      with open(path, 'a', encoding='utf-8') as f:
        f.write(text)
    cloudlog.warning(f"Wi-Fi record: {line}")

  @staticmethod
  def _trim(path: str) -> None:
    if not os.path.exists(path) or os.path.getsize(path) <= MAX_BYTES:
      return
    with open(path, 'rb') as f:
      f.seek(-MAX_BYTES // 2, os.SEEK_END)
      rest = f.read()
    with open(path + '.tmp', 'wb') as f:
      f.write(rest[rest.index(b'\n') + 1:])
    os.replace(path + '.tmp', path)
