"""Connected Bluetooth remote and its battery, as written by selfdrive/carrot/bluetooth/remote_status.py."""
import json
from pathlib import Path

PATH = Path('/dev/shm/carrot-bluetooth/remote.json')
READ_INTERVAL = 0.5
MAX_AGE = 12.0  # the writer renews it every 3 s and may wait 10 s for BlueZ
LOW = 20
CRITICAL = 10


def read_remote(now: float, path: Path = PATH) -> tuple[bool, int | None]:
  """(connected, battery percent); the percent is None for a remote that does not report it."""
  try:
    with path.open('rb') as stream:
      record = json.loads(stream.read(256))
    if not 0 <= now - record['time'] <= MAX_AGE:
      return False, None
    battery = record['battery']
    return True, None if battery is None else max(0, min(100, int(battery)))
  except (OSError, KeyError, ValueError, TypeError):
    return False, None


class RemoteBattery:
  def __init__(self, path: Path = PATH):
    self._path = path
    self._next_read = 0.0
    self.connected = False
    self.battery: int | None = None

  def update(self, now: float) -> None:
    if now >= self._next_read:
      self._next_read = now + READ_INTERVAL
      self.connected, self.battery = read_remote(now, self._path)

  def key(self) -> tuple[bool, int | None]:
    return self.connected, self.battery
