"""Tells the driving screen that a Bluetooth remote is connected and how full its battery is.

The web server runs this next to its other BlueZ client; the input daemon never waits on D-Bus. BlueZ is asked only
while a Bluetooth input device exists, so a device with the radio off never starts it.
"""
import asyncio
import time

from .bluez import Bluez
from .daemon import devices
from .model import RUNTIME, atomic_json

STATUS = RUNTIME / 'remote.json'  # present only while a remote is connected; no name or address in it
INTERVAL = 3.0


def remote_status(addresses, known):
  """None without a connected remote, else its battery; the lowest one if there are several."""
  remotes = [d for d in known if d['connected'] and (d['address'] or '').upper() in addresses]
  if not remotes:
    return None
  levels = [d['battery'] for d in remotes if d['battery'] is not None]
  return {'battery': int(min(levels)) if levels else None}


async def refresh(client, path=STATUS):
  addresses = {mac for mac, _name in devices().values()}
  status = remote_status(addresses, (await client.snapshot())['devices']) if addresses else None
  if status is None:
    path.unlink(missing_ok=True)
  else:
    atomic_json(path, {'time': time.monotonic(), **status})


async def run(path=STATUS):
  client = Bluez()
  try:
    while True:
      try:
        await refresh(client, path)
      except Exception:
        await client.close()  # reconnects on the next round; the screen drops a record that is not renewed
      await asyncio.sleep(INTERVAL)
  finally:
    await client.close()
    path.unlink(missing_ok=True)
