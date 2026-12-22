import asyncio
import json

import pytest

from openpilot.selfdrive.carrot.bluetooth import remote_status as module
from openpilot.selfdrive.ui.carrot_hud import remote_battery

A, B = '00:11:22:33:44:55', '00:11:22:33:44:66'


def device(address, connected=True, battery=None):
  return {'address': address, 'connected': connected, 'battery': battery}


@pytest.mark.parametrize('addresses, known, expected', [
  (set(), [device(A, battery=80)], None),                     # a phone or OBD dongle has no input device
  ({A}, [device(A, connected=False, battery=80)], None),      # BlueZ may keep the input device after a disconnect
  ({A}, [], None),
  ({A}, [device(A)], {'battery': None}),
  ({A}, [device(A.lower(), battery=0)], {'battery': 0}),
  ({A, B}, [device(A, battery=80), device(B, battery=15)], {'battery': 15}),
  ({A, B}, [device(A, battery=80), device(B)], {'battery': 80}),
  ({A, B}, [device(A, battery=80), device(B, connected=False, battery=5), device(None, battery=1)], {'battery': 80}),
])
def test_only_connected_input_devices_count(addresses, known, expected):
  assert module.remote_status(addresses, known) == expected


def test_status_file_matches_the_screen_reader():
  assert module.STATUS == remote_battery.PATH
  assert remote_battery.MAX_AGE > 2 * module.INTERVAL


class Client:
  def __init__(self, replies):
    self.replies, self.asked, self.closed = replies, 0, 0

  async def snapshot(self):
    self.asked += 1
    reply = self.replies.pop(0)
    if isinstance(reply, Exception):
      raise reply
    return {'devices': reply}

  async def close(self):
    self.closed += 1


def test_file_follows_the_remote_and_bluez_stays_alone_without_one(tmp_path, monkeypatch):
  path = tmp_path / 'remote.json'
  nodes = {}
  monkeypatch.setattr(module, 'devices', lambda: dict(nodes))
  client = Client([[device(A, battery=42)], [device(A, connected=False)], [device(A)]])

  def step():
    asyncio.run(module.refresh(client, path))
    return json.loads(path.read_text()) if path.exists() else None

  assert step() is None and client.asked == 0
  nodes['/dev/input/event9'] = (A, 'Test remote')
  record = step()
  assert record['battery'] == 42
  assert set(record) == {'time', 'battery'}  # no name or address
  assert remote_battery.read_remote(record['time'] + 1, path) == (True, 42)
  assert step() is None  # disconnected, input device still there
  assert step()['battery'] is None
  nodes.clear()
  assert step() is None and client.asked == 3


def test_loop_survives_bluez_errors_and_cleans_up(tmp_path, monkeypatch):
  path = tmp_path / 'remote.json'
  client = Client([[device(A, battery=42)], OSError('bus lost'), TimeoutError(), [device(A, battery=41)]])
  monkeypatch.setattr(module, 'Bluez', lambda: client)
  monkeypatch.setattr(module, 'devices', lambda: {'/dev/input/event9': (A, 'Test remote')})
  seen = []

  async def sleep(_seconds):
    seen.append(json.loads(path.read_text())['battery'])
    if len(seen) == 4:
      raise asyncio.CancelledError
  monkeypatch.setattr(module.asyncio, 'sleep', sleep)
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(module.run(path))
  assert seen == [42, 42, 42, 41]  # a failed round keeps the last record; the screen ages it out
  assert client.closed == 3  # after each error and at the end
  assert not path.exists()


def test_web_server_publishes_while_it_runs(monkeypatch):
  from aiohttp import web
  from openpilot.selfdrive.carrot.server.features import bluetooth as feature
  events = []

  async def publish():
    events.append('start')
    try:
      await asyncio.Event().wait()
    finally:
      events.append('stop')
  monkeypatch.setattr(feature, 'publish_remote_status', publish)

  async def run():
    app = web.Application()
    feature.register(app)
    runner = web.AppRunner(app)
    await runner.setup()
    await asyncio.sleep(0)
    assert events == ['start']
    await runner.cleanup()
  asyncio.run(run())
  assert events == ['start', 'stop']
