"""Carrot Web and legacy settings API integration with a temporary Params store."""
import asyncio
from pathlib import Path

from aiohttp.test_utils import TestClient, TestServer
import pytest

from openpilot.selfdrive.carrot.server import app_factory, core


@pytest.fixture
def web_setup(monkeypatch, tmp_path):
  params = core.Params(str(tmp_path / 'params'))
  params.put_bool('IsOffroad', True)
  params.put_bool('IsOnroad', False)
  params.put_int('AutoTurnControl', 1)
  catalog = Path(__file__).resolve().parents[2] / 'carrot_settings.json'
  monkeypatch.setattr(core, 'Params', lambda: params)
  monkeypatch.setattr(core, '_settings_cache', dict(core._settings_cache, path=str(catalog), data=None))
  app = app_factory.make_app()
  app.on_startup.remove(core.on_startup)
  app.on_cleanup.remove(core.on_cleanup)
  return app, params


def test_web_and_legacy_api_same_params_and_stale_writes(web_setup):
  app, params = web_setup

  async def run():
    async with TestClient(TestServer(app)) as client:
      page = await client.get('/carrot/')
      assert page.status == 200 and "frame-ancestors 'none'" in page.headers['Content-Security-Policy']
      assert (await client.get('/')).status == 200
      assert (await client.get('/carrot/settings.js')).status == 200
      values = await (await client.get('/api/carrot/values')).json()
      assert values['offroad'] and set(values['values']) == set(core._get_settings_cached()[2])
      url = '/api/carrot/setting'
      headers = {'Origin': str(client.make_url('/')).rstrip('/')}
      data = {'name': 'AutoTurnControl', 'previous': 1, 'value': 2}
      assert (await client.post(url, json=data, headers={'Origin': 'https://invalid.example'})).status == 403
      assert (await client.post(url, json=data, headers=headers)).status == 200
      legacy = await (await client.get('/api/params_bulk?names=AutoTurnControl')).json()
      assert int(legacy['values']['AutoTurnControl']) == 2
      assert (await client.post('/api/param_set', json={'name': 'AutoTurnControl', 'value': 3})).status == 200
      assert (await client.post(url, json=dict(data, previous=2), headers=headers)).status == 409
      assert params.get_int('AutoTurnControl') == 3
      for invalid in ({'value': 4}, {'value': False}, {'name': 'IsOffroad'}, {'name': 'CanfdBlinkerKickMode'}):
        assert (await client.post(url, json={**data, **invalid}, headers=headers)).status == 400
      params.put_bool('HumanLikeLaneChanges', False)
      toggle = {'name': 'HumanLikeLaneChanges', 'previous': 0, 'value': 1}
      assert (await client.post(url, json=toggle, headers=headers)).status == 200
      assert params.get_bool('HumanLikeLaneChanges')
      params.put_bool('IsOnroad', True)
      assert (await client.post(url, json=dict(data, previous=3), headers=headers)).status == 409
      assert params.get_int('AutoTurnControl') == 3

  asyncio.run(run())


@pytest.mark.parametrize(('offroad', 'onroad'), [(False, True), (False, False), (True, True)])
def test_settings_read_only_without_unambiguous_offroad_status(web_setup, offroad, onroad):
  app, params = web_setup
  params.put_bool('IsOffroad', offroad)
  params.put_bool('IsOnroad', onroad)

  async def run():
    async with TestClient(TestServer(app)) as client:
      values = await (await client.get('/api/carrot/values')).json()
      assert not values['offroad'] and values['values']['AutoTurnControl'] == 1
      headers = {'Origin': str(client.make_url('/')).rstrip('/')}
      data = {'name': 'AutoTurnControl', 'previous': 1, 'value': 2}
      assert (await client.post('/api/carrot/setting', json=data, headers=headers)).status == 409
      assert params.get_int('AutoTurnControl') == 1

  asyncio.run(run())
