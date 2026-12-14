"""Local Carrot settings, backed by this branch's catalog and native Params."""
import asyncio
import json
from pathlib import Path

from aiohttp import web

from . import core

WRITE_LOCK = web.AppKey('carrot_settings_lock', asyncio.Lock)


def offroad():
  try:
    params = core.Params()
    return params.get_bool('IsOffroad') and not params.get_bool('IsOnroad')
  except Exception:
    return False


def guard(request):
  if (request.headers.get('Origin') != f'{request.scheme}://{request.host}'
      or request.headers.get('Sec-Fetch-Site', 'same-origin') != 'same-origin'):
    raise web.HTTPForbidden(text='같은 주소에서 열린 콤마 웹 화면을 이용하세요.')
  if request.content_type != 'application/json':
    raise web.HTTPUnsupportedMediaType(text='JSON required')
  if not offroad():
    raise web.HTTPConflict(text='시동을 끄고 콤마가 오프로드 상태일 때 변경할 수 있습니다.')


async def body(request):
  guard(request)
  if request.content_length is None or request.content_length > 32768:
    raise web.HTTPRequestEntityTooLarge(max_size=32768, actual_size=request.content_length or 0)
  try:
    data = json.loads(await request.read())
    if not isinstance(data, dict):
      raise ValueError
    return data
  except (RecursionError, ValueError) as exc:
    raise web.HTTPBadRequest(text='잘못된 요청입니다.') from exc


def value(params, item):
  stored = params.get(item['name'])
  return int(item['default'] if stored is None else stored)


def snapshot():
  _, _, items, _ = core._get_settings_cached()
  params = core.Params() if core.HAS_PARAMS else None
  values = {}
  if params:
    for name, item in items.items():
      try:
        values[name] = value(params, item)
      except Exception:  # Includes UnknownKeyName if the installed Params binary is older than the catalog.
        continue
  return {'values': values, 'offroad': offroad(), 'fixed': sorted(core.FIXED_BLINKER_PROFILE_KEYS)}


async def current(request):
  return web.json_response(await asyncio.to_thread(snapshot), headers={'Cache-Control': 'no-store'})


def change(data):
  _, _, items, _ = core._get_settings_cached()
  name, new, old = (data.get(k) for k in ('name', 'value', 'previous'))
  item = items.get(name) if isinstance(name, str) else None
  if (not item or name in core.FIXED_BLINKER_PROFILE_KEYS or type(new) is not int or type(old) is not int
      or not item['min'] <= new <= item['max']):
    raise web.HTTPBadRequest(text='이 설정이나 값은 사용할 수 없습니다.')
  params = core.Params()
  kind = params.get_type(name)
  if kind not in (core.ParamKeyType.INT, core.ParamKeyType.BOOL) or (kind == core.ParamKeyType.BOOL and new not in (0, 1)):
    raise web.HTTPBadRequest(text='지원하지 않는 설정 형식입니다.')
  if not offroad() or value(params, item) != old:
    raise web.HTTPConflict(text='주행 상태 또는 설정값이 변경됐습니다. 다시 불러오세요.')
  if new != old:
    if kind == core.ParamKeyType.BOOL:
      params.put_bool(name, bool(new))
    else:
      params.put_int(name, new)
  if value(params, item) != new:
    raise web.HTTPConflict(text='저장 결과가 다릅니다. 다시 불러오세요.')
  return {'name': name, 'value': new}


async def save(request):
  data = await body(request)
  async with request.app[WRITE_LOCK]:
    guard(request)
    return web.json_response(await asyncio.to_thread(change, data))


async def index(request):
  return web.FileResponse(Path(core.WEB_DIR) / 'carrot/index.html', headers={
    'Cache-Control': 'no-store', 'X-Frame-Options': 'DENY',
    'Content-Security-Policy': "default-src 'self'; frame-ancestors 'none'; base-uri 'none'; object-src 'none'",
  })


def register(app):
  app[WRITE_LOCK] = asyncio.Lock()
  for path in ('/carrot', '/carrot/', '/carrot/index.html'):
    app.router.add_get(path, index)
  app.router.add_get('/api/carrot/values', current)
  app.router.add_post('/api/carrot/setting', save)
