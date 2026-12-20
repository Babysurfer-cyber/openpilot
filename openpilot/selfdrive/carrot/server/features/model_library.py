"""Internal driving model choice (Scarab / K-model Nav / CD210) for the Tools page.

ms-xy1.0 has no eGPU or Jetson, so this replaces the former /api/egpu/model
routes. A saved choice applies from the next boot; the running model never changes.
"""
from __future__ import annotations

import asyncio
from typing import Any

from aiohttp import web

from openpilot.common import big_model_catalog as catalog


def library_status() -> dict[str, Any]:
  effective, pending = catalog.internal_id(), catalog.internal_id(pending=True)
  boot = catalog.read_json(catalog.storage() / 'boot-selection.json')
  return {
    'internal': catalog.INTERNAL[effective],
    'internal_models': catalog.INTERNAL,
    'internal_noo': list(catalog.INTERNAL_NOO),
    'internal_effective': effective,
    'internal_selected': pending,
    'internal_failed': boot.get('boot') == catalog.boot_id() and boot.get('internal_failed') is True,
  }


async def api_status(_request: web.Request) -> web.Response:
  return web.json_response({'ok': True, 'library': await asyncio.to_thread(library_status)})


async def api_library(request: web.Request) -> web.Response:
  try:
    body = await request.json()
    if not isinstance(body, dict) or set(body) != {'action', 'model'} or body['action'] != 'select_internal':
      raise ValueError('unknown model action')
    await asyncio.to_thread(catalog.select_internal, body['model'])
    return web.json_response({'ok': True, 'library': await asyncio.to_thread(library_status)})
  except (ValueError, OSError) as exc:
    return web.json_response({'ok': False, 'error': str(exc)}, status=409)


def register(app: web.Application) -> None:
  app.router.add_get("/api/model/library", api_status)
  app.router.add_post("/api/model/library", api_library)
