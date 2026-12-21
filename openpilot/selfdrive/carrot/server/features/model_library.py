"""Driving model choice for the Tools page: Scarab / K-model Nav / CD210 or a downloaded sunnypilot model.

ms-xy1.0 has no eGPU or Jetson, so this replaces the former /api/egpu/model
routes. A saved choice applies from the next boot; the running model never changes.
The choice list and its rules live in openpilot/sunnypilot/models/selection.py, shared with the device settings.
"""
from __future__ import annotations

import asyncio
from typing import Any

from aiohttp import web

from openpilot.common import big_model_catalog as catalog
from openpilot.common.params import Params
from openpilot.sunnypilot.models import selection


def library_status() -> dict[str, Any]:
  models = selection.status(Params())
  return {
    'internal': models['effective_name'],
    'internal_models': catalog.INTERNAL,
    'internal_noo': list(catalog.INTERNAL_NOO),
    'internal_effective': models['effective'],
    'internal_selected': models['pending'],
    'internal_failed': models['failed'],
    'models': models,
  }


async def api_status(_request: web.Request) -> web.Response:
  return web.json_response({'ok': True, 'library': await asyncio.to_thread(library_status)})


async def api_library(request: web.Request) -> web.Response:
  try:
    body = await request.json()
    if not isinstance(body, dict) or set(body) != {'action', 'model'} or body['action'] != 'select_internal':
      raise ValueError('unknown model action')
    await asyncio.to_thread(selection.select, Params(), body['model'])
    return web.json_response({'ok': True, 'library': await asyncio.to_thread(library_status)})
  except (ValueError, OSError) as exc:
    return web.json_response({'ok': False, 'error': str(exc)}, status=409)


def register(app: web.Application) -> None:
  app.router.add_get("/api/model/library", api_status)
  app.router.add_post("/api/model/library", api_library)
