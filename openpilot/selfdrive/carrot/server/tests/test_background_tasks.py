import asyncio
import gc

import pytest

from openpilot.selfdrive.carrot.server.features.carrot_navi.client_hub import CarrotNaviClientHub
from openpilot.selfdrive.carrot.server.services.support_terminal import SupportTerminalManager


@pytest.mark.parametrize("owner_type", [CarrotNaviClientHub, SupportTerminalManager])
def test_background_task_is_kept_until_it_is_done(owner_type):
  owner = owner_type.__new__(owner_type)
  owner._background = set()
  done = []

  async def work(result):
    await asyncio.sleep(0)
    done.append(result)
    if result == "fails":
      raise RuntimeError(result)

  async def run():
    asyncio.get_running_loop().set_exception_handler(lambda *_args: None)
    owner._spawn(work("works"))
    owner._spawn(work("fails"))
    gc.collect()
    assert len(owner._background) == 2
    for _ in range(5):
      await asyncio.sleep(0)
    assert owner._background == set()

  asyncio.run(run())
  assert done == ["works", "fails"]
