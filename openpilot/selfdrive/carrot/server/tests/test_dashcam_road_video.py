import asyncio
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
from types import SimpleNamespace

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from openpilot.selfdrive.carrot.server.features.dashcam import catalog, ffmpeg, paths, routes


ROUTE = "00000001--0123456789"


@pytest.fixture
def recordings(tmp_path, monkeypatch):
  root = tmp_path / "realdata"
  root.mkdir()
  for module in (catalog, paths, routes):
    monkeypatch.setattr(module, "DASHCAM_ROOT", str(root))
  monkeypatch.setattr(paths, "DASHCAM_CACHE_DIR", str(tmp_path / "cache"))
  ffmpeg_runs = []

  def run_ffmpeg(args, timeout=90.0):
    ffmpeg_runs.append(args)
    source = Path(args[args.index("-i") + 1])
    Path(args[-1]).write_bytes(b"mp4:" + source.read_bytes())
    return SimpleNamespace(returncode=0)

  monkeypatch.setattr(ffmpeg, "run_ffmpeg", run_ffmpeg)

  def add(index, **files):
    folder = root / f"{ROUTE}--{index}"
    folder.mkdir()
    for name, data in files.items():
      (folder / name).write_bytes(data)
    return folder.name

  add.ffmpeg_runs = ffmpeg_runs
  add.cache = tmp_path / "cache" / "road"
  return add


def test_the_recorded_video_is_copied_not_encoded_again(recordings):
  segment = recordings(0, **{"fcamera.hevc": b"hevc"})
  assert Path(ffmpeg.road_video(segment)).read_bytes() == b"mp4:hevc"

  args = recordings.ffmpeg_runs[0]
  assert args[args.index("-c") + 1] == "copy"
  assert args[args.index("-framerate") + 1] == "20"
  assert args[args.index("-tag:v") + 1] == "hvc1"  # Apple devices do not play hev1
  assert args[args.index("-movflags") + 1] == "+faststart"


def test_requests_at_the_same_time_make_the_file_once(recordings):
  segment = recordings(0, **{"fcamera.hevc": b"hevc"})
  with ThreadPoolExecutor(4) as pool:
    assert len(set(pool.map(ffmpeg.road_video, [segment] * 8))) == 1
  assert len(recordings.ffmpeg_runs) == 1


def test_only_the_last_watched_segments_stay_on_the_device(recordings):
  segments = [recordings(i, **{"fcamera.hevc": bytes([i])}) for i in range(ffmpeg.ROAD_VIDEO_CACHE_SEGMENTS + 2)]
  outputs = []
  for age, segment in enumerate(segments[:-1]):
    outputs.append(Path(ffmpeg.road_video(segment)))
    os.utime(outputs[-1], (1000 + age, 1000 + age))
  # The oldest one that is still there gets watched again, so the next one has to go.
  assert not outputs[0].exists()
  ffmpeg.road_video(segments[1])
  ffmpeg.road_video(segments[-1])
  assert outputs[1].exists() and not outputs[2].exists()
  assert len(list(recordings.cache.iterdir())) == ffmpeg.ROAD_VIDEO_CACHE_SEGMENTS


def test_a_failed_copy_leaves_nothing_behind(recordings, monkeypatch):
  segment = recordings(0, **{"fcamera.hevc": b"hevc"})

  def fail(args, timeout=90.0):
    Path(args[-1]).write_bytes(b"half")
    return SimpleNamespace(returncode=1)

  monkeypatch.setattr(ffmpeg, "run_ffmpeg", fail)
  with pytest.raises(web.HTTPInternalServerError):
    ffmpeg.road_video(segment)
  assert list(recordings.cache.iterdir()) == []


@pytest.mark.parametrize("files", [
  {"qcamera.ts": b"ts"},
  {"fcamera.hevc": b""},
  {"fcamera.hevc": b"hevc", "fcamera.hevc.lock": b""},
])
def test_a_missing_or_unfinished_recording_is_not_offered(recordings, files):
  segment = recordings(0, **{"qcamera.ts": b"ts", "rlog.zst": b"log", **files})
  with pytest.raises(web.HTTPNotFound):
    ffmpeg.road_video(segment)
  assert routes.client_replay_source_description(segment)["video"]["roadUrl"] is None


def test_the_players_can_ask_for_either_camera(recordings):
  segment = recordings(0, **{"qcamera.mp4": b"qcamera", "fcamera.hevc": b"hevc", "rlog.zst": b"log"})

  async def exercise():
    app = web.Application()
    routes.register(app)
    async with TestClient(TestServer(app)) as client:
      video = (await (await client.get(f"/api/dashcam/replay-source/{segment}")).json())["video"]
      road = await client.get(video["roadUrl"], headers={"Range": "bytes=4-7"})
      assert road.status == 206 and road.content_type == "video/mp4"
      assert await road.read() == b"hevc"
      assert await (await client.get(video["mp4Url"])).read() == b"qcamera"

  asyncio.run(exercise())
