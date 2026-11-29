"""Regression checks for Fleet Manager thumbnails without startup-black frames."""

from openpilot.selfdrive.frogpilot.fleetmanager.thumbnail import (
  PREVIEW_NAME, PREVIEW_SEEK_TIMES, preferred_preview_segment, preview_ffmpeg_command,
)


def test_preview_samples_early_in_first_segment():
  assert PREVIEW_NAME == "preview_v2.gif"
  assert PREVIEW_SEEK_TIMES == (5, 2, 0)
  assert preferred_preview_segment(["route--0", "route--1"], ["route--0"]) == "route--0"
  assert preferred_preview_segment([], ["route--4", "route--5"]) == "route--4"
  assert preferred_preview_segment([], []) is None


def test_qcamera_ffmpeg_seek_after_input():
  command = preview_ffmpeg_command("/logs/qcamera.ts", "/tmp/frame.gif", 5)
  assert command[command.index("-i") + 1] == "/logs/qcamera.ts"
  assert command[command.index("-ss") + 1] == "5"
  assert command.index("-ss") > command.index("-i")
  assert command[command.index("-frames:v") + 1] == "1"
  assert command[-1] == "/tmp/frame.gif"


def test_raw_fcamera_uses_hevc_input():
  command = preview_ffmpeg_command("/logs/fcamera.hevc", "/tmp/frame.gif", 2)
  assert command[command.index("-f") + 1] == "hevc"
  assert command[command.index("-r") + 1] == "20"


def test_first_frame_fallback_omits_seek():
  command = preview_ffmpeg_command("/logs/qcamera.ts", "/tmp/frame.gif", 0)
  assert "-ss" not in command
