"""Reliable, low-cost preview sampling for Fleet Manager recordings."""

# New name invalidates cached previews captured from the startup frame.
PREVIEW_NAME = "preview_v2.gif"
PREVIEW_SEEK_TIMES = (20, 8, 0)


def preferred_preview_segment(qcamera_segments, fcamera_segments):
  """Use a warmed-up segment when possible; prefer low-cost qcamera."""
  for segments in (qcamera_segments, fcamera_segments):
    if segments:
      return next((segment for segment in segments if int(segment.rsplit("--", 1)[-1]) > 0), segments[0])
  return None


def preview_ffmpeg_command(source, output, seek_at):
  """Decode a representative frame rather than the dark startup frame."""
  raw_hevc = source.endswith(".hevc")
  command = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-threads", "1"]
  if raw_hevc:
    command += ["-f", "hevc", "-r", "20"]
  command += ["-i", source]
  if seek_at:
    # Output-side seek is reliable even when MPEG-TS lacks nearby keyframes.
    command += ["-ss", str(seek_at)]
  command += ["-an", "-vf", "scale=480:-2", "-frames:v", "1", "-y", output]
  return command
