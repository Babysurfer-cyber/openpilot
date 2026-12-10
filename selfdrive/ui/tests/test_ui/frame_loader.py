"""Validate the first video frame used by the screenshot fixture."""
import re
import subprocess


def _ffmpeg_version():
  try:
    result = subprocess.run(['ffmpeg', '-version'], check=True, stdout=subprocess.PIPE,
                            stderr=subprocess.DEVNULL, text=True, timeout=5)
    words = result.stdout.splitlines()[0].split()
    if words[:2] == ['ffmpeg', 'version'] and re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.+_~:-]*', words[2]):
      return words[2]
  except (OSError, subprocess.SubprocessError, IndexError):
    pass
  return 'unavailable'


def _gop_frame_mismatch(error):
  traceback = error.__traceback__
  while traceback is not None:
    frame = traceback.tb_frame
    if (frame.f_code.co_name == '_get_one'
        and frame.f_code.co_filename.replace('\\', '/').endswith('/framereader.py')):
      # Whitelist only these two numbers. Never dump paths, frame locals or
      # exception text, which may contain private route metadata.
      expected = frame.f_locals.get('num_frames')
      decoded = frame.f_locals.get('ret')
      if type(expected) is int and decoded is not None:
        actual = int(decoded.shape[0])
        if actual != expected:
          first_gop = frame.f_locals.get('num') == frame.f_locals.get('frame_b') == 0
          return expected, decoded, first_gop
    traceback = traceback.tb_next
  return None


def _decode_first_nv12(filename):
  from openpilot.tools.lib.filereader import FileReader

  with FileReader(filename) as video:
    return subprocess.check_output([
      'ffmpeg', '-v', 'error', '-xerror', '-threads', '1', '-f', 'hevc', '-i', 'pipe:0',
      '-frames:v', '1', '-threads', '1', '-f', 'rawvideo', '-pix_fmt', 'nv12', 'pipe:1',
    ], input=video.read(), stderr=subprocess.DEVNULL, timeout=60)


def load_ui_frame(frame_reader, filename, *, verify_first_frame=False):
  try:
    reader = frame_reader(filename)
    return reader.get(0, pix_fmt='nv12')[0]
  except AssertionError as error:
    try:
      mismatch = _gop_frame_mismatch(error)
      if mismatch is not None:
        expected, decoded, first_gop = mismatch
        actual = decoded.shape[0]
        print(f'UI fixture GOP frame count: expected={expected} actual={actual}; ffmpeg={_ffmpeg_version()}')
        # The screenshot needs frame zero. Cross-check it against an independent
        # sequential decode of the original stream before using the partial GOP.
        if verify_first_frame and first_gop and actual > 0 and reader.vid_fmt == 'hevc':
          frame = decoded[0]
          if frame.nbytes == reader.w * reader.h * 3 // 2 and _decode_first_nv12(filename) == frame.tobytes():
            return frame
    except Exception:
      # Diagnostics and a failed cross-check preserve the original error.
      pass
    raise
