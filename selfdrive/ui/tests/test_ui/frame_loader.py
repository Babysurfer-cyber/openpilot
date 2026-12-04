"""Diagnostics for the screenshot fixture loader; never alter decoding."""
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


def _gop_frame_counts(error):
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
          return expected, actual
    traceback = traceback.tb_next
  return None


def load_ui_frame(frame_reader, filename):
  try:
    # Keep the existing factory/get calls, frame, format and return object.
    return frame_reader(filename).get(0, pix_fmt='nv12')[0]
  except AssertionError as error:
    try:
      counts = _gop_frame_counts(error)
      if counts is not None:
        expected, actual = counts
        print(f'UI fixture GOP frame count: expected={expected} actual={actual}; ffmpeg={_ffmpeg_version()}')
    except Exception:
      # Diagnostics must never replace the original decoding failure.
      pass
    raise
