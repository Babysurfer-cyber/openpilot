import io
import json
import os
import pickle
import shutil
import struct
import tempfile
from collections.abc import Collection
from pathlib import Path
from typing import TypeVar


MODELS_DIR = Path(__file__).resolve().parent / 'models'
TG_INPUT_DEVICES_PATH = MODELS_DIR / 'tg_input_devices.json'
VisionStreamT = TypeVar("VisionStreamT")


def select_vision_streams(available_streams: Collection[VisionStreamT], road_stream: VisionStreamT,
                          wide_stream: VisionStreamT, use_wide_camera: bool) -> tuple[VisionStreamT | None, bool]:
  """Select modeld camera inputs without waiting on a disabled wide camera."""
  if road_stream in available_streams:
    return road_stream, use_wide_camera and wide_stream in available_streams
  if use_wide_camera and wide_stream in available_streams:
    return wide_stream, False
  return None, False


def _default_tg_input_devices(process_name: str, usbgpu: bool = False):
  backend = os.getenv("DEV", "QCOM")
  defaults = {
    'openpilot.selfdrive.modeld.modeld': {
      'default': {'WARP_DEV': backend, 'QUEUE_DEV': backend},
    },
  }
  return defaults[process_name]['default']


def get_tg_input_devices(process_name: str, usbgpu: bool = False):
  # ms-xy1.0: no eGPU; the usbgpu argument is kept for callers and must be False.
  if usbgpu:
    raise ValueError('ms-xy1.0 has no USB eGPU')
  try:
    with open(TG_INPUT_DEVICES_PATH) as f:
      return json.load(f)[process_name]['default']
  except FileNotFoundError:
    return _default_tg_input_devices(process_name)

def modeld_pkl_path(usbgpu: bool = False, model_sha256: str | None = None):
  if usbgpu:
    raise ValueError('ms-xy1.0 has no USB eGPU')
  return MODELS_DIR / 'driving_tinygrad.pkl'

def dump_oob(obj, f):
  with tempfile.TemporaryFile(dir=".") as tmp:
    def buffer_callback(pb: pickle.PickleBuffer):
      m = pb.raw()
      tmp.write(struct.pack('<q', m.nbytes))
      tmp.write(m)
      pb.release() # keep peak ram at ~1 buffer
    stream = io.BytesIO()
    pickle.Pickler(stream, protocol=5, buffer_callback=buffer_callback).dump(obj)
    opcodes = stream.getvalue()
    f.write(struct.pack('<q', len(opcodes)))
    f.write(opcodes)
    tmp.seek(0)
    shutil.copyfileobj(tmp, f)

def load_oob(f):
  opcodes = f.read(struct.unpack('<q', f.read(8))[0])
  def buffers():
    prev = None
    while (h := f.read(8)):
      if prev is not None:
        prev.release()
      buf = bytearray(struct.unpack('<q', h)[0])
      if f.readinto(buf) != len(buf):
        raise EOFError("incomplete model buffer")
      prev = pickle.PickleBuffer(buf)
      yield prev
  return pickle.load(io.BytesIO(opcodes), buffers=buffers())


def validate_model_file(path: str | Path) -> None:
  with open(path, "rb") as f:
    load_oob(f)
    if f.read(1):
      raise ValueError("unexpected model buffer data")
