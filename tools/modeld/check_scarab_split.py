"""Prove that Scarab in pieces, once per four camera frames, answers like the whole Scarab on every frame.

Both built artifacts see the same moving synthetic camera pictures and a lane change desire. The split one runs through
the scheduler of the real process (scarab_passes.Passes). Every fourth answer has to match.
"""
import argparse
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np


def pictures(size, frame, rng, base):
  """A picture that drifts like a road at constant speed, plus camera noise."""
  moved = np.roll(base, frame * 211)
  return np.clip(moved + rng.integers(-6, 7, size), 0, 255).astype(np.uint8)


def check(whole, split, width, height, count):
  from openpilot.selfdrive.modeld import cheddar_runtime
  from openpilot.selfdrive.modeld.cheddar_model import CheddarModelState
  from openpilot.selfdrive.modeld.scarab_passes import DesirePulses, Passes, request, warm_up
  from openpilot.selfdrive.modeld.scarab_split import FRAMES_PER_PASS, SplitScarab

  cheddar_runtime.activate(split.parent / '.cheddar-runtime')
  reference = CheddarModelState(width, height, whole)
  try:
    runner = SplitScarab(cheddar_runtime.load_bundle(split), width, height)
    passes, desires = Passes(runner), DesirePulses()
    passes.times = warm_up(runner, sleep=lambda _: None)
    rng = np.random.default_rng(0)
    base = {name: np.repeat(rng.integers(40, 200, runner.frame_size // 32 + 1), 32)[:runner.frame_size] for name in ('img', 'big_img')}
    transforms = {name: np.diag([width / 512, height / 256, 1]).astype(np.float32) for name in base}
    action_t = np.array([.35, .45], np.float32)
    worst, compared, slots = 0., 0, []
    for frame in range(count):
      data = {name: pictures(runner.frame_size, frame, rng, value) for name, value in base.items()}
      desire = 3 if count // 3 <= frame < count // 2 else 0
      inputs = {'desire_pulse': np.eye(8, dtype=np.float32)[desire], 'traffic_convention': np.array([1, 0], np.float32), 'action_t': action_t}
      raw = reference.run({name: SimpleNamespace(data=value) for name, value in data.items()}, transforms, inputs, False)['raw_pred']
      desires.update(desire)
      if passes.frame is None and (passes.next_frame is None or frame >= passes.next_frame):
        for name, value in data.items():
          runner.views[name][:] = value
        runner.views['tfm'][:], runner.views['big_tfm'][:] = transforms['img'], transforms['big_img']
        runner.views['traffic_convention'][:], runner.views['action_t'][:] = [[1, 0]], [action_t]
        passes.load(frame, frame, desires.take())
        expected = raw.copy()
        if frame == 0:
          # The whole model answers its first frame with an empty history; the split one only keeps that picture.
          # Give both the same feature so everything after it can be compared.
          first = raw[reference.output_slices['hidden_state']].copy()
      result = passes.step() if passes.frame is not None else None
      if frame == 0:
        passes.features[-1] = first
      if result is not None:
        slots.append(result.longest)
        difference = float(np.abs(result.output - expected).max())
        worst, compared = max(worst, difference), compared + 1
        if compared % 8 == 0:
          answer = request(result.output, runner.output_slices, .45, .5)
          print(f'  frame {result.frame.frame_id}: difference {difference:.2e}, acceleration {answer[0]:+.3f}, stop {answer[1]}', flush=True)
    assert compared == (count - FRAMES_PER_PASS) // FRAMES_PER_PASS and compared > 0
    assert worst <= 1e-3, worst
    shares = [round(sum(result.times[piece] for piece in part)) for part in passes.slots]
    print(f'{width}x{height}: {compared} answers, largest difference {worst:.2e}; ms per camera frame here {shares}', flush=True)
  finally:
    reference.close()


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('whole', type=Path)
  parser.add_argument('split', type=Path)
  parser.add_argument('--frames', type=int, default=48)
  parser.add_argument('--camera-resolution', default='1928x1208')
  args = parser.parse_args()
  os.environ['SEND_RAW_PRED'] = '1'
  check(args.whole, args.split, *map(int, args.camera_resolution.split('x')), args.frames)
