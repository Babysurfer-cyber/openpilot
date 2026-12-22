"""Spoken Emergency Stop Assist states for soundd: one clip per emergencyStopAssist.voiceSeq.

A state waits while a selfdrive alert or an earlier clip sounds, and is dropped after MAX_WAIT_S or when a newer one
arrives. Only a cancel or an error cuts an earlier clip; an alert that starts during a clip ends it. Clips exist in Korean; the
other sound languages play one prompt chime per state.
"""
import os
import time
import wave

import numpy as np

SERVICE = 'emergencyStopAssist'
STALE_S = 0.5
MAX_WAIT_S = 4.0
URGENT = ('canceled', 'fault')
GAP_S = 0.15
CLIPS = {state: state for state in ('requested', 'laneWait', 'laneChange', 'searching', 'zoneFork', 'zoneRest', 'zoneToll', 'zoneTunnel',
                                    'hold', 'entering', 'stopped', 'canceled', 'fault')} | {'rejected': 'fault'}
SIMULATION = 'simulation'    # "this is a simulation, the driver must stop the car", after every accepted request


def read_clip(path: str, rate: int) -> np.ndarray:
  with wave.open(path, 'rb') as f:
    assert f.getsampwidth() == 2 and f.getnchannels() == 1
    source, samples = f.getframerate(), np.frombuffer(f.readframes(f.getnframes()), dtype=np.int16)
  count = int(len(samples) * rate / source)
  return (np.interp(np.arange(count) * source / rate, np.arange(len(samples)), samples) / 2 ** 15).astype(np.float32)


class EsaVoice:
  def __init__(self, sample_rate: int):
    self.rate = sample_rate
    self.last_seq: int | None = None
    self.waiting: tuple[float, list[str]] | None = None
    self.playing: np.ndarray | None = None    # read by the audio callback
    self.position = 0
    self.cache: dict[str, np.ndarray] = {}

  def samples(self, names: list[str], sound_dir: str, fallback_dir: str) -> np.ndarray:
    parts = []
    for name in names:
      path = os.path.join(sound_dir, f'audio_esa_{name}.wav')
      if not os.path.exists(path):
        path = os.path.join(fallback_dir, 'prompt.wav')
      if path not in self.cache:
        self.cache[path] = read_clip(path, self.rate)
      parts += [self.cache[path], np.zeros(int(GAP_S * self.rate), dtype=np.float32)]
      if path.endswith('prompt.wav'):
        break
    return np.concatenate(parts)

  def update(self, sm, busy: bool, sound_dir: str, fallback_dir: str) -> None:
    now = time.monotonic()
    if busy:
      self.playing = None
    if sm.updated[SERVICE]:
      esa = sm[SERVICE]
      seq = esa.voiceSeq
      if self.last_seq is None or seq < self.last_seq:  # started later than esad, or esad restarted: only its new states
        self.last_seq = seq if self.last_seq is None else 0
      if seq != self.last_seq:
        self.last_seq = seq
        clip = CLIPS.get(str(esa.voice))
        if clip:
          self.waiting = (now, [clip, SIMULATION] if clip == 'requested' and not esa.controlEnabled else [clip])
    if self.waiting and now - self.waiting[0] > MAX_WAIT_S:
      self.waiting = None
    if self.waiting and not busy and (self.playing is None or self.waiting[1][0] in URGENT):
      clip = self.samples(self.waiting[1], sound_dir, fallback_dir)
      self.playing, self.position, self.waiting = None, 0, None
      self.playing = clip

  def read(self, frames: int) -> np.ndarray:
    out = np.zeros(frames, dtype=np.float32)
    clip = self.playing
    if clip is not None:
      part = clip[self.position:self.position + frames]
      out[:len(part)] = part
      self.position += frames
      if self.position >= len(clip):
        self.playing = None
    return out
