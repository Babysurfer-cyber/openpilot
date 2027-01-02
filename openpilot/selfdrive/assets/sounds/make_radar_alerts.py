#!/usr/bin/env python3
"""Generate the radar cut-in tone and the double tap of a steering torque request."""

from array import array
import math
from pathlib import Path
import wave


SAMPLE_RATE = 48_000
AMPLITUDE = 0.62 * (2**15 - 1)
FADE_SECONDS = 0.006

# The device's speaker is weak below about 600 Hz. With the same background noise and volume the logged
# microphone level rose by about 18 dB for a 780 Hz sound, 10 dB at 580 Hz and not at all for the first tap at 430 Hz.
TAP_PARTIALS = ((1050.0, 1.0, 0.055), (2900.0, 0.28, 0.025))  # Hz, share, decay in seconds
TAP_PEAK = 0.82 * (2**15 - 1)
TAP_SECONDS = 0.2
TAP_STARTS = (0.02, 0.26)
TAP_TOTAL = 0.5
TAP_ATTACK = 0.004
TAP_RELEASE = 0.02


def tone(frequency: float, duration: float) -> array:
  sample_count = round(SAMPLE_RATE * duration)
  fade_count = round(SAMPLE_RATE * FADE_SECONDS)
  samples = array("h")
  for index in range(sample_count):
    envelope = min(1.0, index / fade_count, (sample_count - 1 - index) / fade_count)
    sample = AMPLITUDE * envelope * math.sin(2.0 * math.pi * frequency * index / SAMPLE_RATE)
    samples.append(round(sample))
  return samples


def double_tap() -> array:
  tap = []
  for index in range(round(SAMPLE_RATE * TAP_SECONDS)):
    t = index / SAMPLE_RATE
    envelope = min(1.0, t / TAP_ATTACK, (TAP_SECONDS - t) / TAP_RELEASE)
    tap.append(envelope * sum(share * math.exp(-t / decay) * math.sin(2.0 * math.pi * frequency * t)
                              for frequency, share, decay in TAP_PARTIALS))
  scale = TAP_PEAK / max(abs(value) for value in tap)
  samples = array("h", bytes(2 * round(SAMPLE_RATE * TAP_TOTAL)))
  for start in TAP_STARTS:
    first = round(SAMPLE_RATE * start)
    for index, value in enumerate(tap):
      samples[first + index] = round(scale * value)
  return samples


def write_samples(path: Path, samples: array) -> None:
  with wave.open(str(path), "wb") as output:
    output.setnchannels(1)
    output.setsampwidth(2)
    output.setframerate(SAMPLE_RATE)
    output.writeframes(samples.tobytes())


def write_alert(path: Path, tones: tuple[tuple[float, float], ...]) -> None:
  samples = array("h")
  for frequency, duration in tones:
    samples.extend(tone(frequency, duration))
  write_samples(path, samples)


def main() -> None:
  output_dir = Path(__file__).resolve().parent.parent / "sounds_eng"
  write_alert(output_dir / "radar_cutin.wav", ((1400.0, 0.140), (1900.0, 0.180)))
  write_samples(output_dir / "torque_tap.wav", double_tap())


if __name__ == "__main__":
  main()
