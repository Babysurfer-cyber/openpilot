"""File-layout validation for downloaded split driving models."""
from pathlib import Path

POLICY_NAMES = ("driving_on_policy", "driving_policy")
VISION_NAME = "driving_vision"
OFF_POLICY_NAME = "driving_off_policy"
COMPILED_SUFFIXES = ("_tinygrad.pkl", "_metadata.pkl")


def _complete(base: Path, name: str, suffixes: tuple[str, ...]) -> bool:
  return all((base / (name + suffix)).is_file() and (base / (name + suffix)).stat().st_size > 0
             for suffix in suffixes)


def model_names(base: Path, *, compiled: bool, require_off_policy: bool = False) -> list[str]:
  """Return a complete vision/policy set, or no set for incomplete files.

  Accept both policy naming schemes. An explicitly present off-policy source
  or compiled artifact requires its complete set; do not silently omit it.
  """
  suffixes = COMPILED_SUFFIXES if compiled else (".onnx",)
  if not _complete(base, VISION_NAME, suffixes):
    return []
  policy = next((name for name in POLICY_NAMES if _complete(base, name, suffixes)), None)
  if policy is None:
    return []
  names = [VISION_NAME, policy]
  off_present = any((base / (OFF_POLICY_NAME + suffix)).exists()
                    for suffix in (".onnx", *COMPILED_SUFFIXES))
  if off_present or require_off_policy:
    if not _complete(base, OFF_POLICY_NAME, suffixes):
      return []
    names.append(OFF_POLICY_NAME)
  return names
