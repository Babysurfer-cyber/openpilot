"""Offline CAN health comparison; not an authorization to transmit."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Snapshot:
  time_ns: int
  bus: int
  total_errors: int
  bus_off_count: int
  tx_errors: int
  rx_errors: int
  bus_off: bool = False
  error_warning: bool = False
  error_passive: bool = False


def compare(before: Snapshot, after: Snapshot) -> tuple[str, ...]:
  """Flag observed errors or discontinuities in two recorded snapshots."""
  if any(type(v) is not int or v < 0 for s in (before, after)
         for v in (s.time_ns, s.bus, s.total_errors, s.bus_off_count, s.tx_errors, s.rx_errors)):
    return ("invalid_counter",)
  if any(type(v) is not bool for s in (before, after)
         for v in (s.bus_off, s.error_warning, s.error_passive)):
    return ("invalid_status",)
  if before.bus != after.bus or after.time_ns <= before.time_ns:
    return ("invalid_interval",)
  flags = []
  for name in ("total_errors", "bus_off_count"):
    a, b = getattr(before, name), getattr(after, name)
    if b < a:
      flags.append(name + "_reset_or_wrap")
    elif b > a:
      flags.append(name + "_increased")
  for name in ("tx_errors", "rx_errors"):
    if getattr(before, name) or getattr(after, name):
      flags.append(name + "_nonzero")
  for name in ("bus_off", "error_warning", "error_passive"):
    if getattr(before, name) or getattr(after, name):
      flags.append(name)
  return tuple(flags)
