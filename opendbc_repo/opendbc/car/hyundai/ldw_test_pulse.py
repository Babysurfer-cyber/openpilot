from copy import copy


def lfa_warning_fields(mode):
  if mode not in range(1, 9):
    return {}
  fields = {"LKA_WARNING_LEFT_CANDIDATE" if mode % 2 else "LKA_WARNING": 1}
  if mode in (3, 4, 7, 8):
    fields["LKA_ICON"] = 3
  return fields


def virtual_ldw_result(packer, mode):
  """Pack a synthetic snapshot only. Never share counters or return frames to the CAN sender."""
  if mode not in (5, 6, 7, 8):
    raise ValueError(mode)
  virtual = copy(packer)
  virtual.counters = {}
  left = mode % 2 == 1
  fields = {"TORQUE_REQUEST": 0, "LKA_ICON": 2, **lfa_warning_fields(mode)}
  _, lfa, _ = virtual.make_can_msg("LFA", 0, fields)
  _, lanes, _ = virtual.make_can_msg("CCNC_0x1B5", 0, {"LEFT_LDW" if left else "RIGHT_LDW": 1})
  if len(lfa) != 16 or len(lanes) != 32:
    return f"virtual mode={mode} DBC unavailable"
  return (f"virtual mode={mode} left={lfa[3] >> 6 & 1} right={lfa[4] & 1} icon={lfa[4] >> 6} "
          f"left_ldw={lanes[3] >> 3 & 3} right_ldw={lanes[12] >> 3 & 3}")


class LdwTestPulse:
  """One pulse per stable selection. Ignore stale selections on startup or after a gap."""

  def __init__(self):
    self.selection = None
    self.last_ns = None
    self.start_ns = None

  def update(self, selection, now_ns, ready):
    gap = self.last_ns is None or not 0 < now_ns - self.last_ns <= 250_000_000
    self.last_ns = now_ns
    changed = selection != self.selection
    self.selection = selection
    if gap or not ready or selection not in range(1, 9):
      self.start_ns = None
    elif changed:
      self.start_ns = now_ns + 1_000_000_000
    if self.start_ns is not None and 0 <= now_ns - self.start_ns < 1_000_000_000:
      return selection
    return 0
