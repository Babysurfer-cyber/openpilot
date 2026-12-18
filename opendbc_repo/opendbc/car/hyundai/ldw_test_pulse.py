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
    if gap or not ready or selection not in (1, 2):
      self.start_ns = None
    elif changed:
      self.start_ns = now_ns + 1_000_000_000
    if self.start_ns is not None and 0 <= now_ns - self.start_ns < 1_000_000_000:
      return selection
    return 0
