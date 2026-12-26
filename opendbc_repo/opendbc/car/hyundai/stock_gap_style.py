"""Keep the style the stock camera adds to the SCC gap level (SCC_CONTROL DISTANCE_SETTING).

The stock camera does not always send a plain gap level of 1..4. With "link driving style" on, an EV6 sent 14 for level 4
(4 + 10) in every logged drive; those drives were all in ECO, so what NORMAL and SPORT add is not known. openpilot replaces
the message and sent its own 1..4 only, which drops that part. The added part is taken from the camera as it is, never
derived from the drive mode, so nothing here depends on the meaning of a group.
"""

LEVELS = 4       # gap levels in one group
GROUP_STEP = 5   # 1..4, 6..9, 11..14; 0, 5, 10 and 15 are no gap level


def stock_style_offset(stock_setting) -> int | None:
  """What the camera added to its gap level: 0, 5 or 10. None when it sends no gap level (0 in stand-by)."""
  group, level = divmod(int(stock_setting), GROUP_STEP)
  return group * GROUP_STEP if 0 <= group <= 2 and 1 <= level <= LEVELS else None


class StockGapStyle:
  def __init__(self) -> None:
    self.enabled = False
    self.offset = 0

  def set_enabled(self, enabled: bool) -> None:
    self.enabled = enabled
    if not enabled:
      self.offset = 0

  def apply(self, bars, stock_setting):
    """DISTANCE_SETTING to send: openpilot's own gap level with the camera's style. Off: the level as it is."""
    if not self.enabled:
      return bars
    offset = stock_style_offset(stock_setting)
    if offset is not None:  # the camera stops sending a level at a standstill: keep the last style
      self.offset = offset
    return bars + self.offset if 1 <= bars <= LEVELS else bars
