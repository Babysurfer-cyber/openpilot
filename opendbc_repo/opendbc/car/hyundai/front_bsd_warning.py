"""EV6 display only. Keep factory and rear warnings separate from the merged blindspot flag."""


def front_bsd_warning(cs, lat_active):
  if not lat_active or not cs.MD_valid:
    return 0
  meta, car = cs.MD.meta, cs.out
  direction = getattr(meta, "oneTouchObstacleDirection", 0)
  if (direction not in (1, 2) or meta.laneChangeState != "preLaneChange"
      or not car.canValid or car.blinkerLever != 0 or car.gearShifter != "drive"):
    return 0

  left = direction == 1
  if (meta.laneChangeDirection != ("left" if left else "right")
      or (car.leftBlinker, car.rightBlinker) != (left, not left) or cs.stock_bsd[direction - 1]):
    return 0
  if car.bsdDataMonitorAvailable:
    valid = (car.leftBsdStockValid and car.leftBsdCornerValid if left
             else car.rightBsdStockValid and car.rightBsdCornerValid)
    if not valid:
      return 0

  state = cs.corner_bsd.sides["L" if left else "R"]
  rear = state.rear
  if rear.in_zone or cs.bsd_reference_ns < max(rear.deadline_ns, rear.unresolved_deadline_ns):
    return 0
  # Only an actual front observation qualifies, never a retained blindspot timer.
  if meta.laneChangeBlocked == 1:
    return direction if state.front.in_zone else 0
  if meta.laneChangeBlocked == 0 and not (car.leftBlindspot if left else car.rightBlindspot):
    return direction
  return 0


def lfa_warning_fields(direction):
  if direction == 1:
    return {"LKA_WARNING_LEFT_CANDIDATE": 1}
  if direction == 2:
    return {"LKA_WARNING": 1}
  return {}
