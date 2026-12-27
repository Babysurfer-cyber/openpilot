"""An exit on the guided side before the route's own exit: no torque-free ATC start into it.

Adapted from carrot-wip's DesireHelper._earlier_exit. A right exit ATC starts without torque when a lane opens on the
right, up to 350 m before the guidance point. The deceleration lane of an earlier exit (interchange with two exits, a
rest area before the exit) looks the same. carState.vehicleNaviExitPoints (stock navigation, opendbc navi_turn.py) lists
the exits and deceleration lanes ahead on a motorway/IC/JC link.

From just before the deceleration lane of an earlier exit until just past its branch the change is not started and the
driver is not asked for torque. The turn signal, the slowdown, torque by the driver and every other condition stay as
they are; the request waits and starts under them behind the earlier exit. No stock list, no hold.

Differences from carrot-wip: the side comes from the angles of the junction's roads (its stubs carry the angle alone, and
the route's own junction then has the side of the road the route leaves), the zone starts earlier (START_MARGIN_M),
and carrot-wip's fallbacks without any branch are left out (2 of 160 recorded deceleration lanes had none).
"""
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT

EXIT_BRANCH, EXIT_LANE = 1, 2  # VehicleNaviExitPoint.source
FORK_TYPES = {"fork left": BLINKER_LEFT, "fork right": BLINKER_RIGHT}

ROUTE_WINDOW_M = 250.0  # the route's own exit lies this close to the guidance point
MIN_GAP_M = 100.0  # closer branches belong to one exit (recorded: 18-27 m apart, or 89 m on one deceleration lane)
# The lane looks open to side_state (1 s ahead) before the announced start of the deceleration lane: 18 recorded right
# exits, median 48 m before, earliest 105 m (carrot-wip's 30 m would miss 14 of them).
START_MARGIN_M = 120.0
END_MARGIN_M = 30.0
# A deceleration lane starts this far before its branch at most (149 recorded: median 129 m, longest 446 m). Without one
# the whole distance counts.
LANE_SEARCH_M = 450.0


def _exits(points, side):
  branches = sorted(float(p.distance) for p in points if p.source == EXIT_BRANCH and p.side == side)
  lanes = [float(p.distance) for p in points if p.source == EXIT_LANE]
  return branches, lanes


def earlier_exit_zones(points, guide_distance: float, side: int) -> list[tuple[float, float]]:
  """(start, end) in m from the car of the exits on side that leave before the one at guide_distance."""
  branches, lanes = _exits(points, side)
  route = min(branches, key=lambda d: abs(d - guide_distance), default=None)
  if route is None or abs(route - guide_distance) > ROUTE_WINDOW_M:
    return []  # the guided exit is not in the list: nothing says which of the others comes before it
  zones = []
  for branch in branches:
    if branch >= route - MIN_GAP_M:
      break
    starts = [lane for lane in lanes if branch - LANE_SEARCH_M <= lane <= branch + END_MARGIN_M]
    zones.append((max(starts, default=branch - LANE_SEARCH_M) - START_MARGIN_M, branch + END_MARGIN_M))
  return zones


def into_exit_lane(physical_lane: int, map_lane_count: int, side: int) -> bool:
  """The lane beside the car is the outermost one. Unknown lane data counts as yes."""
  if not 1 <= physical_lane <= map_lane_count:
    return True
  return physical_lane + 1 >= map_lane_count if side == BLINKER_RIGHT else physical_lane <= 2


def earlier_exit_hold(atc_type: str, carrot_man, carstate, lanes) -> bool:
  """The ATC exit/fork change (atc_type) would lead into an exit before the guided one. lanes: LaneNumber."""
  side = FORK_TYPES.get(atc_type)
  points = getattr(carstate, "vehicleNaviExitPoints", ())
  if side is None or not len(points):
    return False
  return (any(start <= 0.0 <= end for start, end in earlier_exit_zones(points, float(carrot_man.xDistToTurn), side))
          and into_exit_lane(lanes.physical_lane, lanes.map_lane_count, side))
