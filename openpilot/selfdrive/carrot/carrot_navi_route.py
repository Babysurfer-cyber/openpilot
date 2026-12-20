# ms-xy1.0: ms-xy's CarrotNavi route source (ported from carrot-wip 5c970aa51) is the navigation.source module of
# this tree; ms-xy's malformed-point guard and v2 legacy-route reset live there. This name stays for ms-xy callers.
from openpilot.selfdrive.navigation.source import MAX_ROUTE_POINTS, RouteSource, coordinates

__all__ = ['MAX_ROUTE_POINTS', 'RouteSource', 'coordinates']
