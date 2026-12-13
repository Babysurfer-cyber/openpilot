# CarrotNavi route-turn speed

`carrot_man.carrot_navi_route()` turns the received CarrotNavi/Mapbox route polyline into the `route`
speed candidate that `carrot_serv.update_navi()` uses with turn speed control mode 2 (near a TBT) or 3
(always). The geometry and planning live in `selfdrive/carrot/route_speed.py`, ported from
ajouatom/openpilot carrot-wip (dfcb8ec00, 4f5d82ffa, afc25184a, a5350e34c, fc3d9d146).

The stock-navi route curve (`vehicle_navi_curve.py`, 0x4BA profile) is a separate source and does not
use this module.

## Geometry

- `RouteGeometry` caches the polyline in metres and its cumulative distance until the route list changes.
- The route is sampled every 10 m. Curvature comes from a three-point 80 m window and is placed at the
  window's middle point, not at its start.
- An isolated gentle kink can be relaxed by at most half when 160 m of forward support shows the bend is
  concentrated in 30 m. Sustained arcs, S-bends (absolute heading change) and U-turns are kept.
- Compact sharp turns (30–45° chord-heading change) also use a centred 40 m estimate, so an 80 m window
  cannot flatten a tight city turn.
- A passed bend releases once the next 80 m of original vertices are straight.
- The first route segment is clipped at the horizon. The old path could run past 300 m on a long first
  segment and create a false return segment.
- The curvature-to-speed table and the road-limit floor for curves gentler than R50 are unchanged.

## Speed planning

The user's `MapTurnSpeedFactor` and `AutoCurveSpeedLowerLimit` are applied to the curve targets `t`
first. Then, for each target at distance `d`, with `AutoNaviSpeedDecelRate` as `a`:

```
T = clip((v_ego - t) / a, 0, 4 s)          response allowance, shrinks as the speed gap closes
B = min(T, 2 s)
limit(d, T) = sqrt(t² + (a·T)² + 2·a·d) - a·T
near = d - 0.5 · max(d - t·B, 0)           the extra lead uses at most half the remaining distance
ceiling = min over targets of max(t, limit(d, T), limit(near, B))
```

The factor is divided out of the result because `update_navi` applies it to the returned speed. The
look-ahead covers the braking distance, the lead and 80 m of geometry support, bounded to 300–800 m.
The published path (`naviPaths`, ATC route geometry) keeps the (forward, right) convention and the
300 m display horizon.

## Not ported

- The upstream accelerator-floor change for the `route` source: this branch does not apply an
  accelerator floor to carrot speed sources at all.
- The shapely dependency is gone. If shapely was missing on a device, the old code silently disabled
  the route path and its speed. The new code computes them whenever route points are received.

## Verification

- `selfdrive/carrot/tests/test_route_geometry.py` and `test_route_turn_preview.py` (upstream tests):
  analytic circles, kinks, S-bends, hairpins, trimming, long first segments, curve exit, braking
  constraints, a first-order response sensitivity model and the production method with the geometry cache.
- Old and new outputs on synthetic routes give the same path coordinates. They differ in the speed
  ceiling as described above.
- Not validated on the road.
