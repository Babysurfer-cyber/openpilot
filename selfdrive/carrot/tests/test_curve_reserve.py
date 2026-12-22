import unittest
from types import SimpleNamespace

from openpilot.selfdrive.carrot.vehicle_navi_curve import CurveReserve, route_curve_limit


class TestCurveReserve(unittest.TestCase):
  def test_increase_is_immediate_release_is_bounded(self):
    state = CurveReserve()
    self.assertEqual(state.begin_frame(1., 1, 20.)(55., 100., 10.), 10.)
    self.assertEqual(state.begin_frame(1.05, 1, 20.)(55., 99., 24.), 24.)
    self.assertAlmostEqual(state.begin_frame(1.10, 1, 20.)(55., 98., 10.), 14.)
    self.assertEqual(state.begin_frame(1.15, 1, 20.)(55., 97., 0.), 0.)

  def test_no_transfer(self):
    for now, path, radius, distance in [(1.05, 2, 55., 99.), (1.4, 1, 55., 92.), (1.05, 1, -55., 99.),
                                        (1.05, 1, 55., 150.), (1., 1, 55., 100.)]:
      state = CurveReserve()
      state.begin_frame(1., 1, 20.)(55., 100., 24.)
      self.assertEqual(state.begin_frame(now, path, 20.)(radius, distance, 10.), 10.)

  def test_missing_curve_or_reset_discards_history(self):
    state = CurveReserve()
    state.begin_frame(1., 1, 20.)(55., 100., 24.)
    state.begin_frame(1.05, 1, 20.)
    self.assertEqual(state.begin_frame(1.10, 1, 20.)(55., 98., 10.), 10.)
    state.reset()
    self.assertEqual(state.begin_frame(1.15, 1, 20.)(55., 97., 5.), 5.)

  def test_curve_profile(self):
    state = CurveReserve()
    cs = SimpleNamespace(vehicleNaviCurveValid=True, vehicleNaviCurveRadii=[64.8, 50.4], vEgo=15.)
    def approach(d, t):
      return (t*t + 41.472 * max(0., d - t/1.2))**0.5

    changed = False
    for i in range(80):
      cs.aEgo = 0.2 if i % 2 else -0.2
      cs.vehicleNaviCurveDistances = [100. - i*.75, 121. - i*.75]
      raw = route_curve_limit(cs, 1., 15, approach, 1.6)
      result = route_curve_limit(cs, 1., 15, approach, 1.6, stabilize=state.begin_frame(i*.05, 1, cs.vEgo))
      self.assertLessEqual(result.speed, raw.speed)
      self.assertGreaterEqual(result.speed, result.target)
      changed |= result.speed < raw.speed
    self.assertTrue(changed)
    cs.vehicleNaviCurveDistances = [-1.]
    cs.vehicleNaviCurveRadii = [50.4]
    self.assertEqual(route_curve_limit(cs, 1., 15, approach, 1.6, stabilize=state.begin_frame(4., 1, 15.)).reserve, 0.)
