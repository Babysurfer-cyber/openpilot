"""Synthetic target tests. These do not exercise the vehicle or replace MPC replay."""
import math
from types import SimpleNamespace as NS
import unittest

from openpilot.selfdrive.controls.lib.far_lead_accel import FarLeadAccelSuppressor, FarLeadInputs
from openpilot.selfdrive.controls.lib.preview_accel import PreviewLimiter, fraction, preview_cap, road_targets


def scenario(speed=20 / 3.6):
  lead = NS(status=True, radar=True, dRel=100., vRel=-speed, vLead=0., dPath=0.)
  return FarLeadInputs(speed, 0., 0., 25., 0., 1.45, lead, False, False, False, True)


class Messages(dict):
  def __init__(self):
    super().__init__(carrotMan=NS(accelPreview=[NS(source='route', distance=100., speedKph=36., decel=1.5)]))
    self.alive = {'carrotMan': True}
    self.valid = {'carrotMan': True}
    self.logMonoTime = {'modelV2': 2_000_000_000, 'carrotMan': 1_900_000_000}


class TestPreview(unittest.TestCase):
  def test_modes_at_stopped_lead(self):
    for mode in range(4):
      x, gate, limiter = scenario(), FarLeadAccelSuppressor(), PreviewLimiter()
      gate.read_mode(NS(get_int=lambda key: mode))
      for i in range(41):
        x.lead.dRel = 100. - x.v_ego * i * .05
        gate.update(x)
        if i < 40:
          self.assertFalse(gate.active)
      if mode < 3:
        self.assertAlmostEqual(gate.apply(1.), (1., .2, 0.)[mode])
      else:
        self.assertTrue(gate.active)
        cap = limiter.update(x, 1., gate.active, [], .05)
        self.assertTrue(.2 < cap < 1.)
        x.lead.dRel = 50.
        for _ in range(50):
          last, cap = cap, limiter.update(x, 1., True, [], .05)
          self.assertLessEqual(last - cap, .025001)
        self.assertEqual(cap, 0.)

  def test_motion_and_breakpoints(self):
    self.assertEqual([fraction(t) for t in (2, 3, 5, 7, 10)], [0., .25, .5, .75, 1.])
    self.assertGreater(preview_cap(15., 1., 85., 12., 2., lead=True),
                       preview_cap(15., 1., 85., 12., 2.))
    self.assertEqual(preview_cap(15., 1., 85., 20., 2.), 1.)

  def test_order_and_blinker(self):
    x = scenario(18.)
    x.blinker = True
    targets = [('atc', 210., 12., 2.), ('route', 100., 9., 2.), ('adasis', 300., 16., 2.)]
    for roads in (targets, targets[::-1]):
      limiter = PreviewLimiter()
      cap = limiter.update(x, 1., False, roads, .05)
      self.assertEqual(limiter.source, 'route')
      self.assertEqual(cap, min(preview_cap(18., 1., d, v, a) for _, d, v, a in targets))
      self.assertEqual(limiter.update(x, 1., False, [], .05), cap + .05)
      x.engaged = False
      self.assertEqual(limiter.update(x, 1., False, roads, .05), 1.)
      x.engaged = True

  def test_road_sources_and_stale_packet(self):
    sm = Messages()
    sources = ('atc', 'atc2', 'adasis', 'route', 'camera', 'bump')
    sm['carrotMan'].accelPreview = [NS(source=name, distance=100., speedKph=36., decel=1.5)
                                  for name in (*sources, 'model', 'vision', 'red', 'unknown')]
    self.assertEqual(list(road_targets(sm, 20.)), [(name, 98., 10., 1.5) for name in sources])
    sm.logMonoTime['carrotMan'] = 1_000_000_000
    self.assertEqual(list(road_targets(sm, 20.)), [])

  def test_ceiling_invariants(self):
    for v in (1., 6., 12., 20., 35.):
      for target in (0., 5., 15., 25., 45.):
        for a in (-.5, 0., .2, 1., 2.):
          caps = [preview_cap(v, a, d, target, 1.5) for d in range(1, 501)]
          self.assertEqual(caps, sorted(caps))
          self.assertTrue(all(min(0., a) <= c <= a for c in caps))
          self.assertEqual(preview_cap(v, a, math.nan, target, 1.5), a)
