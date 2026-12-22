from types import SimpleNamespace as NS
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai.blindspot_inputs import STOCK_BSD_MESSAGE, read_stock_blindspots, read_stock_bsd_sound
from opendbc.car.hyundai.one_touch_bsd_warning import STOCK_SOUND_WAIT_NS, OneTouchBsdWarning, lfa_warning_fields

DBC = "hyundai_canfd_generated"
MS = 1_000_000


class TestOneTouchBsdWarning(unittest.TestCase):
  def setUp(self):
    self.meta = NS(oneTouchObstacleDirection=1)
    self.car = NS(canValid=True, gearShifter="drive", blinkerLever=0, leftBlinker=True, rightBlinker=False)
    self.cs = NS(out=self.car, MD_valid=True, MD=NS(meta=self.meta), bsd_reference_ns=1000 * MS,
                 stock_bsd=(False, False), stock_bsd_sound=(False, False))
    self.warning = OneTouchBsdWarning()

  def step(self, ms=0, lat_active=True):
    self.cs.bsd_reference_ns += ms * MS
    return self.warning.update(self.cs, lat_active)

  def right(self):
    self.meta.oneTouchObstacleDirection = 2
    self.car.leftBlinker, self.car.rightBlinker = False, True

  def test_non_direction_values_do_not_request_an_icon_or_warning(self):
    for value in (0, *range(3, 9)):
      self.assertEqual(lfa_warning_fields(value), {})

  def test_each_side_and_release(self):
    self.assertEqual(lfa_warning_fields(self.step()), {"LKA_WARNING_LEFT_CANDIDATE": 1})
    self.right()
    self.assertEqual(lfa_warning_fields(self.step()), {"LKA_WARNING": 1})
    self.meta.oneTouchObstacleDirection = 0
    self.assertEqual(self.step(), 0)

  def test_every_silent_detection_is_shown(self):
    # DesireHelper already decided that this side is occupied. Which sensor saw it, whether it is still held, and
    # what the lane-change FSM does with the request do not change the display.
    for state in ("off", "preLaneChange", "laneChangeStarting"):
      for blocked in (0, 1, 2):
        self.meta.laneChangeState, self.meta.laneChangeBlocked = state, blocked
        self.assertEqual(self.step(), 1)

  def test_factory_warning_that_sounds(self):
    # As logged: light with the lamp, sound 0.2 s later for 1.75 s, light still on afterwards.
    self.cs.stock_bsd = (True, False)
    self.assertEqual([self.step(50 if n else 0) for n in range(4)], [0] * 4)
    self.cs.stock_bsd_sound = (True, False)
    self.assertEqual({self.step(50) for _ in range(35)}, {0})
    self.cs.stock_bsd_sound = (False, False)
    self.assertEqual(self.step(50), 1)

  def test_factory_light_without_sound(self):
    self.cs.stock_bsd = (True, False)
    self.assertEqual(self.step(), 0)
    self.assertEqual(self.step(STOCK_SOUND_WAIT_NS // MS - 1), 0)
    self.assertEqual(self.step(1), 1)

  def test_light_joining_a_shown_lane_does_not_blink_it(self):
    self.assertEqual(self.step(), 1)
    self.cs.stock_bsd = (True, False)
    self.assertEqual(self.step(50), 1)
    self.cs.stock_bsd_sound = (True, False)
    self.assertEqual(self.step(50), 0)

  def test_sound_outlasting_its_light(self):
    self.cs.stock_bsd_sound = (True, False)
    self.assertEqual(self.step(), 0)

  def test_factory_warning_on_the_other_side(self):
    self.cs.stock_bsd = self.cs.stock_bsd_sound = (False, True)
    self.assertEqual(self.step(), 1)

  def test_a_new_request_waits_for_the_factory_again(self):
    self.cs.stock_bsd = (True, False)
    self.step()
    self.assertEqual(self.step(400), 1)
    self.meta.oneTouchObstacleDirection = 0
    self.assertEqual(self.step(50), 0)
    self.meta.oneTouchObstacleDirection = 1
    self.assertEqual(self.step(50), 0)

  def test_suppression(self):
    self.assertEqual(self.step(lat_active=False), 0)
    for obj, key, value in ((self.cs, "MD_valid", False), (self.car, "canValid", False), (self.car, "blinkerLever", 2),
                            (self.car, "gearShifter", "reverse"), (self.car, "rightBlinker", True),
                            (self.car, "leftBlinker", False), (self.meta, "oneTouchObstacleDirection", 3)):
      with self.subTest(key=key):
        old = getattr(obj, key)
        setattr(obj, key, value)
        self.assertEqual(self.step(), 0)
        setattr(obj, key, old)


class TestStockBsdSound(unittest.TestCase):
  def test_parsed_per_side_and_expires(self):
    packer = CANPacker(DBC)
    parser = CANParser(DBC, [(STOCK_BSD_MESSAGE, 20)], 0)
    for n, (left, right) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1)), start=1):
      now = n * 50 * MS
      values = {"INDICATOR_LEFT_TWO": 2 * left, "INDICATOR_RIGHT_TWO": 2 * right,
                "WARNING_SOUND_LEFT": left, "WARNING_SOUND_RIGHT": right}
      parser.update([(now, [packer.make_can_msg(STOCK_BSD_MESSAGE, 0, values)])])
      self.assertEqual(read_stock_bsd_sound((parser,), now), (left, right))
      self.assertEqual(read_stock_blindspots((parser,), now)[:2], (left, right))
    self.assertEqual(read_stock_bsd_sound((parser,), now + 1000 * MS), (False, False))

  def test_logged_bit_positions(self):
    # Bytes 3 and 4 of a logged warning on each side: light state 2 and the sound bit.
    for byte3, byte4, expected in ((0x83, 0x04, (True, False)), (0x03, 0x12, (False, True)), (0x43, 0x00, (False, False))):
      parser = CANParser(DBC, [(STOCK_BSD_MESSAGE, 20)], 0)
      packed = bytearray(CANPacker(DBC).make_can_msg(STOCK_BSD_MESSAGE, 0, {})[1])
      packed[3], packed[4] = byte3, byte4
      message = parser.dbc.name_to_msg[STOCK_BSD_MESSAGE]
      sig = message.sigs["CHECKSUM"]
      packed[0:2] = sig.calc_checksum(message.address, sig, packed).to_bytes(2, "little")
      parser.update([(50 * MS, [(message.address, bytes(packed), 0)])])
      self.assertEqual(read_stock_bsd_sound((parser,), 50 * MS), expected)
      self.assertEqual(parser.vl[STOCK_BSD_MESSAGE]["INDICATOR_LEFT_TWO"], byte3 >> 6)
