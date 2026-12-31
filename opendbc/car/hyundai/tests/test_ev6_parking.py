"""What the EV6's parking computer says, in both DBCs: frames as recorded while the car parked by itself"""
import unittest

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC

DBCS = ("hyundai_canfd_generated", "hyundai_canfd_generated_carrot")
ZONES = [f"PDW_{end}_{side}" for end in ("FRONT", "REAR") for side in ("LEFT", "CENTER", "RIGHT")]


def decode(dbc, message, data):
  out = {}
  for name, sig in DBC(dbc).name_to_msg[message].sigs.items():
    raw = sig.get_raw_value(data)
    if sig.is_signed:
      raw -= ((raw >> (sig.size - 1)) & 1) * (1 << sig.size)
    out[name] = raw * sig.factor + sig.offset
  return out


class TestEv6Parking(unittest.TestCase):
  def test_ultrasonic_zones(self):
    for dbc in DBCS:
      for text, zones, front, rear in (("10020000080a0c", [0, 2, 2, 0, 0, 0], 2, 0), ("1b030000cc0f0c", [3, 3, 3, 0, 0, 0], 3, 0),
                                       ("0010000020200c", [0, 0, 0, 2, 0, 0], 0, 2), ("00001b0030c00f", [0, 0, 0, 0, 3, 3], 0, 3)):
        out = decode(dbc, "SPAS1", bytes(5) + bytes.fromhex(text) + bytes(12))
        self.assertEqual([out[z] for z in ZONES], zones)
        self.assertEqual((out["PDW_FRONT_MAX"], out["PDW_REAR_MAX"]), (front, rear))
        self.assertEqual(out["PARK_STEER_STATE"], 3)

  def test_steering_and_gear(self):
    for dbc in DBCS:
      self.assertAlmostEqual(decode(dbc, "SPAS1", bytes(11) + bytes([5 << 2]) + (-4380).to_bytes(2, "little", signed=True) + bytes(10))["PARK_STEER_ANGLE_CMD"], -438.0)
      data = bytearray(32)
      data[15], data[16], data[18], data[19] = 0x15, 0x62, 0x45, 80
      out = decode(dbc, "SPAS2", bytes(data))
      self.assertEqual((out["PARK_STATE"], out["PARK_ON"], out["PARK_GEAR_REQ"], out["BLINKER_CONTROL"], out["PARK_STOP_REQ"]), (5, 1, 2, 3, 5))
      self.assertAlmostEqual(out["PARK_SPEED_CMD"], 0.8)

  def test_our_turn_signal_is_as_before(self):
    for dbc in DBCS:
      _, spas1, _ = CANPacker(dbc).make_can_msg("SPAS1", 0, {})
      _, spas2, _ = CANPacker(dbc).make_can_msg("SPAS2", 0, {"BLINKER_CONTROL": 3})
      self.assertEqual((any(spas1[3:]), spas2[3:]), (False, bytes(13) + bytes([3 << 5]) + bytes(15)))
