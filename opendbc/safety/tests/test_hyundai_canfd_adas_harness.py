#!/usr/bin/env python3
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests import common
from opendbc.safety.tests.libsafety import libsafety_py


class TestHyundaiCanfdADASHarness(common.SafetyTestBase):
  """Kia EV6 + Carrot ADAS-module harness (HDA2 + CameraSCC + openpilot long)."""

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd
  SAFETY_PARAM = (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC |
                  HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_CLUSTER_DIRECT_TX |
                  HyundaiSafetyFlags.CANFD_BLINKER_KICK)

  def _tx_packet(self, name, bus, values):
    return self._tx(self.packer.make_can_msg_safety(name, bus, values))

  def test_camera_scc_hda2_tx_allowlist(self):
    self.assertTrue(self._tx_packet("LFA", 0, {"StrTqReqVal": 0, "ActToiSta": 0}))
    self.assertTrue(self._tx_packet("SCC_CONTROL", 0, {"ACCMode": 0, "aReqValue": 0, "aReqRaw": 0}))
    self.assertTrue(self._tx_packet("LFAHDA_CLUSTER", 0, {}))
    self.assertTrue(self._tx_packet("ADRV_0x1ea", 0, {}))
    self.assertTrue(self._tx_packet("ADRV_0x200", 0, {}))
    self.assertTrue(self._tx_packet("MDPS", 2, {}))
    self.assertTrue(self._tx_packet("TCS", 2, {}))
    self.assertTrue(self._tx_packet("CRUISE_BUTTONS", 2, {"CRUISE_BUTTONS": 0}))
    self.assertTrue(self._tx(self.packer.make_can_msg_safety("NEW_MSG_4B9", 2, {})) if "NEW_MSG_4B9" in self.packer.dbc.name_to_msg
                    else self._tx(libsafety_py.make_CANPacket(0x4B9, 2, bytes(8))))

  def test_steering_allowed_without_full_engagement_but_bounded(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx_packet("LFA", 0, {"StrTqReqVal": 120, "ActToiSta": 1}))
    # low speed (no wheel speed yet): bound is the increased 384
    self.assertTrue(self._tx_packet("LFA", 0, {"StrTqReqVal": 384, "ActToiSta": 1}))
    self.assertFalse(self._tx_packet("LFA", 0, {"StrTqReqVal": 385, "ActToiSta": 1}))
    self.assertFalse(self._tx_packet("LFA", 0, {"StrTqReqVal": -385, "ActToiSta": 1}))

  def test_steering_bounded_at_high_speed(self):
    self.safety.set_controls_allowed(False)
    # 54 kph = 15 m/s: bound drops to 330
    for _ in range(6):
      self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0,
                                              {f"WHL_Spd{pos}Val": 54 for pos in ("FL", "FR", "RL", "RR")}))
    self.assertTrue(self._tx_packet("LFA", 0, {"StrTqReqVal": 330, "ActToiSta": 1}))
    self.assertFalse(self._tx_packet("LFA", 0, {"StrTqReqVal": 331, "ActToiSta": 1}))
    self.assertFalse(self._tx_packet("LFA", 0, {"StrTqReqVal": -331, "ActToiSta": 1}))

  def test_fwd_blocks_host_replacements(self):
    # camera bus (2) -> ECAN (0) alternatives owned by openpilot are blocked
    for addr in (0x12A, 0x1A0, 0x1E0, 0x1EA, 0x200):
      self.assertEqual(self.safety.safety_fwd_hook(2, addr), -1, hex(addr))
    # ECAN (0) -> camera bus (2) feedback writes are blocked
    for addr in (0xEA, 0x175, 0x1CF):
      self.assertEqual(self.safety.safety_fwd_hook(0, addr), -1, hex(addr))
    # other messages still forward
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x160), 0)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x35), 2)

  def test_blinker_kick_allowlist(self):
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x7B1, 0, bytes([0x02, 0x10, 0x03, 0, 0, 0, 0, 0]))))
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x7B1, 1, bytes([0x02, 0x10, 0x01, 0, 0, 0, 0, 0]))))
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x165, 0, bytes(24))))
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x16A, 0, bytes(32))))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x7B1, 0, bytes([0x02, 0x10, 0x02, 0, 0, 0, 0, 0]))))

  def test_rx_checks_cover_harness_buses(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 6)


class TestHyundaiCanfdESCC(common.SafetyTestBase):
  """Kia EV6 with the C4 at the camera and a red panda as ESCC in front of the ADAS unit"""

  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd
  SAFETY_PARAM = TestHyundaiCanfdADASHarness.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_ESCC
  DBC = "hyundai_canfd_generated"
  OURS = {0x12A: 16, 0x1A0: 32, 0x1E0: 16, 0x1EA: 32, 0x200: 8}

  def _send(self, addr, bus=0):
    idle = {0x12A: ("LFA", {"StrTqReqVal": 0, "ActToiSta": 0}), 0x1A0: ("SCC_CONTROL", {"ACCMode": 0, "aReqValue": 0, "aReqRaw": 0})}
    if addr in idle:
      return self._tx(self.packer.make_can_msg_safety(idle[addr][0], bus, idle[addr][1]))
    return self._tx(libsafety_py.make_CANPacket(addr, bus, bytes(self.OURS[addr])))

  def _hear(self, addr, bus=0):
    self._rx(libsafety_py.make_CANPacket(addr, bus, bytes(self.OURS.get(addr, 16))))

  def _drive(self, start, end, step=10000, heard=None):
    for now in range(start, end, step):
      self.safety.set_timer(now % 2**32)
      for addr in self.OURS:
        self._send(addr)
      if heard is not None:
        self._hear(heard)

  def test_only_our_messages_on_the_ecan(self):
    for addr in self.OURS:
      self.assertTrue(self._send(addr), hex(addr))
      for bus in (1, 2):
        self.assertFalse(self._send(addr, bus), hex(addr))
    # nothing for the ADAS unit, and never the messages with the AEB in them
    for addr, size in {0xEA: 24, 0x175: 24, 0x1CF: 8, 0x2AF: 8, 0x4B9: 8, 0x160: 16, 0x1DA: 32, 0x345: 8, 0x51: 32, 0x730: 8, 0x50: 16, 0x2A4: 24}.items():
      for bus in (0, 1, 2):
        self.assertFalse(self._tx(libsafety_py.make_CANPacket(addr, bus, bytes(size))), (hex(addr), bus))

  def test_nothing_is_forwarded(self):
    for bus in range(3):
      for addr in (0x12A, 0x1A0, 0x160, 0x50, 0x35):
        self.assertEqual(self.safety.safety_fwd_hook(bus, addr), -1)

  def test_same_limits_as_the_harness(self):
    for torque, ok in ((384, True), (385, False), (-385, False)):
      self.assertEqual(self._tx(self.packer.make_can_msg_safety("LFA", 0, {"StrTqReqVal": torque, "ActToiSta": 1})), ok)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("SCC_CONTROL", 0, {"ACCMode": 1, "aReqValue": 1.0, "aReqRaw": 1.0})))

  def test_adas_unit_before_our_first_frame_is_fine(self):
    for now in range(0, 5000000, 10000):
      self.safety.set_timer(now)
      for addr in self.OURS:
        self._hear(addr)
    self.assertFalse(self.safety.get_relay_malfunction())
    self.assertTrue(self._send(0x12A))
    self._hear(0x12A)  # one that was on its way
    self.assertFalse(self.safety.get_relay_malfunction())

  def test_stops_without_a_working_escc(self):
    for addr in self.OURS:
      for start in (1000000, 2**32 - 100000):  # also over the wrap of the timer
        with self.subTest(addr=hex(addr), start=start):
          self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
          self._drive(start, start + 190000, heard=addr)
          self.assertFalse(self.safety.get_relay_malfunction())
          self._drive(start + 190000, start + 230000, heard=addr)
          self.assertTrue(self.safety.get_relay_malfunction())
          self.assertFalse(any(self._send(a) for a in self.OURS))

  def test_adas_unit_is_back_after_we_stopped(self):
    self._drive(0, 1000000)
    self.safety.set_timer(1600000)
    self._hear(0x1A0)
    self.assertFalse(self.safety.get_relay_malfunction())
    self._drive(1700000, 1800000, heard=0x1A0)
    self.assertFalse(self.safety.get_relay_malfunction())

  def test_same_ids_elsewhere_and_other_messages_do_not_count(self):
    self._drive(0, 1000000)
    self._hear(0x1A0, 1)
    self._hear(0x1A0, 2)
    self._hear(0x160)
    self.assertFalse(self.safety.get_relay_malfunction())

  def test_flag_needs_the_ev6_setup(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ESCC)
    self.assertNotEqual(self.safety.safety_fwd_hook(0, 0x35), -1)


if __name__ == "__main__":
  unittest.main()
