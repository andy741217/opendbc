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

  def test_freeway_only_while_engaged(self):
    car, freeway = bytes.fromhex("0000000800000000"), bytes.fromhex("41649a0940000100")
    for engaged, steering in ((True, False), (False, True), (False, False)):
      self.safety.set_controls_allowed(engaged)
      self.safety.set_controls_allowed_lateral(steering)
      claim = engaged or steering
      self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x4A3, 2, car)))
      self.assertEqual(self._tx(libsafety_py.make_CANPacket(0x4A3, 2, freeway)), claim)
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x4A3, 0, car)))  # never to the car itself
      self.assertEqual(self._tx(libsafety_py.make_CANPacket(0x4BA, 2, bytes.fromhex("c1078102ca07206c"))), claim)
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x4BA, 0, bytes(8))))
      self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x4B4, 2, bytes(8))))
      for position in ("06000140808ac8ad", "0020000000000000", "0000040000000000"):
        self.assertEqual(self._tx(libsafety_py.make_CANPacket(0x4B4, 2, bytes.fromhex(position))), claim)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x4A3), -1)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x4B4), -1)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x160), 0)  # AEB

  def test_blinker_kick_allowlist(self):
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x7B1, 0, bytes([0x02, 0x10, 0x03, 0, 0, 0, 0, 0]))))
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x7B1, 1, bytes([0x02, 0x10, 0x01, 0, 0, 0, 0, 0]))))
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x165, 0, bytes(24))))
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x16A, 0, bytes(32))))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x7B1, 0, bytes([0x02, 0x10, 0x02, 0, 0, 0, 0, 0]))))

  def test_rx_checks_cover_harness_buses(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 6)


if __name__ == "__main__":
  unittest.main()
