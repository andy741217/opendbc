"""The car drives itself: only what the navigation tells the ADAS ECU is replaced, checked against the panda's safety code."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.hyundai import interface
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_ev6_adas_harness import FakeParams, ev6_adas_fingerprint
from opendbc.car.hyundai.values import CAR, HyundaiSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

NAVI = {0x4A3: "0000000800000000", 0x4B4: "0000000000000000"}
OTHERS = ("ACCELERATOR", "MDPS", "STEERING_SENSORS", "TCS", "CRUISE_BUTTONS_ALT", "ADAS_CMD_50_50ms", "FR_CMR_02_100ms",
          "MANUAL_SPEED_LIMIT_ASSIST", "DOORS_SEATBELTS", "BLINKERS")
OTHERS_ADAS = ("LFA", "ADRV_0x160", "ADRV_0x1da", "ADRV_0x1ea", "ADRV_0x200", "ADRV_0x345")
UKRAINE = "4164240b3e000000"


class Car:
  """The whole path from the messages of the car to the panda."""
  def __init__(self, intercept=True):
    original, interface.Params = interface.Params, lambda: FakeParams({"AdasNaviIntercept": intercept})
    try:
      self.CP = CarInterface.get_params(CAR.KIA_EV6, ev6_adas_fingerprint(), [], False, False, False)
      CP_SP = CarInterface.get_params_sp(self.CP, CAR.KIA_EV6, ev6_adas_fingerprint(), [], False, False, False)
      self.CI = CarInterface(self.CP, CP_SP)
    finally:
      interface.Params = original
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(self.CP.safetyConfigs[-1].safetyModel.raw, self.CP.safetyConfigs[-1].safetyParam)
    self.safety.init_tests()
    self.packer, self.carrot, self.frame = CANPacker("hyundai_canfd_generated"), CANPacker("hyundai_canfd_generated_carrot"), 0

  def step(self, kph, main=True, cruise=False, hda=0, enabled=False):
    t = self.frame * int(1e7)
    frames = [self.packer.make_can_msg("WHEEL_SPEEDS", 0, {f"WHL_Spd{w}Val": kph for w in ("FL", "FR", "RL", "RR")}),
              self.packer.make_can_msg("CRUISE_BUTTONS", 0, {"LDA_BTN": self.frame // 50 % 2, "ADAPTIVE_CRUISE_MAIN_BTN": self.frame // 70 % 2}),
              self.carrot.make_can_msg("SCC_CONTROL", 2, {"MainMode_ACC": main, "ACCMode": int(cruise)}),
              self.carrot.make_can_msg("LFAHDA_CLUSTER", 2, {"HDA_CntrlModSta": hda, "HDA_LFA_SymSta": 2}),
              *(self.packer.make_can_msg(name, 0, {}) for name in OTHERS), *(self.carrot.make_can_msg(name, 2, {}) for name in OTHERS_ADAS),
              *((a, bytes.fromhex(d), 0) for a, d in NAVI.items())]
    for addr, dat, bus in frames:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    CS, _ = self.CI.update([(t, frames)])
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = enabled
    CC.actuators.torque, CC.actuators.accel = 0.5, 1.0
    CC.cruiseControl.cancel = enabled
    actuators, sent = self.CI.apply(CC.as_reader(), structs.CarControlSP(), t)
    self.frame += 1
    return CS, actuators, sent

  def run(self, seconds, *args, **kwargs):
    sent = {}
    for _ in range(round(seconds * 100)):
      self.CS, self.actuators, messages = self.step(*args, **kwargs)
      for addr, dat, bus in messages:
        assert self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (hex(addr), bytes(dat).hex())
        sent.setdefault((addr, bus), []).append(bytes(dat).hex())
    return sent


class TestNaviIntercept(unittest.TestCase):
  def test_off_unless_chosen(self):
    cp = Car(intercept=False).CP
    self.assertEqual(cp.safetyConfigs[-1].safetyParam, 34845)  # as before
    self.assertTrue(cp.openpilotLongitudinalControl)
    cp = Car().CP
    param = cp.safetyConfigs[-1].safetyParam
    self.assertTrue(param & HyundaiSafetyFlags.CANFD_NAVI_INTERCEPT)
    self.assertFalse(param & (HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_BLINKER_KICK))
    self.assertFalse(cp.openpilotLongitudinalControl)

  def test_only_the_navigation_and_only_on_a_fast_road(self):
    car = Car()
    own = {(a, 2): {d} for a, d in NAVI.items()}
    for args in ({"kph": 0}, {"kph": 55}, {"kph": 100, "main": False}):
      car.run(1, **args)
      self.assertEqual({k: set(v) for k, v in car.run(10, **args).items()}, own, args)
    sent = car.run(10, 100)
    self.assertEqual(set(sent), {(a, 2) for a in (0x4A3, 0x4B4, 0x4B9, 0x4BA)})
    self.assertEqual(set(sent[0x4A3, 2]), {UKRAINE})  # known before cruise comes on
    self.assertEqual(len(set(car.run(9, 100, cruise=True)[0x4A3, 2])), 3)
    self.assertEqual(len(set(car.run(9, 55, cruise=True)[0x4A3, 2])), 3)  # until 50
    car.run(1, 48, cruise=True)
    self.assertEqual({k: set(v) for k, v in car.run(10, 48, cruise=True).items()}, own)

  def test_stays_where_hda_came_on(self):
    car = Car()
    car.run(1, 100)
    self.assertEqual(set(car.run(20, 100, cruise=True, hda=2)[0x4A3, 2]), {UKRAINE})

  def test_openpilot_neither_drives_nor_takes_itself_for_engaged(self):
    car = Car()
    self.assertLessEqual({a for a, _ in car.run(20, 100, cruise=True, enabled=True)}, {0x4A3, 0x4B4, 0x4B9, 0x4BA})
    self.assertEqual((car.actuators.torque, car.actuators.torqueOutputCan, car.actuators.accel), (0, 0, 0))
    self.assertFalse(car.CS.cruiseState.enabled or car.CS.cruiseState.available)
    for _ in range(200):
      CS, _, _ = car.step(100, cruise=True)
      self.assertEqual(len(CS.buttonEvents), 0)


if __name__ == "__main__":
  unittest.main()
