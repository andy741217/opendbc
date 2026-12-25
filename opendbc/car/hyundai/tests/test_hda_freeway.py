import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai.hyundaicanfd import create_camera_scc_messages, create_lfahda_cluster_camera_scc


CAR_4A3 = "0000000800000000"


def segments(enabled, hda, brake_hold=False, corner_radar=2, address=0x4B9):
  CS = NS(lfahda_cluster={"HDA_CntrlModSta": hda, "HDA_LFA_SymSta": 2}, brakeHoldActive=brake_hold, parkingBrake=False,
          out=NS(vEgo=20.0, canValid=True, steeringAngleDeg=0.0))
  parser = CANParser("hyundai_canfd_generated_carrot", [("HDA_INFO_4A3", 0)], 0)
  parser.update([(1, [(0x4A3, bytes.fromhex(CAR_4A3), 0)])])
  CS.hda_info_4a3 = dict(parser.vl["HDA_INFO_4A3"])
  packer, out = CANPacker("hyundai_canfd_generated_carrot"), []
  for frame in range(500):
    for addr, dat, bus in create_camera_scc_messages(NS(carFingerprint="KIA_EV6"), packer, NS(ECAN=0, CAM=2), frame,
                                                     NS(enabled=enabled, latActive=enabled), CS, NS(leadDistanceBars=2), corner_radar, False):
      if addr == address:
        out.append((frame, bytes(dat).hex(), bus))
  return out


class TestHdaFreeway(unittest.TestCase):
  def test_freeway_only_while_driving(self):
    padding = [(f, "ff" * 8, 2) for f in (40, 50, 60)]
    freeway = [(f, "0000808931300100", 2) for f in (10, 20, 30)] + padding
    before = [(f, "0000808a32300100", 2) for f in (10, 20, 30)] + padding
    self.assertEqual(segments(True, 0), freeway)
    self.assertEqual(segments(True, 2), [], "quiet once HDA is on")
    self.assertEqual(segments(False, 0), before)
    self.assertEqual(segments(False, 2), before, "HDA is taken back after disengaging")
    self.assertEqual(segments(True, 0, brake_hold=True), before)
    self.assertEqual(segments(True, 0, corner_radar=0), [])

  def test_hda_info(self):
    def info(**kw):
      sent = segments(hda=0, address=0x4A3, **kw)
      self.assertEqual([(f, bus) for f, _, bus in sent], [(f, 2) for f in range(0, 500, 20)])  # 5 Hz, as the car
      return {dat for _, dat, _ in sent}
    self.assertEqual(info(enabled=True), {"41649a0940000100"})
    self.assertEqual(info(enabled=False), {CAR_4A3})
    self.assertEqual(info(enabled=True, brake_hold=True), {CAR_4A3})

  def test_icons_tell_the_state_of_the_adas_ecu(self):
    parser = CANParser("hyundai_canfd_generated_carrot", [("LFAHDA_CLUSTER", 0)], 0)
    packer = CANPacker("hyundai_canfd_generated_carrot")
    state = dict(parser.vl["LFAHDA_CLUSTER"])
    for steering, lfa, icon in ((False, 0, 0), (False, 1, 1), (True, 0, 1), (True, 1, 2), (True, 2, 2)):
      for hda in (0, 1, 2):
        CS = NS(lfahda_cluster=state | {"HDA_LFA_SymSta": lfa, "HDA_CntrlModSta": hda})
        msg, = create_lfahda_cluster_camera_scc(packer, CS, NS(ECAN=0), steering)
        sent = int.from_bytes(msg[1], "little")
        self.assertEqual((sent >> 47 & 3, sent >> 30 & 3), (icon, hda), (steering, lfa))


if __name__ == "__main__":
  unittest.main()
