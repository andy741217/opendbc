import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaicanfd import create_camera_scc_messages


def segments(enabled, hda, brake_hold=False, corner_radar=2):
  CS = NS(lfahda_cluster={"HDA_CntrlModSta": hda, "HDA_LFA_SymSta": 2}, brakeHoldActive=brake_hold, parkingBrake=False,
          out=NS(vEgo=20.0, canValid=True, steeringAngleDeg=0.0))
  packer, out = CANPacker("hyundai_canfd_generated_carrot"), []
  for frame in range(500):
    for addr, dat, bus in create_camera_scc_messages(NS(carFingerprint="KIA_EV6"), packer, NS(ECAN=0, CAM=2), frame,
                                                     NS(enabled=enabled, latActive=enabled), CS, NS(leadDistanceBars=2), corner_radar, False):
      if addr == 0x4B9:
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


if __name__ == "__main__":
  unittest.main()
