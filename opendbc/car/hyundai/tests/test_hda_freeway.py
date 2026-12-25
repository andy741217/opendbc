import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai.carstate import NaviCANParser
from opendbc.car.hyundai.hyundaicanfd import create_camera_scc_messages, create_lfahda_cluster_camera_scc

DBC = "hyundai_canfd_generated_carrot"
CAR = {0x4A3: "0000000800000000", 0x4B4: "0000000000000000", 0x4B9: "0000808a32300100"}
CURVE = "c1078102ca07206c"
GERMANY, USA, KOREA, UKRAINE = "416414093e000000", "4164480b3e000000", "41649a093e000000", "4164240b3e000000"
HERE, AHEAD = {"0000808931300100", "0000018931300100"}, {"cc0701a941340000"}
POSITIONS = {"06000140808ac8ad", "06000940808ac8ad", "06001140808ac8ad", "06001940808ac8ad"}


class Drive:
  def __init__(self, corner_radar=2):
    parser = NaviCANParser(DBC, [("HDA_INFO_4A3", 0), ("NEW_MSG_4B4", 0)], 0)
    parser.update([(1, [(a, bytes.fromhex(CAR[a]), 0) for a in (0x4A3, 0x4B4)] + [(0x4B4, b"\1" * 8, 130)])])
    self.CS = NS(hda_info_4a3=dict(parser.vl["HDA_INFO_4A3"]), navi_position_4b4=parser.navi_position, brakeHoldActive=False, parkingBrake=False, ACCMode=0,
                 out=NS(vEgo=20.0, canValid=True, steeringAngleDeg=0.0))
    self.packer, self.frame, self.corner_radar = CANPacker(DBC), 0, corner_radar

  def run(self, enabled=True, hda=0, frames=1000, steering=None):
    self.CS.ACCMode = 1 if enabled else 4
    steering = enabled if steering is None else steering
    self.CS.lfahda_cluster = {"HDA_CntrlModSta": hda, "HDA_LFA_SymSta": 2}
    sent, self.curves = {a: [] for a in CAR}, []
    for _ in range(frames):
      for addr, dat, bus in create_camera_scc_messages(NS(carFingerprint="KIA_EV6"), self.packer, NS(ECAN=0, CAM=2), self.frame,
                                                       NS(enabled=enabled, latActive=steering), self.CS, NS(leadDistanceBars=2), self.corner_radar, False):
        if addr == 0x4BA:
          self.curves.append((bus, bytes(dat).hex()))
        if addr in sent:
          assert bus == 2
          sent[addr].append(bytes(dat).hex())
      self.frame += 1
    self.counts = {a: len(s) for a, s in sent.items()}
    return {a: set(s) - {"ff" * 8} for a, s in sent.items()}


class TestHdaFreeway(unittest.TestCase):
  def test_the_car_s_own_when_not_driving(self):
    drive = Drive()
    self.assertEqual(drive.run(enabled=False), {a: {dat} for a, dat in CAR.items()})
    self.assertEqual(drive.curves, [])
    drive.CS.brakeHoldActive = True
    self.assertEqual(drive.run(), {a: {dat} for a, dat in CAR.items()})

  def test_next_trial_as_cruise_ends(self):
    drive = Drive()
    trials = [{0x4A3: {info}, 0x4B4: POSITIONS, 0x4B9: segments}
              for info, segments in ((UKRAINE, AHEAD), (GERMANY, HERE), (GERMANY, AHEAD), (USA, AHEAD), (KOREA, AHEAD))]
    for trial in trials + trials[:1]:
      # known already before cruise comes on, from the first message
      self.assertEqual(drive.run(enabled=False, steering=True), trial)
      self.assertEqual(drive.run(frames=250)[0x4A3], trial[0x4A3])  # too short for a trial
      self.assertEqual(drive.run(enabled=False, steering=True), trial)
      self.assertEqual(drive.run(frames=6000), trial)
      self.assertEqual(sorted(drive.curves), [(2, CURVE)] * 90 + [(2, "ff" * 8)] * 90)
      self.assertEqual((drive.counts[0x4A3], drive.counts[0x4B4]), (300, 300))  # 5 Hz, as the car

  def test_not_claimed_while_only_steering_slowly(self):
    drive = Drive()
    drive.CS.out.vEgo = 15.
    self.assertEqual(drive.run(enabled=False, steering=True), {a: {dat} for a, dat in CAR.items()})
    self.assertEqual(drive.run()[0x4A3], {UKRAINE})

  def test_stays_where_hda_came_on(self):
    drive = Drive()
    for _ in range(3):
      drive.run()
      drive.run(enabled=False)
    for _ in range(3):
      sent = drive.run(hda=2)
      self.assertEqual((sent[0x4A3], sent[0x4B4], sent[0x4B9]), ({USA}, POSITIONS, set()))
      self.assertEqual(drive.run(enabled=False), {a: {dat} for a, dat in CAR.items()})

  def test_position_of_the_car_passes_unchanged(self):
    drive = Drive()
    drive.CS.navi_position_4b4 = bytes.fromhex("0c00454b3092d08c")
    self.assertEqual(drive.run(enabled=False)[0x4B4], {"0c00454b3092d08c"})
    drive.CS.navi_position_4b4 = drive.CS.hda_info_4a3 = None
    drive.run()
    self.assertEqual((drive.counts[0x4A3], drive.counts[0x4B4]), (0, 0))

  def test_icons_tell_the_state_of_the_adas_ecu(self):
    parser, packer = CANParser(DBC, [("LFAHDA_CLUSTER", 0)], 0), CANPacker(DBC)
    state = dict(parser.vl["LFAHDA_CLUSTER"])
    for steering, lfa, icon in ((False, 0, 0), (False, 1, 1), (True, 0, 1), (True, 1, 2), (True, 2, 2)):
      for hda in (0, 1, 2):
        CS = NS(lfahda_cluster=state | {"HDA_LFA_SymSta": lfa, "HDA_CntrlModSta": hda})
        msg, = create_lfahda_cluster_camera_scc(packer, CS, NS(ECAN=0), steering)
        sent = int.from_bytes(msg[1], "little")
        self.assertEqual((sent >> 47 & 3, sent >> 30 & 3), (icon, hda), (steering, lfa))


if __name__ == "__main__":
  unittest.main()
