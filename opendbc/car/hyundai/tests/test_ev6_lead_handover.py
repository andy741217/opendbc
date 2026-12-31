import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANParser
from opendbc.car import structs
from opendbc.car.hyundai.carstate import escc_template
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_ev6_adas_harness import escc_fingerprint_at_camera, ev6_adas_fingerprint
from opendbc.car.hyundai.values import CAR


def point(d, y, track=2100):
  return SimpleNamespace(measured=True, radarSource="corner430", trackId=track, dRel=d, yRel=y)


class TestEV6LeadHandover(unittest.TestCase):
  def setUp(self):
    clock = patch("opendbc.car.hyundai.hyundaicanfd.time.monotonic", return_value=10.0)
    self.clock = clock.start()
    self.addCleanup(clock.stop)
    self.start()

  def start(self, fingerprint=escc_fingerprint_at_camera):
    fp = fingerprint()
    cp = CarInterface.get_params(CAR.KIA_EV6, fp, [], True, False, False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.KIA_EV6, fp, [], True, False, False)
    self.ci = CarInterface(cp, cp_sp)
    self.cs = self.ci.CS
    self.ci.CC.escc = False  # with the ESCC 0x1EA is made here all the same, but not sent
    self.cs.out.canValid = True
    self.cs.out.cruiseState.available = True
    if self.cs.scc_control is None:
      self.cs.scc_control = escc_template("SCC_CONTROL")
      self.cs.adrv_0x1ea = escc_template("ADRV_0x1ea")
      self.cs.lfa = escc_template("LFA")
    self.cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
    self.cc.actuators.accel = 0.4
    self.sp = structs.CarControlSP(leadOne=structs.LeadData(dRel=20.0, yRel=2.0, vRel=-1.0, status=True, radarTrackId=35))
    self.parser = CANParser("hyundai_canfd_generated_carrot", [("SCC_CONTROL", 50), ("ADRV_0x1ea", 20)], 0)

  def run_frames(self, n, *points, age=0.0):
    for _ in range(n):
      self.clock.return_value += 0.01
      now = self.clock.return_value
      self.cs.ev6_cluster_radar_snapshot = (now - age, points)
      _, self.sent = self.ci.apply(self.cc.as_reader(), self.sp, int(now * 1e9))
      self.parser.update([int(now * 1e9), self.sent])
    self.assertTrue(self.parser.can_valid)
    return self.parser.vl["SCC_CONTROL"], self.parser.vl["ADRV_0x1ea"]

  def test_both_sides_and_harnesses(self):
    for fp in (escc_fingerprint_at_camera, ev6_adas_fingerprint):
      for sign, side, other in ((1, "LF", "RF"), (-1, "RF", "LF")):
        with self.subTest(fp=fp.__name__, side=side):
          self.start(fp)
          self.sp.leadOne.yRel = sign * 2.0
          points = [point(21, sign * 2.0), point(20, -sign * 2.0, 2101), point(-4, 3, 2102), point(-6, -3, 2103)]
          _, scene = self.run_frames(41, *points)
          self.assertEqual(scene[side + "_DETECT"], 1)  # wait for the actual cluster lead
          acc, scene = self.run_frames(10, *points)
          self.assertAlmostEqual(acc["ACC_ObjLatPos"], -sign * 2.0)
          self.assertAlmostEqual(acc["ACC_ObjDist"], 20.0)
          self.assertEqual(scene[side + "_DETECT"], 0)
          self.assertEqual([scene[s + "_DETECT"] for s in (other, "LR", "RR")], [1, 1, 1])

  def test_distance_hysteresis_and_identity(self):
    self.sp.leadOne.vRel = 0.0  # it keeps its distance
    _, scene = self.run_frames(51, point(23.0, 2))
    self.assertEqual(scene["LF_DETECT"], 1)  # enter strictly below 3 m
    for x, visible in ((22.9, 0), (24.0, 0), (24.9, 0), (25.0, 1), (24.0, 1)):
      _, scene = self.run_frames(5, point(x, 2))
      self.assertEqual(scene["LF_DETECT"], visible, x)
    self.run_frames(5, point(22.5, 2))
    self.sp.leadOne.radarTrackId += 1
    _, scene = self.run_frames(5, point(24.0, 2))
    self.assertEqual(scene["LF_DETECT"], 1)

  def test_centering_and_coasting(self):
    self.run_frames(51, point(20, 2))
    self.sp.leadOne.yRel = 0.0
    acc, scene = self.run_frames(10)
    self.assertEqual(scene["LF_DETECT"], 0)  # no ghost when the slot lock coasts
    self.assertAlmostEqual(self.ci.CC.cluster_handover.lateral, -1.88)
    self.assertAlmostEqual(acc["ACC_ObjLatPos"], -1.9)  # DBC resolution is 0.1 m
    acc, _ = self.run_frames(170)
    self.assertAlmostEqual(acc["ACC_ObjLatPos"], 0.0)

  def test_no_match_for_center_or_separate_lane(self):
    self.sp.leadOne.yRel = 1.49
    acc, scene = self.run_frames(51, point(20, 2))
    self.assertEqual((scene["LF_DETECT"], acc["ACC_ObjLatPos"]), (1, 0.0))
    self.sp.leadOne.yRel = 2.0
    _, scene = self.run_frames(40, point(20, 4, 2101))
    self.assertEqual(scene["LF_DETECT"], 1)

  def test_no_new_match_on_a_coasting_icon(self):
    self.sp.leadOne.yRel = 0.0
    self.run_frames(51, point(20, 2))
    self.sp.leadOne.yRel = 2.0
    acc, scene = self.run_frames(10)
    self.assertEqual((scene["LF_DETECT"], acc["ACC_ObjLatPos"]), (1, 0.0))

  def test_signed_lateral_limit_and_lead_change_between_scenes(self):
    self.sp.leadOne.yRel = -5.8
    acc, _ = self.run_frames(51, point(20, -5.8))
    self.assertAlmostEqual(acc["ACC_ObjLatPos"], 5.5)
    self.sp.leadOne.radarTrackId += 1
    acc, _ = self.run_frames(2, point(20, -5.8))
    self.assertAlmostEqual(acc["ACC_ObjLatPos"], 0.0)

  def test_preserves_factory_data(self):
    self.cs.scc_control.update(HUD_LEAD_INFO=2, ACC_ObjDist=36.0, ACC_ObjLatPos=-0.4)
    acc, scene = self.run_frames(51, point(20, 2))
    self.assertEqual(scene["LF_DETECT"], 1)
    self.assertAlmostEqual(acc["ACC_ObjDist"], 36.0)
    self.assertAlmostEqual(acc["ACC_ObjLatPos"], -0.4)
    self.cs.scc_control["ACC_ObjDist"] = 20.0
    acc, scene = self.run_frames(10, point(20, 2))
    self.assertEqual(scene["LF_DETECT"], 0)
    self.assertAlmostEqual(acc["ACC_ObjLatPos"], -0.4)
    self.cs.adrv_0x1ea.update(LF_DETECT=2, LF_DETECT_DISTANCE=20.0, LF_DETECT_LATERAL=2.0)
    _, scene = self.run_frames(10, point(20, 2))
    self.assertEqual((scene["LF_DETECT"], scene["LF_DETECT_DISTANCE"], scene["LF_DETECT_LATERAL"]), (2, 20.0, 2.0))

  def test_expiry_and_invalid_lead(self):
    for condition in ("stale", "invalid", "lost", "nan", "new"):
      with self.subTest(condition=condition):
        self.start()
        self.run_frames(51, point(20, 2))
        self.cs.out.canValid = condition != "invalid"
        self.sp.leadOne.status = condition != "lost"
        if condition == "nan":
          self.sp.leadOne.yRel = float("nan")
        if condition == "new":
          self.sp.leadOne = structs.LeadData(dRel=35.0, yRel=0.0, vRel=-1.0, status=True, radarTrackId=36)
          acc, scene = self.run_frames(50, point(20, 2))
          self.assertEqual((acc["ACC_ObjLatPos"], scene["LF_DETECT"]), (-2.0, 0))  # not yet: the icon and its side are still the old car's
          self.run_frames(60, point(20, 2))
        acc, scene = self.run_frames(10, point(20, 2), age=0.26 if condition == "stale" else 0.0)
        self.assertAlmostEqual(acc["ACC_ObjLatPos"], 0.0)
        self.assertEqual(scene["LF_DETECT"], int(condition not in ("stale", "invalid")))
        self.assertIsNone(self.ci.CC.cluster_handover.match)

  def test_display_fields_only(self):
    self.run_frames(51, point(20, 2))
    changed = self.sent
    # Keep the original lead visible in the comparison by using a centered target.
    self.start()
    self.sp.leadOne.yRel = 0.0
    self.run_frames(51, point(20, 2))
    self.assertEqual([(a, b) for a, _, b in changed], [(a, b) for a, _, b in self.sent])
    masks = {0x1A0: 0xffff | (0x1ff << 47), 0x1EA: 0xffff | (0x7ff << 46) | (0x7f << 64) | (7 << 72)}
    for (addr, before, _), (_, after, _) in zip(self.sent, changed, strict=True):
      delta = int.from_bytes(before, 'little') ^ int.from_bytes(after, 'little')
      self.assertEqual(delta & ~masks.get(addr, 0), 0, hex(addr))
