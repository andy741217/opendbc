import math
import unittest
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai import interface, radar_interface as hri, rear_scan as rs
from opendbc.car.hyundai.hyundaicanfd import (CanBus, ClusterLamps, create_acc_control_scc2, create_camera_scc_messages, fill_cluster_lead,
                                              fill_ev6_cluster_corner_targets)
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.values import CAR, CarControllerParams, HyundaiExtFlags, HyundaiFlags, HyundaiSafetyFlags
from opendbc.can import CANPacker, CANParser
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadDataCarController
from opendbc.car import structs


RLOG_PARAMS = {
  "HyundaiCameraSCC": 1,
  "CanfdHDA2": 1,
  "EnableRadarTracks": 1,
  "EnableCornerRadar": 2,
  "HyundaiCanfdClusterDirectTx": 1,
  "CanfdBlinkerKick": 1,
}


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get_int(self, key):
    return int(self.values.get(key, 0) or 0)

  def get_bool(self, key):
    return bool(self.values.get(key, 0))


def ev6_adas_fingerprint():
  fp = gen_empty_fingerprint()
  for addr, size in {
    0x35: 32, 0x50: 16, 0x51: 32, 0x130: 16, 0x160: 16, 0x165: 24, 0x16A: 32, 0x175: 24,
    0x1A0: 32, 0x1AA: 16, 0x1BA: 24, 0x1CF: 8, 0x1DA: 32, 0x1E0: 16, 0x1EA: 32, 0x1FA: 32,
    0x200: 8, 0x210: 32, 0x2A4: 24, 0x345: 8, 0x3C1: 8, 0xA0: 24, 0xEA: 24, 0x12A: 16,
  }.items():
    # populate the address on the bus used by the rlog ADAS-harness topology
    if addr == 0x50:
      fp[1][addr] = size
    elif addr in (0x12A, 0x1A0, 0x1E0, 0x1EA, 0x200, 0x160, 0x345, 0x1DA):
      fp[2][addr] = size
    elif addr in (0x51, 0x210, 0x2A4):
      fp[1][addr] = size
    else:
      fp[0][addr] = size
  for addr in range(0x180, 0x185):
    fp[1][addr] = 32
  return fp


class TestEV6ADASHarness(unittest.TestCase):
  def setUp(self):
    self._orig_params = interface.Params
    interface.Params = lambda: FakeParams(RLOG_PARAMS)

  def tearDown(self):
    interface.Params = self._orig_params

  def test_cluster_lead(self):
    none = {"ACC_ObjDist": 204.6, "ACC_ObjRelSpd": 239.5, "ACC_ObjLatPos": 0.0, "HUD_LEAD_INFO": 0, "aReqValue": -0.5}
    values = dict(none)
    fill_cluster_lead(values, (18.0, -1.2))
    self.assertEqual(values, {"ACC_ObjDist": 18.0, "ACC_ObjRelSpd": -1.2, "ACC_ObjLatPos": 0.0, "HUD_LEAD_INFO": 2, "aReqValue": -0.5})
    # the car's own lead comes first, and without a usable lead nothing changes
    own = {**none, "ACC_ObjDist": 25.0, "HUD_LEAD_INFO": 1}
    for start, lead in ((own, (18.0, -1.2)), (none, None), (none, (float("nan"), 0.0)), (none, (0.0, 0.0))):
      values = dict(start)
      fill_cluster_lead(values, lead)
      self.assertEqual(values, start)

  def lamps(self, nav=(False, False), probs=(.9, .9, .9, .9), state="off", seconds=3.0, lamps=None, enabled=True, **out):
    out = {**dict(vEgo=15.0, canValid=True, steerFaultTemporary=False, steerFaultPermanent=False, leftBlindspot=False, rightBlindspot=False), **out}
    CS = SimpleNamespace(out=SimpleNamespace(**out), cluster_nav=nav, modelV2=SimpleNamespace(laneLineProbs=probs, meta=SimpleNamespace(laneChangeState=state)))
    lamps = lamps or ClusterLamps()
    self.now = getattr(self, "now", 0.0)
    for _ in range(round(seconds / 0.05)):
      self.now += 0.05
      lamps.update(CS, SimpleNamespace(enabled=enabled, longActive=enabled, latActive=enabled), self.now)
    return lamps.nav, lamps.lane_change

  def test_cluster_lamps(self):
    self.assertEqual(self.lamps(), (0, 2))
    self.assertEqual(self.lamps(nav=(True, False)), (1, 2))
    self.assertEqual(self.lamps(nav=(True, True)), (2, 2))
    self.assertEqual(self.lamps(nav=(True, True), enabled=False), (0, 0))
    self.assertEqual(self.lamps(canValid=False), (0, 0))
    self.assertEqual(self.lamps(steerFaultTemporary=True), (0, 0))
    self.assertEqual(self.lamps(vEgo=8.0), (0, 1))
    self.assertEqual(self.lamps(probs=(.1, .9, .9, .1)), (0, 1))
    self.assertEqual(self.lamps(probs=(.9, .9, .9, .1), leftBlindspot=True), (0, 1))
    self.assertEqual(self.lamps(probs=(.9, .9, .9, .1), rightBlindspot=True), (0, 2))
    self.assertEqual(self.lamps(probs=(.1, .1, .1, .1), state="laneChangeStarting"), (0, 2))
    # no flicker, but off at once
    lamps = ClusterLamps()
    self.assertEqual(self.lamps(nav=(True, True), lamps=lamps), (2, 2))
    self.assertEqual(self.lamps(nav=(True, False), vEgo=8.0, seconds=1.0, lamps=lamps), (2, 2))
    self.assertEqual(self.lamps(nav=(True, False), vEgo=8.0, lamps=lamps), (1, 1))
    self.assertEqual(self.lamps(enabled=False, seconds=0.05, lamps=lamps), (0, 0))

  def test_cluster_lamps_fill_only_dark_ones(self):
    dbc = "hyundai_canfd_generated_carrot"
    packer, CAN, hud = CANPacker(dbc), SimpleNamespace(ECAN=0, CAM=2), SimpleNamespace(leadDistanceBars=2)
    def send(nav, lane, oper=0, mode=0, message=0, enabled=True):
      stock = CANParser(dbc, [("SCC_CONTROL", 50), ("ADRV_0x1ea", 20)], 2)
      stock.update([1, [packer.make_can_msg("SCC_CONTROL", 2, {"NSCCOper": oper, "NSCCOnOff": 1, "VSetDis": 60}),
                        packer.make_can_msg("ADRV_0x1ea", 2, {"HDA_MODE2": mode, "AUTOLANECHANGE_MSG": message, "LANELINE_LEFT_POSITION": 15})]])
      out = SimpleNamespace(cruiseState=SimpleNamespace(available=True), vEgo=15.0, aEgo=0.0, steeringAngleDeg=0.0, canValid=True)
      CS = SimpleNamespace(scc_control=dict(stock.vl["SCC_CONTROL"]), adrv_0x1ea=dict(stock.vl["ADRV_0x1ea"]), out=out)
      acc, _ = create_acc_control_scc2(packer, CAN, enabled, 0.0, 0.5, False, False, 60, hud, CS, nav_lamp=nav)
      scene = create_camera_scc_messages(SimpleNamespace(carFingerprint="KIA_EV6"), packer, CAN, 5, SimpleNamespace(enabled=enabled, latActive=enabled), CS,
                                         hud, 0, False, lane_change_lamp=lane)
      shown = CANParser(dbc, [("SCC_CONTROL", 50), ("ADRV_0x1ea", 20)], 0)
      self.assertEqual(shown.update([1, [acc, *scene]]), {0x1A0, 0x1EA})
      return dict(shown.vl["SCC_CONTROL"]), dict(shown.vl["ADRV_0x1ea"])
    def lit(*args, **kwargs):
      acc, scene = send(*args, **kwargs)
      return acc["NSCCOper"], scene["HDA_MODE2"]
    self.assertEqual(lit(1, 2), (1, 2))
    self.assertEqual(lit(2, 1), (2, 1))
    self.assertEqual(lit(0, 0), (0, 0))
    self.assertEqual(lit(2, 2, oper=3, mode=5), (3, 5))
    self.assertEqual(lit(2, 2, oper=1, mode=1), (1, 1))
    self.assertEqual(lit(2, 2, message=3), (2, 0))
    self.assertEqual(lit(2, 0, enabled=False), (0, 0))
    # nothing else in the two messages changes
    for dark, bright in zip(send(0, 0), send(2, 2), strict=True):
      self.assertLessEqual({k for k in dark if dark[k] != bright[k]}, {"NSCCOper", "NSCCOnOff", "HDA_MODE2", "CHECKSUM", "COUNTER"})

  def test_cluster_lead_hold(self):
    c = LeadDataCarController(None)
    def feed(status, frames, distance=20.0):
      for _ in range(frames):
        c.update_lead_data(SimpleNamespace(leadOne=SimpleNamespace(status=status, dRel=distance, vRel=-1.0), leadTwo=None))
      return c.cluster_lead
    self.assertIsNone(feed(True, 20))               # only a flash
    shown = feed(True, 60)
    self.assertAlmostEqual(shown[0], 20.0, delta=0.3)
    self.assertEqual(shown[1], -1.0)
    self.assertEqual(feed(False, 30, 0.0), shown)  # drops out for a moment
    self.assertIsNone(feed(False, 40, 0.0))

  def test_cluster_lead_does_not_jump(self):
    c = LeadDataCarController(None)
    def feed(distance, speed=0.0):
      c.update_lead_data(SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=distance, vRel=speed), leadTwo=None))
      return c.cluster_lead
    for _ in range(100):
      feed(52.0)
    # two cars ahead that take turns, as on 12-31: the icon stays with the first, what we drive by does not wait
    for i in range(400):
      raw = 61.0 if i // 10 % 2 else 52.0
      self.assertAlmostEqual(feed(raw)[0], 52.0, delta=0.1)
      self.assertEqual(c.lead_distance, raw)
    # one that stays nearer is there within a second and gets there without a jump
    way = [feed(40.0)[0] for _ in range(150)]
    self.assertAlmostEqual(way[-1], 40.0, delta=0.2)
    self.assertLess(way[80], 42.5)
    self.assertLess(max(abs(b - a) for a, b in zip(way, way[1:], strict=False)), 0.6)
    # a car that approaches is followed without a lag
    for i in range(300):
      shown = feed(40.0 - 0.05 * i, -5.0)[0]
    self.assertAlmostEqual(shown, 40.0 - 0.05 * 299, delta=0.2)

  def test_car_params_match_rlog(self):
    cp = CarInterface.get_params(CAR.KIA_EV6, ev6_adas_fingerprint(), [], True, False, False)
    self.assertEqual(cp.flags, 134227977)  # CANFD_LKA_STEER_MSG | CANFD_CAMERA_SCC | EV | CANFD | HAS_BSM(bit27)
    self.assertTrue(cp.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.assertTrue(cp.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    self.assertEqual(cp.extFlags, 532612)
    self.assertEqual(cp.extFlags, int(HyundaiExtFlags.NAVI_CLUSTER | HyundaiExtFlags.RADAR_GROUP1 |
                                      HyundaiExtFlags.CORNER_RADAR_OBJECTS_180 | HyundaiExtFlags.CANFD_INDICATOR_HOLD))
    self.assertEqual(cp.safetyConfigs[-1].safetyParam, 34845)
    self.assertEqual(cp.safetyConfigs[-1].safetyParam,
                     int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC |
                         HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_CLUSTER_DIRECT_TX |
                         HyundaiSafetyFlags.CANFD_BLINKER_KICK))
    self.assertTrue(cp.openpilotLongitudinalControl)
    self.assertFalse(cp.pcmCruise)
    self.assertFalse(cp.radarUnavailable)
    self.assertEqual(cp.safetyConfigs[-1].safetyModel, structs.CarParams.SafetyModel.hyundaiCanfd)

    CAN = CanBus(cp)
    self.assertEqual((CAN.ECAN, CAN.ACAN, CAN.CAM), (0, 1, 2))

  def test_harness_hardcoded_when_params_unset(self):
    interface.Params = lambda: FakeParams({})
    cp = CarInterface.get_params(CAR.KIA_EV6, ev6_adas_fingerprint(), [], False, False, False)
    self.assertEqual(cp.flags, 134227977)
    self.assertEqual(cp.extFlags, 532612)
    self.assertEqual(cp.safetyConfigs[-1].safetyParam, 34845)
    self.assertTrue(cp.openpilotLongitudinalControl)

  def test_can_parser_set_on_adas_harness(self):
    cp = CarInterface.get_params(CAR.KIA_EV6, ev6_adas_fingerprint(), [], True, False, False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.KIA_EV6, ev6_adas_fingerprint(), [], True, False, False)
    ci = CarInterface(cp, cp_sp)
    self.assertIn("carrot_pt", ci.can_parsers)
    self.assertIn("carrot_cam", ci.can_parsers)
    self.assertEqual(ci.can_parsers["carrot_pt"].bus, 0)
    self.assertEqual(ci.can_parsers["carrot_cam"].bus, 2)


class TestSurroundObjects(unittest.TestCase):
  """Corner radar object lists 0x279-0x287 (first bank) and 0x241-0x24F (second bank)."""
  EMPTY = (0x7FF << 64).to_bytes(24, "little")

  def setUp(self):
    self.packer = CANPacker("hyundai_canfd_rear_scan")
    self.rcp = CANParser("hyundai_canfd_rear_scan", [(a, 20) for bank in rs.SURROUND_BANKS for a in bank], 1)
    self.objects = rs.SurroundObjects()

  def frame(self, x, y, vx, number, vy=0, length=4.4):
    return self.packer.make_can_msg("CORNER_OBJECT_279", 1, {"X": x, "Y": y, "VX": vx, "VY": vy, "ID": number, "LENGTH": length})[1]

  def feed(self, t, first=(), second=(), bus=1):
    frames = [(base + i, bank[i] if i < len(bank) else self.EMPTY, bus) for base, bank in ((0x279, first), (0x241, second)) for i in range(4)]
    self.rcp.update([(int(t * 1e9), frames)])
    return self.objects.points(self.rcp, t)

  def test_real_frame(self):
    # an oncoming car next to us, recorded 2026-12-23
    self.rcp.update([(1, [(0x279, bytes.fromhex("f45948a700590269f45f05d503f01f0013d0c292a20a0000"), 1)])])
    self.assertEqual([round(v, 1) for v in self.rcp.vl["CORNER_OBJECT_279"].values()], [39, 4.4, -1.2, 8.5, -8.6, 0.0, 1.9, 180])

  def test_position(self):
    (number, d, y, v), = self.feed(1.0, [self.frame(-10, 3.2, 2, 5), self.frame(20, 0, 0, 6), self.frame(-120, 0, 0, 7)])
    self.assertEqual((number, round(d, 2), round(y, 2), round(v, 2)), (2100, -12.1, 3.5, 2))

  def test_a_passing_car_is_followed_until_it_is_ahead(self):
    seen = [self.feed(1.0 + i * 0.05, [self.frame(-12 + i * 0.25, 3.2, 5, 5), self.frame(-0.5 + i * 0.05, 0.4, 1, 6)]) for i in range(80)]
    self.assertEqual({p[0] for points in seen for p in points if p[2] > 2}, {2100})
    self.assertEqual([len([p for p in points if p[2] > 2]) for points in seen], [1] * 80)
    self.assertFalse(any(abs(p[2]) < 1.5 for points in seen for p in points))  # what is right ahead is left to the front radar
    self.assertEqual(self.feed(9.0, [self.frame(10.5, 3.2, 5, 5)]), [])

  def test_ids(self):
    # the same radar id twice in one cycle, then both move and swap slots
    a = {round(d): n for n, d, *_ in self.feed(1.0, [self.frame(-10, 3, 2, 5), self.frame(-30, -3, 0, 5)])}
    b = {round(d): n for n, d, *_ in self.feed(1.05, [self.frame(-30, -3, 0, 5), self.frame(-9.9, 3, 2, 5)])}
    self.assertEqual((a[-12], a[-32]), (b[-12], b[-32]))
    self.assertEqual(len(set(a.values())), 2)
    # reused for something elsewhere
    self.assertNotIn(self.feed(1.1, [self.frame(-20, 0, 0, 5)])[0][0], a.values())

  def test_both_banks(self):
    # one car in both banks and one that only the second bank has
    a = self.feed(1.0, [self.frame(-10, 3, 2, 5)], [self.frame(-10.5, 3.3, 2, 9), self.frame(-30, -3, 1, 5, 0.8)])
    self.assertEqual([round(p[1] + rs.SURROUND_HALF_LENGTH) for p in a], [-10, -30])
    # the car keeps its number when only the other bank still sees it, and when the first one is back
    b = self.feed(1.05, [], [self.frame(-10.4, 3.3, 2, 9), self.frame(-30, -3, 1, 5, 0.8)])
    c = self.feed(1.1, [self.frame(-9.8, 3, 2, 6)], [self.frame(-10.3, 3.3, 2, 9), self.frame(-29.9, -3, 1, 5, 0.8)])
    self.assertEqual({p[0] for p in a}, {p[0] for p in b})
    self.assertEqual({p[0] for p in a}, {p[0] for p in c})

  def test_stale_and_other_bus(self):
    self.feed(1.0, [self.frame(-10, 0, 0, 1)])
    self.assertEqual(self.objects.points(self.rcp, 1.5), [])
    self.assertEqual(self.feed(2.0, [self.frame(-10, 0, 0, 1)], bus=0), [])

  def test_length(self):
    (number, *_), = self.feed(1.0, [self.frame(-10, 3.2, 2, 5, length=2.2)])
    self.assertAlmostEqual(self.objects.tracks[number][-1], 2.2)

  def test_never_given_to_control(self):
    interface.Params = lambda: FakeParams(RLOG_PARAMS)
    CP = CarInterface.get_params(CAR.KIA_EV6, ev6_adas_fingerprint(), [], True, False, False)
    ri = hri.RadarInterface(CP, None)
    others = [(a, bytes(32), 1) for a in [*range(0x180, 0x185), *range(0x210, 0x220)]]
    rd = ri.update([(1_000_000_000, [(0x279, self.frame(-10, 3, 2, 5), 1), *others])])
    self.assertFalse(rd.errors.canError)
    self.assertEqual([p.trackId for p in rd.displayPoints if p.trackId >= 2100], [2100])
    self.assertEqual([p for p in rd.points if p.trackId >= 2100], [])


if __name__ == "__main__":
  unittest.main()


class TestEV6ADASRadar(unittest.TestCase):
  def setUp(self):
    self._orig_interface_params = interface.Params
    self._orig_radar_params = hri.Params
    interface.Params = lambda: FakeParams(RLOG_PARAMS)
    hri.Params = lambda: FakeParams(RLOG_PARAMS)
    cp = CarInterface.get_params(CAR.KIA_EV6, ev6_adas_fingerprint(), [], True, False, False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.KIA_EV6, ev6_adas_fingerprint(), [], True, False, False)
    self.CP = cp
    self.CP_SP = cp_sp

  def tearDown(self):
    interface.Params = self._orig_interface_params
    hri.Params = self._orig_radar_params

  def test_radar_uses_hardcoded_ev6_settings_with_empty_params(self):
    hri.Params = lambda: FakeParams({})
    ri = hri.RadarInterface(self.CP, self.CP_SP)
    self.assertEqual(ri.radar_track_mode, 1)
    self.assertEqual(ri.enable_corner_radar, 2)
    self.assertTrue(ri.radar_tracks)
    self.assertTrue(ri.corner_object_180_tracks)

  def test_radar_parsers_selected_from_ext_flags(self):
    ri = hri.RadarInterface(self.CP, self.CP_SP)
    self.assertTrue(ri.radar_group1)
    self.assertTrue(ri.radar_tracks)
    self.assertIsNotNone(ri.rcp_tracks)
    self.assertIsNotNone(ri.rcp_corner_objects_180)
    self.assertIsNone(ri.rcp_corner_objects)
    self.assertIsNotNone(ri.rcp_scc)

  def test_front_tracks_and_corner_180_points(self):
    ri = hri.RadarInterface(self.CP, self.CP_SP)
    group1_packer = CANPacker("hyundai_canfd_radar_generated")
    corner_packer = CANPacker("hyundai_canfd_corner_radar_180_generated")
    scc_packer = CANPacker("hyundai_canfd_generated")

    frames = []
    for addr in range(0x210, 0x220):
      msg = group1_packer.make_can_msg(f"RADAR_TRACK_{addr:x}", 1, {
        "VALID_CNT1": 20, "LONG_DIST1": 20.0 + (addr - 0x210), "LAT_DIST1": -1.0,
        "REL_SPEED1": -2.0, "REL_ACCEL1": 0.0, "LAT_SPEED1": 0.0,
        "VALID_CNT2": 20, "LONG_DIST2": 30.0 + (addr - 0x210), "LAT_DIST2": 1.5,
        "REL_SPEED2": 1.0, "REL_ACCEL2": 0.0, "LAT_SPEED2": 0.0,
      })
      frames.append((msg[0], msg[1], 1))
    for addr in range(0x180, 0x185):
      msg = corner_packer.make_can_msg(f"CORNER_RADAR_180_OBJECTS_{addr:x}", 1, {
        "SLOT1_QUAL_LEVEL": 80, "SLOT1_AGE": 1, "SLOT1_OBJECT_ID": 7 + (addr - 0x180),
        "SLOT1_REL_POS_X": 8.0, "SLOT1_REL_POS_Y": 2.0, "SLOT1_REL_VEL_X": 0.5,
        "SLOT1_REL_VEL_Y": 0.0, "SLOT1_REL_ACCEL_X": 0.0,
      })
      frames.append((msg[0], msg[1], 1))

    rd = ri.update([(1_000_000_000, frames)])
    self.assertIsNotNone(rd)
    by_source = {}
    for pt in rd.points:
      by_source.setdefault(str(pt.radarSource), []).append(pt)
    self.assertIn("frontRadar", by_source)
    self.assertIn("corner180", by_source)
    self.assertEqual(len(by_source["frontRadar"]), 32)
    self.assertEqual(len(by_source["corner180"]), 5)
    self.assertAlmostEqual(by_source["frontRadar"][0].dRel, 20.0, places=3)
    self.assertAlmostEqual(by_source["frontRadar"][1].dRel, 21.0, places=3)
    self.assertAlmostEqual(by_source["corner180"][0].dRel, 8.0, places=3)
    self.assertAlmostEqual(by_source["corner180"][0].yRel, 2.0, places=3)
    self.assertEqual(len(rd.displayPoints), len(rd.points))


  def test_front_track_state(self):
    ri = hri.RadarInterface(self.CP, self.CP_SP)
    packer = CANPacker("hyundai_canfd_radar_generated")

    def cycle(i, state, coast_age, valid=20):
      frames = [(*packer.make_can_msg(f"RADAR_TRACK_{addr:x}", 1, {
        "VALID_CNT1": valid, "LONG_DIST1": 20.0, "STATE1": state, "COAST_AGE1": coast_age,
        "VALID_CNT2": 20, "LONG_DIST2": 30.0, "STATE2": 3, "COAST_AGE2": 0})[:2], 1) for addr in range(0x210, 0x220)]
      points = {p.trackId: p.trackState for p in ri.update([(int((1 + i * 0.05) * 1e9), frames)]).points if str(p.radarSource) == "frontRadar"}
      return points.get(32), points[48]

    self.assertEqual(cycle(0, 3, 0), (3, 3))
    self.assertEqual(cycle(1, 4, 7), (4 | 7 << 3, 3))
    self.assertEqual(cycle(2, 0, 0, valid=0), (None, 3))     # the slot is given up
    self.assertEqual(cycle(3, 2, 0), (2 | 1 << 7, 3))        # and holds another target


class TestFillEV6ClusterRearScan(unittest.TestCase):
  @staticmethod
  def point(source, x, y, track_id=2000, measured=True):
    from types import SimpleNamespace
    return SimpleNamespace(measured=measured, trackId=track_id, radarSource=source, dRel=x, yRel=y)

  @staticmethod
  def empty_values():
    return {f"{slot}_DETECT": 0 for slot in ("LF", "RF", "LR", "RR")}

  def test_rear_scan_fills_quadrant_by_sign(self):
    # Rear points fill LR/RR; as the vehicle passes side-front the same
    # rearScan point hands off to LF/RF instead of disappearing.
    values = self.empty_values()
    fill_ev6_cluster_corner_targets(values, [
      self.point("rearScan", -3.0, 3.6, 2000),
      self.point("rearScan", -5.0, -3.6, 2001),
      self.point("rearScan", 4.0, -3.6, 2002),
    ])
    self.assertEqual((values["LR_DETECT"], values["LR_DETECT_DISTANCE"], values["LR_DETECT_LATERAL"]), (1, 3.0, 3.1))
    self.assertEqual((values["RR_DETECT"], values["RR_DETECT_DISTANCE"], values["RR_DETECT_LATERAL"]), (1, 5.0, 3.1))
    self.assertEqual((values["RF_DETECT"], values["RF_DETECT_DISTANCE"], values["RF_DETECT_LATERAL"]), (1, 4.0, 3.1))
    self.assertEqual(values["LF_DETECT"], 0)

  def test_rear_scan_front_corner_priority_and_cap(self):
    # Corner object in LF wins over a rearScan front point; front distance
    # beyond 15 m and near-origin points never fill.
    values = self.empty_values()
    fill_ev6_cluster_corner_targets(values, [
      self.point("corner180", 6.0, 3.0, 1500),
      self.point("rearScan", 4.0, 3.6, 2000),
    ])
    self.assertEqual((values["LF_DETECT"], values["LF_DETECT_DISTANCE"]), (1, 6.0))
    for bad in (self.point("rearScan", 15.1, 3.6), self.point("rearScan", 0.2, 3.6)):
      values = self.empty_values()
      fill_ev6_cluster_corner_targets(values, [bad])
      self.assertEqual(values["LF_DETECT"], 0, bad)

  def test_rear_scan_priority_and_gates(self):
    # Camera value already in LR wins; corner object in RR wins over rear scan.
    values = self.empty_values()
    values.update({"LR_DETECT": 2, "LR_DETECT_DISTANCE": 9.0, "LR_DETECT_LATERAL": 3.0})
    fill_ev6_cluster_corner_targets(values, [
      self.point("corner180", -4.0, -3.0, 1500),
      self.point("rearScan", -2.0, 3.6, 2000),
      self.point("rearScan", -2.0, -3.6, 2001),
    ])
    self.assertEqual((values["LR_DETECT"], values["LR_DETECT_DISTANCE"]), (2, 9.0))
    self.assertEqual((values["RR_DETECT"], values["RR_DETECT_DISTANCE"]), (1, 4.0))

    for bad in (self.point("rearScan", -0.2, 3.6), self.point("rearScan", -25.6, 3.6),
                self.point("rearScan", -3.0, 1.3), self.point("rearScan", -3.0, 6.4),
                self.point("rearScan", -3.0, 3.6, measured=False),
                self.point("rearScan", float("nan"), 3.6)):
      values = self.empty_values()
      fill_ev6_cluster_corner_targets(values, [bad])
      self.assertEqual(values["LR_DETECT"], 0, bad)

  def test_rear_object_shown_at_standstill_without_bcw(self):
    from opendbc.car.hyundai.rear_scan import RearScanTracker
    # x=-4.0 m, y=+3.0 m, object id 7 (0.1 m per bit)
    dat = ((7 << 24) | ((-40 & 0xFFF) << 64) | (30 << 76)).to_bytes(24, "little")
    tracker = RearScanTracker()
    ms = 1_000_000
    for i in range(10):
      t = (1000 + 50 * i) * ms
      tracker.observe(t, 1, 0x279, dat)
      moving = tracker.points(t)
      self.assertEqual(moving, [])  # moving without BCW: nothing, as before
    tracker = RearScanTracker()
    shown = []
    for i in range(10):
      t = (1000 + 50 * i) * ms
      tracker.observe(t, 1, 0x279, dat)
      shown.append(tracker.points(t, True))
    self.assertEqual(shown[5], [])  # not yet confirmed (250 ms)
    self.assertEqual(shown[6], [(2000, -4.0, 3.0, 0.0)])
    self.assertEqual(tracker.points(t + 50 * ms), [])  # driving off clears it

  def test_cluster_car_passing_us_is_never_left_out(self):
    # A car drives past on either side while another one is already shown further ahead (or behind).
    for side, sign in (("L", 1), ("R", -1)):
      for first, far in (("R", 30.0), ("F", -15.0)):
        way = 1 if first == "R" else -1
        lock, shown = {}, []
        for i in range(60):
          x = way * (-3.0 + 0.1 * i)
          if abs(x) < 0.4:
            x = math.copysign(0.4, x)
          values = {f"{s}_DETECT": 0 for s in ("LF", "RF", "LR", "RR")}
          points = [SimpleNamespace(measured=True, radarSource="corner180", trackId=t, dRel=d, yRel=sign * 3.2)
                    for t, d in ((2000, x), (4155, far))]
          fill_ev6_cluster_corner_targets(values, points, lock, i * 0.05)
          slot = side + ("F" if x > 0 else "R")
          shown.append(values[f"{slot}_DETECT"] == 1 and values[f"{slot}_DETECT_DISTANCE"] == abs(x))
        assert all(shown), (side, first, shown)

  def test_cluster_target_lock(self):
    lock = {}
    def show(now, *points):
      values = self.empty_values()
      fill_ev6_cluster_corner_targets(values, list(points), lock, now)
      return (values["LR_DETECT"], values.get("LR_DETECT_DISTANCE")) if values["LR_DETECT"] else None

    car = self.point("corner180", -8.0, 3.0, 1500)
    near = self.point("corner180", -4.0, 3.0, 1501)
    self.assertEqual(show(0.00, car), (1, 8.0))
    self.assertEqual(show(0.05, car, self.point("corner180", -7.0, 3.0, 1502)), (1, 8.0))  # slightly nearer: ignored
    self.assertEqual(show(0.10, car, near), (1, 8.0))  # much nearer: wait
    self.assertEqual(show(0.35, car, near), (1, 4.0))  # still there: switch
    self.assertEqual(show(0.50), (1, 4.0))             # short dropout: hold
    self.assertIsNone(show(0.70))                      # gone
    self.assertEqual(show(1.00, car), (1, 8.0))
    # the same object passing to the front must not leave a copy behind
    self.assertIsNone(show(1.05, self.point("corner180", 1.0, 3.0, 1500)))

  def test_rear_scan_nearest_per_side(self):
    values = self.empty_values()
    fill_ev6_cluster_corner_targets(values, [
      self.point("rearScan", -8.0, 3.6, 2000),
      self.point("rearScan", -3.0, 3.0, 2001),
    ])
    self.assertEqual((values["LR_DETECT_DISTANCE"], values["LR_DETECT_LATERAL"]), (3.0, 2.7))

  def test_rear_scan_nearest_wins_over_far_corner(self):
    # A far corner object must not block the passing vehicle the rear scan
    # is tracking: rearScan wins when more than 5 m nearer. Within the
    # margin the corner object keeps the slot (same vehicle, no flicker),
    # and a displayed camera slot is never overridden by either.
    values = self.empty_values()
    fill_ev6_cluster_corner_targets(values, [
      self.point("corner180", 18.0, -6.3, 1500),
      self.point("rearScan", 2.0, -3.6, 2001),
      self.point("corner180", 9.0, 3.0, 1501),
      self.point("rearScan", 4.0, 3.6, 2000),
    ])
    self.assertEqual((values["RF_DETECT"], values["RF_DETECT_DISTANCE"], values["RF_DETECT_LATERAL"]), (1, 2.0, 3.1))
    self.assertEqual((values["LF_DETECT"], values["LF_DETECT_DISTANCE"], values["LF_DETECT_LATERAL"]), (1, 9.0, 2.7))

    # Exactly at the margin the corner object still wins.
    values = self.empty_values()
    fill_ev6_cluster_corner_targets(values, [
      self.point("corner180", -9.0, 3.0, 1500),
      self.point("rearScan", -4.0, 3.6, 2000),
    ])
    self.assertEqual((values["LR_DETECT"], values["LR_DETECT_DISTANCE"]), (1, 9.0))

    values = self.empty_values()
    values.update({"RF_DETECT": 2, "RF_DETECT_DISTANCE": 20.0, "RF_DETECT_LATERAL": 6.0})
    fill_ev6_cluster_corner_targets(values, [
      self.point("corner180", 18.0, -6.3, 1500),
      self.point("rearScan", 2.0, -3.6, 2001),
    ])
    self.assertEqual((values["RF_DETECT"], values["RF_DETECT_DISTANCE"], values["RF_DETECT_LATERAL"]), (2, 20.0, 6.0))

  def test_hidden_slot_with_stale_distance_is_filled(self):
    # DETECT == 0 means hidden even if the camera left a stale/invalid
    # DISTANCE in the slot; both passes must fill it. A displayed slot
    # (DETECT nonzero) is never overridden.
    values = self.empty_values()
    values.update({"LR_DETECT_DISTANCE": 25.5, "LR_DETECT_LATERAL": 0.0,
                   "LF_DETECT_DISTANCE": 204.7, "LF_DETECT_LATERAL": 0.0,
                   "RR_DETECT": 2, "RR_DETECT_DISTANCE": 9.0, "RR_DETECT_LATERAL": 3.0})
    fill_ev6_cluster_corner_targets(values, [
      self.point("rearScan", -3.0, 3.6, 2000),
      self.point("corner180", 8.0, 3.6, 1500),
      self.point("rearScan", -2.0, -3.6, 2001),
      self.point("corner180", -4.0, -3.0, 1501),
    ])
    self.assertEqual((values["LR_DETECT"], values["LR_DETECT_DISTANCE"], values["LR_DETECT_LATERAL"]), (1, 3.0, 3.1))
    self.assertEqual((values["LF_DETECT"], values["LF_DETECT_DISTANCE"], values["LF_DETECT_LATERAL"]), (1, 8.0, 3.1))
    self.assertEqual((values["RR_DETECT"], values["RR_DETECT_DISTANCE"], values["RR_DETECT_LATERAL"]), (2, 9.0, 3.0))


class TestRearScanParser(unittest.TestCase):
  """Native rear-scan parser (radartrack): port of ev6_xy SectorTrack."""

  def _scan_frame(self, side, group, returns):
    # returns: {sector: raw}; flag=2, code=0 records at scan_v2 offsets
    import struct
    from opendbc.car.hyundai.rear_scan import OFFSETS
    dat = bytearray(32)
    for i, offset in enumerate(OFFSETS):
      sector = group * 7 + i
      raw = returns.get(sector, 0)
      struct.pack_into("<HBB", dat, offset, raw, 0, 2 if raw else 0)
    base = 0x270 if side == "L" else 0x288
    return base + group, bytes(dat)

  def _cycle(self, tracker, t, side, slot, raw=280):
    for group in range(7):
      addr, dat = self._scan_frame(side, group, {slot: raw, slot + 1: raw + 10})
      tracker.observe(t, 1, addr, dat)

  def _bcw(self, tracker, t, left=False, right=False):
    dat = bytearray(24)
    if left:
      dat[3] |= 1 << 6
    if right:
      dat[4] |= 1
    tracker.observe(t, 0, 0x1BA, bytes(dat))

  def test_bcw_confirmed_track_point(self):
    from opendbc.car.hyundai.rear_scan import RearScanTracker
    tracker = RearScanTracker()
    ms = 1_000_000
    for i in range(6):
      t = i * 50 * ms
      self._bcw(tracker, t, right=True)
      self._cycle(tracker, t, "R", 14 + i)
    pts = tracker.points(250 * ms)
    self.assertEqual(len(pts), 1)
    track_id, x, y, vx = pts[0]
    self.assertEqual(track_id, 2001)
    self.assertLess(x, 0)          # still rear quadrant
    self.assertLess(y, 0)          # right side
    self.assertAlmostEqual(abs(y), 2.8, places=1)

  def test_no_bcw_no_point(self):
    from opendbc.car.hyundai.rear_scan import RearScanTracker
    tracker = RearScanTracker()
    ms = 1_000_000
    for i in range(6):
      self._cycle(tracker, i * 50 * ms, "L", 16 + i)
    self.assertEqual(tracker.points(250 * ms), [])
    self.assertEqual(tracker.snapshots(250 * ms)["L"]["state"], "dot")

  def test_follow_after_bcw_release_and_expiry(self):
    from opendbc.car.hyundai.rear_scan import RearScanTracker
    tracker = RearScanTracker()
    ms = 1_000_000
    for i in range(6):
      t = i * 50 * ms
      self._bcw(tracker, t, left=True)
      self._cycle(tracker, t, "L", 16 + i)
    # BCW off, vehicle keeps passing: follow state, then expiry
    for i in range(6, 12):
      t = i * 50 * ms
      self._bcw(tracker, t, left=False)
      self._cycle(tracker, t, "L", 16 + i)
    self.assertEqual(tracker.snapshots(550 * ms)["L"]["state"], "follow")
    self.assertEqual(len(tracker.points(550 * ms)), 1)
    self.assertEqual(tracker.points(550 * ms + 300 * ms), [])

  def test_malformed_frames_never_raise(self):
    from opendbc.car.hyundai.rear_scan import RearScanTracker
    tracker = RearScanTracker()
    for args in [(0, 1, 0x270, b""), (0, 1, 0x288, b"\x00" * 31), (0, 0, 0x1BA, b"\x00"),
                 (0, 9, 0x270, b"\xff" * 32), (0, 1, 0x999, b"\xff" * 32)]:
      tracker.observe(*args)
    self.assertEqual(tracker.points(0), [])

  def test_rear_scan_dbc_loads(self):
    from opendbc.can.dbc import DBC
    dbc = DBC("hyundai_canfd_rear_scan")
    self.assertIn(0x270, dbc.msgs)
    self.assertIn(0x28F, dbc.msgs)
    self.assertIn(0x1BA, dbc.msgs)
    self.assertEqual(dbc.msgs[0x270].size, 32)


def escc_fingerprint_at_camera():
  """The same car seen from the camera: bus 0 and 2 A-CAN, bus 1 E-CAN with the messages of the ADAS unit, and the answer of the ESCC"""
  fp = ev6_adas_fingerprint()
  return {**fp, 0: fp[1], 1: {**fp[0], **fp[2], interface.ESCC_ANSWER: 8}, 2: dict(fp[1])}


def camera_fingerprint_without_escc():
  fp = escc_fingerprint_at_camera()
  del fp[1][interface.ESCC_ANSWER]
  return fp


class FakeCar:
  """can_recv, can_send and a clock: 100 Hz of the car, and the ESCC from the given time on"""
  def __init__(self, answers_from=0.0, answer=b"KSDV1!\x01\x00", bus=1):
    self.now, self.answers_from, self.answer, self.bus, self.asked, self.sent = 0.0, answers_from, answer, bus, False, []

  def clock(self):
    return self.now

  def send(self, msgs):
    self.sent += [(m.address, m.dat, m.src) for m in msgs]
    self.asked = self.now >= self.answers_from

  def recv(self, wait_for_one=False):
    self.now += 0.01
    out = [CanData(0x35, bytes(32), 1)]
    if self.asked:
      self.asked = False
      out.append(CanData(interface.ESCC_ANSWER, self.answer, self.bus))
    return [out]


class TestAskESCC(unittest.TestCase):
  def ask(self, car, fp=None, candidate=CAR.KIA_EV6):
    fp = camera_fingerprint_without_escc() if fp is None else fp
    interface.ask_escc(candidate, fp, car.recv, car.send, car.clock)
    return interface.ESCC_ANSWER in fp[1]

  def test_answer(self):
    for start in (0.0, 1.0, 3.5):  # it takes some time after the ignition
      car = FakeCar(start)
      self.assertTrue(self.ask(car))
      self.assertLess(car.now, start + 0.3)
      self.assertEqual(set(car.sent), {(0x18DAE5F1, b"KSDV1?\x00\x00", 1)})

  def test_no_answer(self):
    for car in (FakeCar(99.0), FakeCar(answer=bytes(8)), FakeCar(bus=0)):
      self.assertFalse(self.ask(car))
      self.assertLess(car.now, 4.1)

  def test_only_at_the_camera_of_an_ev6(self):
    for fp, candidate in ((ev6_adas_fingerprint(), CAR.KIA_EV6), (camera_fingerprint_without_escc(), CAR.HYUNDAI_IONIQ_5)):
      car = FakeCar()
      self.assertFalse(self.ask(car, fp, candidate))
      self.assertEqual((car.sent, car.now), ([], 0.0))


class TestEV6WithoutESCC(unittest.TestCase):
  def setUp(self):
    self._orig_params = interface.Params
    interface.Params = lambda: FakeParams(RLOG_PARAMS)
    adas = structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.adas)
    fp = camera_fingerprint_without_escc()
    self.CP = CarInterface.get_params(CAR.KIA_EV6, fp, [adas], alpha_long=True, is_release=False, docs=False)
    self.CP_SP = CarInterface.get_params_sp(self.CP, CAR.KIA_EV6, fp, [adas], alpha_long=True, is_release_sp=False, docs=False)

  def tearDown(self):
    interface.Params = self._orig_params

  def test_steers_only(self):
    self.assertFalse(self.CP.openpilotLongitudinalControl or self.CP.alphaLongitudinalAvailable)
    self.assertTrue(self.CP.pcmCruise)
    self.assertEqual(self.CP.safetyConfigs[0].safetyParam, HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG)
    self.assertFalse(self.CP.dashcamOnly)
    CAN = CanBus(self.CP)
    self.assertEqual((CAN.ACAN, CAN.ECAN, CAN.CAM), (0, 1, 2))

  def test_nothing_that_switches_off_or_replaces_the_adas_unit(self):
    CI = CarInterface(self.CP, self.CP_SP)
    sent = set()
    CarInterface.init(self.CP, self.CP_SP, lambda **_: [], lambda msgs: sent.update((m.address, m.src) for m in msgs))
    for cancel, resume in ((False, False), (True, False), (False, True)):
      CC = structs.CarControl(enabled=True, latActive=True, longActive=False)
      CC.actuators.torque = 1.0
      CC.cruiseControl.cancel, CC.cruiseControl.resume = cancel, resume
      for i in range(300):
        CI.update([(i * 10_000_000, [])])
        sent.update((a, b) for a, _, b in CI.apply(CC.as_reader(), structs.CarControlSP(), i * 10_000_000)[1])
    self.assertEqual(sent, {(0x50, 0), (0x2A4, 0), (0x1CF, 1)})  # steering and the lane message to the ADAS unit, cruise buttons

  def test_same_torque_as_with_the_escc(self):
    escc = CarInterface.get_params(CAR.KIA_EV6, escc_fingerprint_at_camera(), [], alpha_long=True, is_release=False, docs=False)
    for v in (0.0, 9.0, 30.0):
      self.assertEqual(vars(CarControllerParams(self.CP, v)), vars(CarControllerParams(escc, v)))

  def test_radar_for_the_map(self):
    RI = CarInterface.RadarInterface(self.CP, self.CP_SP)
    self.assertEqual({p.bus for p in (RI.rcp_tracks, RI.rcp_surround, RI.rcp_corner_objects_180) if p is not None}, {0})
    self.assertEqual(RI.rcp_scc.bus, 1)


class TestEV6ESCC(unittest.TestCase):
  DBC = "hyundai_canfd_generated_carrot"

  def setUp(self):
    self._orig_params = interface.Params
    interface.Params = lambda: FakeParams(RLOG_PARAMS)

  def tearDown(self):
    interface.Params = self._orig_params

  def params(self, fp):
    CP = CarInterface.get_params(CAR.KIA_EV6, fp, [], alpha_long=True, is_release=False, docs=False)
    return CP, CarInterface.get_params_sp(CP, CAR.KIA_EV6, fp, [], alpha_long=True, is_release_sp=False, docs=False)

  def test_only_the_safety_flag_differs(self):
    (CP, CP_SP), (old, old_sp) = self.params(escc_fingerprint_at_camera()), self.params(ev6_adas_fingerprint())
    escc = HyundaiSafetyFlags.CANFD_ESCC.value
    self.assertEqual(CP.safetyConfigs[0].safetyParam, old.safetyConfigs[0].safetyParam | escc)
    self.assertFalse(old.safetyConfigs[0].safetyParam & escc)
    CP.safetyConfigs[0].safetyParam &= ~escc
    self.assertEqual(str(CP), str(old))
    self.assertEqual(str(CP_SP), str(old_sp))

  def test_sends_without_the_adas_unit(self):
    CP, CP_SP = self.params(escc_fingerprint_at_camera())
    CI = CarInterface(CP, CP_SP)
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True).as_reader()
    sent = {}
    for i in range(1000):
      CI.update([(i * 10_000_000, [])])
      _, msgs = CI.apply(CC, structs.CarControlSP(), i * 10_000_000)
      for addr, dat, bus in msgs:
        self.assertEqual(bus, 0, hex(addr))
        sent.setdefault(addr, []).append(dat)
    self.assertEqual({a: len(d) for a, d in sent.items()}, {0x12A: 1000, 0x1A0: 500, 0x1E0: 200, 0x200: 200})
    parser = CANParser(self.DBC, [("LFA", 100), ("SCC_CONTROL", 50), ("LFAHDA_CLUSTER", 20), ("ADRV_0x200", 20)], 0)
    for i in range(200):
      parser.update([(i * 10_000_000, [(a, d[i], 0) for a, d in sent.items()])])
    self.assertTrue(parser.can_valid)  # checksums and counters
    self.assertEqual(parser.vl["LFAHDA_CLUSTER"]["HDA_CntrlModSta"], 2)
    self.assertEqual(parser.vl["LFAHDA_CLUSTER"]["HDA_OptUsmSta"], 2)
    self.assertEqual(parser.vl["ADRV_0x200"]["SET_ME_E1"], 225)
    self.assertAlmostEqual(parser.vl["SCC_CONTROL"]["ACC_ObjDist"], 204.6)

  def test_hda_lamp_is_that_of_the_adas_unit(self):
    """The red panda repeats its HDA twice a second. Without the firmware that does, the lamp is our own speed control as before"""
    def lamp(CI, start, steps, status, long=True):
      CC = structs.CarControl(enabled=True, latActive=True, longActive=long).as_reader()
      parser = CANParser(self.DBC, [("LFAHDA_CLUSTER", 20)], 0)
      for i in range(start, start + steps):
        t = i * 10_000_000
        CI.update([(t, [CanData(0x18DAF1E6, status, 0)] if status and i % 50 == 0 else [])])
        parser.update([(t, [m for m in CI.apply(CC, structs.CarControlSP(), t)[1] if m[0] == 0x1E0])])
      self.assertEqual(parser.vl["LFAHDA_CLUSTER"]["HDA_LFA_SymSta"], 2)
      return parser.vl["LFAHDA_CLUSTER"]["HDA_CntrlModSta"]

    def status(hda):
      return bytes([ord("N"), 1, hda, 0, 0, 0, 0, 0])

    CI = CarInterface(*self.params(escc_fingerprint_at_camera()))
    self.assertEqual(lamp(CI, 0, 100, None), 2)
    self.assertEqual(lamp(CI, 100, 100, None, long=False), 0)
    for n, (hda, expected) in enumerate(((0, 0), (1, 1), (2, 2), (3, 0), (2, 2))):
      for long in (True, False):
        self.assertEqual(lamp(CI, 200 + 200 * n + 100 * (not long), 100, status(hda), long), expected)
    self.assertEqual(lamp(CI, 1200, 150, None), 2)  # one lost is nothing
    self.assertEqual(lamp(CI, 1350, 100, None), 0)  # gone: nobody knows

    CI = CarInterface(*self.params(ev6_adas_fingerprint()))  # the ADAS harness has no red panda
    self.assertNotIn(0x18DAF1E6, CI.can_parsers["carrot_pt"].addresses)
    self.assertIsNone(CI.CS.adas_hda)

  def test_cluster_shows_the_main_switch(self):
    for fp, off in ((escc_fingerprint_at_camera(), 0), (ev6_adas_fingerprint(), 1)):
      CI = CarInterface(*self.params(fp))
      CI.CS.scc_control = {"MainMode_ACC": 1}
      sent = {}
      packer = type("Packer", (), {"make_can_msg": staticmethod(lambda name, bus, values, rx_counter=None: sent.update(values))})
      for available, enabled, expected in ((False, False, off), (True, False, 1), (True, True, 1), (False, True, off)):
        CI.CS.out.cruiseState.available = available
        create_acc_control_scc2(packer, CI.CC.CAN, enabled, 0.0, 1.0, False, False, 50, structs.CarControl().hudControl, CI.CS)
        self.assertEqual(sent["MainMode_ACC"], expected)
        self.assertEqual(sent["ACCMode"], int(available and enabled))

  def test_radar_without_the_lead_of_the_adas_unit(self):
    RI = CarInterface.RadarInterface(*self.params(escc_fingerprint_at_camera()))
    self.assertIsNone(RI.rcp_scc)
    self.assertIsNotNone(RI.rcp_tracks)
    self.assertNotIn(0, RI.pts)
