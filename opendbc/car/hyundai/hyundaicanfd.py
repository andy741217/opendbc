import copy
import math
import time
import numpy as np
from opendbc.car import CanBusBase
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadData


def _camera_scc_param_enabled() -> bool:
  try:
    from openpilot.common.params import Params
    return int(Params().get_int("HyundaiCameraSCC")) > 0
  except Exception:
    return False


class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None, camera_scc=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value if CP is not None else False

    # On the CAN-FD platforms, the LKAS camera is on both A-CAN and E-CAN. LKA steering cars
    # have a different harness than the LFA steering variants in order to split
    # a different bus, since the steering is done by different ECUs.
    # Carrot camera-SCC / ADAS harness: bus 0 is ECAN even with LKA/HDA2 steering.
    if camera_scc is None:
      if CP is not None:
        camera_scc = bool(CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC.value | HyundaiFlags.CAMERA_SCC.value))
      else:
        camera_scc = _camera_scc_param_enabled()
    self._a, self._e = 1, 0
    if lka_steering and not camera_scc:
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam


def create_steering_messages(packer, CP, CAN, enabled, lat_active, apply_torque, lkas_icon):
  values = {
    "LKA_OptUsmSta": 2,
    "LKA_SysIndReq": lkas_icon,
    "StrTqReqVal": apply_torque,
    "LKA_SysWrn": 0,
    "ActToiSta": 1 if lat_active else 0,
    "LKA_UsmMod": 0,  # hide LKAS settings
    "LKA_RcgSta": 0,
    "Damping_Gain": 100,  # can potentially tuned for better perf [3, 200]
  }

  ret = []
  if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"
    if CP.openpilotLongitudinalControl:
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))
    ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, values))
  else:
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret


def create_suppress_lfa(packer, CAN, lfa_block_msg, lka_steering_alt):
  suppress_msg = "CAM_0x362" if lka_steering_alt else "CAM_0x2a4"
  msg_bytes = 32 if lka_steering_alt else 24

  values = {f"BYTE{i}": lfa_block_msg[f"BYTE{i}"] for i in range(3, msg_bytes) if i != 7}
  values["COUNTER"] = lfa_block_msg["COUNTER"]
  values["SET_ME_0"] = 0
  values["SET_ME_0_2"] = 0
  values["LEFT_LANE_LINE"] = 0
  values["RIGHT_LANE_LINE"] = 0
  return packer.make_can_msg(suppress_msg, CAN.ACAN, values)


def create_buttons(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  }

  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)


def create_acc_cancel(packer, CP, CAN, cruise_info_copy):
  # CAN FD camera-based SCC requires additional signals to be preserved
  # verbatim from the previous SCC_CONTROL frame to avoid checksum or
  # state validation faults. Classic CAN SCC only validates a subset.
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "NEW_SIGNAL_1",
      "MainMode_ACC",
      "ACCMode",
      "ZEROS_9",
      "CRUISE_STANDSTILL",
      "ZEROS_5",
      "DISTANCE_SETTING",
      "VSetDis",
    ]}
  else:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "ACCMode",
      "VSetDis",
      "CRUISE_STANDSTILL",
    ]}
  values.update({
    "ACCMode": 4,
    "aReqRaw": 0.0,
    "aReqValue": 0.0,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_lfahda_cluster(packer, CAN, enabled, lfa_icon):
  values = {
    "HDA_ICON": 1 if enabled else 0,
    "LFA_ICON": lfa_icon,
  }
  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)


def create_acc_control(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control,
                       lead_data: LeadData, main_cruise_enabled, tuning):
  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel  # noqa: F841
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)  # noqa: F841

  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1 if main_cruise_enabled else 0,
    "StopReq": 1 if tuning.stopping else 0,
    "aReqValue": tuning.actual_accel,
    "aReqRaw": tuning.actual_accel,
    "VSetDis": set_speed,
    "JerkLowerLimit": tuning.jerk_lower,
    "JerkUpperLimit": tuning.jerk_upper,

    "ACC_ObjDist": int(lead_data.lead_distance),
    "ACC_ObjRelSpd": lead_data.lead_rel_speed,
    "ObjValid": int(not lead_data.lead_visible),
    "SCC_ObjSta": 0 if not (enabled and lead_data.lead_visible) else (1 if gas_override else 2),
    "SET_ME_2": 0x4,
    "SET_ME_3": 0x3,
    "SET_ME_TMP_64": 0x64,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
  }

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_spas_messages(packer, CAN, left_blink, right_blink):
  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("SPAS1", CAN.ECAN, values))

  blink = 0
  if left_blink:
    blink = 3
  elif right_blink:
    blink = 4
  values = {
    "BLINKER_CONTROL": blink,
  }
  ret.append(packer.make_can_msg("SPAS2", CAN.ECAN, values))

  return ret


def create_fca_warning_light(packer, CAN, frame):
  ret = []

  if frame % 2 == 0:
    values = {
      'AEB_SETTING': 0x1,  # show AEB disabled icon
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret


def create_adrv_messages(packer, CAN, frame):
  # messages needed to car happy after disabling
  # the ADAS Driving ECU to do longitudinal control

  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("ADRV_0x51", CAN.ACAN, values))

  ret.extend(create_fca_warning_light(packer, CAN, frame))

  if frame % 5 == 0:
    values = {
      'SET_ME_1C': 0x1c,
      'SET_ME_FF': 0xff,
      'SET_ME_TMP_F': 0xf,
      'SET_ME_TMP_F_2': 0xf,
    }
    ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

    values = {
      'SET_ME_E1': 0xe1,
      'SET_ME_3A': 0x3a,
    }
    ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

  if frame % 20 == 0:
    values = {
      'SET_ME_15': 0x15,
    }
    ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

  if frame % 100 == 0:
    values = {
      'SET_ME_22': 0x22,
      'SET_ME_41': 0x41,
    }
    ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

  return ret


def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  if len(d) == 8:
    crc ^= 0x5F29
  elif len(d) == 16:
    crc ^= 0x041D
  elif len(d) == 24:
    crc ^= 0x819D
  elif len(d) == 32:
    crc ^= 0x9F5B
  return crc


# ---------------------------------------------------------------------------
# Carrot-compatible camera-SCC / ADAS-harness helpers
# Uses the companion DBC `hyundai_canfd_generated_carrot` for TX field names
# and received camera/vehicle templates.
# ---------------------------------------------------------------------------

def _hyundai_crc8(data: bytes) -> int:
  poly = 0x2F
  crc = 0xFF
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF


def create_steering_messages_camera_scc(frame, packer, CP, CAN, CC, lat_active, apply_steer, CS,
                                        apply_angle=0.0, max_torque=0, angle_control=False):
  emergency_steering = False
  if getattr(CS, "adrv_0x161", None) is not None:
    emergency_steering = CS.adrv_0x161["ALERTS_1"] in [11, 12, 13, 14, 15, 21, 22, 23, 24, 25, 26]

  ret = []
  if getattr(CS, "mdps", None) is not None:
    values = copy.copy(CS.mdps)
    rx_counter = values.pop("COUNTER", None)
    if angle_control:
      if getattr(CS, "lfa_alt", None) is not None:
        values["LFA2_ACTIVE"] = CS.lfa_alt["LKAS_ANGLE_ACTIVE"]
    else:
      if getattr(CS, "lfa", None) is not None:
        values["LKA_ACTIVE"] = 1 if CS.lfa["STEER_REQ"] == 1 else 0
    if frame % 1000 < 40:
      values["STEERING_COL_TORQUE"] += 220
    ret.append(packer.make_can_msg("MDPS", CAN.CAM, values, rx_counter=rx_counter))

  if frame % 10 == 0 and getattr(CS, "steer_touch_2af", None) is not None:
    values = copy.copy(CS.steer_touch_2af)
    if frame % 1000 < 40:
      values["TOUCH_DETECT"] = 3
      values["TOUCH1"] = 50
      values["TOUCH2"] = 50
      values["CHECKSUM_"] = 0
      dat = packer.make_can_msg("STEER_TOUCH_2AF", 0, values)[1]
      values["CHECKSUM_"] = _hyundai_crc8(dat[1:8])
    ret.append(packer.make_can_msg("STEER_TOUCH_2AF", CAN.CAM, values))

  if angle_control:
    if getattr(CS, "lfa_alt", None) is not None:
      values = copy.copy(CS.lfa_alt)
      rx_counter = values.pop("COUNTER", None)
      if not emergency_steering:
        values["LKAS_ANGLE_ACTIVE"] = 2 if CC.latActive else 1
        values["LKAS_ANGLE_CMD"] = -apply_angle
        values["LKAS_ANGLE_MAX_TORQUE"] = max_torque if CC.latActive else 0
      ret.append(packer.make_can_msg("LFA_ALT", CAN.ECAN, values, rx_counter=rx_counter))
    if getattr(CS, "lfa", None) is not None:
      values = copy.copy(CS.lfa)
      rx_counter = values.pop("COUNTER", None)
      if not emergency_steering:
        values.update({
          "LKA_MODE": 0, "LKA_ICON": 2 if CC.latActive else 1, "TORQUE_REQUEST": -1024,
          "VALUE63": 0, "STEER_REQ": 0, "HAS_LANE_SAFETY": 0,
          "LKA_ACTIVE": 3 if CC.latActive else 0, "VALUE64": 0,
          "LKAS_ANGLE_CMD": -25.6, "LKAS_ANGLE_ACTIVE": 0, "LKAS_ANGLE_MAX_TORQUE": 0,
          "NEW_SIGNAL_1": 10,
        })
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, values, rx_counter=rx_counter))
  elif getattr(CS, "lfa", None) is not None:
    values = {
      "LKA_MODE": 2,
      "LKA_ICON": 2 if lat_active else 1,
      "TORQUE_REQUEST": apply_steer,
      "STEER_REQ": 1 if lat_active else 0,
      "VALUE64": 0,
      "HAS_LANE_SAFETY": 0,
      "LKA_ACTIVE": 0,
      "DampingGain": 0 if lat_active else 100,
    }
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret


def create_lfahda_cluster_camera_scc(packer, CS, CAN, long_active, lat_active):
  if getattr(CS, "lfahda_cluster", None) is None:
    return []
  values = copy.copy(CS.lfahda_cluster)
  rx_counter = values.pop("COUNTER", None)
  hda = getattr(CS, "adas_hda", None)  # the lamp says what the ADAS unit really does, as far as we are told
  values["HDA_CntrlModSta"] = hda if hda is not None else 2 if long_active else 0
  values["HDA_LFA_SymSta"] = 2 if lat_active else 0
  return [packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values, rx_counter=rx_counter)]


def create_tcs_messages(packer, CAN, CS):
  ret = []
  if getattr(CS, "tcs", None) is not None:
    values = copy.copy(CS.tcs)
    rx_counter = values.pop("COUNTER", None)
    values["DriverBraking"] = 0
    values["NEW_SIGNAL_20"] = 0
    values["NEW_SIGNAL_11"] = 0
    values["DriverBrakingLowSens"] = 0
    values["NEW_SIGNAL_1"] = 0 if values["ACC_REQ"] == 1 else 1
    ret.append(packer.make_can_msg("TCS", CAN.CAM, values, rx_counter=rx_counter))
  return ret


def fill_cluster_lead(values, lead, lateral=0.0):
  """Show openpilot's lead in the cluster when the car reports none, which is always the case while its own cruise control is off.

  lead: (distance m, relative speed m/s) or None. A lead that the car reports itself stays as it is.
  """
  if lead is None or values.get("HUD_LEAD_INFO", 0) != 0:
    return
  distance, rel_speed = lead
  if not (math.isfinite(distance) and math.isfinite(rel_speed)) or distance <= 0:
    return
  values["ACC_ObjDist"] = float(np.clip(distance, 0.1, 204.0))
  values["ACC_ObjRelSpd"] = float(np.clip(rel_speed, -100.0, 100.0))
  values["ACC_ObjLatPos"] = lateral
  values["HUD_LEAD_INFO"] = 1 if rel_speed > 0.3 else 2


class ClusterLamps:
  """Two lamps that the ADAS ECU of the EV6 leaves dark while openpilot drives, after Carrot. Display only.

  nav, the letters NAV over km/h (NSCCOper): 1 white with a route or a known speed limit, 2 green while one of them holds the speed.
  lane_change, the icon between the steering wheel and the lane (HDA_MODE2): 1 grey while we steer, 2 green while a lane change is possible.
  """
  MIN_SPEED = 20 * 0.44704  # m/s, LANE_CHANGE_SPEED_MIN of the desire helper
  NAV_HOLD = 1.5            # s that NAV stays green
  ON, OFF = 0.5, 1.5        # s that the lane change icon waits before it turns green, and grey again

  def __init__(self):
    self.nav = self.lane_change = 0
    self.nav_until = 0.0
    self.green, self.since = False, None

  @classmethod
  def lane_change_possible(cls, CS, model):
    if model.meta.laneChangeState in ("laneChangeStarting", "laneChangeFinishing"):
      return True
    if not getattr(CS, "lane_change_enabled", True) or CS.out.vEgo < cls.MIN_SPEED or len(model.laneLineProbs) != 4:
      return False
    # A lane on that side: its near and its far line are seen, and nobody is in the blind spot
    left, near_left, near_right, right = model.laneLineProbs
    return bool((min(left, near_left) > 0.5 and not CS.out.leftBlindspot) or (min(right, near_right) > 0.5 and not CS.out.rightBlindspot))

  def update(self, CS, CC, now):
    ready, holding = getattr(CS, "cluster_nav", (False, False))
    if not (CC.enabled and CC.longActive and CS.out.canValid):
      self.nav, self.nav_until = 0, 0.0
    else:
      if holding:
        self.nav_until = now + self.NAV_HOLD
      self.nav = 2 if now < self.nav_until else int(ready)

    if not CC.latActive or not CS.out.canValid or CS.out.steerFaultTemporary or CS.out.steerFaultPermanent:
      self.lane_change, self.green, self.since = 0, False, None
      return
    model = getattr(CS, "modelV2", None)
    possible = model is not None and self.lane_change_possible(CS, model)
    if possible == self.green:
      self.since = None
    elif self.since is None:
      self.since = now
    elif now - self.since >= (self.ON if possible else self.OFF):
      self.green, self.since = possible, None
    self.lane_change = 2 if self.green else 1


def fill_cluster_nav(values, lamp):
  """Only a dark lamp: the ready, active and error states of the ECU stay"""
  if lamp and values["ACCMode"] in (1, 2) and values["NSCCOper"] == 0:
    values.update(NSCCOper=lamp, NSCCOnOff=2)


def fill_cluster_lane_change(values, lamp):
  """Only a dark lamp without a message: the states, faults and messages of the ECU stay"""
  if lamp and values["HDA_MODE2"] == 0 and values["AUTOLANECHANGE_MSG"] == 0:
    values["HDA_MODE2"] = lamp


def create_acc_control_scc2(packer, CAN, enabled, accel_value_last, accel, stopping, gas_override, set_speed,
                            hud_control, CS, tuning=None, stop_controller=None, lead=None, nav_lamp=0, lead_lateral=0.0):
  if getattr(CS, "scc_control", None) is None:
    return None, accel_value_last
  interlock_active = bool(getattr(CS, "brakeHoldActive", False) or getattr(CS, "parkingBrake", False))
  soft_hold_active = getattr(CS, "softHoldActive", 0) > 0 and CS.out.cruiseState.available
  acc_control_enabled = (enabled or soft_hold_active) and CS.out.cruiseState.available and not interlock_active
  enabled = acc_control_enabled

  jerk_u = 5.0
  jerk_l = 1.0
  if enabled:
    jerk_u = 3.0
    jerk_l = 5.0
    if tuning is not None:
      tu = float(getattr(tuning, "jerk_upper", 0.0) or 0.0)
      tl = float(getattr(tuning, "jerk_lower", 0.0) or 0.0)
      if tu > 0:
        jerk_u = max(1.0, min(tu, 5.0))
      if tl > 0:
        jerk_l = max(1.0, min(tl, 5.0))

  if not enabled or gas_override:
    a_val, a_raw = 0.0, 0.0
  else:
    a_raw = float(accel)
    max_step = jerk_u / 50.0
    a_val = float(np.clip(a_raw, accel_value_last - jerk_l / 50.0, accel_value_last + max_step))

  values = copy.copy(CS.scc_control)
  rx_counter = values.pop("COUNTER", None)
  values.update({
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    # With the ESCC nobody but us shows the driver whether the main switch is on. Without it the cluster always said CRUISE
    "MainMode_ACC": int(CS.out.cruiseState.available) if getattr(CS, "escc", False) else 1,
    "StopReq": 1 if acc_control_enabled and (stopping or soft_hold_active) else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    "JerkLowerLimit": jerk_l if enabled else 1,
    "JerkUpperLimit": jerk_u,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
    "DriveMode": 0,
    "DriverAlert": 0,
    "TARGET_DISTANCE": CS.out.vEgo + 4.0 if math.isfinite(CS.out.vEgo) else 4.0,
    "InfoDisplay": 4 if not interlock_active and stopping and CS.out.aEgo > -0.3 else 0,
    "TakeOverReq": 0,
    "SysFailState": 0,
    "AccelLimitBandUpper": 0.0,
    "AccelLimitBandLower": 0.0,
  })
  fill_cluster_lead(values, lead, lead_lateral)
  fill_cluster_nav(values, nav_lamp)
  msg = packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values, rx_counter=rx_counter)
  return msg, values["aReqValue"]


def _lock_cluster_target(lock, slot, candidates, best, moved_ids, now):
  # Keep showing the same object in a slot. Another candidate takes over only
  # when it stays more than 2 m nearer for 0.2 s, or the held one has been
  # missing for 0.3 s. Candidates are (abs_x, abs_y, track_id).
  held = lock.get(slot)
  pending = None
  if held is not None:
    x, y, track_id, seen, pending = held
    same = [c for c in candidates if (c[2] == track_id and abs(c[0] - x) < 3.0 and abs(c[1] - y) < 1.2)
            or (abs(c[0] - x) < 1.5 and abs(c[1] - y) < 0.6)]
    if same:
      kept = min(same, key=lambda c: (c[2] != track_id, abs(c[0] - x) + abs(c[1] - y)))
      if best[0] < kept[0] - 2.0:
        pending = now if pending is None else pending
        if now - pending < 0.2:
          best = kept
        else:
          pending = None
      else:
        best, pending = kept, None
    elif now - seen <= 0.3 and track_id not in moved_ids:
      lock[slot] = (x, y, track_id, seen, None)
      return x, y
    else:
      pending = None
  if best is None:
    lock.pop(slot, None)
    return None
  lock[slot] = (best[0], best[1], best[2], now, pending)
  return best[0], best[1]


def _crossed_beside(lock, slot, candidates):
  # The candidate that was shown in the other slot of this side a moment ago and has just driven past our middle.
  held = lock.get(slot[0] + ("R" if slot[1] == "F" else "F"))
  if held is None or held[0] > 5.0:
    return None
  crossed = [c for c in candidates if c[2] == held[2] and c[0] < 5.0 and abs(c[1] - held[1]) < 1.5]
  return min(crossed, default=None)


def fill_ev6_cluster_corner_targets(values, points, lock=None, now=0.0):
  # A slot is taken only when DETECT is nonzero (actually displayed). With
  # DETECT == 0 the camera may still send a stale/invalid DISTANCE, so
  # that field must not block filling a hidden slot.
  #
  # Per slot, the nearest corner-object candidate and the nearest rear
  # corner-radar scan (0x270/0x288, already BCW-confirmed by the publisher)
  # candidate compete: rearScan wins only when it is more than 5 m nearer,
  # so a far corner object cannot block the passing vehicle the scan is
  # tracking, while the same vehicle seen by both sources does not flicker
  # between them. Quadrant by x/y sign so the scan icon hands off LR->LF
  # (RR->RF) as the vehicle passes side-front; rearScan front distance is
  # capped at 15 m, rear at the 25.5 m field limit.
  corner_nearest = {}
  scan_nearest = {}
  candidates = {}
  for point in points:
    if not point.measured:
      continue
    source = str(point.radarSource)
    x, y = float(point.dRel), float(point.yRel)
    if not math.isfinite(x) or not math.isfinite(y) or not 1.4 <= abs(y) <= 6.3:
      continue
    if source in ("corner180", "corner235", "corner430"):
      if point.trackId < 1000 or not 0.2 < abs(x) <= (60.0 if x > 0 else 25.5):
        continue
      nearest = corner_nearest
    elif source == "rearScan":
      if not -25.5 <= x <= 15.0 or abs(x) < 0.3:
        continue
      nearest = scan_nearest
    else:
      continue
    slot = ("L" if y > 0 else "R") + ("F" if x > 0 else "R")
    candidate = (abs(x), abs(y), getattr(point, "trackId", None))
    candidates.setdefault(slot, []).append(candidate)
    if slot not in nearest or abs(x) < nearest[slot][0]:
      nearest[slot] = candidate

  slots = corner_nearest.keys() | scan_nearest.keys()
  crossed = {}
  if lock is not None:
    slots = slots | lock.keys()
    crossed = {slot: _crossed_beside(lock, slot, found) for slot, found in candidates.items()}
  for slot in slots:
    signal = f"{slot}_DETECT"
    if signal not in values or values[signal]:
      if lock is not None:
        lock.pop(slot, None)
      continue
    corner = corner_nearest.get(slot)
    scan = scan_nearest.get(slot)
    best = scan if scan is not None and (corner is None or corner[0] - scan[0] > 5.0) else corner
    if crossed.get(slot) is not None:
      # Its old slot is cleared in this same message, so it takes the new one at once, also from a car further away.
      # Waiting for the 0.2 s takeover would leave it out of the picture in between.
      best = crossed[slot]
      lock.pop(slot, None)
    if lock is None:
      distance, lateral = best[:2]
    else:
      moved_ids = {c[2] for other, found in candidates.items() if other != slot for c in found}
      target = _lock_cluster_target(lock, slot, candidates.get(slot, []), best, moved_ids, now)
      if target is None:
        continue
      distance, lateral = target
    values.update({signal: 1, f"{signal}_DISTANCE": distance, f"{signal}_LATERAL": max(lateral - 0.5, 2.7)})


class EV6LeadHandover:
  """Match the displayed lead to one of our front corner icons, after slot selection.

  Adapted from sunnypilot/opendbc LeadHandover (4009e824). Use the EV6 track ID and
  raw lateral distance from the slot lock, before the cluster's 2.7 m display floor.
  """
  ENTER, KEEP = 3.0, 5.0
  SIDE_MIN, MAX_DY = 1.5, 1.2
  LATERAL_RATE = 1.2  # m/s

  def __init__(self):
    self.reset()

  def reset(self):
    self.match = None
    self.lateral = 0.0  # SCC positive right, leadOne.yRel positive left
    self.distance = None
    self.lead_id = -1
    self.last_update = None

  def _same_lead(self, distance, lead_one):
    if self.lead_id >= 0 and lead_one.radarTrackId >= 0 and self.lead_id != lead_one.radarTrackId:
      return False
    if abs(lead_one.yRel) >= self.SIDE_MIN and lead_one.yRel * self.lateral > 0:
      return False
    return self.distance is not None and abs(distance - self.distance) <= max(3.0, 0.1 * self.distance)

  def lateral_for(self, CS, lead, lead_one):
    # Never carry an offset onto a different target between two 0x1EA frames.
    if not self.lateral:
      return 0.0
    stamp, _ = getattr(CS, "ev6_cluster_radar_snapshot", (0.0, ()))
    now = time.monotonic()
    if (not CS.out.canValid or CS.adrv_0x1ea is None or not 0.0 <= now - stamp <= 0.25 or
        self.last_update is None or not 0.0 <= now - self.last_update <= 0.25 or
        lead is None or not lead_one.status or not math.isfinite(lead_one.yRel) or not self._same_lead(lead[0], lead_one)):
      self.reset()
    return self.lateral

  def update(self, values, CS, lead, lead_one, lock, now):
    scc = CS.scc_control
    if (scc is None or lead is None or lead_one is None or not lead_one.status or
        not all(math.isfinite(v) for v in (*lead, lead_one.yRel)) or not 0.3 < lead[0] <= 60.0):
      self.reset()
      return

    distance, y = lead[0], lead_one.yRel
    if self.last_update is None or not 0.0 <= now - self.last_update <= 0.25 or not self._same_lead(distance, lead_one):
      self.reset()
    dt = 0.0 if self.last_update is None else now - self.last_update
    self.last_update, self.distance, self.lead_id = now, distance, lead_one.radarTrackId

    # Never overwrite a factory lead or remove a corner icon for a different factory lead.
    stock = scc.get("HUD_LEAD_INFO", 0)
    stock_distance = scc.get("ACC_ObjDist", 204.6)
    if stock and (stock not in (1, 2) or not math.isfinite(stock_distance) or abs(stock_distance - distance) >= self.ENTER):
      self.reset()
      return

    side = abs(y) >= self.SIDE_MIN
    slot = self.match[0] if self.match else None
    if side:
      slot = "LF" if y > 0 else "RF"
    match, target = None, 0.0
    if slot in lock:
      x, side_y, track, seen, _ = lock[slot]
      same = self.match == (slot, track)
      limit = self.KEEP if same else self.ENTER
      # A coasting icon may keep an existing match but cannot start one. When
      # the lead centers, don't re-show the old icon during its 300 ms hold.
      aligned = side and abs(side_y - abs(y)) <= self.MAX_DY and (same or seen == now)
      coasting = same and not side and (seen < now or side_y <= self.SIDE_MIN)
      near = abs(x - distance) < limit and (not stock or abs(x - stock_distance) < limit)
      if near and (aligned or coasting):
        match = (slot, track)
        if side:
          target = -math.copysign(min(side_y, 5.5), y)  # signed 9-bit ACC_ObjLatPos, offset -20
        # Only undo our own addition. Preserve all original slots, including both rear icons.
        for suffix in ("", "_DISTANCE", "_LATERAL"):
          key = f"{slot}_DETECT{suffix}"
          values[key] = CS.adrv_0x1ea.get(key, 0)

    if stock:
      self.lateral = 0.0
    elif match is not None and match != self.match:
      self.lateral = target
    else:
      step = self.LATERAL_RATE * dt
      self.lateral += max(-step, min(step, target - self.lateral))
    self.match = match


def create_camera_scc_messages(CP, packer, CAN, frame, CC, CS, hud_control, enable_corner_radar,
                               stopping, now_nanos=None, lane_change_lamp=0, handover=None, lead=None, lead_one=None):
  ret = []
  interlock_active = bool(getattr(CS, "brakeHoldActive", False) or getattr(CS, "parkingBrake", False))
  HDA_CntrlModSta = 0
  HDA_LFA_SymSta = 0
  if getattr(CS, "lfahda_cluster", None) is not None:
    HDA_CntrlModSta = CS.lfahda_cluster["HDA_CntrlModSta"]
    HDA_LFA_SymSta = CS.lfahda_cluster["HDA_LFA_SymSta"]

  if frame % 2 == 0 and getattr(CS, "cruise_buttons_msg", None) is not None:
    values = copy.copy(CS.cruise_buttons_msg)
    values["NORMAL_CRUISE_MAIN_BTN"] = 0
    driver_pressed = (CS.cruise_buttons_msg.get("LFA_BTN", 0) != 0 or CS.cruise_buttons_msg.get("CRUISE_BUTTONS", 0) != 0 or
                      CS.cruise_buttons_msg.get("ADAPTIVE_CRUISE_MAIN_BTN", 0) != 0 or
                      CS.cruise_buttons_msg.get("NORMAL_CRUISE_MAIN_BTN", 0) != 0)
    if not driver_pressed:
      if HDA_LFA_SymSta == 0 and 0 < frame % 200 < 12:
        values["LFA_BTN"] = 1
      if CC.enabled and not interlock_active:
        if CS.MainMode_ACC == 0:
          if 10 < frame % 200 <= 16 and CS.out.vEgo > 3.:
            values["ADAPTIVE_CRUISE_MAIN_BTN"] = 1
        elif getattr(CS, "ACCMode", 0) in (0, 4):
          if 10 < frame % 200 <= 16 and CS.out.vEgo > 3.:
            values["CRUISE_BUTTONS"] = 2
        elif getattr(CS, "scc_control", None) is not None and CS.scc_control.get("InfoDisplay", 0) == 4:
          if 10 < frame % 30 <= 16 and not stopping:
            values["CRUISE_BUTTONS"] = 2
    ret.append(packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values))

  if frame % 5 == 0:
    if getattr(CS, "adrv_0x200", None) is not None:
      values = copy.copy(CS.adrv_0x200)
      rx_counter = values.pop("COUNTER", None)
      values["TauGapSet"] = hud_control.leadDistanceBars
      ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values, rx_counter=rx_counter))
    if getattr(CS, "adrv_0x1ea", None) is not None:
      values = copy.copy(CS.adrv_0x1ea)
      rx_counter = values.pop("COUNTER", None)
      values["LEFT_BLINK_HOLD"] = 0
      values["RIGHT_BLINK_HOLD"] = 0
      curvature = round(CS.out.steeringAngleDeg / 3)
      mag = min(abs(curvature), 15)
      values["LANELINE_CURVATURE"] = (mag + (-1 if curvature < 0 else 0)) if CC.latActive else 0
      values["LANELINE_CURVATURE_DIRECTION"] = 1 if curvature < 0 and CC.latActive else 0
      if CP.carFingerprint == "KIA_EV6" and enable_corner_radar > 0:
        now = time.monotonic()
        stamp, points = getattr(CS, "ev6_cluster_radar_snapshot", (0.0, ()))
        lock = getattr(CS, "ev6_cluster_lock", None)
        if lock is None:
          lock = CS.ev6_cluster_lock = {}
        if CS.out.canValid and 0.0 <= now - stamp <= 0.25:
          fill_ev6_cluster_corner_targets(values, points, lock, now)
          if handover is not None:
            handover.update(values, CS, lead, lead_one, lock, now)
        else:
          lock.clear()
          if handover is not None:
            handover.reset()
      fill_cluster_lane_change(values, lane_change_lamp)
      ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values, rx_counter=rx_counter))

  if enable_corner_radar > 0 and HDA_CntrlModSta == 0:
    if frame % 500 in (10, 20, 30):
      values = {"BYTE_1": 0, "BYTE_2": 0, "BYTE_3": 0x80, "BYTE_4": 0x8A,
                "BYTE_5": 0x32, "BYTE_6": 0x30, "BYTE_7": 0x01, "BYTE_8": 0}
      ret.append(packer.make_can_msg("NEW_MSG_4B9", CAN.CAM, values))
    elif frame % 500 in (40, 50, 60):
      values = {f"BYTE_{i}": 0xFF for i in range(1, 9)}
      ret.append(packer.make_can_msg("NEW_MSG_4B9", CAN.CAM, values))

  return ret
