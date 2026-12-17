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
  values["HDA_CntrlModSta"] = 2 if long_active else 0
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


def create_acc_control_scc2(packer, CAN, enabled, accel_value_last, accel, stopping, gas_override, set_speed,
                            hud_control, CS, tuning=None, stop_controller=None):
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
    "MainMode_ACC": 1,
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
  msg = packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values, rx_counter=rx_counter)
  return msg, values["aReqValue"]


def fill_ev6_cluster_corner_targets(values, points):
  nearest = {}
  for point in points:
    if (not point.measured or point.trackId < 1000
        or str(point.radarSource) not in ("corner180", "corner235", "corner430")):
      continue
    x, y = float(point.dRel), float(point.yRel)
    if not math.isfinite(x) or not math.isfinite(y) or not 1.4 <= abs(y) <= 6.3:
      continue
    if not 0.2 < abs(x) <= (60.0 if x > 0 else 25.5):
      continue
    slot = ("L" if y > 0 else "R") + ("F" if x > 0 else "R")
    if slot not in nearest or abs(x) < nearest[slot][0]:
      nearest[slot] = (abs(x), abs(y))

  for slot, (distance, lateral) in nearest.items():
    signal = f"{slot}_DETECT"
    if signal not in values or values[signal] or values.get(f"{signal}_DISTANCE", 0):
      continue
    values.update({signal: 1, f"{signal}_DISTANCE": distance, f"{signal}_LATERAL": lateral})


def _apply_ev6_lane_change_animation(values, CS, lat_active, model, now_nanos):
  if (not lat_active or not CS.out.canValid or CS.out.steeringPressed
      or getattr(CS.out, "cruiseCancelState", False) or CS.out.stockAeb or CS.out.stockFcw
      or model is None or now_nanos is None or not model.timestampEof
      or not 0 <= now_nanos - model.timestampEof <= 250_000_000):
    return

  if values.get("HDA_MODE2") not in (0, 1, 2) or values.get("AUTOLANECHANGE_MSG", 0) or values.get("LANE_CHANGING", 0):
    return

  meta = model.meta
  if str(meta.laneChangeState) not in ("laneChangeStarting", "laneChangeFinishing"):
    return
  direction = str(meta.laneChangeDirection)
  if direction == "left" and not CS.out.leftBlindspot:
    values["LANE_CHANGING"] = 3
  elif direction == "right" and not CS.out.rightBlindspot:
    values["LANE_CHANGING"] = 4
  else:
    return

  if values.get("LANELINE_LEFT_POSITION") != 15 or values.get("LANELINE_RIGHT_POSITION") != 15:
    return
  lines, probs = getattr(model, "laneLines", ()), getattr(model, "laneLineProbs", ())
  if len(lines) < 3 or len(probs) < 3 or not (probs[1] >= 0.5 and probs[2] >= 0.5):
    return
  if not len(lines[1].y) or not len(lines[2].y):
    return
  left, right = float(lines[1].y[0]), float(lines[2].y[0])
  width = right - left
  if not (math.isfinite(left) and math.isfinite(right) and 2.4 <= width <= 5.0 and max(abs(left), abs(right)) <= 5.0):
    return
  left_position = round(30 * max(0.0, min(1.0, -left / width)))
  values["LANELINE_LEFT_POSITION"], values["LANELINE_RIGHT_POSITION"] = left_position, 30 - left_position


def create_camera_scc_messages(CP, packer, CAN, frame, CC, CS, hud_control, enable_corner_radar,
                               stopping, now_nanos=None):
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
      if CP.carFingerprint == "KIA_EV6":
        _apply_ev6_lane_change_animation(values, CS, bool(CC.latActive), getattr(CS, "modelV2", None), now_nanos)
      if CP.carFingerprint == "KIA_EV6" and enable_corner_radar > 0 and CS.out.canValid:
        stamp, points = getattr(CS, "ev6_cluster_radar_snapshot", (0.0, ()))
        if 0.0 <= time.monotonic() - stamp <= 0.25:
          fill_ev6_cluster_corner_targets(values, points)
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
