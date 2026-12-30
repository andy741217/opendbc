import math
import time

from opendbc.car import Bus, get_safety_config, structs, uds
from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import (
  HyundaiFlags, HyundaiExtFlags, CAR, DBC, HyundaiSafetyFlags,
  EV6_ADAS_CAMERA_SCC, EV6_ADAS_CANFD_HDA2, EV6_ADAS_RADAR_TRACKS,
  EV6_ADAS_CLUSTER_DIRECT_TX, EV6_ADAS_BLINKER_KICK,
)
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.radar_interface import RadarInterface

from opendbc.sunnypilot.car.hyundai.escc import ESCC_MSG
from opendbc.sunnypilot.car.hyundai.longitudinal.helpers import get_longitudinal_tune
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP

try:
  from openpilot.common.params import Params
except Exception:
  Params = None


class _EmptyParams:
  def get_int(self, key: str) -> int:
    return 0

  def get_bool(self, key: str) -> bool:
    return False


def _get_params_obj():
  if Params is None:
    return _EmptyParams()
  try:
    return Params()
  except Exception:
    return _EmptyParams()


def _kick_compatible(fingerprint, bus: int, camera_scc: bool) -> bool:
  # Matches Carrot's camera-SCC harness contract: SPAS1/SPAS2 sizes plus a known blinker stalk frame on ECAN.
  messages = fingerprint.get(bus, {})
  return bool(camera_scc and bus % 4 == 0 and messages.get(0x165) == 24 and messages.get(0x16A) == 32 and
              (messages.get(0x3C1) == 8 or messages.get(0x417) == 8))


ButtonType = structs.CarState.ButtonEvent.Type
Ecu = structs.CarParams.Ecu

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.cancel, ButtonType.mainCruise)


# Openpilot asks once at the start whether the ESCC is there. A diagnostic address that no ECU of the car has, the ESCC keeps the question to itself
ESCC_ASK, ESCC_ASK_DATA = 0x18DAE5F1, b"KSDV1?\x00\x00"
ESCC_ANSWER, ESCC_ANSWER_DATA = 0x18DAF1E5, b"KSDV1!"
ESCC_TIME = 4.0  # s, it only answers once it has seen both sides of the car for 2 s


def at_camera(candidate, fingerprint) -> bool:
  """The EV6 on a standard harness at the camera: bus 0 A-CAN, bus 1 E-CAN, bus 2 camera"""
  return candidate == CAR.KIA_EV6 and 0x35 in fingerprint[1] and 0x35 not in fingerprint[0] and 0x50 in fingerprint[2]


def ask_escc(candidate, fingerprint, can_recv, can_send, clock=time.monotonic) -> None:
  """Puts the answer of the ESCC into the fingerprint of the E-CAN"""
  if not at_camera(candidate, fingerprint):
    return
  start, asked = clock(), -math.inf
  while (now := clock()) - start < ESCC_TIME:
    if now - asked >= 0.2:
      can_send([CanData(ESCC_ASK, ESCC_ASK_DATA, 1)])
      asked = now
    for packet in can_recv(wait_for_one=True):
      for msg in packet:
        if msg.src == 1 and msg.address == ESCC_ANSWER and msg.dat[:6] == ESCC_ANSWER_DATA:
          fingerprint[1][ESCC_ANSWER] = len(msg.dat)
          carlog.warning(f"ESCC: it answers, {msg.dat.hex()}")
          return
  carlog.warning("ESCC: no answer. We only steer, through the ADAS unit, and the car's own cruise control drives")


def escc_fingerprint(candidate, fingerprint):
  """(True, fingerprint with the bus numbers of the ADAS harness) for the EV6 with the ESCC, else (False, fingerprint)

  With the ESCC we sit at the camera, on a standard harness: bus 0 A-CAN, bus 1 E-CAN, bus 2 camera. As soon as the safety mode is set, the
  panda numbers them as the ADAS harness does: bus 0 E-CAN, bus 1 A-CAN. So everything that reads CAN stays as it is.
  """
  escc = at_camera(candidate, fingerprint) and ESCC_ANSWER in fingerprint[1]
  if escc:
    fingerprint = {**fingerprint, 0: fingerprint[1], 1: fingerprint[0]}
  return escc, fingerprint


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.sport, structs.CarState.GearShifter.manumatic)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "hyundai"
    escc, fingerprint = escc_fingerprint(candidate, fingerprint)
    params = _get_params_obj()
    def _param_int(key: str, default: int = 0) -> int:
      try:
        return int(params.get_int(key))
      except Exception:
        return default

    def _param_bool(key: str, default: bool = False) -> bool:
      try:
        return bool(params.get_bool(key))
      except Exception:
        return default

    without_escc = at_camera(candidate, fingerprint) and not escc
    if without_escc:
      # Steering as on any HDA2 car. The ADAS unit stays on, and with it the emergency braking, so no openpilot longitudinal control
      camera_scc, hda2_param, enable_radar_tracks, cluster_direct_tx, blinker_kick = 0, False, EV6_ADAS_RADAR_TRACKS, False, False
    elif candidate == CAR.KIA_EV6:
      # EV6 ADAS harness settings are hardcoded from the reference rlog.
      camera_scc = EV6_ADAS_CAMERA_SCC
      hda2_param = EV6_ADAS_CANFD_HDA2
      enable_radar_tracks = EV6_ADAS_RADAR_TRACKS
      cluster_direct_tx = EV6_ADAS_CLUSTER_DIRECT_TX
      blinker_kick = EV6_ADAS_BLINKER_KICK
    else:
      camera_scc = _param_int("HyundaiCameraSCC")
      hda2_param = _param_int("CanfdHDA2") > 0
      enable_radar_tracks = _param_int("EnableRadarTracks")
      cluster_direct_tx = _param_bool("HyundaiCanfdClusterDirectTx")
      blinker_kick = _param_bool("CanfdBlinkerKick")

    if ret.flags & HyundaiFlags.CANFD:
      # Shared configuration for CAN-FD cars

      # "LKA steering" if LKAS or LKAS_ALT messages are seen coming from the camera, or the Carrot
      # HDA2/ADAS-harness params explicitly select the HDA2 topology.
      cam_can = CanBus(None, fingerprint).CAM
      lka_from_fp = 0x50 in fingerprint[cam_can] or 0x110 in fingerprint[cam_can]
      if candidate == CAR.KIA_EV6 and camera_scc == 0 and not hda2_param and not lka_from_fp:
        # Auto-detect the Carrot ADAS-harness topology on EV6 when the explicit params are unset:
        # ECAN carries the vehicle, ACAN carries LKAS/ADRV, and CAM carries LFA/SCC_CONTROL only.
        base_can = CanBus(None, fingerprint, False, camera_scc=False)
        acan = fingerprint.get(base_can.ACAN, {})
        if 0x50 in acan and 0x1a0 in fingerprint[cam_can] and 0x35 in fingerprint[base_can.ECAN]:
          camera_scc = 1
          hda2_param = True
          # refresh derived values after mutation
          ret.flags |= HyundaiFlags.CANFD_CAMERA_SCC.value
      adas_harness = camera_scc > 0 and hda2_param
      lka_steering = lka_from_fp or adas_harness
      CAN = CanBus(None, fingerprint, lka_steering, camera_scc=bool(camera_scc > 0 or ret.flags & HyundaiFlags.CANFD_CAMERA_SCC))

      ret.alphaLongitudinalAvailable = not (ret.flags & HyundaiFlags.CANFD_NO_RADAR_DISABLE)
      if lka_steering and not adas_harness and Ecu.adas not in [fw.ecu for fw in car_fw]:
        # this needs to be figured out for cars without an ADAS ECU
        ret.alphaLongitudinalAvailable = False
      if camera_scc > 0 and camera_scc < 3:
        ret.alphaLongitudinalAvailable = True
      if without_escc:
        ret.alphaLongitudinalAvailable = False  # it would switch the ADAS unit off

      if 0x1ba in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.HAS_BSM.value
      if cluster_direct_tx:
        # Carrot uses bit 27 for CANFD_CLUSTER_DIRECT_TX; sunnypilot uses the same bit for HAS_BSM.
        ret.flags |= (1 << 27)

      # Check if the car is hybrid. Only HEV/PHEV cars have 0xFA on E-CAN.
      if 0xFA in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.HYBRID.value

      if lka_steering:
        # detect LKA steering
        ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG.value
        if adas_harness:
          if 0x110 in fingerprint[CAN.ACAN]:
            ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value
        elif 0x110 in fingerprint[CAN.CAM]:
          ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value
      else:
        # no LKA steering
        if 0x1cf not in fingerprint[CAN.ECAN]:
          ret.flags |= HyundaiFlags.CANFD_ALT_BUTTONS.value
        if not ret.flags & HyundaiFlags.CANFD_RADAR_SCC:
          ret.flags |= HyundaiFlags.CANFD_CAMERA_SCC.value

      if camera_scc > 0:
        ret.flags |= HyundaiFlags.CANFD_CAMERA_SCC.value

      # Some LKA steering cars have alternative messages for gear checks
      # ICE cars do not have 0x130; GEARS message on 0x40 or 0x70 instead
      if 0x130 not in fingerprint[CAN.ECAN]:
        if 0x40 not in fingerprint[CAN.ECAN]:
          ret.flags |= HyundaiFlags.CANFD_ALT_GEARS_2.value
        else:
          ret.flags |= HyundaiFlags.CANFD_ALT_GEARS.value

      ext_flags = 0
      if 0x1fa in fingerprint[CAN.ECAN]:
        ext_flags |= HyundaiExtFlags.NAVI_CLUSTER
      if 0x210 in fingerprint[CAN.ACAN]:
        ext_flags |= HyundaiExtFlags.RADAR_GROUP1
      elif 0x400 in fingerprint[CAN.ACAN] and 0x41D in fingerprint[CAN.ACAN]:
        ext_flags |= HyundaiExtFlags.RADAR_GROUP3
      if all(fingerprint[CAN.ACAN].get(addr) == 32 for addr in range(0x235, 0x249)):
        ext_flags |= HyundaiExtFlags.CORNER_RADAR_OBJECTS_235
      if all(fingerprint[CAN.ACAN].get(addr) == 32 for addr in range(0x180, 0x185)):
        ext_flags |= HyundaiExtFlags.CORNER_RADAR_OBJECTS_180
      if ret.flags & HyundaiFlags.CANFD_CAMERA_SCC and fingerprint[CAN.ECAN if escc else CAN.CAM].get(0x1EA) == 32:
        ext_flags |= HyundaiExtFlags.CANFD_INDICATOR_HOLD
      ret.extFlags = int(ext_flags)

      cfgs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiCanfd), ]
      if CAN.ECAN >= 4:
        cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
      ret.safetyConfigs = cfgs

      if ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEER_MSG.value
        if ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT:
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT.value
      if ret.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ALT_BUTTONS.value
      if ret.flags & HyundaiFlags.CANFD_CAMERA_SCC:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
      if cluster_direct_tx and ret.flags & HyundaiFlags.CANFD_CAMERA_SCC:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_CLUSTER_DIRECT_TX.value
      if blinker_kick and _kick_compatible(fingerprint, CAN.ECAN, bool(ret.flags & HyundaiFlags.CANFD_CAMERA_SCC)):
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_BLINKER_KICK.value
      if escc:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ESCC.value

    else:
      # Shared configuration for non CAN-FD cars
      ret.alphaLongitudinalAvailable = not (ret.flags & (HyundaiFlags.LEGACY | HyundaiFlags.UNSUPPORTED_LONGITUDINAL))
      if 0x58b in fingerprint[0]:
        ret.flags |= HyundaiFlags.HAS_BSM.value

      # Send LFA message on cars with HDA
      if 0x485 in fingerprint[2]:
        ret.flags |= HyundaiFlags.SEND_LFA.value

      # These cars use the FCA11 message for the AEB and FCW signals, all others use SCC12
      if 0x38d in fingerprint[0] or 0x38d in fingerprint[2]:
        ret.flags |= HyundaiFlags.USE_FCA.value

      if ret.flags & HyundaiFlags.LEGACY:
        # these cars require a special panda safety mode due to missing counters and checksums in the messages
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiLegacy)]
      else:
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundai, 0)]

      if ret.flags & HyundaiFlags.CAMERA_SCC:
        ret.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value

      # These cars have the LFA button on the steering wheel
      if 0x391 in fingerprint[0]:
        ret.flags |= HyundaiFlags.HAS_LDA_BUTTON.value

    # Common lateral control setup

    ret.centerToFront = ret.wheelbase * 0.4
    ret.steerActuatorDelay = 0.1
    ret.steerLimitTimer = 0.4
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    if ret.flags & HyundaiFlags.ALT_LIMITS:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.ALT_LIMITS.value

    if ret.flags & HyundaiFlags.ALT_LIMITS_2:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.ALT_LIMITS_2.value

      # see https://github.com/commaai/opendbc/pull/1137/
      ret.dashcamOnly = True

    # Common longitudinal control setup

    ret.radarUnavailable = RADAR_START_ADDR not in fingerprint[1] or Bus.radar not in DBC[ret.carFingerprint]
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    if ret.flags & HyundaiFlags.CANFD and camera_scc > 0:
      # Carrot camera-SCC / ADAS-harness configuration: radar/corner radar is reachable and
      # values 1/2 force openpilot longitudinal control regardless of the generic alpha toggle.
      ret.radarUnavailable = False
      if camera_scc < 3:
        ret.openpilotLongitudinalControl = True
      elif camera_scc == 3:
        ret.openpilotLongitudinalControl = False
    elif ret.flags & HyundaiFlags.CANFD and enable_radar_tracks != 0:
      ret.radarUnavailable = False
    ret.pcmCruise = not ret.openpilotLongitudinalControl
    ret.longitudinalActuatorDelay = 0.5

    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.LONG.value
    if ret.flags & HyundaiFlags.HYBRID:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.HYBRID_GAS.value
    elif ret.flags & HyundaiFlags.EV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.EV_GAS.value
    elif ret.flags & HyundaiFlags.FCEV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.FCEV_GAS.value

    # Car specific configuration overrides

    if candidate == CAR.KIA_OPTIMA_G4_FL:
      ret.steerActuatorDelay = 0.2

    # Dashcam cars are missing a test route, or otherwise need validation
    # TODO: Optima Hybrid 2017 uses a different SCC12 checksum
    if candidate in (CAR.KIA_OPTIMA_H,):
      ret.dashcamOnly = True

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    _, fingerprint = escc_fingerprint(candidate, fingerprint)
    # identical logic used in _get_params
    # "LKA steering" if LKAS or LKAS_ALT messages are seen coming from the camera.
    # Generally means our LKAS message is forwarded to another ECU (commonly ADAS ECU)
    # that finally retransmits our steering command in LFA or LFA_ALT to the MDPS.
    # "LFA steering" if camera directly sends LFA to the MDPS
    cam_can = CanBus(None, fingerprint).CAM
    lka_steering = 0x50 in fingerprint[cam_can] or 0x110 in fingerprint[cam_can]
    CAN = CanBus(None, fingerprint, lka_steering,
                 camera_scc=bool(stock_cp.flags & HyundaiFlags.CANFD_CAMERA_SCC))

    if not stock_cp.flags & HyundaiFlags.CANFD:
      # TODO-SP: add route with ESCC message for process replay
      if ESCC_MSG in fingerprint[0]:
        ret.flags |= HyundaiFlagsSP.ENHANCED_SCC.value

    if ret.flags & HyundaiFlagsSP.ENHANCED_SCC:
      ret.safetyParam |= HyundaiSafetyFlagsSP.ESCC
      stock_cp.radarUnavailable = False

    if stock_cp.flags & HyundaiFlags.HAS_LDA_BUTTON:
      ret.safetyParam |= HyundaiSafetyFlagsSP.HAS_LDA_BUTTON

    if stock_cp.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC):
      stock_cp.radarUnavailable = False

    if stock_cp.flags & HyundaiFlags.ALT_LIMITS_2:
      stock_cp.dashcamOnly = False

    if stock_cp.flags & HyundaiFlags.CANFD:
      if 0x1fa in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE.value

      if any(0x161 in fingerprint[b] and 0x162 in fingerprint[b] for b in (CAN.ECAN, CAN.CAM)):
        ret.flags |= HyundaiFlagsSP.CCNC.value
    else:
      # Detect smartMDPS, which bypasses EPS low-speed lockout, allowing sunnypilot to send steering commands down to 0
      if 0x2AA in fingerprint[0]:
        stock_cp.minSteerSpeed = 0.0
        stock_cp.flags &= ~HyundaiFlags.MIN_STEER_32_MPH.value

      if 0x544 in fingerprint[0]:
        ret.flags |= HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE.value

      if 0x53E in fingerprint[2]:
        ret.flags |= HyundaiFlagsSP.HAS_LKAS12.value

    if ret.flags & HyundaiFlagsSP.CCNC and not lka_steering:
      ret.safetyParam |= HyundaiSafetyFlagsSP.CCNC

      # the front radar of ccNC cars without HDA II is on a private bus with the camera, which sends SCC
      if stock_cp.flags & HyundaiFlags.CANFD_RADAR_SCC:
        stock_cp.flags = (stock_cp.flags & ~HyundaiFlags.CANFD_RADAR_SCC.value) | HyundaiFlags.CANFD_CAMERA_SCC.value
        stock_cp.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
        stock_cp.radarUnavailable = False

    if ret.flags & HyundaiFlagsSP.CCNC and lka_steering:
      # this needs to be figured out for ccNC cars with an ADAS Driving ECU
      stock_cp.alphaLongitudinalAvailable = False
      stock_cp.openpilotLongitudinalControl = False
      stock_cp.pcmCruise = True
      stock_cp.safetyConfigs[-1].safetyParam &= ~HyundaiSafetyFlags.LONG.value

      if 0x1cf not in fingerprint[CAN.ECAN]:
        stock_cp.flags |= HyundaiFlags.CANFD_ALT_BUTTONS.value
        stock_cp.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ALT_BUTTONS.value

    if ret.flags & HyundaiFlagsSP.NON_SCC:
      stock_cp.alphaLongitudinalAvailable = False
      stock_cp.openpilotLongitudinalControl = False
      stock_cp.pcmCruise = True
      ret.safetyParam |= HyundaiSafetyFlagsSP.NON_SCC

    # untested non-SCC platforms, need user validations
    if stock_cp.carFingerprint in (CAR.HYUNDAI_BAYON_1ST_GEN_NON_SCC, CAR.KIA_FORTE_2021_NON_SCC,
                                   CAR.KIA_SELTOS_2023_NON_SCC, CAR.GENESIS_G70_2021_NON_SCC):
      stock_cp.dashcamOnly = True

    ret.intelligentCruiseButtonManagementAvailable = not (stock_cp.flags & HyundaiFlags.CANFD_ALT_BUTTONS)

    return ret

  @staticmethod
  def _get_longitudinal_tuning_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP) -> structs.CarParamsSP:
    if ret.flags & (HyundaiFlagsSP.LONG_TUNING_DYNAMIC | HyundaiFlagsSP.LONG_TUNING_PREDICTIVE):
      get_longitudinal_tune(stock_cp)

    return ret

  @staticmethod
  def init(CP, CP_SP, can_recv, can_send, communication_control=None):
    # 0x80 silences response
    if communication_control is None:
      communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, 0x80 | uds.CONTROL_TYPE.DISABLE_RX_DISABLE_TX, uds.MESSAGE_TYPE.NORMAL])

    if CP.openpilotLongitudinalControl and not ((CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)) or
                                                (CP_SP.flags & HyundaiFlagsSP.ENHANCED_SCC)):
      addr, bus = 0x7d0, CanBus(CP).ECAN if CP.flags & HyundaiFlags.CANFD else 0
      if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, CanBus(CP).ECAN
      disable_ecu(can_recv, can_send, bus=bus, addr=addr, com_cont_req=communication_control)

    # for blinkers
    if CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      disable_ecu(can_recv, can_send, bus=CanBus(CP).ECAN, addr=0x7B1, com_cont_req=communication_control)

  @staticmethod
  def deinit(CP, can_recv, can_send):
    communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, 0x80 | uds.CONTROL_TYPE.ENABLE_RX_ENABLE_TX, uds.MESSAGE_TYPE.NORMAL])
    CarInterface.init(CP, can_recv, can_send, communication_control)
