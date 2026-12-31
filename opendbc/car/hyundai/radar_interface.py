import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import (
  DBC, HyundaiFlags, HyundaiExtFlags, CAR, EV6_ADAS_RADAR_TRACKS, EV6_ADAS_CORNER_RADAR, is_canfd_escc, is_ev6_without_escc,
)
try:
  from opendbc.car.hyundai.rear_scan import RearScanTracker, SURROUND_BANKS, SurroundObjects, TRACK_IDS as REAR_SCAN_TRACK_IDS
except Exception:
  # Rear scan is display/track only; a missing/broken module (e.g. partial
  # submodule update) must not take down the whole radar interface.
  RearScanTracker = None
  REAR_SCAN_TRACK_IDS = {"L": 2000, "R": 2001}

from opendbc.sunnypilot.car.hyundai.radar_interface_ext import RadarInterfaceExt

try:
  from openpilot.common.params import Params
except Exception:
  Params = None


class _EmptyParams:
  def get_int(self, key):
    return 0


def _params():
  if Params is None:
    return _EmptyParams()
  try:
    return Params()
  except Exception:
    return _EmptyParams()


def _read_int_param(name: str, default: int = 0) -> int:
  try:
    return int(_params().get_int(name))
  except Exception:
    return default


# A front radar slot can be reused for another object between two 20 Hz cycles.
FRONT_NEW_ID_START = 100000
FRONT_MAX_DREL_JUMP = 3.0
FRONT_MAX_YREL_JUMP = 1.5
FRONT_DT = 0.05

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# CAN-FD radar groups
RADAR_START_ADDR_CANFD1 = 0x210
RADAR_MSG_COUNT1 = 16
RADAR_START_ADDR_CANFD2 = 0x3A5
RADAR_MSG_COUNT2 = 32
RADAR_START_ADDR_CANFD3 = 0x400
RADAR_MSG_COUNT3 = 30

CORNER_OBJECT_235_START_ADDR = 0x235
CORNER_OBJECT_235_MSG_COUNT = 20
CORNER_OBJECT_235_TRACK_ID_OFFSET = 200
CORNER_OBJECT_235_DBC = "hyundai_canfd_corner_radar_235_generated"

CORNER_OBJECT_180_START_ADDR = 0x180
CORNER_OBJECT_180_MSG_COUNT = 5
CORNER_OBJECT_180_SLOTS_PER_MSG = 2
CORNER_OBJECT_180_TRACK_ID_OFFSET = 240
CORNER_OBJECT_180_DBC = "hyundai_canfd_corner_radar_180_generated"

CORNER_OBJECT_STABLE_TRACK_ID_START = 1000
CORNER_OBJECT_IDENTITY_STALE_CYCLES = 3
CORNER_OBJECT_IDENTITY_MAX_DREL_DELTA = 7.0
CORNER_OBJECT_IDENTITY_MAX_YREL_DELTA = 3.2
CORNER_OBJECT_HANDOFF_MAX_DREL_DELTA = 2.0
CORNER_OBJECT_HANDOFF_MAX_YREL_DELTA = 1.0
CORNER_OBJECT_HANDOFF_MAX_VREL_DELTA = 3.0
CORNER_SIDE_OBJECT_MAX_DREL = 0.2
CORNER_SIDE_OBJECT_MIN_ABS_YREL = 1.4
CORNER_SIDE_OBJECT_MAX_ABS_YREL = 4.5


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class CornerObjectTrackIdManager:
  def __init__(self):
    self.next_track_id = CORNER_OBJECT_STABLE_TRACK_ID_START
    self.source_cycles: dict[str, int] = {}
    self.track_states: dict[tuple[str, int], tuple[int, int, int, float, float, int]] = {}

  def clear_source(self, source: str):
    self.track_states = {key: value for key, value in self.track_states.items() if key[0] != source}
    self.source_cycles.pop(source, None)

  def get_track_ids(self, source: str, candidates) -> dict[int, int]:
    cycle = self.source_cycles.get(source, 0) + 1
    self.source_cycles[source] = cycle
    previous = {
      track_id: state for (state_source, track_id), state in self.track_states.items()
      if state_source == source and cycle - state[5] <= CORNER_OBJECT_IDENTITY_STALE_CYCLES
    }
    used_track_ids = set()
    assignments = {}
    for candidate in candidates:
      slot_id, object_id, age, _, d_rel, y_rel, *_ = candidate
      matches = []
      for track_id, state in previous.items():
        previous_slot, previous_object_id, previous_age, previous_d_rel, previous_y_rel, _ = state
        if track_id in used_track_ids or object_id != previous_object_id or age < previous_age:
          continue
        d_delta = abs(d_rel - previous_d_rel)
        y_delta = abs(y_rel - previous_y_rel)
        if d_delta > CORNER_OBJECT_IDENTITY_MAX_DREL_DELTA or y_delta > CORNER_OBJECT_IDENTITY_MAX_YREL_DELTA:
          continue
        matches.append((previous_slot != slot_id, d_delta + y_delta * 1.5, track_id))
      if matches:
        track_id = min(matches)[2]
      else:
        track_id = self.next_track_id
        self.next_track_id += 1
      assignments[slot_id] = track_id
      used_track_ids.add(track_id)
      self.track_states[(source, track_id)] = (slot_id, object_id, age, d_rel, y_rel, cycle)

    self.track_states = {
      key: state for key, state in self.track_states.items()
      if key[0] != source or cycle - state[5] <= CORNER_OBJECT_IDENTITY_STALE_CYCLES
    }
    return assignments


def deduplicate_corner_candidates(candidates):
  objects = []
  for candidate in candidates:
    _, object_id, age, quality, d_rel, y_rel, v_rel, *_ = candidate
    duplicate_index = None
    for index, previous in enumerate(objects):
      if object_id != previous[1]:
        continue
      if (abs(d_rel - previous[4]) <= CORNER_OBJECT_HANDOFF_MAX_DREL_DELTA and
          abs(y_rel - previous[5]) <= CORNER_OBJECT_HANDOFF_MAX_YREL_DELTA and
          abs(v_rel - previous[6]) <= CORNER_OBJECT_HANDOFF_MAX_VREL_DELTA):
        duplicate_index = index
        break
    if duplicate_index is None:
      objects.append(candidate)
    elif (age, quality) > (objects[duplicate_index][2], objects[duplicate_index][3]):
      objects[duplicate_index] = candidate
  return objects


def corner_object_position_valid(d_rel: float, y_rel: float) -> bool:
  normal_object = 0.2 < d_rel < 180.0
  clipped_side_object = (
    0.0 <= d_rel <= CORNER_SIDE_OBJECT_MAX_DREL and
    CORNER_SIDE_OBJECT_MIN_ABS_YREL <= abs(y_rel) <= CORNER_SIDE_OBJECT_MAX_ABS_YREL
  )
  return (normal_object or clipped_side_object) and abs(y_rel) < 40.0


def get_canfd_radar_can_parser(CP, radar_tracks, start_addr, msg_count):
  if not radar_tracks:
    return None
  CAN = CanBus(CP)
  messages = [(f"RADAR_TRACK_{addr:x}", 20) for addr in range(start_addr, start_addr + msg_count)]
  return CANParser("hyundai_canfd_radar_generated", messages, CAN.ACAN)


def get_corner_object_can_parser(CP, enabled):
  if not enabled or not (CP.flags & HyundaiFlags.CANFD):
    return None
  CAN = CanBus(CP)
  messages = [(f"CORNER_RADAR_235_OBJECTS_{addr:x}", 33)
              for addr in range(CORNER_OBJECT_235_START_ADDR, CORNER_OBJECT_235_START_ADDR + CORNER_OBJECT_235_MSG_COUNT)]
  return CANParser(CORNER_OBJECT_235_DBC, messages, CAN.ACAN)


def get_corner_object_180_can_parser(CP, enabled):
  if not enabled or not (CP.flags & HyundaiFlags.CANFD):
    return None
  CAN = CanBus(CP)
  messages = [(f"CORNER_RADAR_180_OBJECTS_{addr:x}", 33)
              for addr in range(CORNER_OBJECT_180_START_ADDR, CORNER_OBJECT_180_START_ADDR + CORNER_OBJECT_180_MSG_COUNT)]
  return CANParser(CORNER_OBJECT_180_DBC, messages, CAN.ACAN)


def get_radar_can_parser_scc(CP):
  CAN = CanBus(CP)
  if CP.flags & HyundaiFlags.CANFD:
    messages = [("SCC_CONTROL", 50)]
    bus = CAN.ECAN
  else:
    messages = [("SCC11", 50)]
    bus = CAN.ECAN
  if CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC):
    bus = CAN.CAM
  return CANParser(DBC[CP.carFingerprint][Bus.pt], messages, bus)


class RadarInterface(RadarInterfaceBase, RadarInterfaceExt):
  def __init__(self, CP, CP_SP):
    RadarInterfaceBase.__init__(self, CP, CP_SP)
    RadarInterfaceExt.__init__(self, CP, CP_SP)
    self.canfd = bool(CP.flags & HyundaiFlags.CANFD)

    self.rear_scan = None
    self.rear_scan_t = 0
    self.without_escc = is_ev6_without_escc(CP)
    if not self.canfd:
      # Preserve sunnypilot's legacy / non-CANFD behavior.
      self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1
      if self.rcp is None:
        self.initialize_radar_ext(self.trigger_msg)
      return

    self.v_ego = 0.0
    self.radar_group1 = False
    self.radar_group3 = False
    if CP.extFlags & HyundaiExtFlags.RADAR_GROUP1.value:
      self.radar_start_addr = RADAR_START_ADDR_CANFD1
      self.radar_msg_count = RADAR_MSG_COUNT1
      self.radar_group1 = True
    elif CP.extFlags & HyundaiExtFlags.RADAR_GROUP3.value:
      self.radar_start_addr = RADAR_START_ADDR_CANFD3
      self.radar_msg_count = RADAR_MSG_COUNT3
      self.radar_group3 = True
    else:
      self.radar_start_addr = RADAR_START_ADDR_CANFD2
      self.radar_msg_count = RADAR_MSG_COUNT2
    self.radar_required_msg_count = self.radar_msg_count

    if CP.carFingerprint == CAR.KIA_EV6:
      self.radar_track_mode = EV6_ADAS_RADAR_TRACKS
      self.enable_corner_radar = EV6_ADAS_CORNER_RADAR
    else:
      self.radar_track_mode = _read_int_param("EnableRadarTracks", 0)
      self.enable_corner_radar = _read_int_param("EnableCornerRadar", 0)
    self.radar_tracks = self.radar_track_mode >= 1
    self.corner_object_tracks = bool(CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_235.value) and self.enable_corner_radar > 0
    self.corner_object_180_tracks = bool(CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_180.value) and self.enable_corner_radar > 0

    self.updated_tracks: set[int] = set()
    self.updated_scc: set[int] = set()
    self.updated_corner_objects: set[int] = set()
    self.updated_corner_objects_180: set[int] = set()
    self.corner_object_missed_updates = 0
    self.corner_object_180_missed_updates = 0
    self.corner_object_track_ids = CornerObjectTrackIdManager()
    self.front_last: dict[int, tuple[int, float, float, float]] = {}
    self.front_next_id = FRONT_NEW_ID_START
    self.front_states: dict[int, tuple[int, int]] = {}

    # Group 3 object-list layout is not validated for this port; keep group 1/2 active.
    self.rcp_tracks = None if self.radar_group3 else get_canfd_radar_can_parser(
      CP, self.radar_tracks, self.radar_start_addr, self.radar_msg_count)
    self.rcp_corner_objects = get_corner_object_can_parser(CP, self.corner_object_tracks)
    self.rcp_corner_objects_180 = get_corner_object_180_can_parser(CP, self.corner_object_180_tracks)

    # Behind the ESCC the lead of the ADAS unit is not heard
    self.rcp_scc = None if is_canfd_escc(CP) else get_radar_can_parser_scc(CP)
    self.trigger_msg_scc = 0x1A0 if self.canfd else 0x420
    self.trigger_msg_tracks = self.radar_start_addr + self.radar_required_msg_count - 1
    self.trigger_msg_corner_objects = CORNER_OBJECT_235_START_ADDR + CORNER_OBJECT_235_MSG_COUNT - 1
    self.trigger_msg_corner_objects_180 = CORNER_OBJECT_180_START_ADDR + CORNER_OBJECT_180_MSG_COUNT - 1

    self.corner_objects_available = self.rcp_corner_objects is not None or self.rcp_corner_objects_180 is not None
    self.radar_off_can = CP.radarUnavailable and not self.corner_objects_available and self.rcp_tracks is None
    self.vRel_last = 0.0
    self.dRel_last = 0.0
    self.pts.clear()
    self.frame = 0

    if self.rcp_tracks is not None:
      total_tracks = self.radar_msg_count * (2 if self.radar_group1 else 1)
      for track_idx in range(total_tracks):
        t_id = track_idx + 32
        pt = structs.RadarData.RadarPoint()
        pt.trackId = t_id
        pt.measured = False
        pt.radarSource = "frontRadar"
        self.pts[t_id] = pt
    if self.rcp_scc is not None:
      pt = structs.RadarData.RadarPoint()
      pt.trackId = 0
      pt.radarSource = "scc"
      pt.measured = False
      self.pts[0] = pt
    if self.rcp_corner_objects is not None:
      for slot in range(CORNER_OBJECT_235_MSG_COUNT):
        t_id = CORNER_OBJECT_235_TRACK_ID_OFFSET + slot
        pt = structs.RadarData.RadarPoint()
        pt.trackId = t_id
        pt.measured = False
        pt.radarSource = "corner235"
        self.pts[t_id] = pt
    if self.rcp_corner_objects_180 is not None:
      for slot in range(CORNER_OBJECT_180_MSG_COUNT * CORNER_OBJECT_180_SLOTS_PER_MSG):
        t_id = CORNER_OBJECT_180_TRACK_ID_OFFSET + slot
        pt = structs.RadarData.RadarPoint()
        pt.trackId = t_id
        pt.measured = False
        pt.radarSource = "corner180"
        self.pts[t_id] = pt

    # EV6 rear corner-radar scan (0x270-277/0x288-28F) as a native radar
    # source: BCW-confirmed sector tracks, trackId 2000/2001. Source label
    # reuses corner430: adding a rearScan RadarSource enum aborted the
    # on-device capnp rebuild/manager startup, so no schema change.
    self.rear_scan = RearScanTracker() if RearScanTracker is not None and CP.carFingerprint == CAR.KIA_EV6 and self.enable_corner_radar > 0 else None
    self.rear_scan_t = 0
    self.surround = None if self.rear_scan is None else SurroundObjects()
    if self.rear_scan is not None:
      self.rcp_surround = CANParser("hyundai_canfd_rear_scan", [(address, 20) for bank in SURROUND_BANKS for address in bank], CanBus(CP).ACAN)
      for t_id in REAR_SCAN_TRACK_IDS.values():
        pt = structs.RadarData.RadarPoint()
        pt.trackId = t_id
        pt.measured = False
        pt.radarSource = "corner430"
        self.pts[t_id] = pt

  def _update(self, rcp, updated_messages):
    # Legacy / non-CANFD path (kept from sunnypilot's original Hyundai RadarInterface).
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True
    if self.use_radar_interface_ext:
      return self.update_ext(rcp, ret)
    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]
      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1
      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']
        self.pts[addr].measured = True
      else:
        del self.pts[addr]
    ret.points = list(self.pts.values())
    return ret

  def _update_scc(self, updated_messages):
    if self.rcp_scc is None:
      return
    cpt = self.rcp_scc.vl
    msg = cpt["SCC_CONTROL"] if self.canfd else cpt["SCC11"]
    d_rel = msg["ACC_ObjDist"]
    v_rel = msg["ACC_ObjRelSpd"]
    new_pts = abs(d_rel - self.dRel_last) > 3 or abs(v_rel - self.vRel_last) > 1
    valid = 0 < d_rel < 150 and not new_pts
    if not self.canfd:
      valid = bool(msg["ACC_ObjStatus"]) and d_rel < 150 and not new_pts
    pt = self.pts[0]
    pt.trackId = 0
    pt.radarSource = "scc"
    pt.measured = bool(valid)
    if not valid:
      pt.dRel = 0.0
      pt.yRel = 0.0
      pt.vRel = 0.0
      pt.vLead = 0.0
      pt.aRel = float("nan")
      pt.yvRel = 0.0
    else:
      pt.dRel = d_rel
      pt.yRel = 0.0 if self.canfd else -msg["ACC_ObjLatPos"]
      pt.vRel = v_rel
      pt.vLead = v_rel + self.v_ego
      pt.aRel = float("nan")
      pt.yvRel = 0.0
    self.dRel_last = d_rel
    self.vRel_last = v_rel

  def _assign_front_id(self, slot, pt):
    last = self.front_last.get(slot)
    if not pt.measured:
      self.front_last.pop(slot, None)
      return
    if last is None:
      track_id = slot
    else:
      track_id, d_rel, y_rel, v_rel = last
      if (abs(pt.dRel - (d_rel + v_rel * FRONT_DT)) > FRONT_MAX_DREL_JUMP or
          abs(pt.yRel - y_rel) > FRONT_MAX_YREL_JUMP):
        track_id = self.front_next_id
        self.front_next_id += 1
    pt.trackId = track_id
    self.front_last[slot] = (track_id, pt.dRel, pt.yRel, pt.vRel)

  def _front_state(self, slot, state, coast_age):
    # RadarPoint.trackState, display only: STATE in bits 0-2 (0 and 1: nothing or something new, 4: guessed), how many
    # cycles in a row the radar has guessed in bits 3-6, bit 7 flips when the slot gets another target.
    before, side = self.front_states.get(slot, (0, 0))
    if state < 2 <= before:
      side ^= 1
    self.front_states[slot] = state, side
    return state | coast_age << 3 | side << 7

  def _update_tracks(self, updated_messages):
    t_id = 32
    for addr in range(self.radar_start_addr, self.radar_start_addr + self.radar_msg_count):
      msg = self.rcp_tracks.vl[f"RADAR_TRACK_{addr:x}"]
      if self.radar_group1:
        valid = msg["VALID_CNT1"] > 10
      else:
        valid = msg["VALID_CNT"] > 10 and int(msg["VALID"]) in (1, 2, 3) if "VALID_CNT" in msg else msg["STATE"] in (3, 4)
      pt = self.pts[t_id]
      pt.trackId = t_id
      pt.radarSource = "frontRadar"
      pt.measured = bool(valid and addr in updated_messages)
      if self.radar_group1:
        state = self._front_state(t_id, int(msg["STATE1"]), int(msg["COAST_AGE1"]))
        pt.trackState = state if pt.measured else 0
      if not pt.measured:
        pt.dRel = 0.0
        pt.yRel = 0.0
        pt.vRel = 0.0
        pt.vLead = 0.0
        pt.aRel = float("nan")
        pt.yvRel = 0.0
      elif self.radar_group1:
        pt.dRel = msg["LONG_DIST1"]
        pt.yRel = msg["LAT_DIST1"]
        pt.vRel = msg["REL_SPEED1"]
        pt.vLead = pt.vRel + self.v_ego
        pt.aRel = msg["REL_ACCEL1"]
        pt.yvRel = msg["LAT_SPEED1"]
      else:
        pt.dRel = msg["LONG_DIST"]
        pt.yRel = msg["LAT_DIST"]
        pt.vRel = msg["REL_SPEED"]
        pt.vLead = pt.vRel + self.v_ego
        pt.aRel = msg["REL_ACCEL"]
        pt.yvRel = msg["LAT_SPEED"]
      self._assign_front_id(t_id, pt)
      t_id += 1

    if self.radar_group1:
      for addr in range(self.radar_start_addr, self.radar_start_addr + self.radar_msg_count):
        msg = self.rcp_tracks.vl[f"RADAR_TRACK_{addr:x}"]
        valid = msg["VALID_CNT2"] > 10
        pt = self.pts[t_id]
        pt.trackId = t_id
        pt.radarSource = "frontRadar"
        pt.measured = bool(valid and addr in updated_messages)
        state = self._front_state(t_id, int(msg["STATE2"]), int(msg["COAST_AGE2"]))
        pt.trackState = state if pt.measured else 0
        if not pt.measured:
          pt.dRel = 0.0
          pt.yRel = 0.0
          pt.vRel = 0.0
          pt.vLead = 0.0
          pt.aRel = float("nan")
          pt.yvRel = 0.0
        else:
          pt.dRel = msg["LONG_DIST2"]
          pt.yRel = msg["LAT_DIST2"]
          pt.vRel = msg["REL_SPEED2"]
          pt.vLead = pt.vRel + self.v_ego
          pt.aRel = msg["REL_ACCEL2"]
          pt.yvRel = msg["LAT_SPEED2"]
        self._assign_front_id(t_id, pt)
        t_id += 1

  def _clear_point(self, t_id):
    pt = self.pts[t_id]
    pt.measured = False
    pt.dRel = 0.0
    pt.yRel = 0.0
    pt.vRel = 0.0
    pt.vLead = 0.0
    pt.aRel = float("nan")
    pt.yvRel = 0.0

  def _update_corner_objects(self, updated_messages):
    if self.rcp_corner_objects is None:
      return
    if not updated_messages:
      for slot in range(CORNER_OBJECT_235_MSG_COUNT):
        self._clear_point(CORNER_OBJECT_235_TRACK_ID_OFFSET + slot)
      self.corner_object_track_ids.clear_source("corner235")
      return
    candidates = []
    for slot, addr in enumerate(range(CORNER_OBJECT_235_START_ADDR, CORNER_OBJECT_235_START_ADDR + CORNER_OBJECT_235_MSG_COUNT)):
      t_id = CORNER_OBJECT_235_TRACK_ID_OFFSET + slot
      msg = self.rcp_corner_objects.vl[f"CORNER_RADAR_235_OBJECTS_{addr:x}"]
      d_rel, y_rel, v_rel = msg["OBJ_REL_POS_X"], msg["OBJ_REL_POS_Y"], msg["OBJ_REL_VEL_X"]
      yv_rel, a_rel = msg["OBJ_REL_VEL_Y"], msg["OBJ_REL_ACCEL_X"]
      valid = msg["OBJ_QUAL_LEVEL"] > 0 and corner_object_position_valid(d_rel, y_rel) and v_rel > -99.0
      if valid:
        candidates.append((t_id, int(msg["OBJ_OBJECT_ID"]), int(msg["OBJ_AGE"]), int(msg["OBJ_QUAL_LEVEL"]),
                           d_rel, y_rel, v_rel, yv_rel, a_rel))
    self._apply_corner_objects("corner235", candidates,
                               range(CORNER_OBJECT_235_TRACK_ID_OFFSET,
                                     CORNER_OBJECT_235_TRACK_ID_OFFSET + CORNER_OBJECT_235_MSG_COUNT))

  def _update_corner_objects_180(self, updated_messages):
    if self.rcp_corner_objects_180 is None:
      return
    if not updated_messages:
      for slot in range(CORNER_OBJECT_180_MSG_COUNT * CORNER_OBJECT_180_SLOTS_PER_MSG):
        self._clear_point(CORNER_OBJECT_180_TRACK_ID_OFFSET + slot)
      self.corner_object_track_ids.clear_source("corner180")
      return
    candidates = []
    for msg_index, addr in enumerate(range(CORNER_OBJECT_180_START_ADDR, CORNER_OBJECT_180_START_ADDR + CORNER_OBJECT_180_MSG_COUNT)):
      msg = self.rcp_corner_objects_180.vl[f"CORNER_RADAR_180_OBJECTS_{addr:x}"]
      for slot_index in range(CORNER_OBJECT_180_SLOTS_PER_MSG):
        t_id = CORNER_OBJECT_180_TRACK_ID_OFFSET + msg_index * CORNER_OBJECT_180_SLOTS_PER_MSG + slot_index
        prefix = f"SLOT{slot_index + 1}_"
        d_rel, y_rel, v_rel = msg[f"{prefix}REL_POS_X"], msg[f"{prefix}REL_POS_Y"], msg[f"{prefix}REL_VEL_X"]
        yv_rel, a_rel = msg[f"{prefix}REL_VEL_Y"], msg[f"{prefix}REL_ACCEL_X"]
        valid = msg[f"{prefix}QUAL_LEVEL"] > 0 and corner_object_position_valid(d_rel, y_rel) and v_rel > -99.0
        if valid:
          candidates.append((t_id, int(msg[f"{prefix}OBJECT_ID"]), int(msg[f"{prefix}AGE"]),
                             int(msg[f"{prefix}QUAL_LEVEL"]), d_rel, y_rel, v_rel, yv_rel, a_rel))
    self._apply_corner_objects("corner180", candidates,
                               range(CORNER_OBJECT_180_TRACK_ID_OFFSET,
                                     CORNER_OBJECT_180_TRACK_ID_OFFSET + CORNER_OBJECT_180_MSG_COUNT * CORNER_OBJECT_180_SLOTS_PER_MSG))

  def _apply_corner_objects(self, source, candidates, slot_ids):
    for t_id in slot_ids:
      self._clear_point(t_id)
    objects = deduplicate_corner_candidates(candidates)
    track_ids = self.corner_object_track_ids.get_track_ids(source, objects)
    for t_id, _, _, _, d_rel, y_rel, v_rel, yv_rel, a_rel in objects:
      point = self.pts[t_id]
      point.measured = True
      point.trackId = track_ids[t_id]
      point.radarSource = source
      point.dRel = d_rel
      point.yRel = y_rel
      point.vRel = v_rel
      point.vLead = v_rel + self.v_ego
      point.aRel = a_rel
      point.yvRel = yv_rel

  def _update_rear_scan(self, can_strings):
    # Feed raw frames (scan bus 1, BCW bus 0) exactly as ev6_xy did.
    # Display/track only: a rear-scan failure must never take down the
    # radar interface (card crash surfaces as canError / Unknown Vehicle
    # Variant), so any exception disables the rear scan and returns.
    if self.rear_scan is None or not can_strings:
      return
    try:
      for t, frames in can_strings:
        self.rear_scan_t = t
        # runtime frames are plain (address, dat, src) tuples; CanData unpacks the same way
        for address, dat, src in frames:
          if address == 0x1BA or 0x270 <= address <= 0x28F:
            # it knows the buses as the ADAS harness and the ESCC number them
            self.rear_scan.observe(t, {0: 1, 1: 0}.get(src, src) if self.without_escc else src, address, dat)
    except Exception:
      self.rear_scan = None
    try:
      if self.surround is not None:
        self.rcp_surround.update(can_strings)
    except Exception:
      self.surround = None

  def _surround_points(self, can_strings):
    # Everything the corner radars see behind and beside us, for displayPoints only: control reads points.
    if self.surround is None:
      return []
    try:
      ret = []
      for t_id, d_rel, y_rel, v_rel in self.surround.points(self.rcp_surround, can_strings[-1][0] / 1e9):
        pt = structs.RadarData.RadarPoint()
        pt.trackId, pt.radarSource, pt.measured = t_id, "corner430", True
        pt.dRel, pt.yRel, pt.vRel = d_rel, y_rel, v_rel
        pt.trackState = round(self.surround.tracks[t_id][-1] * 10)  # here the length of the object in 0.1 m
        ret.append(pt)
      return ret
    except Exception:
      self.surround = None
      return []

  def _apply_rear_scan_points(self):
    if self.rear_scan is None:
      return
    try:
      for t_id in REAR_SCAN_TRACK_IDS.values():
        self._clear_point(t_id)
        self.pts[t_id].trackId = t_id
        self.pts[t_id].radarSource = "corner430"
      for t_id, d_rel, y_rel, v_rel in self.rear_scan.points(self.rear_scan_t, getattr(self, "ego_stopped", False)):
        pt = self.pts[t_id]
        pt.measured = True
        pt.dRel = d_rel
        pt.yRel = y_rel
        pt.vRel = v_rel
        pt.vLead = v_rel + self.v_ego
        pt.aRel = float("nan")
        pt.yvRel = 0.0
    except Exception:
      self.rear_scan = None

  def update(self, can_strings):
    if not self.canfd:
      return super().update(can_strings)

    self.frame += 1
    self._update_rear_scan(can_strings)
    if self.radar_off_can or (self.rcp_tracks is None and self.rcp_scc is None and
                              self.rcp_corner_objects is None and self.rcp_corner_objects_180 is None):
      return super().update(None)

    if self.rcp_scc is not None:
      self.updated_scc.update(self.rcp_scc.update(can_strings))

    track_ready = False
    if self.radar_tracks and self.rcp_tracks is not None:
      self.updated_tracks.update(self.rcp_tracks.update(can_strings))
      track_ready = self.trigger_msg_tracks in self.updated_tracks

    corner_ready = False
    if self.rcp_corner_objects is not None:
      self.updated_corner_objects.update(self.rcp_corner_objects.update(can_strings))
      corner_ready = self.trigger_msg_corner_objects in self.updated_corner_objects

    corner_180_ready = False
    if self.rcp_corner_objects_180 is not None:
      self.updated_corner_objects_180.update(self.rcp_corner_objects_180.update(can_strings))
      corner_180_ready = self.trigger_msg_corner_objects_180 in self.updated_corner_objects_180

    scc_ready = (not self.radar_tracks) and self.frame % 5 == 0 and self.rcp_scc is not None

    if track_ready and self.rcp_tracks is not None:
      self._update_tracks(self.updated_tracks)
      self.updated_tracks.clear()
    if corner_ready:
      self._update_corner_objects(self.updated_corner_objects)
      self.corner_object_missed_updates = 0
      self.updated_corner_objects.clear()
    if corner_180_ready:
      self._update_corner_objects_180(self.updated_corner_objects_180)
      self.corner_object_180_missed_updates = 0
      self.updated_corner_objects_180.clear()

    if not (track_ready or scc_ready):
      return None

    if self.rcp_scc is not None:
      self._update_scc(self.updated_scc)
    self.updated_scc.clear()

    if self.rcp_corner_objects is not None:
      if not self.updated_corner_objects:
        self.corner_object_missed_updates += 1
        if self.corner_object_missed_updates > 10:
          for slot in range(CORNER_OBJECT_235_MSG_COUNT):
            self._clear_point(CORNER_OBJECT_235_TRACK_ID_OFFSET + slot)
    if self.rcp_corner_objects_180 is not None:
      if not self.updated_corner_objects_180:
        self.corner_object_180_missed_updates += 1
        if self.corner_object_180_missed_updates > 10:
          for slot in range(CORNER_OBJECT_180_MSG_COUNT * CORNER_OBJECT_180_SLOTS_PER_MSG):
            self._clear_point(CORNER_OBJECT_180_TRACK_ID_OFFSET + slot)

    ret = structs.RadarData()
    can_error = False
    if self.rcp_tracks is not None and self.radar_tracks and not self.rcp_tracks.can_valid:
      can_error = True
    if self.rcp_scc is not None and not self.rcp_scc.can_valid and not self.corner_objects_available:
      can_error = True
    if self.rcp_corner_objects is not None and not self.rcp_corner_objects.can_valid:
      can_error = True
    if self.rcp_corner_objects_180 is not None and not self.rcp_corner_objects_180.can_valid:
      can_error = True
    ret.errors.canError = can_error
    # Rear scan is display/track only: it never sets canError.
    self._apply_rear_scan_points()
    points = [point for point in self.pts.values() if point.measured]
    ret.points = points
    ret.displayPoints = points if can_error else points + self._surround_points(can_strings)
    return ret
