"""EV6 rear corner-radar scan (0x270-277 left / 0x288-28F right) tracker.

Native opendbc port of the ev6_xy research tracker (carrotpilot
openpilot/system/manager/ev6_research: rear_track.py SectorTrack +
paired_returns, sector_geometry.py project_sector, handoff.py scan
pooling + BCW observe, radar_interface.py scan_v2 decode). Logic is
behavior-identical to the research version so the on-car validated
display behavior does not change; only the transport changes (native
radar points instead of a JSON payload from a research process).

The scan messages are sector returns (7 records per message, 8 messages
per side, 56 sectors), not an object list: no object ID, no velocity.
One provisional candidate per side is seeded from paired flag=2 returns
and only simultaneous BCW (0x1BA) can confirm it into a follow track.
Points are display/track only; radard ignores dRel < 0 points, and the
BCW nominal display point stays in the main repo, never here.
"""
import math
import struct
from collections import deque

MS = 1_000_000
TTL = 250 * MS
BCW_TTL = 150 * MS
# Adjacent returns can plateau near closest approach despite fresh 20 Hz scans.
PROGRESS_TTL = 450 * MS
FOLLOW_LIMIT = 1200 * MS

BASES = (0x270, 0x288)
SIDES = {base + i: side for base, side in zip(BASES, ("L", "R")) for i in range(8)}
TRACK_IDS = {"L": 2000, "R": 2001}
BCW_ADDR = 0x1BA

# 0x279-0x27F (bus 1, 24 bytes): one moving object per message. 0.1 m and 0.1 m/s
# per bit, checked against front/corner radar as vehicles pass into view.
# 0x280-0x287 look like 0.05 per bit (static objects) and are not used.
# Bits 32-39 are not an age (often constant). Object IDs repeat within a frame.
# Object ID is bits 24-29. Bits 31-34 look like a confidence (not used).
OBJECT_ADDRS = range(0x279, 0x280)
OBJECT_SCALE = 0.1
OBJECT_TTL = 200 * MS
OBJECT_HOLD = 1000 * MS    # keep following the same object briefly after BCW ends
OBJECT_X = (-25.0, -0.3)   # behind only, so these can never become a lead
OBJECT_ABS_Y = (1.5, 5.0)
OBJECT_MIN_VX = -3.0       # m/s; faster falling behind is likely roadside clutter
STOPPED_CONFIRM = 300 * MS  # without BCW (ego stopped) an object must persist this long


def _signed(value, start, bits):
  v = (value >> start) & ((1 << bits) - 1)
  return v - (1 << bits) if v >= 1 << (bits - 1) else v


def decode_object(dat):
  """(x, y, vx, unknown_32, object_id) or None for an empty slot. y > 0 is left."""
  v = int.from_bytes(dat, "little")
  if (v >> 64) & 0x7FF == 0x7FF and (v >> 75) & 0x1FFF == 0:
    return None
  return (_signed(v, 64, 12) * OBJECT_SCALE, _signed(v, 76, 11) * OBJECT_SCALE, _signed(v, 87, 11) * OBJECT_SCALE,
          (v >> 32) & 0xFF, (v >> 24) & 0x3F)

# Same seven little-endian records as hyundai_canfd_rear_scan.dbc.
# Byte 7 is not a sample.
OFFSETS = (3, 8, 12, 16, 20, 24, 28)


def scan_v2(data):
  return [struct.unpack_from("<HBB", data, offset) for offset in OFFSETS]


def paired_returns(samples, start_sector=14):
  """One cycle of sectors start_sector.. . Keep both members of each plausible pair."""
  valid = {j: v for j, (v, code, flag) in enumerate(samples, start_sector)
           if 100 <= v <= 1000 and code != 13 and flag == 2}
  return [(v, j) for j, v in valid.items()
          if any(k in valid and abs(valid[k] - v) <= 75 for k in (j - 1, j + 1))]


# V3 sector geometry (provisional, uncalibrated origin).
SPLIT = 20
PITCH_M = 0.5
STEP_DEG = 2.5


def project_sector(side, slot, raw):
  """Estimated (forward, left) metres relative to the assumed scan origin.

  Assume 20 longitudinal cells followed by 36 angular bins. Use the centre
  of each bin. Absolute translation to a bumper or vehicle centre is unknown.
  """
  if side not in ("L", "R") or type(slot) is not int or not 0 <= slot < 56:
    return None
  if type(raw) is not int or not 0 < raw < 8000:
    return None
  distance = raw / 100
  centre = slot + 0.5 - SPLIT
  if slot < SPLIT:
    x, y = centre * PITCH_M, distance
  else:
    angle = math.radians(centre * STEP_DEG)
    x, y = distance * math.sin(angle), distance * math.cos(angle)
  return x, y if side == "L" else -y


class SectorTrack:
  """One provisional return per side. Only simultaneous BCW can start a follow."""
  def __init__(self):
    self.run = deque(maxlen=3)
    self.start = None
    self.confirmed = None
    self.progress = None

  def clear(self):
    self.run.clear()
    self.start = self.confirmed = self.progress = None

  def update(self, t, pairs, bcw):
    if self.run:
      last, distance, sector = self.run[-1]
      dt = t - last
      if dt <= 0:
        return
      if dt >= TTL or (len(self.run) < 3 and dt > 85 * MS):
        self.clear()
      elif dt < 20 * MS:
        return
      else:
        # Prefer the nearest adjacent return inside the current continuity gate.
        # A closer, unrelated sector cannot replace the track on one frame.
        close = [(v, j) for v, j in pairs if -3 <= j - sector <= 7 and abs(v - distance) <= 100]
        if not close:
          return
        raw, slot = min(close)
    if not self.run:
      seeds = [(v, j) for v, j in pairs if j <= 24 and v <= 630]
      if not seeds:
        return
      raw, slot = min(seeds)
      self.start = t
    self.run.append((t, raw, slot))
    if len(self.run) < 3 or t - self.start < 60 * MS:
      return
    if bcw is not None and 0 <= t - bcw < BCW_TTL:
      self.confirmed = bcw
      self.progress = t, raw, slot
    elif self.progress is not None:
      stamp, v, j = self.progress
      if t - stamp >= PROGRESS_TTL or t - self.confirmed >= FOLLOW_LIMIT:
        self.confirmed = self.progress = None
      elif slot >= j + 2 or abs(raw - v) >= 25:
        self.progress = t, raw, slot

  def snapshot(self, now, bcw):
    if len(self.run) < 3:
      return None
    t, sample_raw, slot = self.run[-1]
    if t - self.start < 60 * MS or not 0 <= now - t < TTL:
      return None
    raw = sorted(v for _, v, _ in self.run)[1]
    state = "dot"
    if self.confirmed is not None and now - self.confirmed < FOLLOW_LIMIT and now - self.progress[0] < PROGRESS_TTL:
      state = "bcw" if bcw is not None and 0 <= now - self.confirmed < BCW_TTL else "follow"
    return dict(t=t, start=self.start, slot=slot, raw=raw, sample_raw=sample_raw, state=state,
                bcw_t=self.confirmed if state == "bcw" else None)


class RearScanTracker:
  """Pool scan cycles + BCW and produce one confirmed point per side.

  Feed raw CAN frames with observe(t_ns, src, address, dat); read
  points(t_ns) for BCW-confirmed (bcw/follow) tracks as
  (track_id, d_rel, y_rel, v_rel) in the scan-origin frame (main repo
  applies cluster calibration/gates as before). Never raises on
  malformed frames.
  """

  def __init__(self):
    self.bcw = {}
    self.groups = {s: {} for s in "LR"}
    self.tracks = {s: SectorTrack() for s in "LR"}
    self.last_t = None
    self._xy = {}  # side -> (t, x, vx) for v_rel estimation
    self.objects = {}  # address -> (t, decoded object)
    self.picked = {}  # side -> (object_id, last BCW-confirmed t)

  def clear(self):
    self.__init__()

  def observe(self, t, src, address, dat):
    try:
      if self.last_t is not None and t < self.last_t:
        self.clear()
      self.last_t = t
      if src == 0 and address == BCW_ADDR and len(dat) == 24:
        for side, flag in (("L", dat[3] >> 6), ("R", dat[4] & 3)):
          if flag in (1, 2):
            self.bcw[side] = t
          else:
            self.bcw.pop(side, None)
      elif src == 1 and address in OBJECT_ADDRS and len(dat) == 24:
        self.objects[address] = t, decode_object(dat)
      elif src == 1 and address in SIDES and len(dat) == 32:
        side = SIDES[address]
        group = address - (BASES[0] if side == "L" else BASES[1])
        self._record_scan(t, side, group, scan_v2(dat))
    except Exception:
      # A malformed frame must never take down the radar interface.
      pass

  def _record_scan(self, t, side, group, scan):
    # Pool complete cycles only (groups 0-6, sectors 0-48), as ev6_xy did.
    if not 0 <= group <= 6:
      return
    groups = self.groups[side]
    groups[group] = t, scan
    if len(groups) == 7 and t - min(u for u, _ in groups.values()) <= 25 * MS:
      samples = [sample for g in range(7) for sample in groups[g][1]]
      groups.clear()
      pairs = paired_returns(samples, 0)
      self.tracks[side].update(t, pairs, self.bcw.get(side))

  def bcw_sides(self, t):
    return {side: stamp is not None and 0 <= t - stamp < BCW_TTL
            for side, stamp in ((side, self.bcw.get(side)) for side in ("L", "R"))}

  def snapshots(self, t):
    """Raw per-side track snapshots (incl. dot state), for shadow/tests."""
    return {side: track.snapshot(t, self.bcw.get(side)) for side, track in self.tracks.items()}

  def object_point(self, side, t, stopped=False):
    sign = 1 if side == "L" else -1
    rows = [o for stamp, o in self.objects.values()
            if o is not None and 0 <= t - stamp < OBJECT_TTL
            and OBJECT_X[0] <= o[0] <= OBJECT_X[1] and OBJECT_ABS_Y[0] <= sign * o[1] <= OBJECT_ABS_Y[1]
            and o[2] >= OBJECT_MIN_VX]
    held = self.picked.get(side)
    same = sorted((o for o in rows if held is not None and o[4] == held[0]
                   and abs(o[0] - held[2]) < 2.0 and abs(o[1] - held[3]) < 1.5), key=lambda o: abs(o[0] - held[2]))
    bcw = self.bcw_sides(t)[side]
    if not bcw and stopped:
      # BCW stays off at a standstill, so follow the object list on its own.
      if not rows:
        self.picked.pop(side, None)
        return None
      best = same[0] if same else max(rows, key=lambda o: o[0])
      since = held[4] if same else t
      self.picked[side] = best[4], held[1] if same else -OBJECT_HOLD - t, best[0], best[1], since
      return best if t - since >= STOPPED_CONFIRM else None
    if not bcw and not (same and 0 <= t - held[1] < OBJECT_HOLD):
      self.picked.pop(side, None)
      return None
    if not same and not rows:
      return None
    best = same[0] if same else max(rows, key=lambda o: o[0])  # nearest behind
    self.picked[side] = best[4], t if bcw else held[1], best[0], best[1], held[4] if same else t
    return best

  def points(self, t, stopped=False):
    out = []
    for side in ("L", "R"):
      obj = self.object_point(side, t, stopped)
      if obj is not None:
        self._xy.pop(side, None)
        out.append((TRACK_IDS[side], obj[0], obj[1], obj[2]))
        continue
      row = self.tracks[side].snapshot(t, self.bcw.get(side))
      if row is None or row["state"] not in ("bcw", "follow"):
        self._xy.pop(side, None)
        continue
      xy = project_sector(side, row["slot"], row["sample_raw"])
      if xy is None:
        continue
      x, y = xy
      # v_rel from XY progression (scan has no velocity field), smoothed.
      vx = 0.0
      prev = self._xy.get(side)
      if prev is not None and 0 < t - prev[0] <= TTL:
        inst = (x - prev[1]) * 1e9 / (t - prev[0])
        vx = max(-15.0, min(15.0, 0.5 * prev[2] + 0.5 * inst))
      self._xy[side] = (t, x, vx)
      out.append((TRACK_IDS[side], x, y, vx))
    return out


# Vehicles behind and beside us from the corner radars' own object lists, two banks of 15 slots at 20 Hz covering all sides out to
# about 100 m. Display only. Checked on drives: positions follow the reported speeds, and ahead of the car they agree with
# the front radar once half a car length is taken off, so the lists give the center of an object. The banks overlap, so
# doubles are removed here. Behind us on the left 0x279-0x287 has only the last 20 m, 0x241-0x24F overtaking cars from 60 m.
SURROUND_BANKS = (range(0x279, 0x288), range(0x241, 0x250))  # the first one wins for a car that both report
SURROUND_EMPTY_X = 204.0
SURROUND_HALF_LENGTH = 2.1     # m from the center to the rear bumper, which is what the other radar points give
SURROUND_LATERAL_OFFSET = 0.3  # m, puts followers at 0 and both neighbouring lanes at the same distance
SURROUND_MAX_AGE = 0.2         # s
SURROUND_BEHIND = (-110.0, -1.0)  # the displays show the last 60 m, the hint for overtaking needs all
# In the lanes beside us the lists go on without a break. The other radars see a car there only once all of it has passed our bumper
SURROUND_BESIDE = 10.0, 1.5    # m ahead, at least this far to the side
SURROUND_MAX_LATERAL = 15.0
SURROUND_SAME = (2.5, 1.5, 2.0)  # m, m, m/s between the reports of the two banks for one car
SURROUND_FIRST_ID = 2100       # 2000 and 2001 are the side tracks above
SURROUND_LAST_ID = 9999


class SurroundObjects:
  def __init__(self):
    self.tracks = {}  # our id -> (t, x, y, vx, vy, (bank, radar id), length)
    self.next_id = SURROUND_FIRST_ID

  @staticmethod
  def objects(rcp, now):
    """Fresh objects of both banks, one entry per car: (t, x, y, vx, vy, (bank, radar id), length)"""
    first, second = [], []
    for bank, (addresses, found) in enumerate(zip(SURROUND_BANKS, (first, second), strict=True)):
      for address in addresses:
        t, o = rcp.ts_nanos[address]["X"] / 1e9, rcp.vl[address]
        if 0 <= now - t < SURROUND_MAX_AGE and o["X"] < SURROUND_EMPTY_X:
          found.append((t, o["X"], o["Y"], o["VX"], o["VY"], (bank, int(o["ID"])), o["LENGTH"]))

    def same(a, b):
      dt = a[0] - b[0]  # the banks report up to one cycle apart
      return (abs(b[1] + b[3] * dt - a[1]) < SURROUND_SAME[0] and abs(b[2] + b[4] * dt - a[2]) < SURROUND_SAME[1] and
              abs(b[3] - a[3]) < SURROUND_SAME[2])
    objects = first + [o for o in second if not any(same(p, o) for p in first)]
    return [o for o in objects if SURROUND_BEHIND[0] < o[1] < (SURROUND_BESIDE[0] if abs(o[2]) > SURROUND_BESIDE[1] else SURROUND_BEHIND[1]) and
            abs(o[2]) < SURROUND_MAX_LATERAL]

  def points(self, rcp, now):
    """rcp: CANParser of hyundai_canfd_rear_scan. now: s. Returns (track id, dRel of the rear bumper, yRel, vRel).

    The radar reuses its ids, also within one cycle, so tracks get their own.
    """
    old = {number: track for number, track in self.tracks.items() if now - track[0] < 2 * SURROUND_MAX_AGE}
    waiting, tracks = self.objects(rcp, now), {}
    # The same radar id in the same bank first, then cars that the other bank took over
    for takeover in (False, True):
      left = []
      for o in waiting:
        t, x, y, vx, vy, key, _ = o
        best = None
        for number, (t0, x0, y0, vx0, vy0, key0, _) in old.items():
          if number in tracks or (key0[0] == key[0] or abs(vx - vx0) > SURROUND_SAME[2] if takeover else key0 != key):
            continue
          miss = math.hypot(x0 + vx0 * (t - t0) - x, y0 + vy0 * (t - t0) - y)
          if miss < 2.0 and (best is None or miss < best[0]):
            best = miss, number
        if best is None:
          left.append(o)
        else:
          tracks[best[1]] = o
      waiting = left
    for o in waiting:
      tracks[self.next_id] = o
      self.next_id = SURROUND_FIRST_ID if self.next_id >= SURROUND_LAST_ID else self.next_id + 1
    self.tracks = tracks
    return [(number, x - SURROUND_HALF_LENGTH, y + SURROUND_LATERAL_OFFSET, vx) for number, (_, x, y, vx, *_) in tracks.items()]
