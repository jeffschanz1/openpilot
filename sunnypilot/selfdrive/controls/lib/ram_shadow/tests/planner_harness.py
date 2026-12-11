"""
Harness that drives the real LongitudinalPlanner (upstream + LongitudinalPlannerSP) with a fake
SubMaster/PubMaster over a synthetic Ram-like drive. Used by test_no_actuation_change.py and
usable from the replay tool. Installs import stubs only where native modules are missing.
"""
import os

from openpilot.common.basedir import BASEDIR

# Tree root. BASEDIR resolves symlinks, so it is right whether this module was imported through the
# openpilot/ shim (device, Linux) or as a namespace package (Windows checkout without symlinks).
REPO_ROOT = BASEDIR

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import stubs
STUBS_INSTALLED = stubs.install_if_needed(REPO_ROOT)

import numpy as np
from cereal import log, car, custom
from openpilot.selfdrive.modeld.constants import ModelConstants

MPH = 0.44704
DT = 0.05
SERVICES = ['carControl', 'carState', 'controlsState', 'liveParameters', 'radarState', 'modelV2', 'selfdriveState',
            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', 'gpsLocationExternal', 'gpsLocation']


class FakeSubMaster:
  """Enough of cereal.messaging.SubMaster for plannerd's consumers: item access, logMonoTime, frame, all_checks."""

  def __init__(self):
    self.msgs = {}
    self.logMonoTime = dict.fromkeys(SERVICES, 0)
    self.frame = 0
    self.updated = dict.fromkeys(SERVICES, True)
    self.alive = dict.fromkeys(SERVICES, True)
    self.valid = dict.fromkeys(SERVICES, True)
    self.rcv_frame = dict.fromkeys(SERVICES, 0)
    for s in SERVICES:
      e = log.Event.new_message()
      e.init(s)
      self.msgs[s] = getattr(e.as_reader(), s)

  def set(self, service, builder_event, mono_ns):
    self.msgs[service] = getattr(builder_event.as_reader(), service)
    self.logMonoTime[service] = mono_ns
    self.rcv_frame[service] = self.frame

  def __getitem__(self, s):
    return self.msgs[s]

  def all_checks(self, service_list=None):
    return True

  def all_alive(self, service_list=None):
    return True

  def all_valid(self, service_list=None):
    return True


class FakePubMaster:
  def __init__(self):
    self.sent = []   # (service, bytes)

  def send(self, service, dat):
    self.sent.append((service, dat.to_bytes()))


def make_cp(fingerprint="RAM_1500_5TH_GEN"):
  cp = car.CarParams.new_message()
  cp.carFingerprint = fingerprint
  cp.brand = "chrysler"
  cp.openpilotLongitudinalControl = False
  cp.pcmCruise = True
  cp.radarUnavailable = True
  cp.steerRatio = 16.3
  cp.wheelbase = 3.88
  cp.mass = 2493.
  cp.longitudinalActuatorDelay = 0.5
  cp.vEgoStopping = 0.25
  cp.vEgoStarting = 0.25
  cp.minEnableSpeed = 14.5
  return cp.as_reader()


def make_cp_sp(pcm_cruise_speed=True):
  sp = custom.CarParamsSP.new_message()
  sp.pcmCruiseSpeed = pcm_cruise_speed
  sp.intelligentCruiseButtonManagementAvailable = True
  return sp.as_reader()


def _event(service, mono_ns):
  e = log.Event.new_message()
  e.logMonoTime = mono_ns
  e.valid = True
  e.init(service)
  return e


N_CYCLES_FULL = 2660   # 133 s: all five phases of the Scenario below
N_CYCLES_V05 = 2500    # 125 s: phases 1 to 4, the scenario as v0.5 was built and reviewed. Phase 5 only appends to it.


class Scenario:
  """Deterministic synthetic Ram drive. Call step(i) to get the message set for cycle i.

  Phase 1, 0 to 20 s (the first 400 cycles, what most tests run; the pre-drive check runs all five phases): a lead that slows and
  pulls away, a gas dab, one "+" tap at 4 s. A short first episode (a cap from 2.0 s in v0.3; with the v0.4 entry
  wait the closing trigger's persistence is met on the same frame at 2.95 s and the coast goes first), the cap hold
  set by the tap and ended by the lead going away, an early coast on lead deceleration, a restore.
  Phase 2, 20 to 57 s (v0.3 review finding 1, run by test_no_actuation_change.py over N_CYCLES_FULL cycles): a long
  stay in trafficCap behind a lead whose speed rises 5 mph (the in-cap target rule runs and moves the target up), a
  second "+" tap at 34 s that holds the cap out, the lead running up to the set speed (the hold is cleared by
  traffic clearing, not by its time limit), the lead dropping back (the cap re-enters), and at 52 s a cut-in: the
  range falls from 40 m to 18 m in 1.5 s behind a slower car (the range-collapse trigger starts a coast; the two
  log-only candidate bits of v0.4, lead speed drop and tight gap, are set here too and start nothing).
  Phase 3, 57 s on (v0.4, the cap entry wait): the road clears, at 60.0 s a slower car is in view at 58 m for half a
  second (v0.3 started a cap on its first frame, v0.4 must not), and from 62 s a slower lead stays (the cap starts
  once the entry test has held for CAP_ENTER_PERSIST_S). A third "+" tap at 66 s holds the cap out behind that lead,
  which neither speeds up nor goes away, so this hold ends by its time limit (CAP_ACCEL_HOLD_S after the press, v0.3
  review nit 3 of the fix-up review) and the cap comes back at once.
  Phase 4, 100 s on (v0.5, the blinker rules): inside the cap of phase 3 the blinker is on from 101.0 to 103.5 s and
  from 101.5 s the range falls from 45 m to 20 m in 1.5 s behind a slower car, the truck's own lane change. The
  range-collapse condition is present and held back (rawConditions bit 6), so no coast starts, where the same
  collapse at 52 s without a blinker started one. From 110.0 to 112.0 s there is no lead (the cap ends, a restore
  begins), the blinker (the right one this time, the first window was the left) is on from 111.0 to 113.0 s, and at 112.0 s a slower lead is back: the cap entry wait is met
  at 113.0 s, the blinker rule keeps the cap out for CAP_BLINKER_HOLD_S more (rawConditions bit 7), and the cap starts
  about 116.0 s, with a first target under the restore's, a downward move. From 117.0 s that lead pulls away, 52 to
  66 mph in 4 s, faster than the truck follows: the cap wants a higher target about 3.5 s after its downward move,
  inside REVERSAL_DWELL_UP_S, and the opening rule lets it go (moveBlockMask bit 7).
  Phase 5, 125 s on (v0.4 review finding 3 and v0.5 review nit 9, the brake): the lead holds 66 mph at 54 m and the
  cap of phase 4 runs on. The driver brushes the brake three times, each time ending a running cap, and stock ACC
  comes back about a second later (no button event is modelled for the resume). The three presses differ in which
  signal the planner sees first, as on the truck. At 126.0 s the brake switch comes one cycle before cruise goes off
  (the policy's brake gate, exit cause driverBrake). At 128.5 s both come on the same cycle (the exit is cruiseOff and
  the v0.4 relabel names it driverBrake on that row). At 131.0 s cruise goes off two cycles before the brake switch
  (the row logs cruiseOff, and the relabel turns it into driverBrake when the brake arrives inside LOG_BRAKE_EXIT_S).
  The truck's speed is left alone: a brush of the pedal, not a stop. Rows 0 to N_CYCLES_V05 - 1 are not changed by
  this phase."""

  # phase 5: (brake switch on, brake switch off, cruise off, cruise back on), seconds
  BRAKES = ((126.0, 126.5, 126.05, 127.5), (128.5, 129.0, 128.5, 130.0), (131.1, 131.5, 131.0, 132.5))

  @classmethod
  def brake(cls, t):
    """The brake switch (phase 5)."""
    return any(b0 - 1e-6 <= t < b1 - 1e-6 for b0, b1, _, _ in cls.BRAKES)

  @classmethod
  def cruise_on(cls, t):
    """Stock ACC engaged: always, except for about a second after each brake press of phase 5."""
    return not any(c0 - 1e-6 <= t < c1 - 1e-6 for _, _, c0, c1 in cls.BRAKES)

  def __init__(self, n_cycles=400):
    self.n = n_cycles
    self.v_set = 70 * MPH
    self.v_ego = 60 * MPH
    self.toggle = 0

  T_RIGHT_BLINKER = 110.0   # a blinker before this time is the left one, after it the right one

  @staticmethod
  def blinker(t):
    """The truck's own blinker (phase 4), left or right."""
    return 101.0 <= t < 103.5 or 111.0 <= t < 113.0

  @staticmethod
  def _phase4_lead(t):
    """(present, d_rel, v_lead, a_lead) for t >= 100 s. a_lead is reported as 0 throughout, like at the cut-in of
    phase 2, and the slower car's closing speed stays under the closing trigger."""
    if t < 101.5:
      return True, 45., 60. * MPH, 0.
    if t < 110.0:
      return True, max(20., 45. - 25. * (t - 101.5) / 1.5), 52. * MPH, 0.
    if t < 112.0:
      return False, 0., 0., 0.
    if t < 117.0:
      return True, 30., 52. * MPH, 0.
    if t >= 125.0:
      return True, 54., 66. * MPH, 0.      # phase 5: where the ramp below has got to at 125.0 s, held
    ramp = min(t - 117.0, 4.0)
    return True, 30. + 3. * (t - 117.0), (52. + 14. * ramp / 4.0) * MPH, (1.5 if t < 121.0 else 0.)

  @staticmethod
  def _phase2_lead(t):
    """(present, d_rel, v_lead, a_lead) for t >= 20 s. a_lead is reported as 0 while the lead drops back at 44 s and
    at the cut-in, so that the lead-deceleration trigger stays out and the cap and the range collapse are what act."""
    if t >= 100.0:
      return Scenario._phase4_lead(t)
    if t >= 57.0:
      # phase 3: nothing, a 0.5 s glimpse of a car 17 mph under the set speed, nothing, then a lead that stays
      if 60.0 <= t < 60.5:
        return True, 58., 55. * MPH, 0.
      if t >= 62.0:
        return True, 45., 60. * MPH, 0.
      return False, 0., 0., 0.
    if t < 26.0:
      v = 58.
    elif t < 30.0:
      v = 58. + 5. * (t - 26.0) / 4.0          # the flow speeds up 5 mph: the cap target has to follow it up
    elif t < 36.0:
      v = 63.
    elif t < 40.0:
      v = 63. + 9. * (t - 36.0) / 4.0          # after the "+" tap at 34 s the lead runs up to the set speed (72)
    elif t < 44.0:
      v = 72.
    elif t < 47.0:
      v = 72. - 13. * (t - 44.0) / 3.0         # and drops back: the hold is over, the cap may enter again
    elif t < 52.0:
      v = 59.
    else:
      v = 50.5                                 # the car that cuts in is slower: its closing speed stays under the closing
                                               # trigger's 2.5 m/s and, for 0.7 s, over the tight-gap candidate's 1.5 m/s
    d_rel = 40.
    if t >= 52.0:
      d_rel = max(18., 40. - 22. * (t - 52.0) / 1.5)
    a = 0.56 if 26.0 <= t < 30.0 else (1.0 if 36.0 <= t < 40.0 else 0.)
    return True, d_rel, v * MPH, a

  def lead_profile(self, t):
    # no lead for 2 s, then a lead at 45 m going 55 mph that slows to 45 mph between 6 and 12 s,
    # then pulls away from 15 s, gone after 18 s; phase 2 from 20 s
    if t >= 20.0:
      return self._phase2_lead(t)
    if t < 2.0 or t > 18.0:
      return False, 0., 0., 0.
    v_lead = 55 * MPH
    if 6.0 <= t < 12.0:
      v_lead = (55 - 10 * (t - 6.0) / 6.0) * MPH
    elif 12.0 <= t < 15.0:
      v_lead = 45 * MPH
    elif t >= 15.0:
      v_lead = (45 + 8 * (t - 15.0)) * MPH
    d_rel = max(8., 45. - 0.6 * max(0., t - 2.0) * 3.0 + (3.0 * max(0., t - 15.0)) ** 1.5)
    a_lead = -0.75 if 6.0 <= t < 12.0 else (1.2 if t >= 15.0 else 0.)
    return True, d_rel, v_lead, a_lead

  def step(self, i):
    self.cycle = i              # the scenario cycle this message set belongs to (a subclass may shift it): the `can` feed
    t = i * DT
    mono = int(1e9 + t * 1e9)
    has_lead, d_rel, v_lead, a_lead = self.lead_profile(t)
    # ego speed follows the lead loosely
    target = min(self.v_set, v_lead) if has_lead else self.v_set
    self.v_ego += np.clip(target - self.v_ego, -1.5 * DT, 0.8 * DT)
    gas = 9.0 <= t < 10.0
    button_events = []
    # driver taps "+" once at t = 4 s (it was at 13 s before v0.3). The shadow has been active since about 3 s; the press
    # pauses the shadow and starts the v0.3 cap hold, so the coast of 6 to 12 s runs during the hold and exits to
    # restore. At 13 s the hold would have kept both the cap and the restore out of the rest of the drive, and with
    # them out of the byte-identity proof.
    # second "+" tap at 34 s, inside the long cap of phase 2: pause, then the hold keeps the cap out until the lead
    # has come up to the set speed
    # third "+" tap at 66 s, inside the cap of phase 3: the lead stays 13 mph under the set speed, so only the time
    # limit can end this hold
    for t_tap in (4.0, 34.0, 66.0):
      if abs(t - t_tap) < DT / 2:
        button_events.append(("accelCruise", True))
      if abs(t - (t_tap + 0.1)) < DT / 2:
        button_events.append(("accelCruise", False))
        self.v_set += 1 * MPH
        self.toggle ^= 1 << 3

    msgs = {}
    cs = _event('carState', mono)
    CS = cs.carState
    CS.vEgo = float(self.v_ego)
    CS.aEgo = 0.
    CS.vCruise = float(self.v_set * 3.6)
    CS.vCruiseCluster = float(self.v_set * 3.6)
    CS.cruiseState.enabled = self.cruise_on(t)
    CS.brakePressed = self.brake(t)
    CS.cruiseState.available = True
    CS.cruiseState.speed = float(self.v_set)
    CS.cruiseState.speedCluster = float(self.v_set)
    CS.gasPressed = gas
    # the first blinker window is the left blinker, the second the right one (v0.5 review nit 5): the shadow reads
    # "left or right", so both halves of that read see a true value inside the byte-identity proof
    blinker = self.blinker(t)
    CS.leftBlinker = blinker and t < self.T_RIGHT_BLINKER
    CS.rightBlinker = blinker and t >= self.T_RIGHT_BLINKER
    CS.gearShifter = "drive"
    CS.steeringAngleDeg = 2.0
    be = CS.init('buttonEvents', len(button_events))
    for k, (typ, pressed) in enumerate(button_events):
      be[k].type = typ
      be[k].pressed = pressed
    msgs['carState'] = cs

    cc = _event('carControl', mono)
    cc.carControl.enabled = True
    cc.carControl.latActive = True
    cc.carControl.cruiseControl.override = gas
    cc.carControl.orientationNED = [0., 0.01, 0.]
    msgs['carControl'] = cc

    ctrl = _event('controlsState', mono)
    ctrl.controlsState.longControlState = "off"
    ctrl.controlsState.curvature = 0.001
    msgs['controlsState'] = ctrl

    lp = _event('liveParameters', mono)
    lp.liveParameters.angleOffsetDeg = 0.3
    msgs['liveParameters'] = lp

    rs = _event('radarState', mono)
    l1 = rs.radarState.leadOne
    l1.status = has_lead
    if has_lead:
      l1.dRel = float(d_rel)
      l1.vRel = float(v_lead - self.v_ego)
      l1.vLead = float(v_lead)
      l1.vLeadK = float(v_lead)
      l1.aLeadK = float(a_lead)
      l1.aLeadTau = 0.3
      l1.modelProb = 0.9
      l1.radar = False
    msgs['radarState'] = rs

    md = _event('modelV2', mono)
    M = md.modelV2
    n = ModelConstants.IDX_N
    T = ModelConstants.T_IDXS
    M.position.x = [float(self.v_ego * tt) for tt in T]
    M.position.t = list(map(float, T))
    M.velocity.x = [float(self.v_ego)] * n
    M.acceleration.x = [0.0] * n
    M.orientationRate.z = [0.0005] * n
    M.meta.disengagePredictions.gasPressProbs = [0.1, 0.05]
    M.action.desiredAcceleration = 0.
    M.action.shouldStop = False
    leads = M.init('leadsV3', 1 if has_lead else 0)
    if has_lead:
      L = leads[0]
      L.prob = 0.92
      L.t = [0., 2., 4., 6., 8., 10.]
      L.x = [float(d_rel + 1.52 + k * 2.0 * (v_lead - self.v_ego)) for k in range(6)]
      L.xStd = [1.0 + 0.5 * k for k in range(6)]
      L.v = [max(0., float(v_lead + a_lead * 2.0 * k)) for k in range(6)]
      L.vStd = [0.5 + 0.2 * k for k in range(6)]
      L.a = [float(a_lead)] * 6
      L.aStd = [0.3] * 6
      L.y = [0.] * 6
      L.yStd = [0.3] * 6
    msgs['modelV2'] = md

    ss = _event('selfdriveState', mono)
    ss.selfdriveState.enabled = True
    ss.selfdriveState.active = True
    ss.selfdriveState.experimentalMode = False
    ss.selfdriveState.personality = "standard"
    msgs['selfdriveState'] = ss

    msgs['liveMapDataSP'] = _event('liveMapDataSP', mono)
    msgs['carStateSP'] = _event('carStateSP', mono)
    sssp = _event('selfdriveStateSP', mono)
    sssp.selfdriveStateSP.buttonsPressed = (1 << 3) if (button_events and button_events[0][1]) else 0
    sssp.selfdriveStateSP.buttonsReleaseToggle = self.toggle
    sssp.selfdriveStateSP.intelligentCruiseButtonManagement.state = "inactive"
    msgs['selfdriveStateSP'] = sssp
    msgs['gpsLocationExternal'] = _event('gpsLocationExternal', mono)
    msgs['gpsLocation'] = _event('gpsLocation', mono)
    return mono, msgs


# ------------------------------------------------------------------------------------------ the `can` feed of the DASM tap
# What the camera and radar module would put on bus 2 during the Scenario, as raw `can` messages for the shadow's
# read-only tap (dasm_tap.py). The target follows the scenario's lead: it appears, closes, drops out. Five messages per
# planner cycle, 10 ms apart, DAS_5 in every second one and DAS_4 in every sixth, as on the truck. On top of that:
#   30 to 90 s      the distance bit of DAS_4 is set
#   40.0 to 40.5 s  DAS_4 frames are cut short to 4 bytes (malformed: the tap must ignore them, the range goes stale)
#   45.0, 46.0 s    the newest message of the cycle is not a `can` event at all: junk bytes (the decode raises, and
#                   the cycle's frames are lost with it), then a carState event (set aside, the rest of the cycle is
#                   read). Each is one counted fault inside the tap. Two in the whole drive, under the limit that
#                   switches the tap off
#   50.0 s          a backlog of 40 old messages in one cycle (the 10-message bound drops 35 of the 45)
#   70 to 72 s      no DAS_4 frame at all, 80 to 81 s no DAS_5 frame (stale)
# Every seventh message also carries the two addresses on other buses with other bytes, which the tap must not take.
CAN_PER_CYCLE = 5
CAN_FILLER = 18                 # other frames per message here. The pre-drive check measures cost with 58 (a real one has about 60)
DAS_4, DAS_5 = 0x0E8, 0x0A3
SET_KPH = 113                   # what DAS_5 byte 3 shows with no target: the set speed
_CAN_CACHE = {}


def dasm_truth(i):
  """What the module shows at scenario cycle i: (range byte, target kph byte, bit 30, bit 42, distance bit)."""
  t = i * DT
  has_lead, d_rel, v_lead, _ = Scenario().lead_profile(t)
  dist = 1 if 30.0 <= t < 90.0 else 0
  if not has_lead:
    return (255 if 57.0 <= t < 60.0 else 254), SET_KPH, 0, 0, dist
  return min(253, int(round(d_rel))), min(255, int(round(v_lead * 3.6))), 1, int(d_rel < 80.), dist


def can_message(mono_ns, frames):
  """One raw `can` event as pandad publishes it. frames: (address, bytes, bus)."""
  e = log.Event.new_message()
  e.logMonoTime = mono_ns
  e.valid = True
  cans = e.init('can', len(frames))
  for c, (addr, dat, src) in zip(cans, frames, strict=True):
    c.address = addr
    c.dat = dat
    c.src = src
  return e.to_bytes()


def _frame_word(addr, bus=2):
  """The eight bytes a CanData struct for this address and bus starts with in a raw message."""
  return addr.to_bytes(4, "little") + bytes([0, 0, bus, 0])


def dasm_can(i, filler=CAN_FILLER):
  """The raw messages that arrive during scenario cycle i, oldest first."""
  key = (i, filler)
  if key in _CAN_CACHE:
    return _CAN_CACHE[key]
  t = i * DT
  mono = int(1e9 + t * 1e9)
  rng, kph, b30, b42, dist = dasm_truth(i)
  out = []
  for k in range(CAN_PER_CYCLE):
    n = i * CAN_PER_CYCLE + k
    m = mono - (CAN_PER_CYCLE - 1 - k) * 10_000_000
    frames = [(0x100 + ((n + j) % 150), bytes([(n * 7 + j * 13 + b) & 0xFF for b in range(8)]), 0) for j in range(filler)]
    if n % 7 == 3:                                                              # the same addresses on other buses
      frames.append((DAS_4, bytes([1, 2, 3, 0x40, 5, 0x05, 7, 7]), 0))
      frames.append((DAS_5, bytes([9, 9, 9, 222, 9, 9, 9, 9]), 1))
    if n % 2 == 0 and not (80.0 <= t < 81.0):
      frames.insert(len(frames) // 2, (DAS_5, bytes([0x10, 0x20, 0x30, kph, 0x50, 0x60, n & 0xFF, 0x80]), 2))
    if n % 6 == 0 and not (70.0 <= t < 72.0):
      d4 = bytes([0x11, 0x22, 0x33, (b30 << 6) | 0x05, 0x55, (b42 << 2) | dist | 0x10, n & 0xFF, rng])
      frames.insert(len(frames) // 3, (DAS_4, d4[:4] if 40.0 <= t < 40.5 else d4, 2))
    out.append(can_message(m, frames))
  if i == int(round(45.0 / DT)):
    out.append(bytes([0xFF]) * 64 + _frame_word(DAS_4) + _frame_word(DAS_5) + bytes(range(40)))
  if i == int(round(46.0 / DT)):
    cs = _event('carState', mono)
    # a real event of another kind that happens to hold what looks like both frame headers
    cs.carState.canMonoTimesDEPRECATED = [int.from_bytes(_frame_word(a), "little") for a in (DAS_4, DAS_5)]
    out.append(cs.to_bytes())
  if i == int(round(50.0 / DT)):
    old = can_message(mono - 500_000_000, [(DAS_4, bytes([0, 0, 0, 0x40, 0, 4, 0, 99]), 2), (DAS_5, bytes([0, 0, 0, 33]), 2)])
    out = [old] * 40 + out
  _CAN_CACHE[key] = out
  return out


class FakeCanSock:
  """Enough of a msgq SubSocket for the tap: receive(non_blocking=True) gives the next queued message or None."""

  def __init__(self):
    self.q = []
    self.mono = 0

  def receive(self, non_blocking=False):
    return self.q.pop(0) if self.q else None


def attach_dasm(planner, mode="feed", filler=CAN_FILLER, timed=False):
  """Give the planner's shadow a DASM tap fed from the scenario ("feed", the default of run_planner), or none ("off").
  "raising": that tap raises on every poll. "garbage": it hands back junk in every field, different on every cycle.
  The tap's own stopwatch is a constant here so that dasmTapUs does not depend on the machine (timed=True, the
  pre-drive check: the real stopwatch). Returns the socket."""
  rs = getattr(planner, 'ram_shadow', None)
  if rs is None or not hasattr(rs, '_dasm_wanted'):
    return None
  if mode == "off":
    rs._dasm, rs._dasm_wanted = None, False
    return None
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import dasm_tap
  sock = FakeCanSock()
  sock.filler = filler
  kw = {} if timed else {"perf": lambda: 0}
  rs._dasm = tap = dasm_tap.DasmTap(sock=sock, clock=lambda: sock.mono, **kw)
  if mode == "raising":
    def boom():
      raise RuntimeError("injected tap fault")
    tap.poll = boom
  elif mode == "garbage":
    import random
    rnd = random.Random(20261211)
    junk = [10 ** 30, -10 ** 30, float("nan"), float("inf"), float("-inf"), "x", None, 3.7, -1, 1, 255, 256, 70000,
            2 ** 70, b"\x01", [1], True]

    class Junk:
      pass

    def garbage():
      s = Junk()
      for name in dasm_tap.DasmSample.__slots__:
        setattr(s, name, rnd.choice(junk))
      return s
    tap.poll = garbage
  return sock


def feed_dasm(sock, scen, i, mono):
  """Queue the `can` messages of this cycle (the scenario's own cycle number, which a subclass may have shifted)."""
  if sock is not None:
    sock.mono = mono
    sock.q.extend(dasm_can(getattr(scen, 'cycle', i), sock.filler))


def run_planner(planner_factory, scenario_factory, n_cycles=400, dasm="feed"):
  """Run a planner over the scenario; return list of (longitudinalPlan bytes, longitudinalPlanSP bytes)."""
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner  # noqa: F401 (import check)
  planner = planner_factory()
  scen = scenario_factory()
  sm = FakeSubMaster()
  sock = attach_dasm(planner, dasm)
  out = []
  for i in range(n_cycles):
    mono, msgs = scen.step(i)
    feed_dasm(sock, scen, i, mono)
    sm.frame = i
    for s, e in msgs.items():
      sm.set(s, e, mono)
    pm = FakePubMaster()
    planner.update(sm)
    planner.publish(sm, pm)
    d = dict(pm.sent)
    out.append((d['longitudinalPlan'], d['longitudinalPlanSP']))
  return planner, out
