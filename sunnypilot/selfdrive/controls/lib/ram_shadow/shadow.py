"""
RamShadowController: the single integration point between the planner and the shadow.

Called once per planner cycle from LongitudinalPlannerSP.publish_longitudinal_plan_sp with the
SubMaster, the planner object (read-only) and the longitudinalPlanSP.ramShadow builder. It
reads inputs, runs the pure policy and the virtual tap scheduler, and writes the result into
the log sub-struct. It has no return value, touches no planner attribute, and holds no handle
to anything that can reach CAN. Every exception is caught, counted and reported in the log.

Inputs are sanitized before use: non-finite or implausible values are replaced and counted in
inputsClamped, and every integer written to the message is range-clamped to its capnp type.

The v0.3, v0.4 and v0.5 logging fields (custom.capnp ordinals 92 and up) are written by their own guarded calls: a fault there is
counted in errorCount with a "log: " prefix on lastError and leaves the row's decision data as it is.

The DASM tap (dasm_tap.py, docs/dasm_logging_design.md option C) is the one input that does not come from the planner's
SubMaster: a read-only `can` subscriber of its own, polled after the decision and the other log fields of the cycle are
written, inside its own guard. Its values go into the dasm* log fields and nowhere else.
"""
import math
import os
import time
import zlib

from cereal import custom
from opendbc.car import structs
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import (ShadowPolicy, ShadowInputs, ShadowDecision,
                                                                            State, Reason, ACTIVE_STATES, to_units, floor_ms)
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.virtual_press import VirtualTapScheduler, TapOutput

# DASM tap, log only. Imported defensively: without it the dasm* fields stay 0 and nothing else changes.
try:
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import dasm_tap
except Exception:
  dasm_tap = None

# Live traffic cap (docs/live_cap_design.md). Imported defensively: without it the shadow runs exactly as before.
try:
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_hook import LiveCapController
except Exception:
  LiveCapController = None

AssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
VisionState = custom.LongitudinalPlanSP.SmartCruiseControl.VisionState
MapState = custom.LongitudinalPlanSP.SmartCruiseControl.MapState
LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource

SLA_ENGAGED_STATES = (AssistState.preActive, AssistState.pending, AssistState.adapting, AssistState.active)
SCC_V_ACTIVE_STATES = (VisionState.entering, VisionState.turning, VisionState.leaving)
SCC_M_ACTIVE_STATES = (MapState.turning,)

# car.CarState.ButtonEvent.Type raw values
BTN_ACCEL, BTN_DECEL, BTN_CANCEL, BTN_SET, BTN_RESUME = 3, 4, 5, 9, 10
CRUISE_BUTTON_BITS = (1 << BTN_ACCEL) | (1 << BTN_DECEL) | (1 << BTN_SET) | (1 << BTN_RESUME)
CANCEL_BIT = 1 << BTN_CANCEL

DASM_STATE_ERRORS = 3            # dasmTapState: a fault on this row, or given up for the drive (dasm_tap.TS_ERRORS)

MODEL_T = ModelConstants.T_IDXS
PLAN_T = ModelConstants.T_IDXS[:CONTROL_N]


def _nearest_idx(ts, t):
  return min(range(len(ts)), key=lambda i: abs(ts[i] - t))


MODEL_VEL_IDX = [_nearest_idx(MODEL_T, t) for t in C.MODEL_VEL_SAMPLE_T]
PLAN_SPEED_IDX = [_nearest_idx(PLAN_T, t) for t in C.PLAN_SPEED_SAMPLE_T]

# ------------------------------------------------------------------------------------------ range helpers
I16 = (-32768, 32767)
U8 = (0, 255)
U16 = (0, 65535)
U32 = (0, 4294967295)
U64 = (0, 18446744073709551615)
F32_MAX = 3.4e38


def clamp_int(v, lo_hi) -> int:
  """Any number (incl. NaN/inf/huge) to an int inside [lo, hi]."""
  lo, hi = lo_hi
  try:
    if isinstance(v, float):
      if math.isnan(v):
        return 0
      if math.isinf(v):
        return hi if v > 0 else lo
      v = int(v)
    else:
      v = int(v)
  except (TypeError, ValueError, OverflowError):
    return 0
  return lo if v < lo else hi if v > hi else v


def f32(v, lo: float = -F32_MAX, hi: float = F32_MAX) -> float:
  """Any value to a finite float inside [lo, hi]; NaN and non-numbers become 0."""
  try:
    v = float(v)
  except (TypeError, ValueError, OverflowError):
    return 0.
  if math.isnan(v):
    return 0.
  return lo if v < lo else hi if v > hi else v


# plausible physical ranges used both for the policy inputs and for the logged copies
SPEED = (-10., 150.)      # m/s
REL_SPEED = (-60., 60.)   # m/s, lead minus ego (v0.5). v0.1 to v0.4 put vRel through SPEED, so a closing speed above 10 m/s read
                          # exactly -10 in the policy input and in the log and was counted in inputsClamped: 38 engaged frames
                          # in 92 routes. The wider range changed no decision on those 92 routes (replayed cycle for cycle),
                          # but it can change one: the value feeds the 0.5 s closing filter, and a larger input takes the
                          # filter over a threshold sooner and holds it there longer. In a fast approach the closing
                          # condition can now come a cycle or two earlier and a closing coast can run up to about half a
                          # second longer (v0.5 review finding 2: truck at 30 m/s, lead at 55 m, vRel -18 m/s for 1 s)
ACCEL = (-50., 50.)       # m/s2
DIST = (-10., 1000.)      # m
PROB = (0., 1.)
LATACC = (-50., 50.)


class _Sanitizer:
  """Counts how many inputs had to be replaced or clamped this cycle."""

  def __init__(self):
    self.count = 0

  def __call__(self, v, lo_hi=(-F32_MAX, F32_MAX)) -> float:
    try:
      x = float(v)
    except (TypeError, ValueError, OverflowError):
      self.count += 1
      return 0.
    if math.isnan(x) or math.isinf(x) or x < lo_hi[0] or x > lo_hi[1]:
      self.count += 1
      return f32(x, *lo_hi)
    return x

  def target(self, v) -> float:
    """A sunnypilot speed target for the log. These hold V_CRUISE_UNSET (255) when the source has no opinion, which
    is above the SPEED range: it is logged at the top of the range as before, but not counted. Counting it put
    inputsClamped at 3 on every row of the first three batches, so the counter could not flag a real bad input.
    Anything else out of range, and any non-finite value, is still counted."""
    try:
      x = float(v)
    except (TypeError, ValueError, OverflowError):
      self.count += 1
      return 0.
    if SPEED[1] < x <= C.V_CRUISE_UNSET:
      return SPEED[1]
    return self(x, SPEED)


def constants_crc() -> int:
  """zlib.crc32 of the sorted "NAME=repr(value)" lines of the numeric constants in ram_shadow.constants (numbers and
  tuples of numbers; paths and names are left out). Logged as constantsCrc so two routes, or the device and a
  replay, can be told to have run on the same constants."""
  lines = []
  for name in sorted(vars(C)):
    if not name.isupper():
      continue
    v = getattr(C, name)
    if isinstance(v, (bool, int, float)) or (isinstance(v, tuple) and v and all(isinstance(x, (bool, int, float)) for x in v)):
      lines.append(f"{name}={v!r}")
  return zlib.crc32("\n".join(lines).encode("ascii", "replace")) & 0xFFFFFFFF


def read_enabled(params: Params | None, kill_file: str) -> bool:
  """
  Default on. Off while the kill file exists. The kill file lives outside /data/params/d because
  manager's clearAll() deletes every file there whose key is not compiled in (params.cc), which on the
  prebuilt release would silently re-enable the shadow at every boot and onroad/offroad transition.
  When a future buildable branch compiles the RamShadowEnabled key in, that param can also turn it off.
  """
  try:
    if os.path.exists(kill_file):
      return False
  except Exception:
    pass
  if params is None:
    return True
  try:
    return bool(params.get_bool(C.PARAM_KEY))
  except UnknownKeyName:
    return True
  except Exception:
    return True


class RamShadowController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None,
               force_platform: bool = False, kill_file: str | None = None, dasm=None):
    self.CP = CP
    self.CP_SP = CP_SP
    self.kill_file = kill_file if kill_file is not None else C.KILL_FILE
    try:
      self.params = params if params is not None else Params()
    except Exception:
      self.params = None
    self.platform_ok = force_platform or (getattr(CP, "carFingerprint", "") in C.RAM_PLATFORMS)
    self.param_on = False
    self.is_metric = False
    self.frame = 0
    self.error_count = 0
    self.last_error = ""
    self.policy = ShadowPolicy()
    self.scheduler = VirtualTapScheduler()
    # button bookkeeping (50 ms resolution; selfdriveStateSP masks survive sub-sampling)
    self._release_toggle_prev = None
    self._held_cycles = {BTN_ACCEL: 0, BTN_DECEL: 0, BTN_SET: 0, BTN_RESUME: 0, BTN_CANCEL: 0}
    self._last_released_hold_ms = 0
    self._cluster_units_prev = None
    self._t_prev = None
    self._was_enabled = False
    self.decision = ShadowDecision()
    self.tap = TapOutput()
    # v0.3 logging
    self._t_policy_ns = 0
    self._offset_discarded = 0
    self._offset_discard_count = 0
    try:
      self._constants_crc = constants_crc()
    except Exception:
      self._constants_crc = 0
    # DASM tap, log only. Its `can` subscriber is opened HERE, when the controller is built, and never inside a planner
    # cycle (review N2: the reader slot is taken at process start, see dasm_tap._real_asked), and only if the shadow
    # is on at that moment: never on another car, never with the kill file present. A process that starts with the
    # kill file present has no tap for its whole life, also when the file is removed later (the dasm fields then stay
    # 0, state off, until plannerd starts again). While the shadow is switched off the tap is not polled; it is kept,
    # with whatever state it had, for a later switch-on (review N3). It is given up for the life of the process after
    # DASM_ERROR_LIMIT faults in the guarded call below. dasm=False: no tap at all (offline replay). An object: that
    # tap (tests).
    self._dasm = None if (dasm is None or dasm is False) else dasm
    self._dasm_wanted = dasm is not False and dasm_tap is not None
    self._dasm_faults = 0
    self._dasm_dead = False
    self._read_params(force=True)
    if self._dasm is None and self._dasm_wanted and self.platform_ok and self.param_on:
      try:
        self._dasm = dasm_tap.DasmTap()           # never raises; no socket leaves it in TS_NO_SOCKET
      except Exception:
        self._dasm = None
    # Live traffic cap. None unless the arming file armed it when this process started (a fresh install has no such
    # file); with None every line below that mentions self.live is skipped and this class is the v0.5 shadow.
    # live_event is the one thing the planner reads: publish the screen message this cycle.
    self.live = None
    self.live_event = False
    if LiveCapController is not None:
      try:
        self.live = LiveCapController.create(CP_SP, self.platform_ok, self.kill_file)
      except Exception:
        self.live = None

  # ------------------------------------------------------------------------------------------
  def set_platform_ok(self, ok: bool) -> None:
    """Offline replay only: the platform gate comes from the logged carParams instead of the constructor."""
    self.platform_ok = ok
    self._read_params(force=True)

  def _read_params(self, force: bool = False) -> None:
    if force or self.frame % int(C.PARAMS_UPDATE_PERIOD_S / C.DT_PLANNER) == 0:
      try:
        self.is_metric = bool(self.params.get_bool("IsMetric")) if self.params is not None else False
      except Exception:
        self.is_metric = False
      self.param_on = read_enabled(self.params, self.kill_file) if self.platform_ok else False

  def _reset_runtime_state(self) -> None:
    """Called when the shadow is switched off so a later switch-on starts clean. The cumulative log counters are
    kept (the policy's are copied over, the scheduler's are not touched by reset())."""
    self._note_discard(self.scheduler.offset_units_pending)   # log only: the switch-off throws the offset away too
    old = self.policy
    self.policy = ShadowPolicy()
    self.policy.copy_counters(old)
    self.scheduler.reset()
    self._release_toggle_prev = None
    for k in self._held_cycles:
      self._held_cycles[k] = 0
    self._cluster_units_prev = None
    self._t_prev = None
    # The DASM tap is KEPT (review N3): it is not polled while the shadow is off, and a later switch-on goes on with
    # the same tap in the state it was in. A tap that had switched itself off, or that the guard below gave up
    # (_dasm_dead), stays off for the life of the process whatever the kill file does, and no new socket is opened.

  def _buttons(self, sm, inp: ShadowInputs, msg) -> None:
    ss_sp = sm['selfdriveStateSP']
    pressed = clamp_int(ss_sp.buttonsPressed, U16)
    toggle = clamp_int(ss_sp.buttonsReleaseToggle, U16)
    released = 0 if self._release_toggle_prev is None else (toggle ^ self._release_toggle_prev)
    self._release_toggle_prev = toggle
    for bit in self._held_cycles:
      if pressed & (1 << bit):
        self._held_cycles[bit] = min(self._held_cycles[bit] + 1, 1300)
      else:
        if self._held_cycles[bit] > 0 or released & (1 << bit):
          self._last_released_hold_ms = max(1, self._held_cycles[bit]) * 50
        self._held_cycles[bit] = 0
    event_mask = 0
    for b in sm['carState'].buttonEvents:
      event_mask |= 1 << (clamp_int(b.type.raw, (0, 15)))
    inp.cruise_button_held = bool(pressed & CRUISE_BUTTON_BITS)
    inp.cruise_button_released = bool((released | event_mask) & CRUISE_BUTTON_BITS)
    inp.cancel_pressed = bool((pressed | released | event_mask) & CANCEL_BIT)
    msg.buttonsPressedMask = pressed & 0xFFFF
    msg.buttonsReleasedMask = released & 0xFFFF
    msg.buttonsEventMask = event_mask & 0xFFFF
    msg.accelHeldMs = clamp_int(self._held_cycles[BTN_ACCEL] * 50, U16)
    msg.decelHeldMs = clamp_int(self._held_cycles[BTN_DECEL] * 50, U16)
    msg.lastReleasedHoldMs = clamp_int(self._last_released_hold_ms, U16)

  def _gather(self, sm, planner, msg) -> ShadowInputs:
    CS = sm['carState']
    rs = sm['radarState']
    md = sm['modelV2']
    ss_sp = sm['selfdriveStateSP']
    san = _Sanitizer()

    mono = sm.logMonoTime.get('modelV2', 0) if hasattr(sm.logMonoTime, 'get') else 0
    t = mono / 1e9 if mono else time.monotonic()
    dt = C.DT_PLANNER if self._t_prev is None else min(max(t - self._t_prev, 0.01), 0.5)
    self._t_prev = t
    self._t_policy_ns = clamp_int(mono if mono else t * 1e9, U64)   # the clock the policy runs on, logged as tPolicyNs

    inp = ShadowInputs(t=t, dt=dt, platform_ok=self.platform_ok, param_on=self.param_on, is_metric=self.is_metric)
    inp.v_ego = san(CS.vEgo, SPEED)
    inp.a_ego = san(CS.aEgo, ACCEL)
    inp.standstill = bool(CS.standstill)
    inp.gas_pressed = bool(CS.gasPressed)
    inp.brake_pressed = bool(CS.brakePressed)
    inp.cruise_enabled = bool(CS.cruiseState.enabled)
    inp.v_cluster = san(CS.cruiseState.speedCluster, SPEED) or san(CS.cruiseState.speed, SPEED)  # older logs lack speedCluster
    v_cruise_kph = san(CS.vCruise, (0., 1000.))
    inp.v_driver = v_cruise_kph * C.KPH_TO_MS if 0. < v_cruise_kph < C.V_CRUISE_UNSET else inp.v_cluster
    inp.blinker_on = bool(CS.leftBlinker) or bool(CS.rightBlinker)   # v0.5, read only like every other input
    self._buttons(sm, inp, msg)

    l1 = rs.leadOne
    inp.lead_present = bool(l1.status)
    inp.lead_d_rel = san(l1.dRel, DIST)
    inp.lead_v_rel = san(l1.vRel, REL_SPEED)
    inp.lead_v_lead = san(l1.vLead, SPEED)
    inp.lead_a = san(l1.aLeadK, ACCEL)
    inp.lead_prob = san(l1.modelProb, PROB)
    leads = md.leadsV3
    if len(leads) > 0:
      l0 = leads[0]
      inp.model_lead_prob = san(l0.prob, PROB)
      if len(l0.v) > 1:
        inp.model_lead_v0 = san(l0.v[0], SPEED)
        inp.model_lead_v2 = san(l0.v[1], SPEED)

    inp.lp_source_is_cruise = planner.source == LongitudinalPlanSource.cruise
    inp.lp_v_target = san(planner.output_v_target, SPEED)
    inp.sla_engaged = planner.sla.state in SLA_ENGAGED_STATES
    inp.scc_active = (planner.scc.vision.state in SCC_V_ACTIVE_STATES) or (planner.scc.map.state in SCC_M_ACTIVE_STATES)
    inp.virtual_offset_units = self.scheduler.offset_units_pending   # landed plus in-flight taps (v0.2)

    # ---- raw input snapshot into the log (sanitized values)
    msg.isMetric = self.is_metric
    msg.vEgo = inp.v_ego
    msg.aEgo = inp.a_ego
    msg.standstill = inp.standstill
    msg.gear = clamp_int(CS.gearShifter.raw, U8)
    msg.gasPressed = inp.gas_pressed
    msg.brakePressed = inp.brake_pressed
    msg.cruiseEnabled = inp.cruise_enabled
    msg.cruiseAvailable = bool(CS.cruiseState.available)
    msg.vCluster = inp.v_cluster
    msg.vDriver = inp.v_driver
    cluster_units = to_units(inp.v_cluster, self.is_metric)
    if self._cluster_units_prev is not None and cluster_units != self._cluster_units_prev:
      msg.clusterChanged = True
      msg.clusterDeltaMph = clamp_int(cluster_units - self._cluster_units_prev, I16)
    self._cluster_units_prev = cluster_units

    for dst, src in ((msg.leadOne, rs.leadOne), (msg.leadTwo, rs.leadTwo)):
      dst.present = bool(src.status)
      dst.dRel = san(src.dRel, DIST)
      dst.vRel = san(src.vRel, REL_SPEED)
      dst.vLead = san(src.vLead, SPEED)
      dst.aLeadK = san(src.aLeadK, ACCEL)
      dst.aLeadTau = san(src.aLeadTau, (0., 100.))
      dst.modelProb = san(src.modelProb, PROB)
    if len(leads) > 0:
      l0 = leads[0]
      msg.modelLeadProb = inp.model_lead_prob
      if len(l0.x) > 2 and len(l0.v) > 2 and len(l0.a) > 0:
        msg.modelLeadX0 = san(l0.x[0], DIST)
        msg.modelLeadV0 = san(l0.v[0], SPEED)
        msg.modelLeadA0 = san(l0.a[0], ACCEL)
        msg.modelLeadX2 = san(l0.x[1], DIST)
        msg.modelLeadV2 = san(l0.v[1], SPEED)
        msg.modelLeadV4 = san(l0.v[2], SPEED)
      if len(l0.xStd) > 0 and len(l0.vStd) > 0:
        msg.modelLeadXStd0 = san(l0.xStd[0], (0., 1000.))
        msg.modelLeadVStd0 = san(l0.vStd[0], (0., 1000.))

    vel = md.velocity.x
    if len(vel) == ModelConstants.IDX_N:
      msg.modelVel = [san(vel[i], SPEED) for i in MODEL_VEL_IDX]
    traj = getattr(planner, 'v_desired_trajectory', None)
    if traj is not None and len(traj) == CONTROL_N:
      msg.planSpeeds = [san(traj[i], SPEED) for i in PLAN_SPEED_IDX]
    mpc = getattr(planner, 'mpc', None)
    if mpc is not None:
      msg.planSource = clamp_int(getattr(mpc, 'source', 0), U8)
    msg.planATarget = san(getattr(planner, 'output_a_target', 0.), ACCEL)
    # planHasLead is the value longitudinalPlan.hasLead gets in the same cycle: upstream sets that field from
    # radarState.leadOne.status (selfdrive/controls/lib/longitudinal_planner.py), not from the MPC, so on every log it
    # equals leadOne.present. It says nothing about whether the planner's MPC is following a lead.
    msg.planHasLead = inp.lead_present

    msg.slaState = planner.sla.state
    msg.slaEnabled = bool(planner.sla.is_enabled)
    msg.slaVTarget = san.target(planner.sla.output_v_target)
    msg.sccVisionState = planner.scc.vision.state
    msg.sccVisionVTarget = san.target(planner.scc.vision.output_v_target)
    msg.sccVisionCurLatAcc = san(planner.scc.vision.current_lat_acc, LATACC)
    msg.sccVisionMaxPredLatAcc = san(planner.scc.vision.max_pred_lat_acc, LATACC)
    msg.sccMapState = planner.scc.map.state
    msg.sccMapVTarget = san.target(planner.scc.map.output_v_target)
    msg.lpSource = planner.source
    msg.lpVTarget = inp.lp_v_target
    icbm = ss_sp.intelligentCruiseButtonManagement
    msg.icbmState = icbm.state
    msg.icbmSendButton = icbm.sendButton
    msg.icbmVTarget = san(icbm.vTarget, SPEED)
    msg.icbmAvailable = not bool(self.CP_SP.pcmCruiseSpeed)
    msg.inputsClamped = clamp_int(san.count, U8)
    return inp

  def _fill_outputs(self, inp: ShadowInputs, d: ShadowDecision, tap: TapOutput, msg) -> None:
    cluster_units = to_units(inp.v_cluster, inp.is_metric)
    virtual_units = cluster_units + tap.offset_units
    unit = C.KPH_TO_MS if inp.is_metric else C.MPH_TO_MS

    msg.leadValid = d.lead_valid
    msg.vFlow = f32(d.v_flow)
    msg.vLeadFilt = f32(d.v_lead_filt)
    msg.closing = f32(d.closing)
    msg.timeGap = f32(d.time_gap)
    msg.vLeadPred2 = f32(d.v_lead_pred2)

    msg.state = int(d.state)
    msg.reason = int(d.reason)
    msg.vDriverTarget = f32(d.v_driver_target)
    msg.vShadowTarget = f32(d.v_shadow_target)
    msg.shadowTargetMph = clamp_int(to_units(d.v_shadow_target, inp.is_metric), I16)
    msg.vVirtual = f32(virtual_units * unit)
    msg.virtualMph = clamp_int(virtual_units, I16)
    msg.virtualOffsetMph = clamp_int(tap.offset_units, I16)
    msg.deltaTapsNow = clamp_int(to_units(d.v_shadow_target, inp.is_metric) - cluster_units, I16) if d.state in ACTIVE_STATES else 0
    msg.plannedTaps = clamp_int(tap.planned_taps, I16) if d.allow_taps else 0
    msg.intendedPress = int(tap.press)
    msg.pressActive = tap.press_active
    msg.tapsInFlight = clamp_int(tap.taps_in_flight, U8)
    msg.timeSinceLastPress = f32(tap.time_since_last_press, 0., 1e6)
    msg.timeSinceLastRelease = f32(tap.time_since_last_release, 0., 1e6)
    msg.tapsLastSecond = clamp_int(tap.taps_last_second, U8)

    msg.floorBlocked = d.floor_blocked or tap.floor_blocked
    msg.hysteresisSuppressed = d.hysteresis_suppressed
    msg.rateLimited = d.rate_limited or tap.rate_limited
    msg.wouldConflictSla = d.would_conflict_sla
    msg.wouldConflictScc = d.would_conflict_scc
    msg.yieldToLowerSource = d.yield_to_lower_source
    msg.driverOverrideActive = d.driver_override_active
    msg.leadFar = d.lead_far
    msg.leadLowProb = d.lead_low_prob
    msg.timeGapForcedRelease = tap.time_gap_forced_release
    msg.triggerHeldS = f32(d.trigger_held_s, 0., 1e4)
    msg.closingThreshold = f32(d.closing_threshold, 0., 1e3)
    msg.rawTrigger = int(d.raw_trigger)

  # ------------------------------------------------------------------------------------------ v0.3 logging
  def _count_error(self, e: Exception, prefix: str = "") -> None:
    self.error_count += 1
    try:
      self.last_error = (prefix + f"{type(e).__name__}: {e}")[:C.LAST_ERROR_MAX_CHARS]
    except Exception:
      self.last_error = (prefix + type(e).__name__)[:C.LAST_ERROR_MAX_CHARS]
    if self.error_count <= C.MAX_ERRORS_LOGGED:
      try:
        cloudlog.exception("ram_shadow: exception in shadow update (count=%d)", self.error_count)
      except Exception:
        pass

  def _fill_version(self, msg) -> None:
    """logicVersion and constantsCrc go on every row, including the disabled ones. Guarded on its own."""
    try:
      msg.logicVersion = clamp_int(C.LOGIC_VERSION, U16)
      msg.constantsCrc = clamp_int(self._constants_crc, U32)
    except Exception as e:
      self._count_error(e, "log: ")

  def _note_discard(self, offset_units) -> None:
    """Log only: a non-zero virtual offset is being thrown away. The last one is kept for offsetDiscardedMph and
    counted in offsetDiscardCount (v0.4: the latched value alone could not say when, or whether again)."""
    try:
      if offset_units:
        self._offset_discarded = offset_units
        self._offset_discard_count = (self._offset_discard_count + 1) & 0xFFFF
    except Exception:
      pass

  def _fill_log_fields(self, inp: ShadowInputs, d: ShadowDecision, tap: TapOutput, msg) -> None:
    """The v0.3, v0.4 and v0.5 logging fields: copies of what the policy and the scheduler already computed, plus three
    values kept here. Counters are written modulo 65536 so a difference between two rows survives one wrap."""
    if d.reset_offset:
      self._note_discard(inp.virtual_offset_units)
    msg.episodeId = clamp_int(d.episode_id, U16)
    msg.episodeAgeS = f32(d.episode_age_s, 0., 1e6)
    msg.episodeEntryReason = int(d.episode_entry_reason)
    msg.episodePrevState = int(d.episode_prev_state)
    msg.lastExitCause = int(d.last_exit_cause)
    msg.lastExitState = int(d.last_exit_state)
    msg.vLeadCap = f32(d.v_lead_cap)
    msg.vTargetWanted = f32(d.v_target_wanted)
    msg.leadDecelThreshold = f32(d.lead_decel_threshold, 0., 1e3)
    msg.rawConditions = clamp_int(d.raw_conditions, U8)
    msg.coastGateMask = clamp_int(d.coast_gate_mask, U16)
    msg.capGateMask = clamp_int(d.cap_gate_mask, U8)
    msg.moveBlockMask = clamp_int(d.move_block_mask | tap.block_mask, U16)
    msg.decelHeldS = f32(d.decel_held_s, 0., 1e4)
    msg.closingHeldS = f32(d.closing_held_s, 0., 1e4)
    msg.predHeldS = f32(d.pred_held_s, 0., 1e4)
    msg.capHoldActive = bool(d.cap_hold_active)
    msg.capHoldRemainingS = f32(d.cap_hold_remaining_s, 0., 1e6)
    msg.driverAccelPressCount = clamp_int(d.driver_accel_press_count, U16)
    msg.tapStartsAccel = clamp_int(tap.tap_starts_accel, U16)
    msg.tapStartsDecel = clamp_int(tap.tap_starts_decel, U16)
    msg.tapRunCount = clamp_int(tap.tap_run_count, U16)
    msg.tapReversalCount = clamp_int(tap.tap_reversal_count, U16)
    msg.leadSwitchCount = clamp_int(d.lead_switch_count, U16)
    msg.leadAgeS = f32(d.lead_age_s, 0., 1e4)
    msg.leadJumpM = f32(d.lead_jump_m, -1e4, 1e4)
    msg.tPolicyNs = clamp_int(self._t_policy_ns, U64)
    msg.virtualOffsetPendingMph = clamp_int(inp.virtual_offset_units, I16)
    msg.offsetDiscardedMph = clamp_int(self._offset_discarded, I16)
    msg.forcedReleaseCount = clamp_int(tap.forced_release_count, U16)
    msg.gapRef = f32(d.gap_ref, 0., 1e4)
    msg.gapRatio = f32(inp.lead_d_rel / d.gap_ref, 0., 1e3) if (d.lead_valid and d.gap_ref > 0.) else 0.
    msg.cutInHeldS = f32(d.cutin_held_s, 0., 1e4)
    msg.capEntryHeldS = f32(d.cap_entry_held_s, 0., 1e4)   # v0.4
    msg.offsetDiscardCount = clamp_int(self._offset_discard_count, U16)
    msg.blinkerOn = bool(inp.blinker_on)   # v0.5

  def _fill_log_safe(self, inp: ShadowInputs, d: ShadowDecision, tap: TapOutput, msg) -> None:
    try:
      self._fill_log_fields(inp, d, tap, msg)
    except Exception as e:  # a fault in the logging block costs these fields, never the row's decision data
      self._count_error(e, "log: ")

  # ------------------------------------------------------------------------------------------ DASM tap, log only
  def _fill_dasm_fields(self, inp: ShadowInputs, msg) -> None:
    if self._dasm_dead:
      msg.dasmTapState = DASM_STATE_ERRORS        # given up for the drive: the values stay 0
      msg.dasmRangeAgeMs = msg.dasmSpeedAgeMs = U16[1]
      return
    tap = self._dasm
    if tap is None:
      return                                      # no tap in this process: every dasm field stays 0 (state off).
                                                  # None is never opened from here, inside a cycle (review N2)
    s = tap.poll()
    # every value is range-clamped before anything is done with it, whatever the tap handed over
    state, rng, kph, flags = clamp_int(s.state, U8), clamp_int(s.range_m, U8), clamp_int(s.target_kph, U8), clamp_int(s.flags, U8)
    age4, age5 = clamp_int(s.range_age_ms, U16), clamp_int(s.speed_age_ms, U16)
    msg.dasmTapState = state
    msg.dasmRangeM = rng
    msg.dasmTargetKph = kph
    msg.dasmFlags = flags
    msg.dasmRangeAgeMs = age4
    msg.dasmSpeedAgeMs = age5
    msg.dasmTapEvents = clamp_int(s.events, U8)
    msg.dasmTapDropped = clamp_int(s.dropped, U16)
    msg.dasmTapUs = clamp_int(s.poll_us, U16)
    msg.dasmNeededDecel = f32(dasm_tap.needed_decel(inp.v_ego, state, flags, rng, kph, age4, age5), 0., 1e3)

  def _fill_dasm_safe(self, inp: ShadowInputs, msg) -> None:
    """Read by nothing. A fault here costs the row these fields and is counted in errorCount with a "dasm: " prefix;
    after DASM_ERROR_LIMIT of them the tap is dropped for the drive and the state field says so on every later row."""
    try:
      self._fill_dasm_fields(inp, msg)
    except Exception as e:
      self._count_error(e, "dasm: ")
      self._dasm_faults += 1
      if self._dasm_faults >= C.DASM_ERROR_LIMIT:
        self._dasm = None
        self._dasm_dead = True
      try:
        msg.dasmRangeM = msg.dasmTargetKph = msg.dasmFlags = msg.dasmTapEvents = msg.dasmTapUs = 0
        msg.dasmNeededDecel = 0.
        msg.dasmRangeAgeMs = msg.dasmSpeedAgeMs = U16[1]
        msg.dasmTapState = DASM_STATE_ERRORS
      except Exception:
        pass

  # ------------------------------------------------------------------------------------------
  def update_and_fill(self, sm, planner, msg) -> None:
    """Fill longitudinalPlanSP.ramShadow. Never raises. Returns nothing."""
    t0 = time.perf_counter()
    self.frame += 1
    self.live_event = False
    try:
      msg.frame = clamp_int(self.frame, U32)
      msg.monoTime = time.monotonic_ns()
      self._fill_version(msg)
      if not self.platform_ok:
        # Not a Ram 1500: no input gathering, no policy. The sub-struct carries only the gate result.
        msg.enabled = False
        msg.state = int(State.disabled)
        msg.reason = int(Reason.notRamPlatform)
        return
      self._read_params()
      msg.enabled = self.param_on
      if not self.param_on:
        # Switched off (kill file present): no gathering, no policy, no scheduler. Only the gate result is logged.
        if self._was_enabled:
          self._reset_runtime_state()
        self._was_enabled = False
        msg.state = int(State.disabled)
        msg.reason = int(Reason.paramOff)
        return
      self._was_enabled = True
      inp = self._gather(sm, planner, msg)
      if self.live is not None:
        # armed only: the live controller runs on the real dash and hands back the inputs for the shadow instance
        # (the same, with the driver's target D as the dash). It never raises.
        inp, self.live_event = self.live.step(sm, inp, msg)
      d = self.policy.update(inp)
      tap = self.scheduler.update(
        t=inp.t,
        target_units=to_units(d.v_shadow_target, inp.is_metric),
        cluster_units=to_units(inp.v_cluster, inp.is_metric),
        floor_units=to_units(floor_ms(inp.is_metric), inp.is_metric),
        allow=d.allow_taps,
        reset=d.reset_offset,
        allow_up=d.allow_accel_taps,
      )
      self.decision, self.tap = d, tap
      self._fill_outputs(inp, d, tap, msg)
      self._fill_log_safe(inp, d, tap, msg)
      self._fill_dasm_safe(inp, msg)   # log only, after everything the cycle decided and logged is written
    except Exception as e:  # fail-safe: the planner must never see a shadow exception
      self._count_error(e)
      try:
        msg.state = int(State.disabled)
        msg.reason = int(Reason.error)
      except Exception:
        pass
    finally:
      try:
        msg.errorCount = clamp_int(self.error_count, U32)
        msg.lastError = self.last_error
        msg.computeTimeUs = clamp_int((time.perf_counter() - t0) * 1e6, U16)
      except Exception:
        pass
