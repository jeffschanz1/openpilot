"""
RamShadowController: the single integration point between the planner and the shadow.

Called once per planner cycle from LongitudinalPlannerSP.publish_longitudinal_plan_sp with the
SubMaster, the planner object (read-only) and the longitudinalPlanSP.ramShadow builder. It
reads inputs, runs the pure policy and the virtual tap scheduler, and writes the result into
the log sub-struct. It has no return value, touches no planner attribute, and holds no handle
to anything that can reach CAN. Every exception is caught, counted and reported in the log.
"""
import os
import time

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

MODEL_T = ModelConstants.T_IDXS
PLAN_T = ModelConstants.T_IDXS[:CONTROL_N]


def _nearest_idx(ts, t):
  return min(range(len(ts)), key=lambda i: abs(ts[i] - t))


MODEL_VEL_IDX = [_nearest_idx(MODEL_T, t) for t in C.MODEL_VEL_SAMPLE_T]
PLAN_SPEED_IDX = [_nearest_idx(PLAN_T, t) for t in C.PLAN_SPEED_SAMPLE_T]


def read_enabled_param(params: Params) -> bool:
  """
  Default on. Reads RamShadowEnabled through the Params API when the key is compiled in
  (a buildable branch), else the same file Params would use (prebuilt release has no new keys).
  """
  try:
    return params.get_bool(C.PARAM_KEY)
  except UnknownKeyName:
    pass
  try:
    path = params.get_param_path(C.PARAM_KEY)
    if not os.path.exists(path):
      return True
    with open(path, "rb") as f:
      raw = f.read(16).strip().lower()
    return raw not in (b"0", b"false", b"off")
  except Exception:
    return True


class RamShadowController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None,
               force_platform: bool = False):
    self.CP = CP
    self.CP_SP = CP_SP
    self.params = params if params is not None else Params()
    self.platform_ok = force_platform or (CP.carFingerprint in C.RAM_PLATFORMS)
    self.param_on = read_enabled_param(self.params) if self.platform_ok else False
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
    self.decision = ShadowDecision()
    self.tap = TapOutput()
    self._read_params(force=True)

  # ------------------------------------------------------------------------------------------
  def set_platform_ok(self, ok: bool) -> None:
    """Offline replay only: the platform gate comes from the logged carParams instead of the constructor."""
    self.platform_ok = ok
    self._read_params(force=True)

  def _read_params(self, force: bool = False) -> None:
    if force or self.frame % int(C.PARAMS_UPDATE_PERIOD_S / C.DT_PLANNER) == 0:
      try:
        self.is_metric = self.params.get_bool("IsMetric")
      except Exception:
        self.is_metric = False
      self.param_on = read_enabled_param(self.params) if self.platform_ok else False

  def _buttons(self, sm, inp: ShadowInputs, msg) -> None:
    ss_sp = sm['selfdriveStateSP']
    pressed = int(ss_sp.buttonsPressed)
    toggle = int(ss_sp.buttonsReleaseToggle)
    released = 0 if self._release_toggle_prev is None else (toggle ^ self._release_toggle_prev)
    self._release_toggle_prev = toggle
    for bit in self._held_cycles:
      if pressed & (1 << bit):
        self._held_cycles[bit] += 1
      else:
        if self._held_cycles[bit] > 0 or released & (1 << bit):
          self._last_released_hold_ms = max(1, self._held_cycles[bit]) * 50
        self._held_cycles[bit] = 0
    event_mask = 0
    for b in sm['carState'].buttonEvents:
      event_mask |= 1 << int(b.type.raw)
    inp.cruise_button_held = bool(pressed & CRUISE_BUTTON_BITS)
    inp.cruise_button_released = bool((released | event_mask) & CRUISE_BUTTON_BITS)
    inp.cancel_pressed = bool((pressed | released | event_mask) & CANCEL_BIT)
    msg.buttonsPressedMask = pressed & 0xFFFF
    msg.buttonsReleasedMask = released & 0xFFFF
    msg.buttonsEventMask = event_mask & 0xFFFF
    msg.accelHeldMs = min(self._held_cycles[BTN_ACCEL] * 50, 65535)
    msg.decelHeldMs = min(self._held_cycles[BTN_DECEL] * 50, 65535)
    msg.lastReleasedHoldMs = min(self._last_released_hold_ms, 65535)

  def _gather(self, sm, planner, msg) -> ShadowInputs:
    CS = sm['carState']
    rs = sm['radarState']
    md = sm['modelV2']
    ss_sp = sm['selfdriveStateSP']

    t = sm.logMonoTime['modelV2'] / 1e9 if sm.logMonoTime.get('modelV2', 0) else time.monotonic()
    dt = C.DT_PLANNER if self._t_prev is None else min(max(t - self._t_prev, 0.01), 0.5)
    self._t_prev = t

    inp = ShadowInputs(t=t, dt=dt, platform_ok=self.platform_ok, param_on=self.param_on, is_metric=self.is_metric)
    inp.v_ego = float(CS.vEgo)
    inp.a_ego = float(CS.aEgo)
    inp.standstill = bool(CS.standstill)
    inp.gas_pressed = bool(CS.gasPressed)
    inp.brake_pressed = bool(CS.brakePressed)
    inp.cruise_enabled = bool(CS.cruiseState.enabled)
    inp.v_cluster = float(CS.cruiseState.speedCluster) or float(CS.cruiseState.speed)  # older logs lack speedCluster
    v_cruise_kph = float(CS.vCruise)
    inp.v_driver = v_cruise_kph * C.KPH_TO_MS if 0. < v_cruise_kph < C.V_CRUISE_UNSET else inp.v_cluster
    self._buttons(sm, inp, msg)

    l1 = rs.leadOne
    inp.lead_present = bool(l1.status)
    inp.lead_d_rel = float(l1.dRel)
    inp.lead_v_rel = float(l1.vRel)
    inp.lead_v_lead = float(l1.vLead)
    inp.lead_a = float(l1.aLeadK)
    inp.lead_prob = float(l1.modelProb)
    leads = md.leadsV3
    if len(leads) > 0:
      l0 = leads[0]
      inp.model_lead_prob = float(l0.prob)
      if len(l0.v) > 1:
        inp.model_lead_v0 = float(l0.v[0])
        inp.model_lead_v2 = float(l0.v[1])

    inp.lp_source_is_cruise = planner.source == LongitudinalPlanSource.cruise
    inp.lp_v_target = float(planner.output_v_target)
    inp.sla_engaged = planner.sla.state in SLA_ENGAGED_STATES
    inp.scc_active = (planner.scc.vision.state in SCC_V_ACTIVE_STATES) or (planner.scc.map.state in SCC_M_ACTIVE_STATES)
    inp.virtual_offset_units = self.scheduler.offset_units

    # ---- raw input snapshot into the log
    msg.isMetric = self.is_metric
    msg.vEgo = inp.v_ego
    msg.aEgo = inp.a_ego
    msg.standstill = inp.standstill
    msg.gear = int(CS.gearShifter.raw) & 0xFF
    msg.gasPressed = inp.gas_pressed
    msg.brakePressed = inp.brake_pressed
    msg.cruiseEnabled = inp.cruise_enabled
    msg.cruiseAvailable = bool(CS.cruiseState.available)
    msg.vCluster = inp.v_cluster
    msg.vDriver = inp.v_driver
    cluster_units = to_units(inp.v_cluster, self.is_metric)
    if self._cluster_units_prev is not None and cluster_units != self._cluster_units_prev:
      msg.clusterChanged = True
      msg.clusterDeltaMph = max(-32768, min(32767, cluster_units - self._cluster_units_prev))
    self._cluster_units_prev = cluster_units

    for dst, src in ((msg.leadOne, rs.leadOne), (msg.leadTwo, rs.leadTwo)):
      dst.present = bool(src.status)
      dst.dRel = float(src.dRel)
      dst.vRel = float(src.vRel)
      dst.vLead = float(src.vLead)
      dst.aLeadK = float(src.aLeadK)
      dst.aLeadTau = float(src.aLeadTau)
      dst.modelProb = float(src.modelProb)
    if len(leads) > 0:
      l0 = leads[0]
      msg.modelLeadProb = float(l0.prob)
      if len(l0.x) > 2 and len(l0.v) > 2 and len(l0.a) > 0:
        msg.modelLeadX0 = float(l0.x[0])
        msg.modelLeadV0 = float(l0.v[0])
        msg.modelLeadA0 = float(l0.a[0])
        msg.modelLeadX2 = float(l0.x[1])
        msg.modelLeadV2 = float(l0.v[1])
        msg.modelLeadV4 = float(l0.v[2])
      if len(l0.xStd) > 0 and len(l0.vStd) > 0:
        msg.modelLeadXStd0 = float(l0.xStd[0])
        msg.modelLeadVStd0 = float(l0.vStd[0])

    vel = md.velocity.x
    if len(vel) == ModelConstants.IDX_N:
      msg.modelVel = [float(vel[i]) for i in MODEL_VEL_IDX]
    traj = getattr(planner, 'v_desired_trajectory', None)
    if traj is not None and len(traj) == CONTROL_N:
      msg.planSpeeds = [float(traj[i]) for i in PLAN_SPEED_IDX]
    mpc = getattr(planner, 'mpc', None)
    if mpc is not None:
      msg.planSource = int(getattr(mpc, 'source', 0)) & 0xFF
    msg.planATarget = float(getattr(planner, 'output_a_target', 0.))
    msg.planHasLead = inp.lead_present

    msg.slaState = planner.sla.state
    msg.slaEnabled = bool(planner.sla.is_enabled)
    msg.slaVTarget = float(planner.sla.output_v_target)
    msg.sccVisionState = planner.scc.vision.state
    msg.sccVisionVTarget = float(planner.scc.vision.output_v_target)
    msg.sccVisionCurLatAcc = float(planner.scc.vision.current_lat_acc)
    msg.sccVisionMaxPredLatAcc = float(planner.scc.vision.max_pred_lat_acc)
    msg.sccMapState = planner.scc.map.state
    msg.sccMapVTarget = float(planner.scc.map.output_v_target)
    msg.lpSource = planner.source
    msg.lpVTarget = inp.lp_v_target
    icbm = ss_sp.intelligentCruiseButtonManagement
    msg.icbmState = icbm.state
    msg.icbmSendButton = icbm.sendButton
    msg.icbmVTarget = float(icbm.vTarget)
    msg.icbmAvailable = not bool(self.CP_SP.pcmCruiseSpeed)
    return inp

  def _fill_outputs(self, inp: ShadowInputs, d: ShadowDecision, tap: TapOutput, msg) -> None:
    unit_round = lambda v: to_units(v, inp.is_metric)  # noqa: E731
    cluster_units = unit_round(inp.v_cluster)
    virtual_units = cluster_units + tap.offset_units
    unit = C.KPH_TO_MS if inp.is_metric else C.MPH_TO_MS

    msg.leadValid = d.lead_valid
    msg.vFlow = d.v_flow
    msg.vLeadFilt = d.v_lead_filt
    msg.closing = d.closing
    msg.timeGap = d.time_gap
    msg.vLeadPred2 = d.v_lead_pred2

    msg.state = int(d.state)
    msg.reason = int(d.reason)
    msg.vDriverTarget = d.v_driver_target
    msg.vShadowTarget = d.v_shadow_target
    msg.shadowTargetMph = unit_round(d.v_shadow_target)
    msg.vVirtual = virtual_units * unit
    msg.virtualMph = virtual_units
    msg.virtualOffsetMph = tap.offset_units
    msg.deltaTapsNow = (unit_round(d.v_shadow_target) - cluster_units) if d.state in ACTIVE_STATES else 0
    msg.plannedTaps = tap.planned_taps if d.allow_taps else 0
    msg.intendedPress = int(tap.press)
    msg.pressActive = tap.press_active
    msg.tapsInFlight = min(tap.taps_in_flight, 255)
    msg.timeSinceLastPress = tap.time_since_last_press
    msg.timeSinceLastRelease = tap.time_since_last_release
    msg.tapsLastSecond = min(tap.taps_last_second, 255)

    msg.floorBlocked = d.floor_blocked or tap.floor_blocked
    msg.hysteresisSuppressed = d.hysteresis_suppressed
    msg.rateLimited = d.rate_limited or tap.rate_limited
    msg.wouldConflictSla = d.would_conflict_sla
    msg.wouldConflictScc = d.would_conflict_scc
    msg.yieldToLowerSource = d.yield_to_lower_source
    msg.driverOverrideActive = d.driver_override_active
    msg.leadFar = d.lead_far
    msg.leadLowProb = d.lead_low_prob

  # ------------------------------------------------------------------------------------------
  def update_and_fill(self, sm, planner, msg) -> None:
    """Fill longitudinalPlanSP.ramShadow. Never raises. Returns nothing."""
    t0 = time.perf_counter()
    self.frame += 1
    try:
      msg.frame = self.frame
      msg.monoTime = time.monotonic_ns()
      if not self.platform_ok:
        # Not a Ram 1500: no input gathering, no policy. The sub-struct carries only the gate result.
        msg.enabled = False
        msg.state = int(State.disabled)
        msg.reason = int(Reason.notRamPlatform)
        return
      self._read_params()
      msg.enabled = self.param_on
      inp = self._gather(sm, planner, msg)
      d = self.policy.update(inp)
      tap = self.scheduler.update(
        t=inp.t,
        target_units=to_units(d.v_shadow_target, inp.is_metric),
        cluster_units=to_units(inp.v_cluster, inp.is_metric),
        floor_units=to_units(floor_ms(inp.is_metric), inp.is_metric),
        allow=d.allow_taps,
        reset=d.reset_offset,
      )
      self.decision, self.tap = d, tap
      self._fill_outputs(inp, d, tap, msg)
    except Exception as e:  # fail-safe: the planner must never see a shadow exception
      self.error_count += 1
      self.last_error = f"{type(e).__name__}: {e}"[:C.LAST_ERROR_MAX_CHARS]
      if self.error_count <= C.MAX_ERRORS_LOGGED:
        cloudlog.exception("ram_shadow: exception in shadow update (count=%d)", self.error_count)
      try:
        msg.state = int(State.disabled)
        msg.reason = int(Reason.error)
      except Exception:
        pass
    finally:
      try:
        msg.errorCount = self.error_count
        msg.lastError = self.last_error
        msg.computeTimeUs = min(int((time.perf_counter() - t0) * 1e6), 65535)
      except Exception:
        pass
