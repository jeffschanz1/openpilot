"""
Pure target policy for the Ram passive longitudinal shadow.

Imports nothing from the openpilot runtime (no cereal, Params, messaging, numpy), so this
file runs in unit tests and offline replay on any machine with the repo on PYTHONPATH.
Everything is m/s internally; "units" are whole dash steps (1 mph, or 1 km/h when metric).

The policy decides a state and a target set speed. It never issues a button itself; the
VirtualTapScheduler (virtual_press.py) turns the target into a simulated press stream, and
shadow.py writes both to the log. Nothing here returns anything the planner consumes.
"""
from collections import deque
from dataclasses import dataclass
from enum import IntEnum

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C


# Enum values match cereal custom.capnp RamShadowLog.State / Reason ordinals exactly;
# shadow.py writes them by integer value.
class State(IntEnum):
  disabled = 0
  idle = 1
  trafficCap = 2
  earlyCoast = 3
  restore = 4
  pausedOverride = 5


class Reason(IntEnum):
  none = 0
  notRamPlatform = 1
  paramOff = 2
  cruiseOff = 3
  standstill = 4
  belowMinSpeed = 5
  noLead = 6
  leadFar = 7
  leadLowProb = 8
  leadNotSlower = 9
  capping = 10
  coastClosing = 11
  coastLeadDecel = 12
  coastPredicted = 13
  restoring = 14
  restoreComplete = 15
  gasPressed = 16
  brakePressed = 17
  driverButton = 18
  cancel = 19
  yieldLowerSource = 20
  error = 21
  coastCutIn = 22      # v0.3: range collapse relative to the gap being held
  capHold = 23         # v0.3: idle behind a slower lead because the cap is held out after a driver accel press


class ExitCause(IntEnum):
  """Why the most recent episode (a stay in trafficCap, earlyCoast or restore) ended. Log only. Values match cereal
  custom.capnp RamShadowLog.ExitCause."""
  none = 0
  coastTriggerGoneToCap = 1
  coastTriggerGoneToRestore = 2
  capLeadCleared = 3
  capLeadAbsent = 4
  capLeadFar = 5
  capTimeGap = 6
  capToCoast = 7
  restoreComplete = 8
  restoreToCap = 9
  restoreToCoast = 10
  driverButton = 11
  driverGas = 12
  driverBrake = 13
  cancel = 14
  cruiseOff = 15
  belowMinSpeed = 16
  standstill = 17
  shadowOff = 18
  error = 19


ACTIVE_STATES = (State.trafficCap, State.earlyCoast, State.restore)
COAST_REASONS = (Reason.coastClosing, Reason.coastLeadDecel, Reason.coastPredicted, Reason.coastCutIn)

# Log-only bit masks (v0.3 logging), documented with the fields in cereal/custom.capnp. No decision reads them.
RAW_DECEL, RAW_CLOSING, RAW_PREDICTED, RAW_CUT_IN = 1 << 0, 1 << 1, 1 << 2, 1 << 3
RAW_TRIGGER_BITS = RAW_DECEL | RAW_CLOSING | RAW_PREDICTED | RAW_CUT_IN   # the four conditions that can start a coast
# v0.4: two candidate triggers that are computed and logged only (_log_candidates). Nothing but the log reads them.
RAW_SPEED_DROP, RAW_TIGHT_GAP = 1 << 4, 1 << 5
# v0.5, log only: the range-collapse condition was present this cycle and the blinker rule held it back
# (CUTIN_BLINKER_HOLD_S). Bit 3 is clear on such a cycle. Nothing but the log reads this bit.
RAW_CUTIN_BLINKER = 1 << 6
# v0.5, log only: the cap start test passes this cycle (entry test, entry wait and accel hold) while the blinker is on
# or was on less than CAP_BLINKER_HOLD_S ago, on an engaged cycle with no cap running. That is all the bit records. It
# is also set through a driver pause, a coast and under the minimum speed, where no cap could have started anyway
# (three rows in four on the 92 routes, v0.5 review finding 1). "The blinker alone kept a cap out" is this bit on a
# row that reads idle with reason leadNotSlower, or restore: analysis should read it on those rows only.
# capGateMask has no free bit, so it is logged here.
RAW_CAP_BLINKER = 1 << 7
# coastGateMask
CG_NO_LEAD, CG_TIME_GAP, CG_LEAD_FASTER, CG_LOW_PROB = 1 << 0, 1 << 1, 1 << 2, 1 << 3
CG_DECEL_UNDER, CG_CLOSING_UNDER, CG_PRED_UNDER, CG_PERSISTENCE = 1 << 4, 1 << 5, 1 << 6, 1 << 7
CG_DRIVER_PAUSE, CG_BELOW_MIN_SPEED, CG_FAR_THRESHOLD = 1 << 8, 1 << 9, 1 << 10
# capGateMask
KG_NO_LEAD, KG_TIME_GAP, KG_NOT_ENTER_GAP, KG_CLEARED = 1 << 0, 1 << 1, 1 << 2, 1 << 3
KG_ACCEL_HOLD, KG_LOST_TIMER, KG_EGO_LIMIT, KG_DRIVER_LIMIT = 1 << 4, 1 << 5, 1 << 6, 1 << 7
# moveBlockMask, policy half (the scheduler's bits 8 to 11 are in virtual_press.py)
MB_HYSTERESIS, MB_DWELL, MB_REVERSAL, MB_FIRST_SET_HELD = 1 << 0, 1 << 1, 1 << 2, 1 << 3
MB_COAST_NO_UP, MB_FLOOR, MB_YIELD = 1 << 4, 1 << 5, 1 << 6
# v0.5, log only, not a block: an upward move (or an upward first set) went through this cycle because the opening rule
# let it past the reversal wait (REVERSAL_DWELL_UP_OPEN_S had passed, REVERSAL_DWELL_UP_S had not). Bits 1 and 2 are
# clear on such a row.
MB_OPEN_WAIT = 1 << 7

_BRAKE_RELABELS = (ExitCause.cruiseOff, ExitCause.cancel)   # log only: exits a brake press turns into driverBrake (v0.4)

_EXIT_BY_REASON = {
  Reason.notRamPlatform: ExitCause.shadowOff, Reason.paramOff: ExitCause.shadowOff, Reason.cruiseOff: ExitCause.cruiseOff,
  Reason.brakePressed: ExitCause.driverBrake, Reason.cancel: ExitCause.cancel, Reason.driverButton: ExitCause.driverButton,
  Reason.gasPressed: ExitCause.driverGas, Reason.standstill: ExitCause.standstill,
  Reason.belowMinSpeed: ExitCause.belowMinSpeed, Reason.restoreComplete: ExitCause.restoreComplete,
}


@dataclass
class ShadowInputs:
  """One planner cycle of inputs. Speeds m/s, distances m, times s (monotonic)."""
  t: float
  dt: float = C.DT_PLANNER
  platform_ok: bool = True
  param_on: bool = True
  is_metric: bool = False

  v_ego: float = 0.
  a_ego: float = 0.
  standstill: bool = False
  gas_pressed: bool = False
  brake_pressed: bool = False
  cruise_enabled: bool = False
  v_cluster: float = 0.          # dash set speed
  v_driver: float = 0.           # carState.vCruise in m/s (driver's target)
  cruise_button_held: bool = False      # accel/decel/resume/set currently held
  cruise_button_released: bool = False  # any of those released since last cycle
  cancel_pressed: bool = False

  lead_present: bool = False
  lead_d_rel: float = 0.
  lead_v_rel: float = 0.         # lead minus ego; negative when closing
  lead_v_lead: float = 0.
  lead_a: float = 0.             # aLeadK
  lead_prob: float = 0.          # radarState modelProb
  model_lead_prob: float = 0.    # modelV2.leadsV3[0].prob
  model_lead_v0: float = 0.      # leadsV3[0].v at t = 0
  model_lead_v2: float = 0.      # leadsV3[0].v at t = 2 s

  lp_source_is_cruise: bool = True
  lp_v_target: float = C.V_CRUISE_UNSET * C.KPH_TO_MS
  sla_engaged: bool = False      # SLA preActive/pending/adapting/active
  scc_active: bool = False

  virtual_offset_units: int = 0  # from the scheduler: virtual dash = cluster + offset

  blinker_on: bool = False       # v0.5: carState.leftBlinker or rightBlinker (the driver's own lane change or turn)


@dataclass
class ShadowDecision:
  state: State = State.disabled
  reason: Reason = Reason.none
  v_driver_target: float = 0.
  v_shadow_target: float = 0.
  allow_taps: bool = False       # scheduler may press toward the target
  allow_accel_taps: bool = True  # false inside earlyCoast: a coast never raises the dash, even to catch up to its target
  reset_offset: bool = False     # scheduler must forget any virtual offset
  # flags
  floor_blocked: bool = False
  hysteresis_suppressed: bool = False
  rate_limited: bool = False
  would_conflict_sla: bool = False
  would_conflict_scc: bool = False
  yield_to_lower_source: bool = False
  driver_override_active: bool = False
  lead_valid: bool = False
  lead_far: bool = False
  lead_low_prob: bool = False
  # derived inputs
  v_flow: float = 0.
  v_lead_filt: float = 0.
  v_lead_cap: float = 0.         # slower-filtered lead speed, the one the cap's enter and exit tests use (v0.2)
  closing: float = 0.
  time_gap: float = 0.
  v_lead_pred2: float = 0.
  closing_threshold: float = 0.  # m/s, speed-scaled closing threshold in force this cycle
  trigger_held_s: float = 0.     # longest accumulated presence of a raw coast condition (gaps under COAST_TRIGGER_DROPOUT_S bridged)
  raw_trigger: Reason = Reason.none   # first raw coast condition present this cycle, logged even while paused or idle (v0.2)
  gap_ref: float = 0.            # m, largest range to a valid lead over the last CUTIN_WINDOW_S (0 = none); the gap being held
  cut_in: bool = False           # raw range-collapse condition this cycle (v0.3)
  # ---- log-only outputs (v0.3 logging). Written by the policy, copied to the log by shadow.py, read by nothing else.
  lead_decel_threshold: float = 0.   # m/s2, positive: the lead-decel threshold in force (near or far)
  raw_conditions: int = 0            # RAW_* bits: every raw coast condition present this cycle, plus the two v0.4 candidates
                                     # and the v0.5 blinker bits
  coast_gate_mask: int = 0           # CG_* bits: which coast tests failed or which gate held the policy this cycle
  cap_gate_mask: int = 0             # KG_* bits: what keeps the cap out or limits its target
  move_block_mask: int = 0           # MB_* bits: why the target did not move
  decel_held_s: float = 0.           # accumulated presence of each raw coast condition
  closing_held_s: float = 0.
  pred_held_s: float = 0.
  cutin_held_s: float = 0.
  v_target_wanted: float = 0.        # what the active state's rule asked for before hysteresis, dwell and reversal hold
  episode_id: int = 0                # increments on every entry to an active state, modulo 65536
  episode_age_s: float = 0.          # seconds since that entry; 0 outside an episode
  episode_entry_reason: Reason = Reason.none
  episode_prev_state: State = State.disabled
  last_exit_cause: ExitCause = ExitCause.none
  last_exit_state: State = State.disabled
  cap_hold_active: bool = False
  cap_hold_remaining_s: float = 0.
  cap_entry_held_s: float = 0.       # v0.4: consecutive seconds the cap entry test on the lead has been true
  driver_accel_press_count: int = 0
  lead_switch_count: int = 0
  lead_age_s: float = 0.
  lead_jump_m: float = 0.


def unit_ms(is_metric: bool) -> float:
  return C.KPH_TO_MS if is_metric else C.MPH_TO_MS


def floor_ms(is_metric: bool) -> float:
  return C.V_FLOOR_KPH * C.KPH_TO_MS if is_metric else C.V_FLOOR_MPH * C.MPH_TO_MS


def to_units(v_ms: float, is_metric: bool) -> int:
  """Whole dash units. Non-finite input gives 0 (and the caller's policy treats 0 as 'no speed')."""
  try:
    x = v_ms / unit_ms(is_metric)
  except (TypeError, ValueError, OverflowError):
    return 0
  if x != x or x in (float("inf"), float("-inf")):
    return 0
  x = max(-1e6, min(1e6, x))
  return int(round(x))


def _mph(v: float) -> float:
  return v * C.MPH_TO_MS


class _Filter:
  """First-order low-pass, same form as openpilot's FirstOrderFilter (alpha = dt / (tau + dt))."""

  def __init__(self, tau: float):
    self.tau = tau
    self.x = 0.
    self.initialized = False

  def reset(self, x: float) -> None:
    self.x = x
    self.initialized = True

  def update(self, u: float, dt: float) -> float:
    if not self.initialized:
      self.reset(u)
      return self.x
    alpha = dt / (self.tau + dt)
    self.x += alpha * (u - self.x)
    return self.x


class _Presence:
  """Accumulated seconds a condition has been present. A gap shorter than COAST_TRIGGER_DROPOUT_S (a lead flicker
  during a real approach) does not reset it; a longer gap, including any stretch during which update() is not
  called, starts the accumulation over."""

  def __init__(self) -> None:
    self.held_s = 0.
    self.last_t = -1e9

  def reset(self) -> None:
    self.held_s = 0.
    self.last_t = -1e9

  def update(self, present: bool, t: float, dt: float) -> float:
    if (t - self.last_t) >= C.COAST_TRIGGER_DROPOUT_S:
      self.held_s = 0.
    if present:
      self.held_s = min(self.held_s + dt, 10.)
      self.last_t = t
    return self.held_s


class ShadowPolicy:
  """State machine plus target rules from shadow_v0_plan.md section 4."""

  def __init__(self) -> None:
    self.state = State.disabled
    self.reason = Reason.none
    self.v_target = 0.
    self._target_changed_t = -1e9
    self._cap_hold_t = -1e9
    self._closing_last_t = -1e9
    self._decel_held = _Presence()
    self._closing_held = _Presence()
    self._pred_held = _Presence()
    self._cutin_held = _Presence()
    # (t, range) of the valid-lead samples of the last CUTIN_WINDOW_S, for the range-collapse trigger (v0.3). Bounded
    # twice: by time in _derive and by maxlen here.
    self._gap_hist = deque(maxlen=C.CUTIN_HISTORY_MAX)
    self._coast_v = None           # earlyCoast ramp: starts COAST_DROP_MPH under ego, deepens while the trigger holds
    self._gas_released_t = -1e9
    self._button_t = -1e9
    # last target move across states, for the reversal dwell: direction (+1 up, -1 down, 0 none), time, and the
    # target that was in force before the current state was entered
    self._move_dir = 0
    self._move_t = -1e9
    self._v_target_prev = 0.
    self._v_target_prev_state = State.disabled   # the state that produced _v_target_prev (v0.2 review finding 2)
    self._v_lead_filt = _Filter(C.LEAD_V_FILTER_TAU_S)
    self._v_lead_cap = _Filter(C.CAP_LEAD_FILTER_TAU_S)
    self._closing_filt = _Filter(C.LEAD_V_FILTER_TAU_S)
    self._lead_was_valid = False
    self._lead_invalid_t = -1e9     # when the lead last went invalid; a short gap keeps the filters (review finding 1)
    # cap hold after a driver accel press (v0.3): the driver's set speed last cycle while engaged (0 when not
    # engaged), whether cap entry is being held off, and when the press that started the hold was seen
    self._v_driver_prev = 0.
    self._engaged_t = None          # start of the current engagement, for CAP_ENGAGE_SETTLE_S (v0.3 review finding 2)
    self._accel_hold = False
    self._accel_press_t = -1e9
    self._cap_wanted_s = 0.         # consecutive seconds _cap_wanted() has been true, for CAP_ENTER_PERSIST_S (v0.4)
    self._blinker_t = -1e9          # last cycle the blinker was on, engaged or not (v0.5)
    self._lead_opening = False      # this cycle: valid lead pulling away at OPEN_CLOSING_MS or more (v0.5, set in _derive)
    self._open_wait_used = False    # log only: the opening rule released a reversal wait this cycle
    self._last_t = None
    # ---- log-only bookkeeping (v0.3 logging). Written here and in _fill_log, never read by a decision. The three
    # counters outlive a kill-switch rebuild of the policy through copy_counters().
    self._now = 0.
    self._episode_id = 0
    self._episode_t = 0.
    self._episode_entry_reason = Reason.none
    self._episode_prev_state = State.disabled
    self._last_exit_cause = ExitCause.none
    self._last_exit_state = State.disabled
    self._accel_press_count = 0
    self._lead_switch_count = 0
    self._lead_event_t = -1e9
    self._lead_jump_m = 0.
    self._lead_hist = deque(maxlen=C.LOG_LEAD_HISTORY_MAX)     # (t, range, v_rel) of valid-lead cycles, two windows long
    self._engaged_now = False
    self._accel_step_t = -1e9
    self._cap_lost_cause = ExitCause.none
    self._brake_now = False
    self._last_exit_t = -1e9
    self._vdrop_hist = deque(maxlen=C.LOG_VDROP_HISTORY_MAX)   # (t, filtered lead speed) for the speed-drop candidate
    self._vdrop_d_prev = None

  def copy_counters(self, old: "ShadowPolicy") -> None:
    """Log only: carry the cumulative counters over from the policy this one replaces (shadow switched off and on),
    so a difference between two log rows stays right across the gap. An episode that was running then ended by the
    switch-off."""
    self._episode_id = old._episode_id
    self._accel_press_count = old._accel_press_count
    self._lead_switch_count = old._lead_switch_count
    if old.state in ACTIVE_STATES:
      self._last_exit_cause, self._last_exit_state = ExitCause.shadowOff, old.state
    else:
      self._last_exit_cause, self._last_exit_state = old._last_exit_cause, old._last_exit_state

  def _check_time(self, t: float) -> None:
    """Timers are absolute; if the clock jumps backwards (replay of joined routes, clock reset) forget them."""
    if self._last_t is not None and t < self._last_t - 1.0:
      self._target_changed_t = -1e9
      self._cap_hold_t = -1e9
      self._closing_last_t = -1e9
      self._decel_held.reset()
      self._closing_held.reset()
      self._pred_held.reset()
      self._cutin_held.reset()
      self._gap_hist.clear()
      self._gas_released_t = -1e9
      self._button_t = -1e9
      self._move_t = -1e9
      self._move_dir = 0
      self._v_target_prev = 0.
      self._v_target_prev_state = State.disabled
      self._coast_v = None
      self._lead_invalid_t = -1e9
      self._lead_was_valid = False
      self._accel_hold = False
      self._accel_press_t = -1e9
      self._cap_wanted_s = 0.
      self._blinker_t = -1e9
      self._engaged_t = None
      self._episode_t = t
      self._lead_event_t = -1e9
      self._lead_hist.clear()
      self._accel_step_t = -1e9
      self._cap_lost_cause = ExitCause.none
      self._last_exit_t = -1e9
      self._vdrop_hist.clear()
      self._vdrop_d_prev = None
    self._last_t = t

  # ----------------------------------------------------------------------------------- helpers
  def _derive(self, inp: ShadowInputs, d: ShadowDecision) -> None:
    present = inp.lead_present and inp.lead_d_rel > 0.
    d.lead_far = present and inp.lead_d_rel > C.LEAD_MAX_DIST_M
    d.lead_low_prob = present and inp.lead_prob < C.LEAD_PROB_MIN
    d.lead_valid = present and not d.lead_far and not d.lead_low_prob

    if d.lead_valid:
      # The filters restart from the raw sample only when the lead has been gone for LEAD_LOST_HOLD_S or more, the
      # same hold after which the cap calls traffic clear. A one or two frame flicker (133 of them while engaged on
      # the second drive batch) keeps the filter state, or the 2 s cap filter would be undone by every flicker and the
      # cap's enter and clear tests would see one raw sample (v0.2 review finding 1).
      came_back = not self._lead_was_valid and (inp.t - self._lead_invalid_t) >= C.LEAD_LOST_HOLD_S
      if came_back:
        self._v_lead_filt.reset(inp.lead_v_lead)
        self._v_lead_cap.reset(inp.lead_v_lead)
        self._closing_filt.reset(-inp.lead_v_rel)
      d.v_lead_filt = self._v_lead_filt.update(inp.lead_v_lead, inp.dt)
      d.v_lead_cap = self._v_lead_cap.update(inp.lead_v_lead, inp.dt)
      d.closing = self._closing_filt.update(-inp.lead_v_rel, inp.dt)
      d.time_gap = inp.lead_d_rel / max(inp.v_ego, 1.0)
      # Predicted lead speed 2 s out: the model's own predicted change applied to the filtered current lead speed.
      # The model's absolute lead speed carries a bias of up to ~0.8 m/s against radar; its delta does not.
      if inp.model_lead_prob >= C.LEAD_PROB_MIN and inp.model_lead_v0 > 0. and inp.model_lead_v2 >= 0.:
        d.v_lead_pred2 = max(0., d.v_lead_filt + (inp.model_lead_v2 - inp.model_lead_v0))
      else:
        d.v_lead_pred2 = d.v_lead_filt
      d.v_flow = min(inp.v_ego, d.v_lead_filt)
      self._log_lead_switch(inp, came_back)   # log only
    else:
      d.v_lead_filt = self._v_lead_filt.x
      d.v_lead_cap = self._v_lead_cap.x
      d.closing = 0.
      d.time_gap = 0.
      d.v_lead_pred2 = d.v_lead_filt
      d.v_flow = inp.v_ego
      if self._lead_was_valid:
        self._lead_invalid_t = inp.t
    self._lead_was_valid = d.lead_valid
    self._lead_opening = bool(d.lead_valid and d.closing <= -C.OPEN_CLOSING_MS)   # v0.5, for _reversal_blocked

    # The gap being held, for the range-collapse trigger: the largest range to a valid lead over the last
    # CUTIN_WINDOW_S. Samples leave by age, so a lead that has been gone for the whole window leaves no reference
    # and a car arriving on an open road is not a collapse.
    hist = self._gap_hist
    if d.lead_valid:
      hist.append((inp.t, inp.lead_d_rel))
    while hist and (inp.t - hist[0][0]) > C.CUTIN_WINDOW_S:
      hist.popleft()
    d.gap_ref = max(g for _, g in hist) if hist else 0.

    d.would_conflict_sla = inp.sla_engaged
    d.would_conflict_scc = inp.scc_active

  def _log_lead_switch(self, inp: ShadowInputs, came_back: bool) -> None:
    """Log only (v0.4 rule), called on every valid-lead cycle. A lead switch is the lead coming back after
    LEAD_LOST_HOLD_S without one (the event that restarts the filters), or a step in the range: the median of the
    last LOG_LEAD_WINDOW_S against the median of the window before it, less what the mean relative speed explains
    over one window, by more than max(LOG_LEAD_JUMP_M, LOG_LEAD_JUMP_REL of the range). Negative: closer. A flicker
    shorter than the hold keeps the buffer, so the windows straddle it. After a step the buffer starts over, which
    counts one step once. v0.3 tested single cycles and counted the frame-to-frame range flicker of a lead in
    spray. The video cut-ins slid over 2 to 3 s, so this still counts track hand-overs, not every cut-in."""
    h = self._lead_hist
    w = C.LOG_LEAD_WINDOW_S
    jump = None
    if came_back:
      h.clear()
      jump = 0.
    while h and (inp.t - h[0][0]) > 2. * w:
      h.popleft()
    h.append((inp.t, inp.lead_d_rel, inp.lead_v_rel))
    if jump is None:
      recent = sorted(x[1] for x in h if (inp.t - x[0]) < w)
      before = sorted(x[1] for x in h if (inp.t - x[0]) >= w)
      if len(recent) >= C.LOG_LEAD_MIN_SAMPLES and len(before) >= C.LOG_LEAD_MIN_SAMPLES:
        d_now = recent[len(recent) // 2]
        v_rel = sum(x[2] for x in h) / len(h)
        unexplained = (d_now - before[len(before) // 2]) - v_rel * w
        if abs(unexplained) > max(C.LOG_LEAD_JUMP_M, C.LOG_LEAD_JUMP_REL * d_now):
          jump = unexplained
          h.clear()
    if jump is not None:
      self._lead_switch_count = (self._lead_switch_count + 1) & 0xFFFF
      self._lead_event_t = inp.t
      self._lead_jump_m = jump

  def _log_candidates(self, inp: ShadowInputs, d: ShadowDecision) -> int:
    """Log only (v0.4): RAW_SPEED_DROP and RAW_TIGHT_GAP, the two candidate coast triggers of
    docs/v0.4_recommendations.md section 5, as defined by the LOG_VDROP_* and LOG_TIGHT_* constants. Called once per
    engaged cycle from _coast_conditions. The result goes into rawConditions and nowhere else: no trigger, gate,
    persistence or target reads these bits or the two attributes kept here."""
    usable = d.lead_valid and d.time_gap <= C.COAST_TIME_GAP_MAX_S and inp.lead_prob >= C.COAST_PROB_MIN
    h = self._vdrop_hist
    if d.lead_valid:
      if self._vdrop_d_prev is not None:
        if abs((inp.lead_d_rel - self._vdrop_d_prev) - inp.lead_v_rel * inp.dt) >= C.LOG_LEAD_JUMP_M:
          h.clear()                                # another car: the window starts over
      if h and (inp.t - h[-1][0]) > C.LOG_VDROP_LEAD_GAP_S:
        h.clear()                                  # the lead was gone, or the policy was not engaged
      h.append((inp.t, d.v_lead_filt))
      self._vdrop_d_prev = inp.lead_d_rel
    else:
      self._vdrop_d_prev = None
    while h and (inp.t - h[0][0]) > C.LOG_VDROP_WINDOW_S:
      h.popleft()
    bits = 0
    if usable:
      not_faster = d.v_lead_filt <= inp.v_ego + C.COAST_LEAD_FASTER_MARGIN_MS
      if (not_faster and len(h) >= C.LOG_VDROP_MIN_SAMPLES and d.time_gap <= C.LOG_VDROP_TIME_GAP_S
          and (max(x[1] for x in h) - d.v_lead_filt) >= C.LOG_VDROP_MS):
        bits |= RAW_SPEED_DROP
      if d.time_gap <= C.LOG_TIGHT_TIME_GAP_S and d.closing >= C.LOG_TIGHT_CLOSING_MS:
        bits |= RAW_TIGHT_GAP
    return bits

  def _blinker_recent(self, inp: ShadowInputs, hold_s: float) -> bool:
    """The blinker is on, or went off less than hold_s ago (v0.5). A negative hold_s switches the rule that asks
    off. The blinker time is kept on every cycle, engaged or not, and forgotten on a clock jump."""
    return hold_s >= 0. and (inp.blinker_on or (inp.t - self._blinker_t) < hold_s)

  def _lead_slower_than_driver(self, inp: ShadowInputs, d: ShadowDecision, gap_mph: float) -> bool:
    """Cap enter and exit test on the slower-filtered lead speed (CAP_LEAD_FILTER_TAU_S). Route 1b at 445 to 456 s:
    with the 0.5 s filter a lead 2 to 4 mph under the set speed flipped the cap in and out every few seconds on a
    steady follow, because the vision lead speed wanders by about 3 mph, the width of the enter/exit band."""
    return d.lead_valid and (inp.v_driver - d.v_lead_cap) >= _mph(gap_mph)

  def _update_accel_hold(self, inp: ShadowInputs, d: ShadowDecision, engaged: bool) -> None:
    """Cap hold after a driver accel press (v0.3, design rule 3: a physical press redefines the target). The press
    is seen as the driver's set speed stepping up between two engaged cycles, so no button input is needed.
    Engaging or resuming is not a press: steps in the first CAP_ENGAGE_SETTLE_S of an engagement are ignored,
    because on the truck the set speed can reach carState a cycle or two after the engaged flag (v0.3 review
    finding 2). The hold ends when traffic has cleared once (a valid lead within CAP_EXIT_GAP_MPH of the set
    speed, or no valid lead for LEAD_LOST_HOLD_S) or CAP_ACCEL_HOLD_S after the last press, whichever comes first:
    every further press is a new request and starts the time limit again. The hold is not evaluated while
    disengaged, where only the time limit runs. Only cap entry is held (see _cap_enter): the early coast still
    answers a slowing lead.
    Shadow-mode note: v_driver is the real dash, which the shadow's own taps never move. A live build has to tell
    the driver's presses from its own taps before this detection can be used as it stands."""
    if not engaged:
      self._v_driver_prev = 0.
      self._engaged_t = None
      return
    if self._engaged_t is None:
      self._engaged_t = inp.t
    settled = (inp.t - self._engaged_t) >= C.CAP_ENGAGE_SETTLE_S
    if settled and self._v_driver_prev > 0. and inp.v_driver >= self._v_driver_prev + 0.5 * unit_ms(inp.is_metric):
      self._accel_hold = True
      self._accel_press_t = inp.t
      # log only: one press can arrive as two 1 km/h steps on consecutive cycles (3 of 744 steps on the 40 routes);
      # a step right after another one is the same press, so the counter equals the accel button presses
      if (inp.t - self._accel_step_t) > C.LOG_PRESS_MERGE_S:
        self._accel_press_count = (self._accel_press_count + 1) & 0xFFFF
      self._accel_step_t = inp.t
    self._v_driver_prev = inp.v_driver
    if self._accel_hold:
      cleared = d.lead_valid and not self._lead_slower_than_driver(inp, d, C.CAP_EXIT_GAP_MPH)
      lost = (not d.lead_valid) and (inp.t - self._lead_invalid_t) >= C.LEAD_LOST_HOLD_S
      if cleared or lost or (inp.t - self._accel_press_t) >= C.CAP_ACCEL_HOLD_S:
        self._accel_hold = False

  def _cap_wanted(self, inp: ShadowInputs, d: ShadowDecision) -> bool:
    """The cap entry test on the lead alone, before the accel hold."""
    return (d.lead_valid and d.time_gap <= C.CAP_TIME_GAP_MAX_S
            and self._lead_slower_than_driver(inp, d, C.CAP_ENTER_GAP_MPH))

  def _update_cap_wanted(self, inp: ShadowInputs, d: ShadowDecision) -> None:
    """Consecutive seconds the cap entry test on the lead has been true (v0.4). Runs once per cycle, engaged or not,
    and starts over on any cycle the test fails: one frame without a valid lead is a break. Unlike the coast
    triggers there is no dropout bridge, on purpose: the leads this is for flicker in and out at the edge of range
    (route 3c in rain), and a real lead that flickers only delays the cap."""
    if self._cap_wanted(inp, d):
      self._cap_wanted_s = min(self._cap_wanted_s + inp.dt, C.CAP_ENTER_HELD_MAX_S)
    else:
      self._cap_wanted_s = 0.
    d.cap_entry_held_s = self._cap_wanted_s

  def _cap_enter(self, inp: ShadowInputs, d: ShadowDecision) -> bool:
    """A cap may start: _cap_ready(), and the blinker is off and has been for CAP_BLINKER_HOLD_S (v0.5). The driver
    signalling is about to change lanes or has just done it, and a set speed that drops in the middle of that is
    unwelcome (route 65 at 1065 s on video). Only the start is held: _cap_stay() and the cap target do not read the
    blinker, so a running cap is left alone, and a cap that is still due starts when the hold is over. Both callers
    use this, the entry from idle or restore and the hand-over from a coast (which goes to restore instead)."""
    if self._blinker_recent(inp, C.CAP_BLINKER_HOLD_S):
      return False
    return self._cap_ready(inp, d)

  def _cap_ready(self, inp: ShadowInputs, d: ShadowDecision) -> bool:
    """The cap start test before the blinker rule: no accel hold, and the entry test on the lead has held for
    CAP_ENTER_PERSIST_S without a break (v0.4; v0.3 took one frame). At the hand-over from a coast the test has
    normally been true for seconds already."""
    if self._accel_hold:
      return False
    if self._cap_wanted_s < C.CAP_ENTER_PERSIST_S - 1e-9:
      return False
    return self._cap_wanted(inp, d)

  def _cap_gates(self, inp: ShadowInputs, d: ShadowDecision) -> int:
    """Log only: KG_* bits for the cap tests that fail this cycle. The hold bit is masked while disengaged, like
    capHoldActive (v0.3 fix-up review nit 4)."""
    m = KG_ACCEL_HOLD if (self._accel_hold and self._engaged_now) else 0
    if not d.lead_valid:
      return m | KG_NO_LEAD
    if d.time_gap > C.CAP_TIME_GAP_MAX_S:
      m |= KG_TIME_GAP
    if not self._lead_slower_than_driver(inp, d, C.CAP_ENTER_GAP_MPH):
      m |= KG_NOT_ENTER_GAP
    if not self._lead_slower_than_driver(inp, d, C.CAP_EXIT_GAP_MPH):
      m |= KG_CLEARED
    return m

  def _cap_stay(self, inp: ShadowInputs, d: ShadowDecision) -> bool:
    return (d.lead_valid and d.time_gap <= C.CAP_TIME_GAP_MAX_S
            and self._lead_slower_than_driver(inp, d, C.CAP_EXIT_GAP_MPH))

  def _coast_conditions(self, inp: ShadowInputs, d: ShadowDecision) -> tuple[bool, bool, bool, bool]:
    """The four raw coast conditions this cycle, before persistence: (lead decelerating, closing, predicted drop,
    range collapse). The closing threshold grows with ego speed because the same 1 m/s of camera-measured closing
    is routine gap regulation at 70 mph and an approaching slowdown at 35 mph."""
    d.closing_threshold = max(C.COAST_CLOSING_MIN_MS, C.COAST_CLOSING_REL * max(inp.v_ego, 0.))
    d.raw_conditions |= self._log_candidates(inp, d)   # log only (v0.4): bits 4 and 5, never returned from here
    # Graded by time gap (v0.3): a lead far ahead must be braking in earnest before the truck lifts for it. Near
    # leads keep the sensitive threshold; the closing trigger and the outer ceiling are the same at every gap.
    far = d.time_gap > C.COAST_FAR_TIME_GAP_S
    decel_min = C.COAST_FAR_LEAD_DECEL_MS2 if far else C.COAST_LEAD_DECEL_MS2
    d.lead_decel_threshold = decel_min
    if not d.lead_valid or d.time_gap > C.COAST_TIME_GAP_MAX_S:
      d.coast_gate_mask |= CG_TIME_GAP if d.lead_valid else CG_NO_LEAD
      return False, False, False, False
    # A lead that is still faster than the truck and merely easing off is not a reason to coast: the ego-minus-1
    # clamp would put the target well under the lead's speed (v0.2 review finding 3).
    not_faster = d.v_lead_filt <= inp.v_ego + C.COAST_LEAD_FASTER_MARGIN_MS
    decel = inp.lead_a <= -decel_min and inp.lead_prob >= C.COAST_PROB_MIN and not_faster
    closing = d.closing >= d.closing_threshold
    predicted = (d.v_lead_filt - d.v_lead_pred2) >= C.COAST_PRED_DROP_MS
    # Range collapse (v0.3): the range has fallen to CUTIN_GAP_RATIO of the gap that was being held, inside
    # CUTIN_WINDOW_S. That is a car cutting in (video events 12 to 14: 37 to 18 m, 25 to 11 m and 48 to 21 m in
    # about 2.5 s, stock braking one to two seconds later), which neither the lead's deceleration nor the filtered
    # closing speed shows in time. It is relative to the held gap on purpose: an absolute time-gap threshold fired
    # on route 19's steady 20 m follow at stock distance setting 0.
    cut_in = (C.CUTIN_GAP_RATIO > 0. and d.gap_ref > 0. and inp.lead_d_rel <= C.CUTIN_GAP_RATIO * d.gap_ref
              and d.time_gap <= C.CUTIN_TIME_GAP_MAX_S and d.closing >= C.CUTIN_CLOSING_MIN_MS
              and inp.lead_prob >= C.COAST_PROB_MIN)
    # Own lane change (v0.5): while the blinker is on, and for CUTIN_BLINKER_HOLD_S after, a range collapse is the
    # truck moving in behind another car, not a car cutting in, and the driver chose that gap. The condition is
    # dropped before persistence, so its accumulator sees nothing. The other three conditions are untouched.
    if cut_in and self._blinker_recent(inp, C.CUTIN_BLINKER_HOLD_S):
      cut_in = False
      d.raw_conditions |= RAW_CUTIN_BLINKER   # log only
    # log only: which of the tests above failed
    d.coast_gate_mask |= ((0 if not_faster else CG_LEAD_FASTER) | (CG_LOW_PROB if inp.lead_prob < C.COAST_PROB_MIN else 0)
                          | (0 if inp.lead_a <= -decel_min else CG_DECEL_UNDER) | (0 if closing else CG_CLOSING_UNDER)
                          | (0 if predicted else CG_PRED_UNDER) | (CG_FAR_THRESHOLD if far else 0))
    return decel, closing, predicted, cut_in

  def _coast_trigger(self, inp: ShadowInputs, d: ShadowDecision) -> tuple[Reason, Reason]:
    """(raw, gated): the first raw condition present this cycle, in precedence order, and the first one that has
    also met its persistence. Lead deceleration comes first: on the truck the vision relative speed flickers by
    several mph on a steady follow while the lead's filtered deceleration stays near zero (second drive batch,
    section 6 of results/drives/shadow_drives_2026-11-06.md), so closing is the secondary trigger and needs
    COAST_CLOSING_PERSIST_S of presence against COAST_PERSIST_S for the other two. Each condition keeps its own
    accumulator; a gap shorter than COAST_TRIGGER_DROPOUT_S (a lead flicker) does not reset it."""
    decel, closing, predicted, cut_in = self._coast_conditions(inp, d)
    d.cut_in = cut_in
    held = (self._decel_held.update(decel, inp.t, inp.dt),
            self._closing_held.update(closing, inp.t, inp.dt),
            self._pred_held.update(predicted, inp.t, inp.dt),
            self._cutin_held.update(cut_in, inp.t, inp.dt))
    d.trigger_held_s = 0.
    raw = gated = Reason.none
    for present, reason, held_s, need in ((decel, Reason.coastLeadDecel, held[0], C.COAST_PERSIST_S),
                                          (closing, Reason.coastClosing, held[1], C.COAST_CLOSING_PERSIST_S),
                                          (predicted, Reason.coastPredicted, held[2], C.COAST_PERSIST_S),
                                          (cut_in, Reason.coastCutIn, held[3], C.CUTIN_PERSIST_S)):
      if present:
        if raw == Reason.none:
          raw = reason
          d.trigger_held_s = held_s   # the held time of the condition named in rawTrigger (review finding 7)
        if held_s >= need:
          gated = reason
          break
    # log only
    d.decel_held_s, d.closing_held_s, d.pred_held_s, d.cutin_held_s = held
    d.raw_conditions |= ((RAW_DECEL if decel else 0) | (RAW_CLOSING if closing else 0)
                         | (RAW_PREDICTED if predicted else 0) | (RAW_CUT_IN if cut_in else 0))
    if raw != Reason.none and gated == Reason.none:
      d.coast_gate_mask |= CG_PERSISTENCE
    return raw, gated

  def _reversal_blocked(self, inp: ShadowInputs, direction: int) -> bool:
    """A move opposite to the last one must wait REVERSAL_DWELL_UP_S (up after down) or REVERSAL_DWELL_DOWN_S
    (down after up) since that move, whatever state made it. Same-direction moves are not affected.
    The opening rule (v0.5): inside trafficCap or restore, while the lead is valid and pulling away at
    OPEN_CLOSING_MS or more, an upward move waits only REVERSAL_DWELL_UP_OPEN_S. The long wait is there so a coast
    is not undone by a restore a second later while the traffic ahead is still slow; with the lead driving away
    it held the set speed down on an opening road (route 71 at 815 s). Tested on the cycle the move is asked for,
    so a lead that stops opening gets the long wait back. Downward moves and earlyCoast are not affected."""
    if self._move_dir == 0 or direction == self._move_dir:
      return False
    since = inp.t - self._move_t
    if direction > 0 and self._lead_opening and self.state in (State.trafficCap, State.restore):
      blocked = since < C.REVERSAL_DWELL_UP_OPEN_S
      if not blocked and since < C.REVERSAL_DWELL_UP_S:
        self._open_wait_used = True   # log only
      return blocked
    dwell = C.REVERSAL_DWELL_UP_S if direction > 0 else C.REVERSAL_DWELL_DOWN_S
    return since < dwell

  def _record_move(self, inp: ShadowInputs, v_from: float, v_to: float) -> None:
    if v_from > 0. and abs(v_to - v_from) >= 0.5 * unit_ms(inp.is_metric):
      self._move_dir = 1 if v_to > v_from else -1
      self._move_t = inp.t

  def _prev_target_is_live(self, inp: ShadowInputs) -> bool:
    """The previous state's target is a valid reference only while its last move is still inside a dwell window;
    after that (long idle, another road) the driver's set speed is the reference again."""
    return self._v_target_prev > 0. and (inp.t - self._move_t) < max(C.REVERSAL_DWELL_UP_S, C.REVERSAL_DWELL_DOWN_S)

  def _apply_target(self, inp: ShadowInputs, d: ShadowDecision, v_new: float, allow_up: bool = True,
                    hyst_mph: float | None = None) -> None:
    """Hysteresis-gated, dwell-limited move of self.v_target toward v_new. hyst_mph is the width of the hysteresis
    for this caller (the cap passes its own, wider one; None means CAP_HYST_MPH, read at call time). The first set in a new state is immediate,
    with one exception: an UPWARD first set that would undo the previous state's recent downward move is held at the
    previous target until REVERSAL_DWELL_UP_S has passed (a coast is never undone by an instant restore). A downward
    first set is never held: a coast after a restore is instant."""
    if self.v_target <= 0.:
      live = self._prev_target_is_live(inp)
      prev = self._v_target_prev if live else 0.
      if prev > 0. and v_new > prev and self._reversal_blocked(inp, +1):
        # Held, but where the virtual dash is now, not at the previous state's deeper target: leaving a coast or a
        # cap must never keep tapping down toward a target that state no longer wants (route 08 at 962 s: three more
        # decel taps and 4.8 s at 61 mph inside restore). Taps already in flight still land.
        v_virtual = (to_units(inp.v_cluster, inp.is_metric) + inp.virtual_offset_units) * unit_ms(inp.is_metric)
        self.v_target = min(max(prev, v_virtual), v_new)
        d.rate_limited = True
        d.move_block_mask |= MB_FIRST_SET_HELD
      else:
        # reference for the direction of this first move: the previous target while it is live, else the driver's
        # set speed, so a first coast or cap target below it counts as a downward move for the reversal dwell
        self._record_move(inp, prev if prev > 0. else inp.v_driver, v_new)
        self.v_target = v_new
      self._target_changed_t = inp.t
      return
    delta = v_new - self.v_target
    # a move of exactly the hysteresis width passes (the coast ramp makes them); the last step of a restore, back to
    # the driver's own set speed, is exempt so a shallow coast (route 08: 2 mph) can be undone at all
    hyst = _mph(C.CAP_HYST_MPH if hyst_mph is None else hyst_mph)
    if abs(delta) < hyst - 1e-6 and not (self.state == State.restore and v_new >= inp.v_driver - 1e-6):
      d.hysteresis_suppressed = True
      d.move_block_mask |= MB_HYSTERESIS
      return
    if delta > 0. and not allow_up:
      d.rate_limited = True
      d.move_block_mask |= MB_COAST_NO_UP
      return
    direction = 1 if delta > 0. else -1
    dwell = C.DWELL_UP_S if delta > 0. else C.DWELL_DOWN_S
    in_dwell = (inp.t - self._target_changed_t) < dwell
    in_reversal = self._reversal_blocked(inp, direction)
    if in_dwell:
      self._open_wait_used = False   # log only: the plain dwell still holds the move, the opening rule released nothing
    if in_dwell or in_reversal:
      d.rate_limited = True
      d.move_block_mask |= (MB_DWELL if in_dwell else 0) | (MB_REVERSAL if in_reversal else 0)
      return
    self._record_move(inp, self.v_target, v_new)
    self.v_target = v_new
    self._target_changed_t = inp.t

  def _floor_clamp(self, inp: ShadowInputs, d: ShadowDecision, v: float, upper: float) -> float:
    lo = floor_ms(inp.is_metric)
    v = min(v, upper)
    if v < lo:
      d.floor_blocked = True
      d.move_block_mask |= MB_FLOOR
      v = lo
    return v

  def _enter(self, state: State, reason: Reason, t: float, cause: ExitCause = ExitCause.none) -> None:
    if self.v_target > 0.:
      self._v_target_prev = self.v_target
      self._v_target_prev_state = self.state
    # log only: the episode that ends here (if one was running) and the one that starts
    if self.state in ACTIVE_STATES:
      self._last_exit_cause, self._last_exit_state = cause, self.state
      self._last_exit_t = t
    self._episode_id = (self._episode_id + 1) & 0xFFFF
    self._episode_t = t
    self._episode_entry_reason = reason
    self._episode_prev_state = self.state
    self.state, self.reason = state, reason
    self.v_target = 0.
    self._coast_v = None
    self._target_changed_t = -1e9
    self._cap_lost_cause = ExitCause.none   # log only
    if state == State.trafficCap:
      self._cap_hold_t = t

  # ----------------------------------------------------------------------------------- main
  def update(self, inp: ShadowInputs) -> ShadowDecision:
    d = ShadowDecision()
    d.v_driver_target = inp.v_driver
    self._check_time(inp.t)
    self._now = inp.t
    self._open_wait_used = False   # log only
    self._derive(inp, d)
    if inp.blinker_on:
      self._blinker_t = inp.t
    engaged = (inp.platform_ok and inp.param_on and inp.cruise_enabled
               and not inp.brake_pressed and not inp.cancel_pressed)   # none of the "disabled" gates below
    self._engaged_now = engaged   # log only
    self._brake_now = bool(inp.brake_pressed)   # log only
    self._update_accel_hold(inp, d, engaged)
    self._update_cap_wanted(inp, d)
    d.cap_gate_mask = self._cap_gates(inp, d)   # log only
    # log only (v0.5): no cap is running, the cap start test passes and the blinker is recent. Evaluated on every
    # engaged cycle whatever the state machine does next, so it is also set through a driver pause, a coast or under
    # the minimum speed, like bits 4 and 5. Only on an idle / leadNotSlower row or a restore row does it mean that the
    # blinker rule alone kept a cap out (v0.5 review finding 1).
    if (engaged and self.state != State.trafficCap and self._blinker_recent(inp, C.CAP_BLINKER_HOLD_S)
        and self._cap_ready(inp, d)):
      d.raw_conditions |= RAW_CAP_BLINKER

    # Gates that produce "disabled": the shadow holds no opinion and forgets its offset.
    if not inp.platform_ok:
      return self._set(d, State.disabled, Reason.notRamPlatform, inp.v_driver, reset=True)
    if not inp.param_on:
      return self._set(d, State.disabled, Reason.paramOff, inp.v_driver, reset=True)
    if not inp.cruise_enabled:
      return self._set(d, State.disabled, Reason.cruiseOff, inp.v_driver, reset=True)
    if inp.brake_pressed:
      # The DASM drops ACC on brake; treat as disabled with reset even if cruiseState lags a frame.
      return self._set(d, State.disabled, Reason.brakePressed, inp.v_driver, reset=True)
    if inp.cancel_pressed:
      return self._set(d, State.disabled, Reason.cancel, inp.v_driver, reset=True)

    # The coast conditions are watched on every engaged cycle, including a driver pause or a stretch under the
    # minimum speed, so that their persistence is warm the moment the policy may act again (v0.2; the v0.1 review
    # fix that let accumulated time lapse across a pause still holds through the dropout: a condition absent
    # during the pause is forgotten, one present throughout counts). No tap is ever planned in those states.
    raw_trigger, gated_trigger = self._coast_trigger(inp, d)
    d.raw_trigger = raw_trigger

    # Driver always wins. Gas pauses the shadow but keeps the offset (the pedal does not move the dash). A physical
    # cruise button redefines the target: whatever the dash reads after the driver's presses is what they want, so
    # the virtual offset is dropped (virtual = cluster) and nothing is restored afterwards. Drive 1 showed the
    # alternative: after Jeff tapped the set speed down 10 mph the shadow spent its first seconds back tapping it up.
    if inp.cruise_button_held or inp.cruise_button_released:
      self._button_t = inp.t
    if inp.gas_pressed:
      self._gas_released_t = inp.t
    gas_recent = inp.gas_pressed or (inp.t - self._gas_released_t) < C.PEDAL_RESUME_DELAY_S
    button_recent = inp.cruise_button_held or (inp.t - self._button_t) < C.DRIVER_PRESS_HOLDOFF_S
    d.driver_override_active = gas_recent or button_recent
    if button_recent:
      d.coast_gate_mask |= CG_DRIVER_PAUSE
      return self._set(d, State.pausedOverride, Reason.driverButton, inp.v_driver, allow=False, reset=True)
    if gas_recent:
      d.coast_gate_mask |= CG_DRIVER_PAUSE
      return self._set(d, State.pausedOverride, Reason.gasPressed, inp.v_driver, allow=False)

    if inp.standstill or inp.v_ego < _mph(C.V_MIN_ACTIVE_MPH):
      d.coast_gate_mask |= CG_BELOW_MIN_SPEED
      # No set-speed authority down here. Keep any offset so the restore can finish once speed returns.
      return self._set(d, State.idle, Reason.standstill if inp.standstill else Reason.belowMinSpeed,
                       inp.v_driver, allow=False, reset=(inp.virtual_offset_units == 0))

    # Persistence gate: entering earlyCoast needs the trigger's own persistence; staying in it does not.
    coast_reason = raw_trigger if self.state == State.earlyCoast else gated_trigger
    if coast_reason != Reason.none:
      self._closing_last_t = inp.t
    if self._cap_stay(inp, d):
      self._cap_hold_t = inp.t
      self._cap_lost_cause = ExitCause.none
    elif self.state == State.trafficCap:
      # log only: the lost timer is running. Its cause is taken on the cycle it starts, so a lead that was far for
      # most of LEAD_LOST_HOLD_S and absent on the last cycle is logged as far (v0.3 review finding 7).
      d.cap_gate_mask |= KG_LOST_TIMER
      if self._cap_lost_cause == ExitCause.none:
        self._cap_lost_cause = (ExitCause.capLeadFar if d.lead_far else ExitCause.capTimeGap if d.lead_valid
                                else ExitCause.capLeadAbsent)

    # ---- transitions (the ExitCause arguments are log only)
    if coast_reason != Reason.none and self.state != State.earlyCoast:
      cause = (ExitCause.capToCoast if self.state == State.trafficCap
               else ExitCause.restoreToCoast if self.state == State.restore else ExitCause.none)
      self._enter(State.earlyCoast, coast_reason, inp.t, cause)
    elif self.state == State.earlyCoast:
      if coast_reason != Reason.none:
        self.reason = coast_reason
      elif (inp.t - self._closing_last_t) >= C.COAST_EXIT_HOLD_S:
        if self._cap_enter(inp, d):
          self._enter(State.trafficCap, Reason.capping, inp.t, ExitCause.coastTriggerGoneToCap)
        else:
          self._enter(State.restore, Reason.restoring, inp.t, ExitCause.coastTriggerGoneToRestore)
    elif self.state == State.trafficCap:
      cleared = d.lead_valid and not self._lead_slower_than_driver(inp, d, C.CAP_EXIT_GAP_MPH)
      lost = (inp.t - self._cap_hold_t) >= C.LEAD_LOST_HOLD_S
      if cleared or lost:
        cause = (ExitCause.capLeadCleared if cleared
                 else self._cap_lost_cause if self._cap_lost_cause != ExitCause.none
                 else ExitCause.capLeadFar if d.lead_far else ExitCause.capTimeGap if d.lead_valid
                 else ExitCause.capLeadAbsent)
        self._enter(State.restore, Reason.restoring, inp.t, cause)
    elif self._cap_enter(inp, d):
      self._enter(State.trafficCap, Reason.capping, inp.t, ExitCause.restoreToCap)
    elif self.state == State.restore:
      pass
    elif inp.virtual_offset_units != 0:
      # Back from pause/idle with the virtual dash still displaced: finish the restore.
      self._enter(State.restore, Reason.restoring, inp.t)
    else:
      self.state = State.idle
      if d.lead_far:
        self.reason = Reason.leadFar
      elif d.lead_low_prob:
        self.reason = Reason.leadLowProb
      elif d.lead_valid:
        # capHold (v0.3): the lead passes the cap entry test and only the accel hold keeps the cap out
        self.reason = Reason.capHold if (self._accel_hold and self._cap_wanted(inp, d)) else Reason.leadNotSlower
      else:
        self.reason = Reason.noLead

    # ---- targets
    if self.state == State.trafficCap:
      if d.lead_valid:  # during a lead flicker inside LEAD_LOST_HOLD_S, hold the current target
        # The cap target follows the lead's speed through the 2 s cap filter, the same value the enter and exit
        # tests use; the truck's own speed is only a surge limit (set speed at most CAP_EGO_MARGIN_MPH above it).
        # v0.2 followed the lower of ego and lead: live, a truck held by its set speed never runs above it, so with
        # a hysteresis wider than the margin the target could not move up again (v0.3 recommendations section 5).
        v_by_lead = d.v_lead_cap + _mph(C.CAP_MARGIN_MPH)
        v_by_ego = inp.v_ego + _mph(C.CAP_EGO_MARGIN_MPH)
        v_follow = min(v_by_lead, v_by_ego)
        v_cap = self._floor_clamp(inp, d, v_follow, inp.v_driver)
        d.v_target_wanted = v_cap
        d.cap_gate_mask |= (KG_EGO_LIMIT if v_by_ego < v_by_lead else 0) | (KG_DRIVER_LIMIT if v_follow > inp.v_driver else 0)
        self._apply_target(inp, d, v_cap, hyst_mph=C.CAP_TARGET_HYST_MPH)
      elif self.v_target <= 0.:
        self.v_target = self._floor_clamp(inp, d, inp.v_ego + _mph(C.CAP_MARGIN_MPH), inp.v_driver)
    elif self.state == State.earlyCoast:
      # The coast starts COAST_DROP_MPH under the truck's own speed (enough for the DASM to lift off) and walks down at
      # COAST_DEEPEN_MPH_PER_S only while a trigger is present, never below COAST_DROP_MPH under the lead's speed. A
      # one-second blip therefore costs a couple of taps, not a drop to the lead's speed (route 08 at 962 s: 7 mph down
      # for a 1.2 s flicker). The truck slowing keeps the ramp under its current speed as well.
      v_under_ego = inp.v_ego - _mph(C.COAST_DROP_MPH)
      if self._coast_v is None:
        self._coast_v = v_under_ego
        if self._prev_target_is_live(inp) and self._v_target_prev_state in (State.trafficCap, State.restore):
          # entered from a cap (or a restore still inside its dwell): a coast never starts above that target. A coast
          # resumed after a gas dab or a stretch under the minimum speed starts the ramp over at ego minus
          # COAST_DROP_MPH; the previous coast's depth is not inherited (v0.2 review finding 2). Taps that already
          # landed stay where they are: _apply_target holds an upward first set at the virtual dash.
          self._coast_v = min(self._coast_v, self._v_target_prev)
      elif coast_reason != Reason.none:
        self._coast_v -= _mph(C.COAST_DEEPEN_MPH_PER_S) * inp.dt
      self._coast_v = min(self._coast_v, v_under_ego)
      v_lead_floor = min(d.v_lead_filt, d.v_lead_pred2) - _mph(C.COAST_DROP_MPH)
      v_coast = max(self._coast_v, v_lead_floor)
      upper = min(inp.v_driver, inp.v_ego - _mph(C.COAST_BELOW_EGO_MIN_MPH))
      d.v_target_wanted = self._floor_clamp(inp, d, v_coast, upper)
      self._apply_target(inp, d, d.v_target_wanted, allow_up=False)
      # The hysteresis step must not leave the target above the slowing truck: a coast target at or above the
      # current speed gives the DASM nothing to coast toward, so it follows ego down without a dwell.
      # By design (v0.2 review finding 4): this clamp bypasses the hysteresis and both dwells, so under a hard lead
      # brake the target follows ego down in 1 mph steps (still rate-capped by the scheduler, and the same taps per
      # mph as a deeper target), and each step refreshes the move time, so the restore afterwards waits
      # REVERSAL_DWELL_UP_S from the moment the truck stops slowing. That is the intended surge guard: the set speed
      # must never sit above a truck that stock is still braking.
      v_cap = self._floor_clamp(inp, d, upper, upper)
      if self.v_target > v_cap:
        self.v_target = v_cap
        self._target_changed_t = inp.t
        self._move_dir, self._move_t = -1, inp.t   # a downward move for the reversal dwell, whatever its size
    elif self.state == State.restore:
      virtual_units = to_units(inp.v_cluster, inp.is_metric) + inp.virtual_offset_units
      if inp.virtual_offset_units == 0 or virtual_units == to_units(inp.v_driver, inp.is_metric):
        return self._set(d, State.idle, Reason.restoreComplete, inp.v_driver, allow=False, reset=True)
      # Restore raises the set speed in RESTORE_MARGIN_MPH steps above the truck's current speed. By design (v0.2
      # review finding 10): when the truck has slowed more than that margin under the virtual dash before the coast
      # ended, the first restore target is under the dash and the restore begins with decel taps. That is the surge
      # rule (set minus ego under about 6 mph while recovering) and is better than v0.1, which tapped to the coast's
      # own target; the dash is not held where it was.
      v_restore = self._floor_clamp(inp, d, inp.v_ego + _mph(C.RESTORE_MARGIN_MPH), inp.v_driver)
      d.v_target_wanted = v_restore
      self._apply_target(inp, d, v_restore)
    else:
      return self._set(d, State.idle, self.reason, inp.v_driver, allow=False, reset=(inp.virtual_offset_units == 0))

    # In an actuating build the planner's min() would hand ICBM a lower SLA/SCC target instead of ours.
    d.yield_to_lower_source = (not inp.lp_source_is_cruise) and inp.lp_v_target < self.v_target
    if d.yield_to_lower_source:
      d.move_block_mask |= MB_YIELD
    reason = Reason.yieldLowerSource if d.yield_to_lower_source else self.reason
    return self._set(d, self.state, reason, self.v_target, allow=not d.yield_to_lower_source)

  def _set(self, d: ShadowDecision, state: State, reason: Reason, v_target: float,
           allow: bool = True, reset: bool = False) -> ShadowDecision:
    if state not in ACTIVE_STATES:
      if self.state in ACTIVE_STATES:   # log only: an episode ends here
        cause = _EXIT_BY_REASON.get(reason, ExitCause.none)
        if self._brake_now and cause in _BRAKE_RELABELS:
          cause = ExitCause.driverBrake   # the brake came with cruise off or cancel on the same cycle (v0.4)
        self._last_exit_cause = cause
        self._last_exit_state = self.state
        self._last_exit_t = self._now
      if reset:
        # offset forgotten (disengage, cancel, driver button, restore complete): the shadow's own move history goes
        # with it, so the next active state starts from the driver's set speed, not from a stale coast target
        self._v_target_prev = 0.
        self._v_target_prev_state = State.disabled
        self._move_dir = 0
      elif self.v_target > 0.:
        self._v_target_prev = self.v_target
        self._v_target_prev_state = self.state
      self.state, self.reason = state, reason
      self.v_target = 0.
    d.state = state
    d.reason = reason
    d.v_shadow_target = v_target
    d.allow_taps = allow and state in ACTIVE_STATES
    d.allow_accel_taps = state != State.earlyCoast
    d.reset_offset = reset
    self._fill_log(d)
    return d

  def _fill_log(self, d: ShadowDecision) -> None:
    """Log-only outputs that come from the policy's own state (v0.3 logging). Called once per update, last."""
    t = self._now
    if self._open_wait_used:
      d.move_block_mask |= MB_OPEN_WAIT
    d.episode_id = self._episode_id
    d.episode_age_s = max(0., t - self._episode_t) if d.state in ACTIVE_STATES else 0.
    d.episode_entry_reason = self._episode_entry_reason
    d.episode_prev_state = self._episode_prev_state
    # v0.4: on the truck a brake press that ends an episode shows up as cruise off, the brake switch or cancel,
    # whichever signal is first. A brake inside LOG_BRAKE_EXIT_S of an exit logged as cruiseOff or cancel names it.
    if (self._brake_now and self._last_exit_cause in _BRAKE_RELABELS
        and 0. <= (t - self._last_exit_t) <= C.LOG_BRAKE_EXIT_S):
      self._last_exit_cause = ExitCause.driverBrake
    d.last_exit_cause = self._last_exit_cause
    d.last_exit_state = self._last_exit_state
    # The latch itself outlives a disengagement on purpose (only its time limit runs there, and clearing it would
    # change what the cap does after a re-engagement), so the two log fields are masked instead: a row logged while
    # disengaged never shows a hold (v0.3 review finding 8).
    d.cap_hold_active = self._accel_hold and self._engaged_now
    d.cap_hold_remaining_s = (min(C.CAP_ACCEL_HOLD_S, max(0., C.CAP_ACCEL_HOLD_S - (t - self._accel_press_t)))
                              if d.cap_hold_active else 0.)
    d.driver_accel_press_count = self._accel_press_count
    d.lead_switch_count = self._lead_switch_count
    d.lead_age_s = min(max(0., t - self._lead_event_t), C.LOG_LEAD_AGE_MAX_S)
    d.lead_jump_m = self._lead_jump_m
