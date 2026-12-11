"""
Live traffic cap, the controller (stage 1 of the tap path in docs/live_cap_design.md section 3). Runs in plannerd
inside the guarded ram_shadow hook, only when the arming file armed it at process start.

It keeps D (the set speed the driver last chose), runs the live policy, evaluates the two envelopes, attributes
every change of the dash set speed, and asks for at most one tap at a time by raising a sequence number in
longitudinalPlanSP.ramShadow. It sends nothing. It holds no handle to anything that can reach CAN, and whether a
request becomes button frames is decided by the bridge in card under its own limits (live_bridge.py).

LiveCore is pure: one LiveInputs in, one LiveOutput out, no openpilot runtime import, so the unit tests and the
closed-loop simulator run the same code the truck would. shadow.py gathers the inputs and writes the output.

Design rules restated where the code depends on them:
  - Taps down need the whole cap envelope (4.3). Taps up need the restore envelope only (4.2).
  - The live restore never taps down, and is paced by the truck's speed (6).
  - One dash change confirms exactly one tap. A tap with no matching change inside its own window (1.0 s down,
    2.0 s up) is a missed tap. Two in a row are a hard latch.
  - A change nobody asked for never moves D. It stops the taps for the engagement (5).
  - No failure path sends a corrective tap (10).
  - A truck speed that is not a finite number is carState not valid: no tap in that cycle, nothing raised (4.2).
"""
import copy
import math
from collections import deque
from dataclasses import dataclass, field, replace

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_policy import LivePolicy
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import (ShadowInputs, ShadowDecision, State, to_units,
                                                                            KG_EGO_LIMIT)

MPH = C.MPH_TO_MS

# liveState
(LS_OFF, LS_DISARMED, LS_WAITING, LS_CAPPING, LS_RESTORING, LS_CAP_OUT, LS_PAUSED, LS_LOCKOUT, LS_ENG_STOPPED,
 LS_HARD_LATCHED, LS_TEST, LS_TEST_DONE) = range(12)
# liveStopKind (section 10)
SK_NONE, SK_PAUSE, SK_CAP_OUT, SK_ENGAGEMENT, SK_HARD_LATCH, SK_DISARMED = range(6)
# liveStopCause
(SC_NONE, SC_TWO_MISSED, SC_MISREAD, SC_DASH_ABOVE_D, SC_UNKNOWN_TWICE, SC_UNKNOWN_CHANGE, SC_ACC_DROP_AFTER_TAP,
 SC_ACC_DROP, SC_ACC_FAULT_AFTER_TAP, SC_ICBM_ON, SC_EXCEPTION, SC_BUDGET, SC_BUDGET_DRIVE, SC_PLANNER_GAP, SC_DISARM,
 SC_TEST_DRIVER, SC_TEST_MISSED, SC_TEST_END_WRONG, SC_METRIC, SC_BUTTON, SC_GAS, SC_UP_UNANSWERED,
 SC_DOWN_IGNORED_DRIVE, SC_UP_UNANSWERED_DRIVE) = range(24)
# liveTapPurpose
TP_NONE, TP_CAP, TP_RESTORE, TP_WATCHDOG, TP_TEST, TP_CAP_WATCHDOG = range(6)

# liveRestoreEnvMask: one bit per failing row of section 4.2 (plus the rows every tap shares)
(RE_ACC, RE_BUTTON, RE_BRAKE, RE_GAS, RE_NOT_BELOW_D, RE_CARSTATE, RE_AGE, RE_STOPPED, RE_IN_FLIGHT, RE_SETTLE,
 RE_LOW_SPEED) = (1 << i for i in range(11))
# liveCapEnvMask: one bit per failing row of section 4.3
(CE_RESTORE_ROWS, CE_AGE, CE_BAND, CE_D_MIN, CE_LEAD_CONT, CE_LOCKOUT, CE_BLINKER, CE_SOURCE, CE_INPUTS, CE_FLOOR, CE_OFFSET,
 CE_BUDGET, CE_GAS, CE_EGO_FLOOR, CE_NO_CAP) = (1 << i for i in range(15))


@dataclass
class LiveInputs:
  """One planner cycle. base holds the shadow's sanitized inputs with the REAL dash; dash is that in whole mph."""
  t: float
  base: ShadowInputs
  dash: int = 0
  armed: bool = False                # the arming object's present answer
  word: int = L.ARM_NONE
  cruise_available: bool = True
  acc_faulted: bool = False
  non_adaptive: bool = False
  sp_enabled: bool = True            # carControl.enabled
  cc_cancel: bool = False            # carControl.cruiseControl.cancel
  cc_resume: bool = False
  speed_button: bool = False         # physical accel, decel, set or resume: held, or released since the last cycle
  cancel_button: bool = False        # physical cancel
  cs_ok: bool = True                 # carState alive, valid and younger than LIVE_INPUT_MAX_AGE_S
  rs_ok: bool = True                 # radarState, the same
  md_ok: bool = True                 # modelV2, the same
  inputs_clamped: int = 0
  icbm_on: bool = False              # ICBM param on, or selfdrived asking for a button itself
  dash_t: float | None = None        # card's clock, s: logMonoTime of the carState this cycle read the dash from. None
                                     # (the route simulator, which has no such stamp): a nominal clock, cycles times 0.05 s


@dataclass
class LiveOutput:
  armed: bool = False
  word: int = L.ARM_NONE
  session_id: int = 0
  tap_seq: int = 0
  tap_dir: int = 0
  tap_purpose: int = TP_NONE
  tap_dash: int = 0
  requested_now: bool = False        # a request was raised on this cycle (not logged; tests and the simulator)
  state: int = LS_OFF
  stop_kind: int = SK_NONE
  stop_cause: int = SC_NONE
  cap_env_mask: int = 0
  restore_env_mask: int = 0
  dash: int = 0
  d: int = 0                         # D, 0 while unknown
  chosen: int = 0                    # the last number the driver chose (kept across the stops that forget D)
  t_live: int = 0                    # live cap target T, 0 outside a cap
  policy_state: int = 0
  policy_target: int = 0
  taps_requested: int = 0
  taps_confirmed: int = 0
  taps_late: int = 0
  taps_missed: int = 0
  last_latency_ms: int = 0
  unknown_changes: int = 0
  budget_used: int = 0
  reversals: int = 0
  budget_stops: int = 0
  lockout_left_s: float = 0.
  low_no_cap_s: float = 0.
  wd_near: int = 0
  wd_lead: int = 0
  wd_cap: int = 0
  message: bool = False              # publish the screen event on this cycle
  test_step: int = 0
  cap_active: bool = False
  decision: ShadowDecision = field(default_factory=ShadowDecision)


class _Tap:
  __slots__ = ("t", "dir", "dash", "purpose", "idx", "missed")

  def __init__(self, t, direction, dash, purpose, idx):
    self.t, self.dir, self.dash, self.purpose, self.idx = t, direction, dash, purpose, idx
    self.missed = False             # its own window passed with no change; kept until LIVE_TAP_EXPIRE_S for a late landing


class LiveCore:
  def __init__(self, session_id: int = 1, word: int = L.ARM_ONCE):
    self.session_id = int(session_id) & 0xFFFFFFFF or 1
    self.word = word
    self.policy = LivePolicy()
    self.seq = 0
    self.req_dir = 0
    self.req_purpose = TP_NONE
    self.req_dash = 0
    self._t_prev = None
    # engagement
    self.eng = False
    self.eng_t = -1e9
    self.D = None
    self.chosen = 0
    self.eng_stopped = False
    self._drop = None               # (t, dash_low, since_tap_s) of an ACC drop whose cause is not settled yet
    self._fault_prev = False
    self._up_unanswered = 0         # accel taps of this engagement written off without ever being seen to land (review S2)
    self._down_unanswered = 0       # the same for decel taps (review F1)
    self._down_t = []               # request time of every decel tap not seen to land, waiting or written off, oldest
                                    # first. A landing takes the OLDEST entry off (the bridge keeps its list the same
                                    # way), so len() is always the count _unconfirmed_down() gives. For review S1
    self.down_released = 0          # written-off decel taps released from the count in this drive (review S1)
    self.up_unanswered_stops = 0    # stops for an unanswered accel tap in this drive (review N7)
    # dash reading
    self._dash_raw = None
    self._dash_same = 0
    self._dash_chg_t = 0.           # card's clock at the first cycle that read the present dash value (review F3)
    self._cycles = 0
    self._dash_ref = None           # last settled value that has been classified
    self._retake_d = False
    # driver timers
    self.btn_t = -1e9
    self.gas_t = -1e9
    self.blink_t = -1e9
    self.brake_t = -1e9
    self.cancel_t = -1e9
    # envelope timers
    self._t55 = None
    self.band = False
    self._lead_bad_t = -1e9
    self._lead_valid_prev = False
    self._inputs_bad_t = None
    # taps
    self.pending = []               # unconfirmed taps, oldest first
    self._outcome = {}              # request number -> landed (True) or missed (False), the last few taps
    self.last_tap_t = -1e9
    self.last_down_t = -1e9
    self.last_up_t = -1e9
    self.cap_taps = deque()         # (t, dir) of cap taps, for the budget
    self.cap_out_until = -1e9
    self.budget_stops = 0
    self.cap_off_drive = False
    self.hard_latch = SC_NONE
    self.stop_cause = SC_NONE
    self.unknown_n = 0
    self._below_t = None
    self._wd_tap_t = -1e9
    self._capT_below_t = None
    self._wd91_t = -1e9
    self._low_no_cap_s = 0.
    # message
    self._msg_until = -1e9
    self._msg_next_eng = False
    self._disarm_handled = False
    # counters
    self.n_req = self.n_conf = self.n_late = self.n_miss = 0
    self.last_latency_ms = 0
    self.wd_near = self.wd_lead = self.wd_cap = 0
    # tap test
    self.test_i = 0
    self.test_started = False
    self.test_done = False
    self._test_steady_t = None
    self._test_next_t = None
    self._test_start_dash = 0

  # ------------------------------------------------------------------------------------------ small helpers
  def _message(self, t: float, again_next_engagement: bool = True) -> None:
    self._msg_until = t + L.LIVE_MESSAGE_S
    if again_next_engagement:
      self._msg_next_eng = True

  def _latch(self, t: float, cause: int) -> None:
    """Hard latch: no taps of any kind for the rest of the drive, and the message (section 10)."""
    if self.hard_latch == SC_NONE:
      self.hard_latch = cause
      self.stop_cause = cause
      self._forget_taps()
      self._message(t)

  def _forget_taps(self) -> None:
    """Taps in flight are nobody's business any more (the driver pressed, the engagement ended, a latch)."""
    self.pending.clear()
    self._outcome.clear()
    self._up_unanswered = 0
    self._down_unanswered = 0
    self._down_t = []

  def _resolve(self, t: float, tap, landed: bool) -> None:
    """One tap's result. Misses are judged in the order the taps were sent, not in the order their results became
    known: a tap that lands does not hide a missed tap sent just before it (pre-work point 5)."""
    self._outcome[tap.idx] = landed
    for k in [k for k in self._outcome if k < tap.idx - 8]:
      del self._outcome[k]
    if landed:
      return
    self.n_miss += 1
    if self.word == L.ARM_TEST:
      self._latch(t, SC_TEST_MISSED)        # the tap test stops on the first tap that does not show
      return
    run, k = 1, tap.idx - 1
    while self._outcome.get(k) is False:
      run, k = run + 1, k - 1
    k = tap.idx + 1
    while self._outcome.get(k) is False:
      run, k = run + 1, k + 1
    if run >= L.LIVE_MISSES_IN_A_ROW:
      self._latch(t, SC_TWO_MISSED)

  def latch_exception(self, t: float) -> None:
    self._latch(t, SC_EXCEPTION)

  def _n_inflight(self, t: float) -> int:
    return sum(p.dir for p in self.pending if not p.missed)

  def _unconfirmed_up(self) -> int:
    """Accel taps not seen to land: those still waiting, and those written off earlier in this engagement. The
    bridge counts its own the same way against R, with no time limit (review S2), and this side must never count
    fewer, or it would ask for a tap the bridge refuses."""
    return sum(1 for p in self.pending if p.dir > 0) + self._up_unanswered

  def _unconfirmed_down(self) -> int:
    """Decel taps not seen to land, counted the same way (review F1). The bridge holds each of its own against the
    offset and floor rows as if it had landed, so this side does too and never asks for the tap the bridge would
    refuse. Nothing has to stop for it: a tap down is never owed, the cap is only shallower by the count. The
    written-off ones are released again in update() once the dash is settled back at D (review S1)."""
    return sum(1 for p in self.pending if p.dir < 0) + self._down_unanswered

  # ------------------------------------------------------------------------------------------ dash attribution
  def _dash_change(self, t: float, li: LiveInputs, delta: int, btn_recent: bool) -> None:
    dash = li.dash
    if btn_recent:
      # the driver: whatever the dash shows when he stops is the new D, in both directions (section 5)
      self.D = dash
      self.chosen = dash
      self._forget_taps()
      return
    sign = 1 if delta > 0 else -1
    # One change confirms exactly one tap: the tap in that direction that is still inside its own window (the tap in
    # flight), else the oldest one already counted as missed (an earlier tap landing late, inside LIVE_TAP_EXPIRE_S)
    same = [p for p in self.pending if p.dir == sign]
    fresh = [p for p in same if not p.missed]
    cand = fresh[-1] if fresh else (same[0] if same else None)
    if abs(delta) == 1 and cand is not None:
      self.pending.remove(cand)
      if sign < 0 and self._down_t:
        self._down_t.pop(0)           # the oldest entry, whichever tap it was (see _down_t)
      self.n_conf += 1
      if cand.missed:
        self.n_late += 1              # it landed after all: the count is put right, a latch it caused stays
        self.n_miss -= 1
      self._resolve(t, cand, True)
      self.last_latency_ms = int(max(0., min(65535., (t - cand.t) * 1000.)))
    elif (t - self.last_tap_t) <= L.LIVE_TAP_EXPIRE_S + 0.2:
      # more than 1 mph for one tap, a second change for a tap that already landed, or the wrong way
      self._latch(t, SC_MISREAD)
    else:
      # nobody asked for this change: no taps for the rest of this engagement, D is not moved (R3)
      self.unknown_n += 1
      self.eng_stopped = True
      self.stop_cause = SC_UNKNOWN_CHANGE
      self._forget_taps()
      if self.unknown_n >= L.LIVE_UNKNOWN_LATCH_N:
        self._latch(t, SC_UNKNOWN_TWICE)
      elif self.D is not None and dash < self.D:
        self._message(t)
    if self.D is not None and dash > self.D and self.hard_latch == SC_NONE:
      self._latch(t, SC_DASH_ABOVE_D)   # above the driver's number with no press of his: a misread accel tap

  # ------------------------------------------------------------------------------------------ main
  def update(self, li: LiveInputs) -> LiveOutput:
    out = LiveOutput(armed=bool(li.armed), word=self.word, session_id=self.session_id, dash=li.dash)
    b = li.base
    speed_ok = math.isfinite(b.v_ego)
    if not speed_ok:
      # Review N9. The core refuses such a speed itself (it raised on it; only shadow.py's sanitizer and the hook's
      # catch-all stood in front). Read as carState not valid, the row both envelopes share: no dash change is
      # classified and no tap of either kind is asked for in this cycle. The speed is taken as 0 for the rest of the
      # cycle, which ends the speed band, so a cap also waits LIVE_BAND_ENTER_S again once the speed is back.
      b = copy.copy(b)
      b.v_ego = 0.
      li = replace(li, base=b, cs_ok=False)
    t = li.t
    gap = C.DT_PLANNER if self._t_prev is None else (t - self._t_prev)
    self._t_prev = t
    bad_cycle = gap > L.LIVE_PLANNER_GAP_S or gap < -1e-6
    ego = b.v_ego * C.MS_TO_MPH
    dash = int(li.dash)

    # ---- timers the driver sets
    if li.speed_button:
      self.btn_t = t
      self._retake_d = True
    if b.gas_pressed:
      self.gas_t = t
    if b.blinker_on:
      self.blink_t = t
    if b.brake_pressed:
      self.brake_t = t
    if li.cancel_button:
      self.cancel_t = t
    btn_recent = li.speed_button or (t - self.btn_t) <= L.LIVE_BUTTON_QUIET_S

    # ---- things that end everything for the drive
    if li.icbm_on:
      self._latch(t, SC_ICBM_ON)
    metric = bool(b.is_metric)
    if not li.armed and not self._disarm_handled:
      # armed at start, disarmed now (a keep file removed, or the kill file seen by this process)
      self._disarm_handled = True
      self.stop_cause = SC_DISARM
      self._forget_taps()
      if self.eng and self.D is not None and dash < self.D:
        self._message(t)

    # ---- engagement edges
    eng = bool(b.cruise_enabled and not b.brake_pressed)
    if eng and not self.eng:
      self.eng_t = t
      self.D = None
      self.eng_stopped = False
      if self.hard_latch == SC_NONE and self.stop_cause in (SC_UNKNOWN_CHANGE, SC_ACC_DROP, SC_UP_UNANSWERED):
        self.stop_cause = SC_NONE
      self._forget_taps()
      self._dash_ref = None
      self._below_t = None
      self._capT_below_t = None
      if self._drop is not None:
        # engaged again before the drop was judged (review nit N1): judge it now, on what is known
        t_drop, low, since_tap = self._drop
        self._drop = None
        if not ((self.brake_t >= t_drop - L.LIVE_DRIVER_DROP_S) or (self.cancel_t >= t_drop - L.LIVE_DRIVER_DROP_S)):
          if since_tap <= L.LIVE_DROP_AFTER_TAP_S:
            self._latch(t, SC_ACC_DROP_AFTER_TAP)
          elif low:
            self._message(t)
      self._retake_d = False
      if self._msg_next_eng:
        self._msg_next_eng = False
        self._message(t, again_next_engagement=False)   # the guaranteed showing
    if self.eng and not eng:
      since_tap = t - self.last_tap_t
      low = self.D is not None and dash < self.D
      if self.test_started and not self.test_done:
        self._latch(t, SC_TEST_DRIVER)                # any ACC drop ends the tap test (section 14)
      elif self.D is not None and (low or since_tap <= L.LIVE_DROP_AFTER_TAP_S):
        self._drop = (t, low, since_tap)              # whose doing it was is settled below, when the brake had time to show
      self.D = None
      self._forget_taps()
    self.eng = eng
    if self._drop is not None:
      t_drop, low, since_tap = self._drop
      driver = ((self.brake_t >= t_drop - L.LIVE_DRIVER_DROP_S) or (self.cancel_t >= t_drop - L.LIVE_DRIVER_DROP_S))
      if driver:
        self._drop = None
      elif (t - t_drop) >= C.LOG_BRAKE_EXIT_S:
        self._drop = None
        if since_tap <= L.LIVE_DROP_AFTER_TAP_S:
          self._latch(t, SC_ACC_DROP_AFTER_TAP)
        elif low:
          self.stop_cause = SC_ACC_DROP
          self._message(t)
    if li.acc_faulted and not self._fault_prev and (t - self.last_tap_t) <= L.LIVE_DROP_AFTER_TAP_S:
      self._latch(t, SC_ACC_FAULT_AFTER_TAP)
    self._fault_prev = bool(li.acc_faulted)
    age = (t - self.eng_t) if eng else 0.

    # ---- the dash, settled, and whose change it was
    self._cycles += 1
    card_t = self._cycles * C.DT_PLANNER if li.dash_t is None else float(li.dash_t)
    if dash == self._dash_raw:
      self._dash_same = min(self._dash_same + 1, 1000)
    else:
      self._dash_raw, self._dash_same, self._dash_chg_t = dash, 1, card_t
    settled = self._dash_same >= L.LIVE_DASH_SETTLE_CYCLES and li.cs_ok and dash > 0
    if eng and settled:
      if self.D is None:
        if age >= L.LIVE_ENGAGE_SETTLE_S:
          self.D = dash
          self.chosen = dash
          self._dash_ref = dash
      else:
        if self._dash_ref is not None and dash != self._dash_ref:
          self._dash_change(t, li, dash - self._dash_ref, btn_recent)
        self._dash_ref = dash
        if self._retake_d and not btn_recent:
          # 1.5 s after his last press: D is what the dash shows now (the same rule the bridge keeps R by)
          self._retake_d = False
          if (self.eng_stopped and self.stop_cause in (SC_UP_UNANSWERED, SC_UP_UNANSWERED_DRIVE)
              and self.hard_latch == SC_NONE):
            # Review F2: his own press ends this one kind of stop (design section 6, exit table: "Jeff's press or the
            # next engagement starts clean"). The number on the dash is his now, so there is nothing left to restore
            # and no unanswered tap left to count; the bridge takes R and empties its own counts at the same press and
            # was never stopped by this. Every other stop of an engagement, and every hard latch, stays as it is. The
            # second showing of the message at the next engagement is dropped with it: it would say the cap is off.
            # Review N7: after the third such stop of the drive the press still ends the stop of the engagement, but
            # the cap stays off for the drive (cap_off_drive), the cause stays in the log, and so does the second
            # showing, which is then true.
            self.eng_stopped = False
            if self.stop_cause == SC_UP_UNANSWERED:
              self.stop_cause = SC_NONE
              self._msg_next_eng = False
          if self.hard_latch == SC_NONE and not self.eng_stopped:
            self.D = dash
            self.chosen = dash
            self._up_unanswered = 0     # the number is his again: the bridge takes R and empties its own counts here too
            self._down_unanswered = 0
            self._down_t = [p.t for p in self.pending if p.dir < 0]
    D = self.D

    # ---- missed taps
    # A tap is missed when its own confirmation window has passed with no matching change (the classification of a
    # change comes LIVE_DASH_SETTLE_CYCLES after the change, hence the slack). It stays known until LIVE_TAP_EXPIRE_S
    # so that a late landing is read as that tap and not as a change nobody asked for.
    slack = C.DT_PLANNER * (L.LIVE_DASH_SETTLE_CYCLES + 1)
    for p in list(self.pending):
      if not p.missed and (t - p.t) > (L.LIVE_CONFIRM_DOWN_S if p.dir < 0 else L.LIVE_CONFIRM_UP_S) + slack:
        p.missed = True
        self._resolve(t, p, False)
      if p in self.pending and (t - p.t) > L.LIVE_TAP_EXPIRE_S + slack:
        self.pending.remove(p)
        if p.dir > 0:
          self._up_unanswered += 1    # never seen to land: it keeps counting against D (see _unconfirmed_up)
        else:
          self._down_unanswered += 1  # ... and against the offset and the floor (see _unconfirmed_down)

    # ---- review S1: written-off decel taps are released, oldest first, once the dash is settled back at D
    # A decel tap the module never answered would otherwise count against the offset and the floor until the driver
    # presses a button or engages again, and one ignored tap now and then makes the cap fade out in silence. A tap is
    # released when it was asked for LIVE_DOWN_RELEASE_AGE_S ago or more and the dash has read D, unchanged, with no
    # tap asked for and none waiting, for LIVE_DOWN_RELEASE_QUIET_S. Both numbers are above the bridge's
    # (BR_DOWN_RELEASE_*), and the bridge times its own from the tap's first frame, which comes after the request:
    # the bridge has always released first. A released tap that lands after all is a change nobody asked for and
    # stops the engagement (section 5). At most LIVE_DOWN_RELEASE_MAX_DRIVE are released in a drive; one more turns
    # the cap off for the drive with the message, because nothing here goes on tapping at a unit that ignores taps.
    if (self._down_unanswered > 0 and self._down_t and eng and D is not None and settled and dash == D and not self.pending
        and not btn_recent and not bad_cycle and li.armed and self.hard_latch == SC_NONE and not self.eng_stopped
        and (card_t - self._dash_chg_t) >= L.LIVE_DOWN_RELEASE_QUIET_S and (t - self.last_tap_t) >= L.LIVE_DOWN_RELEASE_QUIET_S):
      while self._down_unanswered > 0 and self._down_t and (t - self._down_t[0]) >= L.LIVE_DOWN_RELEASE_AGE_S:
        if self.down_released >= L.LIVE_DOWN_RELEASE_MAX_DRIVE:
          if not self.cap_off_drive:
            self.cap_off_drive = True
            self.stop_cause = SC_DOWN_IGNORED_DRIVE
            self._message(t, again_next_engagement=False)
          break
        self._down_t.pop(0)
        self._down_unanswered -= 1
        self.down_released += 1

    # ---- a planner cycle that came late, or a clock that jumped: no request, cap taps out for a full window
    if bad_cycle and eng:
      self.cap_out_until = max(self.cap_out_until, t + L.LIVE_BUDGET_OUT_S)

    # ---- envelopes
    n_in = self._n_inflight(t)
    if not eng or ego < L.LIVE_BAND_LEAVE_MPH:
      self.band = False
    if eng and ego >= L.LIVE_BAND_ENTER_MPH:
      self._t55 = t if self._t55 is None else self._t55
      if (t - self._t55) >= L.LIVE_BAND_ENTER_S:
        self.band = True
    else:
      self._t55 = None
    if not self._lead_valid_prev:
      self._lead_bad_t = t
    inputs_ok = bool(li.rs_ok and li.md_ok and li.inputs_clamped == 0)
    if inputs_ok:
      self._inputs_bad_t = None
    elif self._inputs_bad_t is None:
      self._inputs_bad_t = t
    inputs_out = self._inputs_bad_t is not None and (t - self._inputs_bad_t) > L.LIVE_INPUT_BAD_CAP_OUT_S
    stopped = (self.hard_latch != SC_NONE or self.eng_stopped or not li.armed or metric)
    cap_mode = self.word in (L.ARM_ONCE, L.ARM_KEEP)
    src_ok = bool(b.lp_source_is_cruise and not b.sla_engaged and not b.scc_active)
    lockout_left = max(0., L.LIVE_LOCKOUT_S - (t - self.btn_t))
    budget_out = self.cap_off_drive or t < self.cap_out_until
    pol = self.policy
    pol.env_stay = bool(cap_mode and eng and D is not None and self.band and D >= L.LIVE_D_MIN_MPH and lockout_left <= 0.
                        and src_ok and not stopped and not budget_out and not inputs_out)
    pol.env_enter = bool(pol.env_stay and age >= L.LIVE_ENGAGE_AGE_S and (t - self._lead_bad_t) >= L.LIVE_LEAD_CONT_S
                         and (t - self.blink_t) >= L.LIVE_BLINKER_HOLD_S)
    pol.count_ok = bool(eng and age >= C.CAP_ENGAGE_SETTLE_S)
    inp = copy.copy(b)
    if D is not None:
      inp.v_cluster = inp.v_driver = D * MPH
      inp.virtual_offset_units = (dash + n_in) - D
    else:
      inp.v_cluster = inp.v_driver = dash * MPH
      inp.virtual_offset_units = 0
    d = pol.update(inp)
    self._lead_valid_prev = bool(d.lead_valid)
    out.decision = d
    out.policy_state = int(d.state)
    out.policy_target = to_units(d.v_shadow_target, False)

    # ---- restore envelope (every tap up needs exactly this), and the rows every tap shares
    acc_ok = bool(eng and li.cruise_available and not li.acc_faulted and not li.non_adaptive and li.sp_enabled
                  and not li.cc_cancel and not li.cc_resume)
    gas_recent = b.gas_pressed or (t - self.gas_t) < L.LIVE_GAS_QUIET_S
    rmask = ((0 if acc_ok else RE_ACC) | (RE_BUTTON if btn_recent else 0) | (RE_BRAKE if b.brake_pressed else 0)
             | (RE_GAS if (gas_recent and not L.LIVE_TAPS_UP_UNDER_GAS) else 0)
             | (0 if (D is not None and dash < D) else RE_NOT_BELOW_D) | (0 if li.cs_ok else RE_CARSTATE)
             | (0 if age >= L.LIVE_ENGAGE_AGE_S else RE_AGE) | (RE_STOPPED if stopped else 0)
             | (0 if settled else RE_SETTLE))
    if D is not None and dash + self._unconfirmed_up() >= D:
      rmask |= RE_IN_FLIGHT           # the accel-in-flight rule, the same the bridge keeps against R
    if b.standstill or not (ego >= L.LIVE_UP_MIN_MPH):
      rmask |= RE_LOW_SPEED           # review S3, the bridge's row (BR_ACCEL_MIN_MPH) held 2 mph tighter. Taps down have
                                      # their own speed rows in the cap envelope, so it is not part of common_ok
    common_ok = not (rmask & ~(RE_NOT_BELOW_D | RE_IN_FLIGHT | RE_GAS | RE_LOW_SPEED))
    up_ok = rmask == 0
    waiting = any(not p.missed for p in self.pending)   # one tap in flight: the next waits for its result

    cap_active = bool(eng and D is not None and d.state == State.trafficCap and d.allow_taps and pol.env_stay)
    out.cap_active = cap_active
    low = dash - self._unconfirmed_down()   # the dash once every decel tap not seen to land has landed (review F1)
    cmask = ((0 if common_ok else CE_RESTORE_ROWS) | (0 if age >= L.LIVE_ENGAGE_AGE_S else CE_AGE) | (0 if self.band else CE_BAND)
             | (0 if (D is not None and D >= L.LIVE_D_MIN_MPH) else CE_D_MIN)
             | (0 if (t - self._lead_bad_t) >= L.LIVE_LEAD_CONT_S else CE_LEAD_CONT) | (CE_LOCKOUT if lockout_left > 0. else 0)
             | (CE_BLINKER if (b.blinker_on or (t - self.blink_t) < L.LIVE_BLINKER_HOLD_S) else 0) | (0 if src_ok else CE_SOURCE)
             | (0 if inputs_ok else CE_INPUTS) | (0 if low > L.LIVE_FLOOR_MPH else CE_FLOOR)
             | (0 if (D is not None and (D - low) < L.LIVE_OFFSET_MAX_MPH) else CE_OFFSET) | (CE_BUDGET if budget_out else 0)
             | (CE_GAS if gas_recent else 0) | (0 if ego >= L.LIVE_BAND_LEAVE_MPH else CE_EGO_FLOOR) | (0 if cap_active else CE_NO_CAP))
    # a tap down: everything above except the rows that only gate a cap START (lead continuity is a start row; the
    # age row is shared with every tap through common_ok)
    down_ok = not (cmask & ~(CE_LEAD_CONT | CE_AGE)) and cap_mode

    # ---- which tap, if any
    want, purpose, Tu = 0, TP_NONE, 0
    interval_up = L.LIVE_UP_INTERVAL_S
    if self.word == L.ARM_TEST:
      want, purpose = self._test_step(t, li, d, acc_ok, common_ok, age, ego, settled, btn_recent)
      interval_up = 0.                # the script does its own pacing
    elif cap_active:
      Tu = int(min(D, max(to_units(d.v_shadow_target, False), L.LIVE_FLOOR_MPH, D - L.LIVE_OFFSET_MAX_MPH)))
      # section 9.1 item 3: T below D, the policy wants more and only the truck-speed limit is in the way
      lead_t = d.v_lead_cap * C.MS_TO_MPH + C.CAP_MARGIN_MPH
      if Tu < D and (d.cap_gate_mask & KG_EGO_LIMIT) and lead_t >= Tu + C.CAP_TARGET_HYST_MPH:
        self._capT_below_t = t if self._capT_below_t is None else self._capT_below_t
        if (t - self._capT_below_t) > L.LIVE_CAP_WATCHDOG_S and (t - self._wd91_t) > L.LIVE_CAP_WATCHDOG_S:
          new_t = int(min(D, dash + L.LIVE_CAP_WATCHDOG_MAX_MPH, round(lead_t)))
          if new_t > Tu:
            pol.v_target = new_t * MPH
            pol._target_changed_t = t
            Tu = new_t
            self._wd91_t = t
            self.wd_cap += 1
            purpose = TP_CAP_WATCHDOG
      else:
        self._capT_below_t = None
      want = Tu - (dash + n_in)
      purpose = purpose or TP_CAP
      self._below_t = None
    elif eng and D is not None and (dash + n_in) < D:
      # the live restore (section 6): taps up only, paced by the truck. No lead, speed band, blinker or model row.
      tgt = min(D, int(ego + L.LIVE_RESTORE_MARGIN_MPH))
      step_ok = (tgt - (dash + n_in)) >= L.LIVE_RESTORE_STEP_MPH or tgt >= D
      if step_ok and tgt > dash + n_in and (t - self.last_down_t) >= L.LIVE_RESTORE_DWELL_S:
        want, purpose = 1, TP_RESTORE
      self._below_t = t if self._below_t is None else self._below_t
      self._low_no_cap_s += C.DT_PLANNER
      wd_first = (t - self._below_t) >= L.LIVE_WATCHDOG_S and (t - self.last_up_t) >= L.LIVE_WATCHDOG_S - 1e-9
      wd_next = self._wd_tap_t > self._below_t and (t - self._wd_tap_t) >= L.LIVE_WATCHDOG_INTERVAL_S
      if want == 0 and up_ok and (wd_first or wd_next) and (dash - ego) <= L.LIVE_WATCHDOG_MAX_OVER_MPH:
        want, purpose = 1, TP_WATCHDOG
        interval_up = L.LIVE_WATCHDOG_INTERVAL_S
    else:
      self._below_t = None
      self._capT_below_t = None
    out.t_live = Tu

    # ---- review S2: accel taps that were never answered have used up the room under D. No tap up can be asked for
    # any more (the bridge would refuse it), so this is the "stopped with a message" state of section 6 and not a
    # dash left low in silence. A speed-button press of the driver (review F2, at the retake of D above) or the next
    # engagement ends the stop and starts the count again.
    if (eng and D is not None and dash < D and self._up_unanswered > 0 and dash + self._up_unanswered >= D
        and not any(p.dir > 0 for p in self.pending) and not (cap_active and Tu < D)
        and self.hard_latch == SC_NONE and not self.eng_stopped and li.armed):
      self.eng_stopped = True
      self.stop_cause = SC_UP_UNANSWERED
      self.up_unanswered_stops += 1
      if self.up_unanswered_stops >= L.LIVE_UP_UNANSWERED_STOPS_DRIVE:
        # Review N7: the third time in one drive. Each of these stops waits for Jeff's press, and a unit that goes on
        # ignoring one accel tap per restore would give a stop and a message every cycle for the whole drive. The cap
        # is off for the rest of the drive, as after the third budget stop; nothing here taps down again.
        self.cap_off_drive = True
        self.stop_cause = SC_UP_UNANSWERED_DRIVE
      self._message(t)
      want = 0

    requested = False
    if not speed_ok:
      want = 0                        # review N9, said twice: no request in a cycle whose speed is not a number
    if want != 0 and not waiting and not bad_cycle:
      direction = 1 if want > 0 else -1
      interval = interval_up if direction > 0 else L.LIVE_DOWN_INTERVAL_S
      ok = (t - self.last_tap_t) >= max(L.LIVE_REQUEST_MIN_S, interval) - 1e-9
      # the bridge classifies a dash change BR_DASH_SETTLE_S after it and refuses a request that arrives sooner. Both
      # waits are on card's clock (review F3): however the planner's cycles are spaced, this one ends after the bridge's
      ok = ok and (card_t - self._dash_chg_t) >= L.LIVE_REQUEST_DASH_STEADY_S - 1e-6
      if purpose == TP_TEST:
        ok = ok and (up_ok if direction > 0 else self._test_down_ok(t, li, common_ok, ego, dash))
      else:
        ok = ok and (up_ok if direction > 0 else down_ok)
      if ok and purpose in (TP_CAP, TP_CAP_WATCHDOG):
        ok = self._budget_ok(t)
      if ok:
        self._request(t, direction, purpose, dash, ego)
        requested = True
    out.requested_now = requested

    # ---- log
    while self.cap_taps and (t - self.cap_taps[0][0]) > L.LIVE_BUDGET_WINDOW_S:
      self.cap_taps.popleft()
    taps = list(self.cap_taps)
    out.budget_used = min(255, len(taps))
    out.reversals = min(255, sum(1 for x, y in zip(taps, taps[1:], strict=False) if x[1] != y[1]))
    out.tap_seq, out.tap_dir, out.tap_purpose, out.tap_dash = self.seq, self.req_dir, self.req_purpose, self.req_dash
    out.d = int(D or 0)
    out.chosen = int(self.chosen)
    out.restore_env_mask, out.cap_env_mask = rmask, cmask
    out.taps_requested, out.taps_confirmed, out.taps_late, out.taps_missed = self.n_req, self.n_conf, self.n_late, self.n_miss
    out.last_latency_ms = self.last_latency_ms
    out.unknown_changes = self.unknown_n
    out.budget_stops = self.budget_stops
    out.lockout_left_s = lockout_left if eng else 0.
    out.low_no_cap_s = self._low_no_cap_s
    out.wd_near, out.wd_lead, out.wd_cap = self.wd_near, self.wd_lead, self.wd_cap
    out.test_step = self.test_i
    out.message = t < self._msg_until
    out.stop_cause = self.stop_cause
    out.state, out.stop_kind = self._state(li, eng, D, dash, cap_active, btn_recent, gas_recent, lockout_left, budget_out, metric)
    return out

  # ------------------------------------------------------------------------------------------ pieces of update()
  def _budget_ok(self, t: float) -> bool:
    """Cap budget (section 8): LIVE_BUDGET_TAPS cap taps or LIVE_BUDGET_REVERSALS reversals in any window puts the
    cap out for LIVE_BUDGET_OUT_S. The third stop turns the cap off for the drive, with the message. The restore
    that follows a stop has its own allowance: it is not counted here."""
    while self.cap_taps and (t - self.cap_taps[0][0]) > L.LIVE_BUDGET_WINDOW_S:
      self.cap_taps.popleft()
    taps = list(self.cap_taps)
    revs = sum(1 for x, y in zip(taps, taps[1:], strict=False) if x[1] != y[1])
    if len(taps) >= L.LIVE_BUDGET_TAPS or revs >= L.LIVE_BUDGET_REVERSALS:
      self.budget_stops += 1
      self.cap_out_until = t + L.LIVE_BUDGET_OUT_S
      self.cap_taps.clear()
      self.stop_cause = SC_BUDGET
      if self.budget_stops >= L.LIVE_BUDGET_STOPS_DRIVE:
        self.cap_off_drive = True
        self.stop_cause = SC_BUDGET_DRIVE
        self._message(t, again_next_engagement=False)
      return False
    return True

  def _request(self, t: float, direction: int, purpose: int, dash: int, ego: float) -> None:
    self.seq = (self.seq + 1) & 0xFFFFFFFF
    self.req_dir, self.req_purpose, self.req_dash = direction, purpose, dash
    self.n_req += 1
    self.pending.append(_Tap(t, direction, dash, purpose, self.n_req))
    self.last_tap_t = t
    if direction < 0:
      self.last_down_t = t
      self._down_t.append(t)
    else:
      self.last_up_t = t
      if purpose == TP_WATCHDOG:
        self._wd_tap_t = t
        if (dash - ego) <= L.LIVE_WATCHDOG_NEAR_MPH:
          self.wd_near += 1
        else:
          self.wd_lead += 1
    if purpose in (TP_CAP, TP_CAP_WATCHDOG):
      self.cap_taps.append((t, direction))
    if purpose == TP_TEST:
      self.test_started = True
      self.test_i += 1

  def _test_down_ok(self, t, li, common_ok, ego, dash) -> bool:
    b = li.base
    return bool(common_ok and not b.gas_pressed and (t - self.gas_t) >= L.LIVE_GAS_QUIET_S and not b.blinker_on
                and (t - self.blink_t) >= L.LIVE_BLINKER_HOLD_S and ego >= L.LIVE_BAND_LEAVE_MPH and dash > L.LIVE_FLOOR_MPH
                and (self._test_start_dash - dash) < L.BR_TEST_OFFSET_MAX_MPH and li.rs_ok and li.md_ok)

  def _test_step(self, t, li, d, acc_ok, common_ok, age, ego, settled, btn_recent):
    """The scripted tap test (section 14): one tap down, and only if the dash went down exactly 1, one up, three
    down, three up, then nothing for the rest of the drive. Every tap goes through the same request path, the same
    attribution and the same bridge as a cap tap. Returns (want, purpose)."""
    b = li.base
    if self.test_done or self.hard_latch != SC_NONE or self.D is None:
      return 0, TP_NONE
    taps = [x for x in L.TEST_SCRIPT if x != 0]
    if self.test_started:
      if btn_recent or b.gas_pressed or b.brake_pressed or li.cancel_button:
        self._latch(t, SC_TEST_DRIVER)             # any press or pedal of the driver ends the test for the drive
        return 0, TP_NONE
      if self.pending:
        return 0, TP_NONE                          # the next step waits for the last tap to show
      landed = sum(taps[:self.test_i])
      if li.dash != self._test_start_dash + landed:
        return 0, TP_NONE                          # not settled on the expected number yet (a miss latches by itself)
      if self.test_i >= len(taps):
        self.test_done = True
        if li.dash != self._test_start_dash:
          self._latch(t, SC_TEST_END_WRONG)
        return 0, TP_NONE
      # pause before this tap: TEST_PAUSE_S at a 0 in the script, else TEST_INTERVAL_S
      k, n = 0, 0
      pause = L.TEST_INTERVAL_S
      for x in L.TEST_SCRIPT:
        if x == 0:
          pause = L.TEST_PAUSE_S if n == self.test_i else pause
        else:
          n += 1
        k += 1
        if n > self.test_i:
          break
      if (t - self.last_tap_t) < pause - 1e-9:
        return 0, TP_NONE
      return taps[self.test_i], TP_TEST
    # not started: steady ACC at 55 mph or more with no lead and nothing pressed for TEST_STEADY_S
    steady = bool(acc_ok and common_ok and settled and ego >= L.LIVE_BAND_ENTER_MPH and not b.lead_present
                  and not b.gas_pressed and not b.brake_pressed and not btn_recent and not b.blinker_on
                  and self.D >= L.LIVE_D_MIN_MPH and li.dash == self.D)
    if not steady:
      self._test_steady_t = None
      return 0, TP_NONE
    self._test_steady_t = t if self._test_steady_t is None else self._test_steady_t
    if (t - self._test_steady_t) < L.TEST_STEADY_S:
      return 0, TP_NONE
    self._test_start_dash = li.dash
    return taps[0], TP_TEST

  def _state(self, li, eng, D, dash, cap_active, btn_recent, gas_recent, lockout_left, budget_out, metric):
    if self.hard_latch != SC_NONE:
      return LS_HARD_LATCHED, SK_HARD_LATCH
    if not li.armed:
      return LS_DISARMED, SK_DISARMED
    if metric:
      return LS_OFF, SK_NONE
    if not eng or D is None:
      return LS_WAITING, (SK_ENGAGEMENT if self.stop_cause == SC_ACC_DROP else SK_NONE)
    if self.eng_stopped:
      return LS_ENG_STOPPED, SK_ENGAGEMENT
    if self.word == L.ARM_TEST:
      return (LS_TEST_DONE if self.test_done else LS_TEST), SK_NONE
    if btn_recent or (gas_recent and not cap_active and dash >= D):
      return LS_PAUSED, SK_PAUSE
    if cap_active:
      return LS_CAPPING, SK_NONE
    if dash < D:
      return LS_RESTORING, (SK_CAP_OUT if budget_out else SK_NONE)
    if budget_out:
      return LS_CAP_OUT, SK_CAP_OUT
    if lockout_left > 0.:
      return LS_LOCKOUT, SK_PAUSE
    return LS_WAITING, SK_NONE
