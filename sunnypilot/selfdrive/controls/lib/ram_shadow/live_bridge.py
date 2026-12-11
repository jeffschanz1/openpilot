"""
Live traffic cap, the tap bridge (stages 3 and 5 of the tap path, docs/live_cap_design.md sections 3, 7 and 8).
Runs in card, only when card itself found the arming file armed at start (make_tap_bridge returns None otherwise
and card's step is the one that ships today).

The bridge has no initiative: it never asks for a tap nobody requested. A request is a sequence number in
longitudinalPlanSP.ramShadow that rose by exactly one (section 7.2). Whether a request becomes a tap is decided
here from carState, pandaStates, card's own clock and the BR_* constants alone (section 7.1). Nothing in the
request can widen a limit: the request carries a direction and the dash value it was computed against, and that
is all that is read from it.

First half, before CI.apply (step()): accepts or refuses a request, and while a tap is open returns the button to
put into the CarControlSP copy of this step. The level is never stored: it exists only in a step in which this
code ran and returned it again. Second half, after CI.apply (FrameGate in live_frame_gate.py, written from the
specification by an agent that had not seen this file): counts the accel and decel frames really present in the
frame list and removes any that breaks a rule.

BridgeCore is pure (plain values in, a direction out) so the tests, the oracle and the simulator run it without
card. TapBridge reads the values out of card's objects. This file imports no CAN builder and sends nothing.
"""
import math
import time
from collections import deque
from dataclasses import dataclass

from opendbc.car import structs
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_arming import Arming
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_frame_gate import FrameGate
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import to_units

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState
SPEED_BUTTON_TYPES = (3, 4, 5, 9, 10)   # car.CarState.ButtonEvent.Type: accelCruise, decelCruise, cancel, setCruise, resumeCruise

# refusal rows (refusalMask bit = 1 << row)
(BR_ROW_LATCHED, BR_ROW_STOPPED, BR_ROW_NOT_ARMED, BR_ROW_ACC, BR_ROW_DRIVER, BR_ROW_STALE, BR_ROW_CEILING, BR_ROW_OFFSET,
 BR_ROW_FLOOR, BR_ROW_RATE, BR_ROW_ACCEL_IN_FLIGHT, BR_ROW_BUDGET, BR_ROW_TEST, BR_ROW_TIMING, BR_ROW_DIRECTION,
 BR_ROW_BUSY, BR_ROW_LOW_SPEED) = range(17)
# latch causes
(BL_NONE, BL_MISREAD, BL_BUDGET, BL_UNKNOWN_TWICE, BL_ACC_DROP, BL_ACC_FAULT, BL_TX_BLOCKED, BL_SEQ_FAULTS, BL_TIMING,
 BL_ICBM, BL_GATE) = range(11)


@dataclass
class BridgeStep:
  """One card step, plain values."""
  now: float                    # card's clock, s
  counter: int = 0              # the wheel's CRUISE_BUTTONS counter (CI.CS.button_counter)
  enabled: bool = False         # cruiseState.enabled
  available: bool = True
  acc_faulted: bool = False
  non_adaptive: bool = False
  brake: bool = False
  gas: bool = False
  blinker: bool = False
  v_ego_mph: float = 0.
  standstill: bool = False      # cruiseState.standstill (the module holds the truck at a stop) or carState.standstill
  dash: int = 0                 # dash set speed, whole mph
  button: bool = False          # a physical speed or cancel button: a bit in this step's wheel frame or an edge event
  cancel_button: bool = False   # the physical cancel among them
  cs_valid: bool = True
  cc_enabled: bool = True       # carControl.enabled
  cc_cancel: bool = False
  cc_resume: bool = False
  icbm_button: bool = False     # selfdrived itself asks for a button in this step's CarControlSP
  metric: bool = False
  tx_blocked: int = 0           # sum of pandaStates.safetyTxBlocked
  # the latest longitudinalPlanSP card holds
  req_new: bool = False         # it is a message card had not seen in an earlier step
  req_age: float = 1e9          # its age when card read it, s
  req_armed: bool = False
  req_session: int = 0
  req_seq: int = 0
  req_dir: int = 0
  req_dash: int = 0


class BridgeCore:
  def __init__(self, word: int = L.ARM_ONCE):
    self.word = word
    self.armed = word != L.ARM_NONE     # TapBridge copies the arming object's answer in every step
    self.gate = FrameGate(L.BR_FRAMES_PER_TAP, L.BR_TAP_MAX_S, L.BR_MIN_GAP_S)
    self.R = None
    self.latch = BL_NONE
    self.stopped = False
    self._now_prev = None
    self._counter_prev = None
    self.step_gap_max = 0.
    self._eng = False
    self._eng_t = -1e9
    self._btn_t = -1e9
    self._brake_t = -1e9
    self._cancel_t = -1e9
    self._r_pending = False
    self._drop_t = None
    self._fault_prev = False
    self._tx_prev = None
    self._dash_raw = None
    self._dash_t = -1e9
    self._dash_ref = None
    self.taps = deque()                 # (t, dir) of own taps, 10 minutes
    self._unshown = []                  # [t, dir] of own taps of the last BR_OWN_TAP_WINDOW_S not yet seen on the dash
    self._up_open = []                  # start time of every own accel tap not yet SEEN to land. No time limit (review
                                        # S2): emptied only when R is taken (engagement, or 1.5 s after a physical press)
    self._down_open = []                # the same for own decel taps (review F1), against the offset and floor rows.
                                        # Oldest first. A landing takes the OLDEST entry off, whichever tap it was, so
                                        # the entries left are never older than the taps really still out; the release
                                        # of review S1 (by age, in step()) rests on that
    self.down_released = 0              # decel taps released from that count in this drive (review S1)
    self._last_frame_t = -1e9           # last step in which the level was raised
    self.unknown_n = 0
    self.seq_faults = 0
    self.timing_ended = 0
    self.refusals = 0
    self.refusal_mask = 0
    self.last_refusal = 0
    self.refusal_log = deque(maxlen=64)  # (now, row, dir) for the tests and the simulator
    self._msg = None                    # (session, seq, armed, fresh) of the previous message card received
    self.session_acted = 0
    self.seq_acted = 0
    self._start = None                  # an accepted request waiting for a wheel-counter step: (dir, deadline)
    self.tap_id = 0
    self._tap = None                    # the open tap: [dir, t0, steps]
    self.tap_dir = 0
    self.tap_steps = 0

  # ------------------------------------------------------------------------------------------ helpers
  def _set_latch(self, cause: int) -> None:
    if self.latch == BL_NONE:
      self.latch = cause
    self._start = None

  def _refuse(self, now: float, row: int, direction: int) -> None:
    self.refusals = (self.refusals + 1) & 0xFFFF
    self.refusal_mask |= 1 << row
    self.last_refusal = row
    self.refusal_log.append((now, row, direction))

  def _end_tap(self, timing: bool) -> None:
    """Ended for good, never resumed (section 7.3 item 3). An ended tap counts as sent."""
    self._tap = None
    if timing:
      self.timing_ended = (self.timing_ended + 1) & 0xFFFF
      if self.timing_ended >= L.BR_TIMING_END_LATCH_N:
        self._set_latch(BL_TIMING)

  def _acc_ok(self, s: BridgeStep) -> bool:
    # A truck speed that is not a finite number is read as carState not valid: no tap in either direction, and an
    # open tap ends (review S1). Every speed comparison in _row is also written so that NaN refuses on its own.
    return bool(self._eng and self.R is not None and (s.now - self._eng_t) >= L.BR_ENGAGE_AGE_S and s.available
                and not s.acc_faulted and not s.non_adaptive and not s.brake and s.cc_enabled and not s.cc_cancel
                and not s.cc_resume and s.cs_valid and not s.metric and math.isfinite(s.v_ego_mph))

  def _driver_ok(self, s: BridgeStep, direction: int) -> bool:
    if s.button or (s.now - self._btn_t) <= L.BR_BUTTON_QUIET_S:
      return False
    if direction < 0:
      return not s.gas and not s.blinker
    return L.BR_ACCEL_UNDER_GAS or not s.gas

  def _drop_was_drivers(self) -> bool:
    return bool(self._brake_t >= self._drop_t - L.BR_DRIVER_DROP_S or self._cancel_t >= self._drop_t - L.BR_DRIVER_DROP_S)

  def _driver_ends_tap(self, s: BridgeStep, direction: int) -> bool:
    """The pedal or the blinker coming on in the middle of a tap (a physical button is checked apart)."""
    if direction < 0:
      return bool(s.gas or s.blinker)
    return bool(s.gas and not L.BR_ACCEL_UNDER_GAS)

  def _low_speed(self, s: BridgeStep, direction: int) -> bool:
    """Review S3. No tap in either direction while the truck stands or is held at a stop, and no accel tap with the
    truck under BR_ACCEL_MIN_MPH (the decel floor of 50 mph is its own row). Nobody knows what the module does with
    an accel frame at a standstill, and the controller has no reason to send one: a dash lowered by a tap is at 50
    or more, and the restore keeps it within 8 mph of the truck. Written so that a NaN speed refuses."""
    return bool(s.standstill or (direction > 0 and not (s.v_ego_mph >= L.BR_ACCEL_MIN_MPH)))

  def _unconfirmed_up(self) -> int:
    """Own accel taps that have not been seen to land. Each one counts against R for as long as R stands, however
    long ago it was sent: a module that answers late, or a tap whose answer the bridge could not attribute, can
    never be topped up past R by a controller that keeps asking (review S2). The 2 s window of _unshown is for
    attribution only and loosens nothing here."""
    return len(self._up_open)

  def _unconfirmed_down(self) -> int:
    """Own decel taps that have not been seen to land (review F1, the mirror of _unconfirmed_up). Each one counts
    against the offset row and the floor row as if it had landed, for as long as R stands or until it is released
    (_release_down, review S1): with a module that answers late, a controller that keeps asking cannot take the
    dash further than R minus the offset, or under the floor, by taps that are still on their way."""
    return len(self._down_open)

  def _release_down(self, now: float, dash: int, eng: bool, settled: bool, btn_recent: bool) -> None:
    """Review S1 (live_constants, at BR_DOWN_RELEASE_AGE_S). A decel tap the module never answered would otherwise
    count until the driver presses a button or engages again, and a unit that ignores one tap now and then makes
    the cap fade out in silence over a long engagement. Released here: the oldest entries that are old enough,
    only while the dash is settled back at R with nothing of the bridge's own in flight, at most
    BR_DOWN_RELEASE_MAX_DRIVE in a drive. From carState, the clock and the constants only; the request has no say."""
    if not (self._down_open and eng and self.R is not None and settled and dash == self.R and self._dash_ref == dash
            and not btn_recent and not self._r_pending and self.latch == BL_NONE and not self.stopped and self.armed
            and self._tap is None and self._start is None
            and (now - self._dash_t) >= L.BR_DOWN_RELEASE_QUIET_S and (now - self._last_frame_t) >= L.BR_DOWN_RELEASE_QUIET_S):
      return
    while (self._down_open and (now - self._down_open[0]) >= L.BR_DOWN_RELEASE_AGE_S
           and self.down_released < L.BR_DOWN_RELEASE_MAX_DRIVE):
      self._down_open.pop(0)
      self.down_released += 1

  def _row(self, s: BridgeStep, direction: int):
    """The first row of section 7.1 that forbids a tap in this direction now, or None. From carState, the clock
    and the constants only."""
    now, dash = s.now, s.dash
    if self.latch != BL_NONE:
      return BR_ROW_LATCHED
    if not self.armed:
      return BR_ROW_NOT_ARMED
    if self.stopped:
      return BR_ROW_STOPPED
    if direction not in (1, -1):
      return BR_ROW_DIRECTION
    if not self._acc_ok(s):
      return BR_ROW_ACC
    if self._low_speed(s, direction):
      return BR_ROW_LOW_SPEED
    if not self._driver_ok(s, direction):
      return BR_ROW_DRIVER
    if self._dash_ref != dash or (now - self._dash_t) < L.BR_DASH_SETTLE_S:
      return BR_ROW_STALE               # the dash is in the middle of a change
    if direction > 0 and dash >= self.R:
      return BR_ROW_CEILING
    offset_max = L.BR_TEST_OFFSET_MAX_MPH if self.word == L.ARM_TEST else L.BR_OFFSET_MAX_MPH
    low = dash - self._unconfirmed_down()   # where the dash stands once every own decel tap not seen to land has landed
    if direction < 0 and (self.R - low) >= offset_max:
      return BR_ROW_OFFSET
    if direction < 0 and (low <= L.BR_FLOOR_MPH or not (s.v_ego_mph >= L.BR_FLOOR_MPH)):
      return BR_ROW_FLOOR
    if self._tap is not None or self._start is not None:
      return BR_ROW_BUSY
    # at least BR_MIN_GAP_S of released wheel frames between the last pressed frame of one tap and the first of the
    # next (the frame gate holds the same release time on its own count and latches if it is broken)
    if (now - self._last_frame_t) < L.BR_MIN_GAP_S + 0.011:
      return BR_ROW_RATE
    same = sum(1 for x in self.taps if (now - x[0]) < L.BR_RATE_WINDOW_S and x[1] == direction)
    if same >= (L.BR_MAX_DOWN_PER_S if direction < 0 else L.BR_MAX_UP_PER_S):
      return BR_ROW_RATE
    if direction > 0 and dash + self._unconfirmed_up() >= self.R:
      return BR_ROW_ACCEL_IN_FLIGHT
    if self.word == L.ARM_TEST and self.tap_id >= L.BR_TEST_MAX_TAPS:
      return BR_ROW_TEST
    if sum(1 for x in self.taps if (now - x[0]) <= 60.) >= L.BR_BUDGET_60S or len(self.taps) >= L.BR_BUDGET_600S:
      self._set_latch(BL_BUDGET)
      return BR_ROW_BUDGET
    return None

  # ------------------------------------------------------------------------------------------ the step
  def step(self, s: BridgeStep) -> int:
    """First half. Returns +1 (raise the accel level in this step), -1 (decel) or 0."""
    now = s.now
    gap = 0. if self._now_prev is None else (now - self._now_prev)
    self._now_prev = now
    self.step_gap_max = max(self.step_gap_max, gap)
    adv = None if self._counter_prev is None else ((int(s.counter) - self._counter_prev) & 0xF)
    self._counter_prev = int(s.counter) & 0xF
    while self.taps and (now - self.taps[0][0]) > 600.:
      self.taps.popleft()
    self._unshown = [u for u in self._unshown if (now - u[0]) <= L.BR_OWN_TAP_WINDOW_S + L.BR_DASH_SETTLE_S + 0.05]
    if self.gate.latched:
      self._set_latch(BL_GATE)
    if s.icbm_button:
      self._set_latch(BL_ICBM)          # somebody else is driving the button field: the bridge is out for the drive

    # ---- the driver, engagement edges, R
    if s.brake:
      self._brake_t = now
    if s.cancel_button:
      self._cancel_t = now
    if s.button:
      self._btn_t = now
      self._r_pending = True
    eng = bool(s.enabled and not s.brake)
    if eng and not self._eng:
      self._eng_t = now
      self.R = None
      self.stopped = False
      self._unshown = []
      self._up_open = []
      self._down_open = []
      self._dash_ref = None
      self._r_pending = False
      if self._drop_t is not None:
        # ACC is on again before the drop after a tap was judged (review nit N1): judge it now, on what is known
        if not self._drop_was_drivers():
          self._set_latch(BL_ACC_DROP)
        self._drop_t = None
    if self._eng and not eng:
      self.R = None
      if (now - self._last_frame_t) <= L.BR_DROP_AFTER_TAP_S:
        self._drop_t = now              # whose doing it was is settled below, when the brake had time to show
    self._eng = eng
    if self._drop_t is not None:
      if self._drop_was_drivers():
        self._drop_t = None
      elif (now - self._drop_t) >= L.BR_DROP_JUDGE_S:
        self._drop_t = None
        self._set_latch(BL_ACC_DROP)
    if s.acc_faulted and not self._fault_prev and (now - self._last_frame_t) <= L.BR_DROP_AFTER_TAP_S:
      self._set_latch(BL_ACC_FAULT)
    self._fault_prev = bool(s.acc_faulted)
    if self._tx_prev is not None and s.tx_blocked > self._tx_prev and (now - self._last_frame_t) <= L.BR_DROP_AFTER_TAP_S:
      self._set_latch(BL_TX_BLOCKED)
    self._tx_prev = s.tx_blocked

    # ---- the dash, settled, and whose change it was
    dash = int(s.dash)
    if dash != self._dash_raw:
      self._dash_raw, self._dash_t = dash, now
    settled = (now - self._dash_t) >= L.BR_DASH_SETTLE_S and s.cs_valid and dash > 0
    btn_recent = s.button or (now - self._btn_t) <= L.BR_BUTTON_QUIET_S
    if eng and settled:
      if self.R is None:
        if (now - self._eng_t) >= L.BR_SETTLE_S:
          self.R = dash
          self._dash_ref = dash
      else:
        if self._dash_ref is not None and dash != self._dash_ref:
          self._dash_change(now, dash - self._dash_ref, btn_recent)
        self._dash_ref = dash
        if self._r_pending and not btn_recent:
          self.R = dash                 # 1.5 s after the last physical press: the number is his. Never changed otherwise
          self._r_pending = False
          self._unshown = []
          self._up_open = []
          self._down_open = []

    self._release_down(now, dash, eng, settled, btn_recent)   # review S1, before this step's request is judged

    # ---- the request (section 7.2)
    want = self._request(s) if s.req_new else 0
    if want != 0:
      row = self._row(s, want)
      if row is None:
        self._start = (want, now + L.BR_START_WAIT_S)
        self.session_acted, self.seq_acted = s.req_session, s.req_seq
      else:
        self._refuse(now, row, want)

    # ---- an open tap: end it for good on any timing fault, any press of the driver, any failed invariant
    out = 0
    if self._tap is not None:
      direction, t0, steps = self._tap
      # closed by the gate's count of frames really sent (section 7.3 item 2), or by this half's own count of steps
      done = steps >= L.BR_STEPS_PER_TAP_MAX or (self.gate.tap_id == self.tap_id and self.gate.tap_complete)
      if done:
        self._tap = None
      elif gap > L.BR_STEP_GAP_MAX_S or (adv is not None and adv > 1) or (now - t0) > L.BR_TAP_MAX_S:
        self._end_tap(timing=True)
      elif (s.button or self.latch != BL_NONE or not self.armed or self.stopped or not self._acc_ok(s) or s.standstill
            or self._driver_ends_tap(s, direction)):
        self._end_tap(timing=False)
      elif adv == 1:
        self._tap[2] = steps + 1
        out = direction
    elif self._start is not None:
      direction, deadline = self._start
      if now > deadline:
        self._start = None
        self._refuse(now, BR_ROW_TIMING, direction)
      elif (self.latch != BL_NONE or not self.armed or self.stopped or not self._acc_ok(s) or not self._driver_ok(s, direction)
            or self._low_speed(s, direction) or (direction > 0 and dash >= self.R) or gap > L.BR_STEP_GAP_MAX_S):
        self._start = None
        self._refuse(now, BR_ROW_ACC, direction)
      elif adv == 1:
        # the level goes up only in a step in which the wheel counter advanced by exactly one (section 7.3 item 1)
        self._start = None
        self.tap_id += 1
        self._tap = [direction, now, 1]
        self.taps.append((now, direction))
        self._unshown.append([now, direction])
        (self._up_open if direction > 0 else self._down_open).append(now)
        out = direction
    if out != 0:
      self._last_frame_t = now
      self.gate.announce(self.tap_id, out)
    self.tap_dir = self._tap[0] if self._tap is not None else 0
    self.tap_steps = self._tap[2] if self._tap is not None else 0
    return out

  def _dash_change(self, now: float, delta: int, btn_recent: bool) -> None:
    if btn_recent or self._r_pending:
      return                            # the driver's. R is retaken when he has stopped
    sign = 1 if delta > 0 else -1
    own = next((u for u in self._unshown if u[1] == sign), None)
    if abs(delta) == 1 and own is not None:
      self._unshown.remove(own)         # the tap landed. A tap seen to land blocks nothing
      if sign > 0 and self._up_open:
        self._up_open.pop(0)
      elif sign < 0 and self._down_open:
        self._down_open.pop(0)
    elif self.taps and (now - self.taps[-1][0]) <= L.BR_OWN_TAP_WINDOW_S + L.BR_DASH_SETTLE_S + 0.05:
      self._set_latch(BL_MISREAD)       # more than 1 mph, or against the tap's direction, within 2 s of an own tap
    else:
      self.unknown_n += 1               # nobody's: stop for this engagement, R is not changed
      self.stopped = True
      if self.unknown_n >= L.BR_UNKNOWN_LATCH_N:
        self._set_latch(BL_UNKNOWN_TWICE)

  def _request(self, s: BridgeStep) -> int:
    """Section 7.2. Returns the direction asked for, or 0. Only a sequence number that rose by exactly one between
    two consecutive messages of one session, both armed and both fresh, with the dash of the request equal to the
    dash now, is a request. The first message, or the first of a new session, only sets the baseline."""
    fresh = 0. <= s.req_age <= L.BR_REQUEST_MAX_AGE_S
    cur = (int(s.req_session), int(s.req_seq), bool(s.req_armed), fresh)
    prev, self._msg = self._msg, cur
    if prev is None:
      return 0
    if cur[0] != prev[0]:
      self._seq_fault()                 # a session change after the first message (a restarted or zeroed plannerd)
      return 0
    step = cur[1] - prev[1]
    if step == 0:
      return 0
    if step != 1:
      self._seq_fault()
      return 0
    if not (cur[2] and prev[2] and cur[3] and prev[3]) or cur[0] == 0:
      self._refuse(s.now, BR_ROW_STALE, int(s.req_dir))
      return 0
    if int(s.req_dash) != int(s.dash):
      self._refuse(s.now, BR_ROW_STALE, int(s.req_dir))
      return 0
    if s.req_dir not in (1, -1):
      self._refuse(s.now, BR_ROW_DIRECTION, 0)
      return 0
    return int(s.req_dir)

  def _seq_fault(self) -> None:
    self.seq_faults = (self.seq_faults + 1) & 0xFFFF
    if self.seq_faults >= L.BR_SEQ_FAULT_LATCH_N:
      self._set_latch(BL_SEQ_FAULTS)


class TapBridge:
  """The object card holds. Each method is called from inside card's own try; alive is cleared by card on any
  exception and the hook is then skipped for the rest of the drive (section 7.4)."""

  def __init__(self, arming: Arming):
    self.arming = arming
    self.alive = True
    self.core = BridgeCore(arming.word)
    self._plan_mono = None
    self._level = 0
    self._now = 0.
    self.error = ""                     # the first exception of either half (review nit N5). card only clears alive,
    self._error_logged = False          # so without this the one trace of a dead hook is alive=False in the log

  def _failed(self, e: Exception) -> None:
    if not self.error:
      try:
        self.error = ("%s: %s" % (type(e).__name__, e))[:200]
      except Exception:
        self.error = "exception"

  def before_apply(self, CS, CC, CC_SP_car, sm, CI, now_nanos: int, is_metric: bool):
    """First half. Returns the SendButtonState for this step's CarControlSP copy, or None to leave it alone. An
    exception is kept as text and raised again: card's own try around this call switches the hook off."""
    try:
      return self._before_apply(CS, CC, CC_SP_car, sm, CI, now_nanos, is_metric)
    except Exception as e:
      self._failed(e)
      raise

  def _before_apply(self, CS, CC, CC_SP_car, sm, CI, now_nanos: int, is_metric: bool):
    self._level = 0
    self.core.armed = bool(self.arming.armed)
    now = now_nanos * 1e-9
    events = [int(getattr(b.type, "raw", b.type)) for b in CS.buttonEvents]
    held = [k for k, v in getattr(CI.CS, "button_states", {}).items() if v]
    cancel = 5 in events or 5 in held
    button = cancel or any(e in SPEED_BUTTON_TYPES for e in events) or any(k in SPEED_BUTTON_TYPES for k in held)
    plan_mono = sm.logMonoTime['longitudinalPlanSP']
    req_new = plan_mono != self._plan_mono and plan_mono != 0
    self._plan_mono = plan_mono
    rs = sm['longitudinalPlanSP'].ramShadow
    cruise = CS.cruiseState
    v_ego = float(CS.vEgo)
    s = BridgeStep(
      now=now, counter=int(CI.CS.button_counter), enabled=bool(cruise.enabled), available=bool(cruise.available),
      acc_faulted=bool(CS.accFaulted), non_adaptive=bool(cruise.nonAdaptive), brake=bool(CS.brakePressed),
      gas=bool(CS.gasPressed), blinker=bool(CS.leftBlinker) or bool(CS.rightBlinker), v_ego_mph=v_ego * C.MS_TO_MPH,
      standstill=bool(cruise.standstill) or bool(CS.standstill),
      dash=to_units(float(cruise.speedCluster) or float(cruise.speed), False), button=button, cancel_button=cancel,
      cs_valid=bool(CS.canValid) and math.isfinite(v_ego), cc_enabled=bool(CC.enabled), cc_cancel=bool(CC.cruiseControl.cancel),
      cc_resume=bool(CC.cruiseControl.resume),
      icbm_button=CC_SP_car.intelligentCruiseButtonManagement.sendButton != SendButtonState.none, metric=bool(is_metric),
      tx_blocked=sum(int(ps.safetyTxBlocked) for ps in sm['pandaStates']),
      req_new=req_new, req_age=(now_nanos - plan_mono) * 1e-9, req_armed=bool(rs.liveArmed), req_session=int(rs.liveSessionId),
      req_seq=int(rs.liveTapSeq), req_dir=int(rs.liveTapDir), req_dash=int(rs.liveTapDashMph))
    self._now = now
    self._level = self.core.step(s)
    if self._level > 0:
      return SendButtonState.increase
    if self._level < 0:
      return SendButtonState.decrease
    return None

  def after_apply(self, can_sends):
    """Second half: the frame gate on the list CI.apply returned. The identity on every frame that is not an accel
    or decel CRUISE_BUTTONS frame on bus 2."""
    try:
      return self.core.gate.check(can_sends, self._now)
    except Exception as e:
      self._failed(e)
      raise

  def params_tick(self) -> None:
    """From card's 0.1 s params thread, never from the control step: the mid-drive disarm of a keep arming (and the
    kill file), and the removal of a test or once file 60 s after card started. Never raises."""
    try:
      self.arming.poll()
      self.arming.consume()
    except Exception:
      pass
    try:
      if self.error and not self._error_logged:
        self._error_logged = True       # once, and from this thread: nothing is logged from the control step
        from openpilot.common.swaglog import cloudlog
        cloudlog.error("ram live cap: tap bridge switched off for the drive after %s", self.error)
    except Exception:
      pass

  def fill_log(self, CS_SP) -> None:
    """Bridge state into carStateSP.ramLiveCapBridge. card publishes carStateSP before the control step, so this
    is the state after the previous step. Never raises."""
    try:
      c, g = self.core, self.core.gate
      m = CS_SP.ramLiveCapBridge
      m.armed = bool(self.arming.armed)
      m.armWord = int(self.arming.word) & 0xFF
      m.alive = bool(self.alive)
      m.rMph = max(-32768, min(32767, int(c.R or 0)))
      m.dashMph = max(-32768, min(32767, int(c._dash_raw or 0)))
      m.sessionId = int(c.session_acted) & 0xFFFFFFFF
      m.seqActed = int(c.seq_acted) & 0xFFFFFFFF
      m.tapId = int(c.tap_id) & 0xFFFFFFFF
      m.tapDir = int(c.tap_dir)
      m.tapSteps = int(c.tap_steps) & 0xFF
      m.gateFrames = int(g.frames_in_tap) & 0xFF
      m.framesTotal = int(g.frames_total) & 0xFFFFFFFF
      m.removedFrames = int(g.removed_frames) & 0xFFFF
      m.refusals = int(c.refusals) & 0xFFFF
      m.refusalMask = int(c.refusal_mask) & 0xFFFFFFFF
      m.lastRefusal = int(c.last_refusal) & 0xFF
      m.timingEnded = int(c.timing_ended) & 0xFFFF
      m.seqFaults = int(c.seq_faults) & 0xFFFF
      m.unknownChanges = int(c.unknown_n) & 0xFFFF
      m.stopped = bool(c.stopped)
      m.latchCause = int(c.latch) & 0xFF
      m.gateLatchCause = int(g.latch_cause) & 0xFF
      m.stepGapMaxMs = max(0, min(65535, int(c.step_gap_max * 1000.)))
    except Exception:
      pass


def make_tap_bridge(CP, CP_SP, arm_file: str | None = None, kill_file: str | None = None, clock=time.monotonic):
  """The bridge for card, or None. None is the normal answer: with no arming file at start, on any car that is not
  a Ram 1500, with the ICBM param on, or on any error, card holds no bridge and runs exactly as it ships. Never
  raises."""
  try:
    if getattr(CP, "carFingerprint", "") not in C.RAM_PLATFORMS:
      return None
    arming = Arming(arm_file, kill_file, clock)
    if not arming.armed:
      return None
    if not bool(CP_SP.pcmCruiseSpeed):
      return None                       # ICBM on: the stock button controller owns the button field
    return TapBridge(arming)
  except Exception:
    return None
