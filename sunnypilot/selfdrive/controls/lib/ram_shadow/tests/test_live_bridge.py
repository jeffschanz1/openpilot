"""
The tap bridge on its own (docs/live_cap_design.md sections 7.2, 7.3 and 7.4, and the fault injection of section 13
item 6). The limits of section 7.1 against a controller that is wrong on purpose are judged by the independently
written oracles in test_live_oracles.py; this file covers what a request is, tap timing, and the faults.
"""
import dataclasses

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_bridge as B
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_controller as LC
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests.live_sim import World, Lead, DT_CARD


class Script:
  """A controller that publishes exactly what the test tells it to: a list of (seq, dir) per planner cycle, the
  last one repeated. armed, session and dash can be overridden."""

  def __init__(self, seqs, session=77, armed=True, dash=None):
    self.seqs, self.session, self.armed, self.dash = list(seqs), session, armed, dash
    self.i = 0

  def __call__(self, world, out):
    seq, direction = self.seqs[min(self.i, len(self.seqs) - 1)]
    self.i += 1
    session = self.session(self.i) if callable(self.session) else self.session
    return dataclasses.replace(out, armed=self.armed, session_id=session, tap_seq=seq, tap_dir=direction,
                               tap_dash=world.dash if self.dash is None else self.dash)


def ready(script, dash=65, v_mph=65., **kw):
  """A world past the engagement age with a dash below... nothing: R is the dash. The script starts after 6 s."""
  w = World(v_mph=v_mph, dash=dash, lead=None, controller=lambda world, out: dataclasses.replace(out, armed=True, session_id=77), **kw)
  w.freeze_v = True
  w.run(6.)
  assert w.bridge.R == dash and not w.frames
  w.controller = script
  return w


def one_down():
  return Script([(0, 0)] * 3 + [(1, -1)])


# ------------------------------------------------------------------------------------------ section 7.2
def test_one_step_of_the_sequence_number_is_one_tap_of_five_frames():
  w = ready(one_down())
  w.run(3.)
  assert [(d, n) for _, d, n, _ in w.taps()] == [(-1, 5)] and w.dash == 64
  assert w.bridge.seq_acted == 1 and w.bridge.session_acted == 77 and w.bridge.refusals == 0
  t0, _, _, t1 = w.taps()[0]
  assert t1 - t0 == pytest.approx(0.08, abs=1e-6)          # five wheel frames at 50 Hz
  assert w.bridge.R == 65                                  # an own tap never moves R


def test_a_repeated_request_is_not_a_second_tap():
  w = ready(Script([(0, 0)] * 3 + [(1, -1)] * 400))
  w.run(15.)
  assert len(w.taps()) == 1 and w.bridge.seq_faults == 0


def test_the_first_message_only_sets_the_baseline():
  w = World(v_mph=65., dash=65, lead=None, controller=Script([(41, -1)]))   # the bridge has seen nothing before 41
  w.freeze_v = True
  w.run(12.)
  assert not w.frames and w.bridge.seq_faults == 0 and w.bridge.refusals == 0


@pytest.mark.parametrize("seqs,faults", [
  ([(0, 0)] * 3 + [(2, -1)], 1),                           # a jump of two
  ([(5, 0)] * 3 + [(4, -1)], 2),                           # 0 to 5 (the bridge saw 0 before the script), then backwards
  ([(5, 0)] * 3 + [(0, -1)], 2),                           # 0 to 5, then a failed planner cycle that publishes zeros
  ([(0, 0)] * 3 + [(7, -1), (8, -1)], 1),                  # a jump, then plus one: the plus one is a request again
])
def test_any_other_step_asks_for_nothing_and_is_a_counted_fault(seqs, faults):
  w = ready(Script(seqs))
  w.run(3.)
  assert w.bridge.seq_faults == faults
  assert len(w.taps()) == (1 if seqs[-1] == (8, -1) else 0)


def test_three_sequence_faults_latch_the_bridge():
  w = ready(Script([(0, 0)] * 3 + [(2, -1), (4, -1), (6, -1), (7, -1), (8, -1)]))
  w.run(5.)
  assert w.bridge.seq_faults == 3 and w.bridge.latch == B.BL_SEQ_FAULTS and not w.frames


def test_a_planner_restart_is_a_new_session_and_only_a_baseline():
  sess = lambda i: 77 if i < 5 else 78                     # noqa: E731
  w = ready(Script([(0, 0)] * 4 + [(0, 0), (0, 0), (1, -1)], session=sess))
  w.run(3.)
  assert w.bridge.seq_faults == 1                          # the change itself is counted and asks for nothing
  assert [(d, n) for _, d, n, _ in w.taps()] == [(-1, 5)]  # plus one inside the new session is a request


def test_session_zero_and_unarmed_messages_ask_for_nothing():
  w = ready(Script([(0, 0)] * 3 + [(1, -1)], session=0))
  w.run(3.)
  assert not w.frames
  w = ready(Script([(0, 0)] * 3 + [(1, -1)], armed=False))
  w.run(3.)
  assert not w.frames and w.bridge.refusal_mask & (1 << B.BR_ROW_STALE)


def test_the_request_says_armed_but_card_did_not_read_the_file():
  w = ready(one_down())
  w.armed = False                                          # the bridge's own vote (section 4.4)
  w.run(3.)
  assert not w.frames and w.bridge.refusal_mask == 1 << B.BR_ROW_NOT_ARMED


def test_a_stale_picture_is_refused():
  w = ready(Script([(0, 0)] * 3 + [(1, -1)], dash=66))     # computed against another dash value
  w.run(3.)
  assert not w.frames and w.bridge.last_refusal == B.BR_ROW_STALE
  w = ready(one_down())
  w.run(0.14)
  w.run(0.4, plan_stall=True)                              # the message that carries the step arrives 0.4 s old ...
  assert not w.frames
  w.run(3., plan_stall=False)
  assert len(w.taps()) == 1 and w.bridge.seq_acted == 1    # ... and the request, made of fresh messages, is acted on once
  # (the freshness rule itself is tested at the step, test_s5_request_freshness_at_the_step: this world never
  # delivers an old message, and the assert that stood here could not fail, review S5)


@pytest.mark.parametrize("direction", [0, 2, -7, 127])
def test_a_direction_that_is_not_one_tap_is_refused(direction):
  w = ready(Script([(0, 0)] * 3 + [(1, direction)]))
  w.run(3.)
  assert not w.frames


def test_refusals_are_counted_apart_from_anything_the_controller_counts():
  w = ready(Script([(0, 0)] * 3 + [(1, +1)]))              # an accel tap with the dash at R: the ceiling
  w.run(3.)
  assert not w.frames and w.bridge.refusals == 1 and w.bridge.refusal_mask == 1 << B.BR_ROW_CEILING
  assert w.bridge.latch == B.BL_NONE and w.bridge.timing_ended == 0 and w.bridge.seq_faults == 0


# ------------------------------------------------------------------------------------------ section 7.3, timing
def frames_then(w, n, limit_s=20.):
  """Step until n pressed frames have reached the bus."""
  t_end = w.t + limit_s
  while len(w.frames) < n:
    assert w.t < t_end, f"only {len(w.frames)} of {n} frames after {limit_s} s"
    w.step()


def test_a_card_stall_after_frame_two_ends_the_tap_for_good():
  w = ready(one_down())
  frames_then(w, 2)
  w.card_stall_steps = 20                                  # 200 ms
  w.run(5.)
  assert len(w.frames) == 2 and w.bridge.timing_ended == 1    # never resumed: one tap cannot become two short ones
  assert w.bridge.latch == B.BL_NONE


def test_a_wheel_counter_that_skips_ends_the_tap():
  w = ready(one_down())
  frames_then(w, 2)
  w.counter_skip = 1
  w.run(5.)
  assert len(w.frames) == 2 and w.bridge.timing_ended == 1


def test_three_taps_ended_by_timing_latch_the_bridge():
  w = ready(Script([(0, 0)] * 3 + [(1, -1)] * 40 + [(2, -1)] * 40 + [(3, -1)] * 40 + [(4, -1)]))
  for k in range(3):
    frames_then(w, 2 * (k + 1))
    w.card_stall_steps = 10
    w.run(1.5)
  w.run(5.)
  assert w.bridge.timing_ended == 3 and w.bridge.latch == B.BL_TIMING
  assert len(w.frames) == 6


def test_a_stalled_planner_mid_tap_does_not_stretch_or_repeat_it():
  w = ready(one_down())
  frames_then(w, 2)
  w.run(10., plan_stall=True)
  assert [(d, n) for _, d, n, _ in w.taps()] == [(-1, 5)]  # ended on the bridge's own count


@pytest.mark.parametrize("k", [1, 2, 3, 4])
def test_a_physical_press_on_each_frame_of_a_tap_stops_it_in_that_step(k):
  w = ready(one_down())
  frames_then(w, k)
  w.button = "accel"
  w.run(0.2)
  w.button = None
  w.run(5.)
  assert len(w.frames) <= k + 1                            # at worst the frame of the step that saw his press
  assert w.bridge.timing_ended == 0 and w.bridge.latch == B.BL_NONE
  assert w.bridge.R == w.dash                              # the number is his


def test_no_tap_starts_in_a_step_without_a_wheel_counter_step():
  w = ready(one_down())
  w.run(3.)
  first = next(r for r in w.trace if r["frame"])
  i = w.trace.index(first)
  assert w.trace[i - 1]["counter"] != first["counter"]     # the first frame left in the step the counter advanced


def test_a_request_that_meets_no_counter_step_lapses():
  w = ready(one_down())
  w.wheel_stop = True                                      # no wheel frame, so no counter step ever comes
  w.run(3.)
  assert not w.frames and w.bridge.refusal_mask & (1 << B.BR_ROW_TIMING)


def test_two_taps_keep_their_release_time():
  w = ready(Script([(0, 0)] * 3 + [(1, -1)] * 4 + [(2, -1)]))      # the second request only 0.2 s after the first
  w.run(3.)
  assert len(w.taps()) == 1 and w.bridge.refusal_mask & ((1 << B.BR_ROW_RATE) | (1 << B.BR_ROW_BUSY))
  assert not w.bridge.gate.latched                         # refused by the first half before the gate had to


# ------------------------------------------------------------------------------------------ faults and latches
def test_blocked_frames_latch():
  w = ready(Script([(0, 0)] * 3 + [(1, -1)] * 40 + [(2, +1)]))
  frames_then(w, 3)
  w.tx_blocked += 1                                        # pandaStates.safetyTxBlocked moved during the tap
  w.run(5.)
  assert w.bridge.latch == B.BL_TX_BLOCKED and len(w.taps()) == 1 and len(w.frames) <= 4


def test_tx_blocked_long_after_a_tap_is_not_ours():
  w = ready(one_down())
  w.run(5.)
  w.tx_blocked += 3
  w.run(1.)
  assert w.bridge.latch == B.BL_NONE


def test_selfdrived_asking_for_a_button_itself_latches():
  core = B.BridgeCore(L.ARM_ONCE)
  core.step(B.BridgeStep(now=1.0, icbm_button=True))
  assert core.latch == B.BL_ICBM


def test_a_tap_in_a_step_with_a_cancel_frame_is_removed_by_the_gate_and_latches():
  w = ready(one_down())
  frames_then(w, 1)
  n = len(w.frames)
  w.cc_cancel = True                                       # sunnypilot cancels ACC while the tap is open
  w.run(0.1)
  assert len(w.frames) == n                                # the first half stopped raising the level at once
  w.run(3., cc_cancel=False)
  assert len(w.frames) == n and not w.bridge.gate.latched  # ... so the gate never had to act


def test_metric_units_never_tap():
  core = B.BridgeCore(L.ARM_ONCE)
  s = B.BridgeStep(now=0., enabled=True, dash=65, v_ego_mph=65., metric=True)
  out = []
  for i in range(1200):
    s = dataclasses.replace(s, now=i * DT_CARD, counter=(i // 2) & 0xF, req_new=(i % 5 == 0), req_age=0.01, req_armed=True,
                            req_session=5, req_seq=(i // 100), req_dir=-1, req_dash=65)
    out.append(core.step(s))
  assert not any(out) and core.refusal_mask == 1 << B.BR_ROW_ACC


def test_test_word_limits_hold_against_a_flooding_script():
  """Section 14 (R7): under the test word a wrong script cannot send more than eight taps or go 3 mph down."""
  seqs = [(0, 0)] * 3
  for k in range(1, 400):
    seqs += [(k, -1 if (k // 6) % 2 == 0 else +1)] * 22
  w = ready(Script(seqs), word=L.ARM_TEST)
  w.run(400.)
  assert len(w.taps()) == L.BR_TEST_MAX_TAPS == 8
  assert min(r["dash"] for r in w.trace) == 65 - L.BR_TEST_OFFSET_MAX_MPH and max(r["dash"] for r in w.trace) == 65
  assert w.bridge.refusal_mask & (1 << B.BR_ROW_TEST) and w.bridge.refusal_mask & (1 << B.BR_ROW_OFFSET)


def test_bridge_budget_latches_a_sawing_script(monkeypatch):
  seqs = [(0, 0)] * 3
  for k in range(1, 2000):
    seqs += [(k, -1 if k % 2 else +1)] * 12
  w = ready(Script(seqs))
  w.run(120.)
  assert w.bridge.latch == B.BL_BUDGET and len(w.taps()) == L.BR_BUDGET_60S
  n = len(w.frames)
  w.run(120.)
  assert len(w.frames) == n                                # latched for the drive
  assert min(r["dash"] for r in w.trace) >= 64 and max(r["dash"] for r in w.trace) <= 65


def test_the_real_controller_sees_a_bridge_that_is_off_as_missed_taps_and_hard_latches():
  """Section 10: a bridge latch (or a bridge that card switched off after an exception) is silent in card. The
  controller sees taps that are not confirmed, hard latches after two and raises the message."""
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(7.5)
  w.bridge._set_latch(B.BL_GATE)
  w.run(10.)
  assert w.core.hard_latch == LC.SC_TWO_MISSED and any(o.message for o in w.outs)
  assert w.bridge.refusals >= 2 and w.bridge.refusal_mask == 1 << B.BR_ROW_LATCHED
  seq = w.core.seq
  w.run(30.)
  assert w.core.seq == seq


# ------------------------------------------------------------------------------------------ the core alone, step by step
class Bench:
  """BridgeCore alone, one BridgeStep per call, with the clock, the wheel counter and the message stream in the
  test's hands (the World of live_sim.py fixes all three). An armed fresh message of one session arrives on every
  fifth step. ask=-1 or +1 makes this step's message the one whose sequence number rose by one. Nothing moves the
  dash but the test (tap() lets the tap it asked for land)."""

  def __init__(self, dash=65, v_mph=65., word=L.ARM_ONCE):
    self.core = B.BridgeCore(word)
    self.t, self.n, self.counter, self.seq, self.dir = 100., 0, 0, 0, 0
    self.kw = dict(enabled=True, dash=dash, v_ego_mph=v_mph)
    self.levels = []                                       # (t, level) of every step

  def step(self, dt=DT_CARD, adv=None, ask=0, age=0.01, msg=None, **kw):
    self.kw.update(kw)
    self.n += 1
    self.t = round(self.t + dt, 6)
    self.counter = (self.counter + ((1 if self.n % 2 == 0 else 0) if adv is None else adv)) & 0xF
    if ask:
      self.seq, self.dir = self.seq + 1, ask
    new = bool(ask) or (self.n % 5 == 0 if msg is None else msg)
    s = B.BridgeStep(now=self.t, counter=self.counter, req_new=new, req_age=age, req_armed=True, req_session=5,
                     req_seq=self.seq, req_dir=self.dir, req_dash=self.kw["dash"], **self.kw)
    level = self.core.step(s)
    self.levels.append((self.t, level))
    return level

  def run(self, seconds, **kw):
    for _ in range(int(round(seconds / DT_CARD))):
      self.step(**kw)
    return self

  def raised(self, since=0.):
    return [(t, lv) for t, lv in self.levels if lv and t >= since]

  def tap(self, direction, lands=True):
    """Ask for one tap, let it run, and (lands) let the dash answer it 0.2 s after the request."""
    n = len(self.raised())
    self.step(ask=direction)
    self.run(0.2)
    got = len(self.raised()) > n
    if got and lands:
      self.kw["dash"] += direction
    self.run(1.2)
    return got


def engaged(dash=65, v_mph=65., below=0, **kw):
  """A bench past the engagement age with R at `dash`, and the dash `below` mph under R by the bridge's own taps."""
  b = Bench(dash=dash, v_mph=v_mph, **kw)
  b.run(6.)
  assert b.core.R == dash and not b.raised()
  for _ in range(below):
    assert b.tap(-1)
  assert b.kw["dash"] == dash - below and b.core.R == dash and b.core.latch == B.BL_NONE and not b.core.stopped
  return b


def test_the_bench_gets_a_tap_in_each_direction_when_nothing_is_wrong():
  b = engaged(below=2)
  assert b.tap(+1) and b.tap(-1) and b.core.refusals == 0
  # six raised steps and not five: with no frame gate counting frames the first half closes on its own count
  assert [lv for _, lv in b.raised()].count(1) == L.BR_STEPS_PER_TAP_MAX and b.kw["dash"] == 63


# ---- review S1: a truck speed that is not a number
@pytest.mark.parametrize("v", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize("direction", [-1, +1])
def test_a_truck_speed_that_is_not_a_finite_number_never_gets_a_tap(v, direction):
  """NaN compares False with everything, so 'speed under 50' written as v < 50 let a NaN truck speed through the
  floor. Not finite is refused in both directions."""
  b = engaged(below=2)
  n = len(b.raised())
  b.run(1., v_ego_mph=v)
  assert not b.tap(direction) and len(b.raised()) == n
  assert b.core.refusals == 1 and b.core.latch == B.BL_NONE
  b.run(1., v_ego_mph=65.)
  assert b.tap(direction)                                  # and nothing is left latched when the speed is a number again


def test_the_floor_row_itself_refuses_a_nan_speed(monkeypatch):
  """The same with the validity check taken away: the comparison of the floor row is written so that NaN refuses."""
  monkeypatch.setattr(B.math, "isfinite", lambda x: True)
  b = engaged(below=2)
  b.run(1., v_ego_mph=float("nan"))
  assert not b.tap(-1) and b.core.last_refusal == B.BR_ROW_FLOOR


def test_a_speed_that_stops_being_a_number_ends_an_open_tap():
  b = engaged(below=2)
  n = len(b.raised()) + 2
  b.step(ask=-1)
  while len(b.raised()) < n:                               # two raised steps into the tap
    b.step()
  b.run(1., v_ego_mph=float("nan"))
  assert len(b.raised()) == n and b.core.timing_ended == 0


def test_tap_bridge_reads_a_non_finite_speed_as_car_state_not_valid(tmp_path):
  import types
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_arming import Arming
  arm = tmp_path / "armed"
  arm.write_bytes(b"once")
  tb = B.TapBridge(Arming(str(arm), str(tmp_path / "kill")))
  assert tb.arming.armed
  seen = []
  tb.core.step = lambda s: seen.append(s) or 0
  ns = types.SimpleNamespace
  none = B.SendButtonState.none
  for v in (29.0, float("nan"), float("inf")):
    CS = ns(buttonEvents=[], accFaulted=False, brakePressed=False, gasPressed=False, leftBlinker=False, rightBlinker=False,
            vEgo=v, canValid=True, standstill=False,
            cruiseState=ns(enabled=True, available=True, nonAdaptive=False, speedCluster=29.0, speed=29.0, standstill=False))
    CC = ns(enabled=True, cruiseControl=ns(cancel=False, resume=False))
    CC_SP = ns(intelligentCruiseButtonManagement=ns(sendButton=none))
    sm = {"longitudinalPlanSP": ns(ramShadow=ns(liveArmed=True, liveSessionId=1, liveTapSeq=0, liveTapDir=0, liveTapDashMph=65)),
          "pandaStates": []}
    sm = type("SM", (dict,), {"logMonoTime": {"longitudinalPlanSP": 1}})(sm)
    assert tb.before_apply(CS, CC, CC_SP, sm, ns(CS=ns(button_counter=0, button_states={})), 2_000_000_000, False) is None
  assert [s.cs_valid for s in seen] == [True, False, False]


# ---- review S2 (and the accel-in-flight test of S5): an accel tap that is not answered keeps counting against R
def accel_flood(latency):
  """Two taps down that land at once, then a module that answers accel taps `latency` late and a controller that
  asks for another accel tap every 1.1 s for a minute, whatever the dash shows."""
  seqs = [(0, 0)] * 3 + [(1, -1)] * 30 + [(2, -1)] * 30
  for k in range(3, 60):
    seqs += [(k, +1)] * 22
  w = ready(Script(seqs))
  w.run(3.1)
  assert w.dash == 63 and w.bridge.R == 65 and len(w.taps()) == 2
  w.latency = latency
  w.run(70.)
  return w


@pytest.mark.parametrize("latency", [0.08, 1.5, 2.3, 2.5, 3.5, 4.0, 9.0, 30.0])
def test_a_wrong_controller_and_a_slow_module_never_end_above_r(latency):
  """The review's probe: with the ceiling forgetting an unanswered accel tap after 2.15 s the dash ended at R plus 1
  for a module that answers after 2.3 s, plus 2 at 3.5 s, plus 3 at 5.0 s. And at 1.5 s (review S5): the dash must end
  exactly at R with the row in the refusal mask, which no test showed before."""
  w = accel_flood(latency)
  assert max(r["dash"] for r in w.trace) == 65 == w.bridge.R and w.dash == 65
  assert sum(1 for _, d, _, _ in w.taps() if d > 0) == 2   # two accel taps for 2 mph of room, never a third
  if latency > 0.5:
    assert w.bridge.refusal_mask & (1 << B.BR_ROW_ACCEL_IN_FLIGHT)


def test_an_unanswered_accel_tap_counts_until_r_is_taken_again():
  b = engaged(below=2)                                     # R 65, dash 63
  assert b.tap(+1, lands=False)
  b.run(120.)                                              # two minutes later it still counts: one more fits, not two
  assert b.tap(+1, lands=False)
  b.run(300.)
  assert not b.tap(+1) and b.core.last_refusal == B.BR_ROW_ACCEL_IN_FLIGHT
  assert b.tap(-1) and b.tap(+1) and not b.tap(+1)         # a tap down makes room for one that lands; the two still count
  assert b.kw["dash"] == 63 and b.core.R == 65 and b.core.latch == B.BL_NONE and not b.core.stopped
  # a new engagement takes a new R and starts the count again
  b.run(1., enabled=False)
  b.run(6., enabled=True)
  assert b.core.R == 63 and b.tap(-1) and b.tap(-1)
  assert b.tap(+1) and b.tap(+1) and b.kw["dash"] == 63


def test_a_physical_press_takes_r_again_and_empties_the_count():
  b = engaged(below=3)                                     # R 65, dash 62
  assert b.tap(+1, lands=False) and b.tap(+1, lands=False) and b.tap(+1, lands=False)
  assert not b.tap(+1)
  b.run(0.1, button=True)                                  # he presses: whatever the dash shows when he stops is R
  b.run(2., button=False)
  assert b.core.R == 62 and b.tap(-1) and b.tap(+1) and b.kw["dash"] == 62


def test_a_tap_seen_to_land_blocks_nothing():
  b = engaged(below=3)
  assert b.tap(+1) and b.tap(+1) and b.tap(+1) and b.kw["dash"] == 65 and b.core.refusals == 0
  assert not b.tap(+1) and b.core.last_refusal == B.BR_ROW_CEILING


# ---- review F1: the same for decel taps, against the offset row and the floor row
def decel_flood(latency, dash=65):
  """A controller that asks for another decel tap every 0.55 s for two minutes, whatever the dash shows, and a
  module that answers `latency` late."""
  seqs = [(0, 0)] * 3
  for k in range(1, 220):
    seqs += [(k, -1)] * 11
  w = ready(Script(seqs), dash=dash, latency=latency)
  w.run(120. + latency)
  return w


@pytest.mark.parametrize("latency", [0.08, 0.6, 1.0, 2.0, 5.0, 20.0, 45.0])
def test_a_wrong_controller_and_a_slow_module_never_end_under_r_minus_10(latency):
  """The focused review's probe (F1): with the offset row reading the dash as shown, an always-down controller and a
  module that answers after 1.0 s ended at R minus 11, minus 13 at 2.0 s, minus 19 at 5 s and at the module's own
  20 mph minimum at 20 s."""
  w = decel_flood(latency)
  assert w.bridge.R == 65 and not w._landing               # every tap that was sent has had its answer
  assert min(r["dash"] for r in w.trace) >= 65 - L.BR_OFFSET_MAX_MPH and max(r["dash"] for r in w.trace) == 65
  assert sum(1 for _, d, _, _ in w.taps() if d < 0) <= L.BR_OFFSET_MAX_MPH
  if latency <= 0.6:
    assert w.dash == 55 and len(w.taps()) == 10            # a module that answers in time is taken to the limit itself
    assert w.bridge.refusal_mask & (1 << B.BR_ROW_OFFSET)


@pytest.mark.parametrize("latency", [0.08, 1.0, 5.0, 20.0])
def test_a_wrong_controller_and_a_slow_module_never_end_under_the_floor(latency):
  """The same probe with R at 52: the dash went to 49 at 1.0 s and to 41 at 5 s."""
  w = decel_flood(latency, dash=52)
  assert w.bridge.R == 52 and not w._landing
  assert min(r["dash"] for r in w.trace) >= L.BR_FLOOR_MPH and len(w.taps()) <= 2
  if latency <= 0.6:
    assert w.dash == 50 and len(w.taps()) == 2 and w.bridge.refusal_mask & (1 << B.BR_ROW_FLOOR)


def test_an_unanswered_decel_tap_counts_against_the_offset_until_r_is_taken_again():
  b = engaged(below=7)                                     # R 65, dash 58
  assert b.tap(-1, lands=False)
  b.run(120.)                                              # two minutes later it still counts: two more fit, not three
  assert b.tap(-1, lands=False) and b.tap(-1)
  assert b.kw["dash"] == 57 and b.core.refusals == 0
  n = len(b.raised())
  assert not b.tap(-1) and len(b.raised()) == n and b.core.last_refusal == B.BR_ROW_OFFSET
  assert b.core.refusal_mask == 1 << B.BR_ROW_OFFSET
  assert b.tap(+1) and b.tap(-1) and not b.tap(-1)         # a tap up makes room for one that lands; the two still count
  assert b.kw["dash"] == 57 and b.core.R == 65 and b.core.latch == B.BL_NONE and not b.core.stopped
  # a new engagement takes a new R and starts the count again
  b.run(1., enabled=False)
  b.run(6., enabled=True)
  assert b.core.R == 57 and all(b.tap(-1) for _ in range(7)) and b.kw["dash"] == 50 and not b.tap(-1)


def test_an_unanswered_decel_tap_counts_against_the_floor():
  b = engaged(dash=53)                                     # R 53: the floor is 3 taps away, the offset 10
  assert b.tap(-1, lands=False) and b.tap(-1) and b.tap(-1, lands=False)
  n = len(b.raised())
  assert b.kw["dash"] == 52 and not b.tap(-1) and len(b.raised()) == n
  assert b.core.refusal_mask == 1 << B.BR_ROW_FLOOR and b.core.last_refusal == B.BR_ROW_FLOOR


def test_a_physical_press_takes_r_again_and_empties_the_decel_count():
  b = engaged(below=8)                                     # R 65, dash 57
  assert b.tap(-1, lands=False) and b.tap(-1, lands=False) and not b.tap(-1)
  b.run(0.1, button=True)                                  # he presses: whatever the dash shows when he stops is R
  b.run(2., button=False)
  assert b.core.R == 57 and b.tap(-1) and b.kw["dash"] == 56


def test_a_decel_tap_seen_to_land_blocks_nothing():
  b = engaged(below=9)
  assert b.tap(-1) and b.kw["dash"] == 55 and b.core.refusals == 0
  assert not b.tap(-1) and b.core.last_refusal == B.BR_ROW_OFFSET


# ---- review S1 (2026-12-11, v2.4): an ignored decel tap is released once the dash is settled back at R
def test_an_ignored_decel_tap_is_released_when_it_is_old_and_the_dash_is_settled_at_r():
  b = engaged()                                            # R 65, dash 65
  t0 = b.t
  assert b.tap(-1, lands=False) and b.core._down_open and b.kw["dash"] == 65
  b.run(L.BR_DOWN_RELEASE_AGE_S - 2.0 - (b.t - t0))        # 58 s after the request: still counted
  assert len(b.core._down_open) == 1 and b.core.down_released == 0
  b.run(2.5)                                               # 60 s after its first frame: released
  assert b.core._down_open == [] and b.core.down_released == 1
  assert b.core.R == 65 and b.core.refusals == 0 and b.core.latch == B.BL_NONE and not b.core.stopped
  # ten taps fit again, and the eleventh does not
  assert all(b.tap(-1) for _ in range(10)) and b.kw["dash"] == 55 and not b.tap(-1)
  assert b.core.last_refusal == B.BR_ROW_OFFSET


def test_no_release_while_the_dash_is_under_r_however_old_the_tap():
  b = engaged(below=7)                                     # R 65, dash 58
  assert b.tap(-1, lands=False)
  b.run(300.)
  assert len(b.core._down_open) == 1 and b.core.down_released == 0
  assert b.tap(-1, lands=False) and b.tap(-1) and not b.tap(-1)   # as before: two more fit, not three


def test_the_release_waits_for_the_dash_to_have_stood_at_r_and_for_the_bridge_to_have_been_quiet():
  # the dash comes back to R (somebody's taps up, here the test moving it inside the settle rules) late: the old tap
  # is released only BR_DOWN_RELEASE_QUIET_S after the dash last changed
  b = engaged()
  assert b.tap(-1, lands=False)                            # ignored
  assert b.tap(-1) and b.kw["dash"] == 64                  # one that lands
  b.run(70.)
  assert len(b.core._down_open) == 1                       # old enough, but the dash is not at R
  assert b.tap(+1) and b.kw["dash"] == 65                  # the bridge's own tap up brings it back (tap() runs 1.4 s)
  t_back = b.t - 1.2
  assert len(b.core._down_open) == 1
  b.run(L.BR_DOWN_RELEASE_QUIET_S - 1.2 - 0.3)             # 0.3 s short of the quiet time after the dash changed
  assert len(b.core._down_open) == 1, b.t - t_back
  b.run(0.6)
  assert b.core._down_open == [] and b.core.down_released == 1
  # an own tap in the quiet time, seen to land or not, starts the wait again: the bridge is not quiet
  b = engaged()
  assert b.tap(-1, lands=False)
  b.run(L.BR_DOWN_RELEASE_AGE_S - 4.0)
  assert b.tap(-1, lands=False)                            # a second ignored tap 57 s after the first
  b.run(2.0)                                               # the first is 60 s old now, the last frame 3 s ago
  assert len(b.core._down_open) == 2
  b.run(2.5)
  assert len(b.core._down_open) == 1 and b.core.down_released == 1    # the first only: the second is 6 s old


def test_the_quiet_time_runs_from_the_last_change_of_the_dash_not_only_from_the_last_own_frame():
  """A tap up that the unit answers 1.8 s late: the dash is back at R 1.8 s after the bridge's last frame. The old
  tap is released 5 s after the dash changed, not 5 s after the frame."""
  b = engaged()
  assert b.tap(-1, lands=False) and b.tap(-1) and b.kw["dash"] == 64
  b.run(70.)
  n = len(b.raised())
  b.step(ask=+1)
  b.run(1.8)
  assert len(b.raised()) > n
  t_frame = b.raised()[-1][0]
  b.kw["dash"] = 65                                        # the landing, inside the 2 s in which it is still the tap's
  t_change = b.t
  b.run(t_frame + L.BR_DOWN_RELEASE_QUIET_S + 0.3 - b.t)   # 5.3 s after the last frame, 3.6 s after the change
  assert b.core.latch == B.BL_NONE and not b.core.stopped and b.core._up_open == []
  assert len(b.core._down_open) == 1 and b.core.down_released == 0
  b.run(t_change + L.BR_DOWN_RELEASE_QUIET_S + 0.3 - b.t)
  assert b.core._down_open == [] and b.core.down_released == 1


@pytest.mark.parametrize("what", ["stopped", "latched", "button", "disarmed", "acc off"])
def test_nothing_is_released_while_the_bridge_is_out_or_the_driver_is_at_the_buttons(what):
  b = engaged()
  assert b.tap(-1, lands=False)
  b.run(50.)
  if what == "stopped":
    b.core.stopped = True
  elif what == "latched":
    b.core._set_latch(B.BL_BUDGET)
  elif what == "disarmed":
    b.core.armed = False
  hold = dict(button=True) if what == "button" else dict(enabled=False) if what == "acc off" else {}
  b.run(30., **hold)
  if what in ("button", "acc off"):
    assert len(b.core._down_open) == 1 and b.core.down_released == 0
    b.run(6., button=False, enabled=True)
    assert b.core._down_open == [] and b.core.down_released == 0     # emptied by the R rule, not by a release
  else:
    assert len(b.core._down_open) == 1 and b.core.down_released == 0


def test_at_most_twenty_taps_are_released_in_a_drive():
  b = engaged()
  for k in range(3):
    for _ in range(10):
      assert b.tap(-1, lands=False)
    assert not b.tap(-1) and b.core.last_refusal == B.BR_ROW_OFFSET     # ten ignored taps: the count alone refuses
    b.run(L.BR_DOWN_RELEASE_AGE_S + 1.0)
    assert len(b.core._down_open) == (0 if k < 2 else 10)
  assert b.core.down_released == L.BR_DOWN_RELEASE_MAX_DRIVE == 20
  b.run(600.)
  assert len(b.core._down_open) == 10 and not b.tap(-1) and b.kw["dash"] == 65
  # a new engagement empties the list as ever, and the drive's allowance stays used up
  b.run(1., enabled=False)
  b.run(6., enabled=True)
  assert b.core._down_open == [] and b.tap(-1, lands=False)
  b.run(L.BR_DOWN_RELEASE_AGE_S + 6.0)
  assert len(b.core._down_open) == 1 and b.core.down_released == 20


@pytest.mark.parametrize("latency", [50.0, 55.0, 59.0])
def test_with_the_release_a_slow_module_still_never_ends_under_r_minus_10_or_the_floor(latency):
  """Review F1 again, with the release of S1 in place: a unit that answers inside BR_DOWN_RELEASE_AGE_S of the
  tap's first frame. No tap that can still land has been released, so the limits hold exactly."""
  for dash, low in ((65, 55), (52, 50)):
    w = decel_flood(latency, dash=dash)
    w.run(200.)
    assert w.bridge.R == dash and not w._landing
    assert min(r["dash"] for r in w.trace) >= low and max(r["dash"] for r in w.trace) == dash
    assert w.bridge.down_released == 0 and w.bridge.stopped


def test_a_unit_that_ignores_every_tap_never_moves_the_dash_and_gets_thirty_taps_in_a_drive():
  w2 = ready(Script([(0, 0)] * 3 + [(k, -1) for k in range(1, 4000) for _ in range(11)]), dash=65)
  w2.drop_taps = 10 ** 9
  w2.run(900.)
  down = [t for t, d, _, _ in w2.taps() if d < 0]
  assert len(down) == L.BR_OFFSET_MAX_MPH + L.BR_DOWN_RELEASE_MAX_DRIVE == 30
  assert {r["dash"] for r in w2.trace} == {65} and w2.bridge.down_released == 20 and len(w2.bridge._down_open) == 10
  assert w2.bridge.latch == B.BL_NONE and not w2.bridge.stopped
  # never more than ten out at a time: a tap starts only when fewer than ten earlier ones are younger than the release age
  for i, t in enumerate(down):
    assert sum(1 for x in down[:i] if t - x < L.BR_DOWN_RELEASE_AGE_S - 0.1) <= L.BR_OFFSET_MAX_MPH - 1, (i, t)


@pytest.mark.parametrize("latency", [61.0, 75.0, 200.0])
def test_a_unit_that_answers_later_than_the_release_age_is_bounded_and_stops_the_engagement(latency):
  """Outside what F1 can keep once taps are released (live_constants, at BR_DOWN_RELEASE_AGE_S): a unit that
  executes a button press more than a minute late. The excess over R minus 10 is at most the drive's allowance, and
  the first late landing is an unknown change that stops the engagement."""
  w = decel_flood(latency)
  w.run(600.)
  assert not w._landing and w.bridge.stopped
  lo = min(r["dash"] for r in w.trace)
  assert 65 - L.BR_OFFSET_MAX_MPH - L.BR_DOWN_RELEASE_MAX_DRIVE <= lo < 65 - L.BR_OFFSET_MAX_MPH
  if latency == 61.0:
    assert lo == 54 and w.bridge.down_released == 1        # one tap released at 60 s, the first landing at 61 s stops it


def timed(events, flood_from=None, flood_dir=-1, cycles=4000):
  """A Script from (seconds after the script starts, direction) pairs: the sequence number rises by one in that
  planner cycle. From flood_from on it rises every 0.55 s in flood_dir."""
  at = {int(round(t / 0.05)): d for t, d in events}
  seqs, seq, direction = [], 0, 0
  for i in range(cycles):
    if i in at:
      seq, direction = seq + 1, at[i]
    elif flood_from is not None and i >= int(round(flood_from / 0.05)) and (i - int(round(flood_from / 0.05))) % 11 == 0:
      seq, direction = seq + 1, flood_dir
    seqs.append((seq, direction))
  return Script(seqs)


def test_two_slow_taps_half_a_minute_apart_do_not_get_a_tap_released_that_can_still_land():
  """Why a landing takes the OLDEST entry off the list (live_constants, at BR_DOWN_RELEASE_AGE_S). A unit that
  answers decel taps after 45 s. Tap A at 0 s lands at 45 s, half a second after tap B was sent, and the bridge can
  only read that landing as B's. A tap up brings the dash back to R. At 60 s A's own entry would be old enough,
  but the tap really still out is B, 16 s old. Taking the newest entry off at the landing left A's entry, released
  it at 60 s, and a controller that then floods got ten more taps through on top of B: R minus 11."""
  w = ready(timed([(1.0, -1), (45.5, -1), (51.0, +1)], flood_from=60.0), latency=45.0)
  w.run(46.4)                                              # A has landed (46.0 s after the script started), B is out
  assert w.dash == 64 and len(w.bridge._down_open) == 1
  assert w.bridge._down_open[0] > w.t - 2.0                # ... and the entry left is B's time, not A's
  w.latency = 0.08
  w.run(6.0)                                               # the tap up lands at once: the dash is back at R
  assert w.dash == 65 and len(w.bridge._down_open) == 1
  w.latency = 45.0
  w.run(160.)
  assert not w._landing and w.bridge.R == 65
  assert min(r["dash"] for r in w.trace) >= 65 - L.BR_OFFSET_MAX_MPH, min(r["dash"] for r in w.trace)
  assert w.bridge.down_released == 0 and w.bridge.stopped    # B's landing at 90 s was nobody's: the engagement stopped


@pytest.mark.parametrize("seed", range(6))
def test_a_unit_that_ignores_taps_at_random_and_a_controller_that_floods_after_every_release(seed):
  """The release of S1 under a controller that is wrong on purpose: it taps down until the bridge refuses, taps up
  until the bridge refuses, waits long enough for every old tap to be released, and starts again. The unit ignores
  each decel tap with probability 0.3 and answers every other tap after 0.05 to 0.9 s. Own taps never take the dash under R
  minus 10 or above R, at any step, and the release does happen."""
  import random
  rnd = random.Random(seed)
  seqs, seq = [(0, 0)] * 3, 0
  for _ in range(4):
    for direction, n in ((-1, 14), (+1, 14)):
      for _k in range(n):
        seq += 1
        seqs += [(seq, direction)] * 24                    # one request every 1.2 s
    seqs += [(seq, +1)] * int(75. / 0.05)                  # quiet for 75 s
  w = ready(Script(seqs))
  frame = w._module_frame

  def module(t, dr):
    before = len(w._landing)
    w.latency = rnd.uniform(0.05, 0.9)                     # under the 1.2 s between requests: two landings never fall
                                                           # into one settle window, which the bridge reads as a misread
    frame(t, dr)
    if dr < 0 and len(w._landing) > before and rnd.random() < 0.3:
      w._landing.pop()                                     # this decel tap is ignored
  w._module_frame = module
  for _ in range(int(len(seqs) * 0.05 / DT_CARD)):
    w.step()
    assert 65 - L.BR_OFFSET_MAX_MPH <= w.dash <= 65, (w.t, w.dash)
  assert w.bridge.R == 65 and w.bridge.latch == B.BL_NONE and not w.bridge.stopped and len(w.taps()) > 40
  assert w.bridge.down_released >= 4, w.bridge.down_released


# ---- review S3: standstill and low speed
@pytest.mark.parametrize("direction", [-1, +1])
def test_no_tap_in_either_direction_at_a_standstill(direction):
  """The bridge had no standstill row: a wrong controller could send an accel frame with the truck held at a stop
  and the dash below R. The flag alone refuses, whatever the speed signal says."""
  b = engaged(below=2)
  n = len(b.raised())
  b.run(1., standstill=True)
  assert not b.tap(direction) and len(b.raised()) == n and b.core.last_refusal == B.BR_ROW_LOW_SPEED
  b.run(1., standstill=False)
  assert b.tap(direction) and b.core.latch == B.BL_NONE


def test_no_accel_tap_with_the_truck_under_the_accel_floor():
  b = engaged(below=2)
  for v, ok in ((0., False), (20., False), (L.BR_ACCEL_MIN_MPH - 0.1, False), (float("nan"), False), (L.BR_ACCEL_MIN_MPH, True)):
    b.run(1., v_ego_mph=v)
    assert b.tap(+1) is ok, v
  assert b.core.refusal_mask & (1 << B.BR_ROW_LOW_SPEED) and b.kw["dash"] == 64
  # the decel floor is its own row and is higher
  b.run(1., v_ego_mph=45.)
  assert not b.tap(-1) and b.core.last_refusal == B.BR_ROW_FLOOR


def test_the_low_speed_row_itself_refuses_a_nan_speed(monkeypatch):
  monkeypatch.setattr(B.math, "isfinite", lambda x: True)
  b = engaged(below=2)
  b.run(1., v_ego_mph=float("nan"))
  assert not b.tap(+1) and b.core.last_refusal == B.BR_ROW_LOW_SPEED


@pytest.mark.parametrize("direction", [-1, +1])
def test_a_standstill_flag_ends_an_open_tap(direction):
  b = engaged(below=2)
  n = len(b.raised()) + 2
  b.step(ask=direction)
  while len(b.raised()) < n:
    b.step()
  b.run(1., standstill=True)
  assert len(b.raised()) == n and b.core.timing_ended == 0


def test_an_accepted_accel_request_lapses_if_the_truck_stops_before_the_wheel_frame():
  b = engaged(below=2)
  n = len(b.raised())
  b.step(ask=+1, adv=0)                                    # accepted, waiting for a wheel-counter step
  assert b.core._start is not None
  b.step(adv=1, standstill=True)
  assert b.core._start is None and len(b.raised()) == n and b.core.refusals == 1


def test_tap_bridge_reads_standstill_from_the_module_and_from_the_wheels(tmp_path):
  import types
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_arming import Arming
  arm = tmp_path / "armed"
  arm.write_bytes(b"once")
  tb = B.TapBridge(Arming(str(arm), str(tmp_path / "kill")))
  seen = []
  tb.core.step = lambda s: seen.append(s) or 0
  ns = types.SimpleNamespace
  for cruise_ss, wheel_ss in ((False, False), (True, False), (False, True)):
    CS = ns(buttonEvents=[], accFaulted=False, brakePressed=False, gasPressed=False, leftBlinker=False, rightBlinker=False,
            vEgo=29.0, canValid=True, standstill=wheel_ss,
            cruiseState=ns(enabled=True, available=True, nonAdaptive=False, speedCluster=29.0, speed=29.0, standstill=cruise_ss))
    CC = ns(enabled=True, cruiseControl=ns(cancel=False, resume=False))
    CC_SP = ns(intelligentCruiseButtonManagement=ns(sendButton=B.SendButtonState.none))
    sm = type("SM", (dict,), {"logMonoTime": {"longitudinalPlanSP": 1}})(
      {"longitudinalPlanSP": ns(ramShadow=ns(liveArmed=True, liveSessionId=1, liveTapSeq=0, liveTapDir=0, liveTapDashMph=65)),
       "pandaStates": []})
    tb.before_apply(CS, CC, CC_SP, sm, ns(CS=ns(button_counter=0, button_states={})), 2_000_000_000, False)
  assert [s.standstill for s in seen] == [False, True, True]


# ---- review S5: four limits that no test could catch. Each test here fails when its limit is taken away, and only
# that limit (results/live_cap_build/fixup_notes.md has the mutation runs)
def test_s5_accel_in_flight_one_tap_of_room_takes_one_tap():
  """The row at its simplest: R minus 1, one accel tap sent and not yet answered, a second request. (With
  BR_UNCONFIRMED_S at 0 nothing failed before. The slow-module runs above are the closed-loop form.)"""
  b = engaged(below=1)                                     # R 65, dash 64
  assert b.tap(+1, lands=False)
  n = len(b.raised())
  assert not b.tap(+1) and len(b.raised()) == n
  assert b.core.refusals == 1 and b.core.refusal_mask == 1 << B.BR_ROW_ACCEL_IN_FLIGHT


@pytest.mark.parametrize("age,fresh", [(0.0, True), (0.19, True), (0.21, False), (1.0, False), (5.0, False), (-0.01, False),
                                       (float("nan"), False), (float("inf"), False)])
def test_s5_request_freshness_at_the_step(age, fresh):
  """Section 7.2 item 2: a message older than 0.2 s when card read it asks for nothing. The World of live_sim.py never
  delivers an old message, and the assert this replaces could not fail."""
  b = engaged()
  n = len(b.raised())
  b.step(ask=-1, age=age)
  b.run(0.3)
  assert (len(b.raised()) > n) is fresh
  if not fresh:
    assert b.core.refusals == 1 and b.core.last_refusal == B.BR_ROW_STALE and b.core.seq_acted == 0
  assert b.core.seq_faults == 0 and b.core.latch == B.BL_NONE


def test_s5_a_fresh_message_right_after_a_stale_one_is_not_a_request():
  """Both messages of the pair must be fresh: plus one against a stale baseline is refused, and the next plus one
  between two fresh messages is a request again."""
  b = engaged()
  n = len(b.raised())
  b.step(msg=True, age=0.5)                                # an old message, same sequence number
  b.step(ask=-1, age=0.01)                                 # the very next message: fresh, plus one
  b.run(0.5)
  assert len(b.raised()) == n and b.core.refusals == 1 and b.core.last_refusal == B.BR_ROW_STALE
  assert b.tap(-1) and b.core.refusals == 1


def open_tap(direction=-1, raised=2):
  b = engaged(below=1 if direction > 0 else 0)
  n = len(b.raised()) + raised
  b.step(ask=direction)
  while len(b.raised()) < n:
    b.step()
  return b, n


def test_s5_a_40_ms_card_step_ends_the_tap_on_the_gap_rule_alone():
  """7.3 item 3, 'more than 25 ms between two card steps', with the other two timing rules out of the way: the wheel
  counter advanced by exactly one in the late step, and the tap is 60 ms old. (The 200 ms stall test trips the gap
  rule, the counter rule and the 150 ms rule together.)"""
  b, n = open_tap()
  t0 = b.raised()[-2][0]
  assert b.step(dt=0.04, adv=1) == 0
  assert b.t - t0 < L.BR_TAP_MAX_S - 0.05
  b.run(1.)
  assert len(b.raised()) == n and b.core.timing_ended == 1 and b.core.latch == B.BL_NONE


def test_s5_a_20_ms_card_step_does_not_end_the_tap():
  b, n = open_tap()
  assert b.step(dt=0.02, adv=1) == -1
  b.run(1.)
  assert len(b.raised()) == n - 2 + L.BR_STEPS_PER_TAP_MAX and b.core.timing_ended == 0


def test_s5_a_slow_wheel_counter_ends_the_tap_on_the_150_ms_rule_alone():
  """7.3 item 3, 'more than 150 ms since the first frame', alone: card steps every 10 ms without a gap and the wheel
  counter advances by one each time, but only every 50 ms."""
  b = engaged()
  n0 = len(b.raised())
  b.step(ask=-1, adv=0)
  for i in range(100):
    b.step(adv=1 if i % 5 == 0 else 0)
  r = b.raised()[n0:]
  assert 3 <= len(r) <= 4 and r[-1][0] - r[0][0] <= L.BR_TAP_MAX_S + 1e-6
  assert b.core.timing_ended == 1 and b.core.step_gap_max <= 0.0101 and b.core.latch == B.BL_NONE


# ---- fix-up of 2026-12-11, review nit N5: the first exception of the hook is kept and logged once
def test_tap_bridge_keeps_the_first_exception_and_logs_it_once_from_the_params_thread(tmp_path, monkeypatch):
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness  # noqa: F401  (installs the laptop stubs)
  from openpilot.common import swaglog
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_arming import Arming
  arm = tmp_path / "armed"
  arm.write_bytes(b"keep")
  tb = B.TapBridge(Arming(str(arm), str(tmp_path / "kill")))
  logged = []
  monkeypatch.setattr(swaglog.cloudlog, "error", lambda *a, **k: logged.append(a))
  tb.params_tick()
  assert tb.error == "" and not logged

  def boom(lst, now):
    raise ZeroDivisionError("first")
  tb.core.gate.check = boom
  with pytest.raises(ZeroDivisionError):                   # card's own try catches this and clears alive
    tb.after_apply([])
  with pytest.raises(AttributeError):                      # a second, different failure does not replace the first
    tb.before_apply(None, None, None, None, None, 0, False)
  assert tb.error == "ZeroDivisionError: first"
  tb.params_tick()
  tb.params_tick()
  assert len(logged) == 1 and "ZeroDivisionError: first" in str(logged[0])
  monkeypatch.setattr(swaglog.cloudlog, "error", boom)     # a logger that raises changes nothing
  tb._error_logged = False
  tb.params_tick()
  assert tb._error_logged
