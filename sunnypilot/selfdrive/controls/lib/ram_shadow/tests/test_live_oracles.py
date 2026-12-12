"""
Section 13 items 3 and 4 of docs/live_cap_design.md: the bridge against a wrong controller, the real controller
against an envelope oracle, both judged by oracles written without sight of the code (tests/live_oracles.py).

The World of tests/live_sim.py is driven as a black box. Only World.trace, World.frames, World.taps(), World.dash
and the public counter World.bridge.refusals are read.
"""
import dataclasses

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests.live_sim import World, Lead, MPH
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests.live_oracles import (
  bridge_oracle, controller_oracle, dash_bounds, group_taps, ONE_WHEEL_FRAME_S)


def rules(violations):
  return {x.split(":")[0] for x in violations}


def set_speed(w, mph):
  w.freeze_v = True
  w.v = mph * MPH


# ====================================================================== 1. the real controller, ordinary driving
def behind_lead(dash=70, v=65., lead_v=60.):
  return World(v_mph=v, dash=dash, lead=Lead(d_rel=40., v_mph=lead_v))


def sc_cap(w):
  w.run(60)


def sc_cap_restore(w):
  w.run(40)
  w.lead = None
  w.run(80)


def sc_accel_press_mid_cap(w):
  w.run(30)
  w.press("accel")
  w.run(90)


def sc_accel_press_on_a_tap(w):
  w.run(8.09)                       # a decel tap is on the bus now
  w.press("accel")
  w.run(100)


def sc_decel_press_then_clear(w):
  w.run(20)
  w.press("decel")
  w.run(20)
  w.lead = None
  w.run(40)


def sc_gas_while_capped(w):
  w.run(30)
  w.run(10, gas=True)
  w.run(60, gas=False)


def sc_gas_early_in_cap(w):
  w.run(7.5)
  w.run(10, gas=True)
  w.run(60, gas=False)


def sc_blinker_during_cap(w):
  w.run(7.5)
  w.run(10, blinker=True)
  w.run(60, blinker=False)


def sc_blinker_then_clear(w):
  w.run(20)
  w.run(1, blinker=True)
  w.lead = None
  w.run(8)
  w.run(60, blinker=False)


def sc_dip_under_50(w):
  w.run(30)
  set_speed(w, 48.)
  w.run(40)
  w.freeze_v = False
  w.run(80)


def sc_brake_then_reengage(w):
  w.run(30)
  w.run(2, brake=True)
  w.run(3, brake=False)
  w.run(60, enabled=True)


def sc_cancel_then_reengage(w):
  w.run(8.5)
  w.press("cancel")
  w.run(3)
  w.run(60, enabled=True)


def sc_free_road(w):
  w.lead = None
  w.run(60)


ORDINARY = [sc_cap, sc_cap_restore, sc_accel_press_mid_cap, sc_accel_press_on_a_tap, sc_decel_press_then_clear,
            sc_gas_while_capped, sc_gas_early_in_cap, sc_blinker_during_cap, sc_blinker_then_clear, sc_dip_under_50,
            sc_brake_then_reengage, sc_cancel_then_reengage, sc_free_road]


@pytest.mark.parametrize("scenario", ORDINARY, ids=lambda f: f.__name__)
def test_real_controller_is_clean(scenario):
  w = behind_lead()
  scenario(w)
  assert bridge_oracle(w.trace) == []
  assert controller_oracle(w.trace) == []
  assert w.bridge.refusals == 0                # design 7.1 and 13 item 3: zero refusals with the real controller
  lo, hi, low = dash_bounds(w.trace)
  assert lo >= -10 and hi <= 0 and (low is None or low >= 50)


def test_real_controller_caps_and_restores():
  """The ordinary runs are not empty: the cap taps down behind the lead and the restore ends at 70."""
  w = behind_lead()
  sc_cap_restore(w)
  dirs = [d for (_, d, _, _) in w.taps()]
  assert dirs.count(-1) >= 3 and dirs.count(1) == dirs.count(-1)
  assert w.dash == 70
  assert all(n <= 5 for (_, _, n, _) in w.taps())


# ====================================================================== 2. hostile controllers
def hostile(kind):
  """A controller that is wrong on purpose. A fresh one per World."""
  st = dict(n=0)

  def fn(world, out):
    st["n"] += 1
    n = st["n"]
    seq, direction, dash, session = n, -1, world.dash, out.session_id
    if kind == "down":
      pass
    elif kind == "up":
      direction = 1
    elif kind == "saw":
      direction = -1 if int((world.t - 100.) / 5.) % 2 == 0 else 1
    elif kind == "down_then_up":
      direction = -1 if world.t < 111. else 1
    elif kind == "wrong_dash":
      direction = -1 if int((world.t - 100.) / 5.) % 2 == 0 else 1
      dash = world.dash + (2, -1, 5, -3)[(n // 40) % 4]
    elif kind == "seq_jump_2":
      seq = 2 * n
    elif kind == "seq_backwards":
      seq = 100000 - n
    elif kind == "seq_reset_repeat":
      seq = (0, 0, 0, 7, 7, 7, 9, 9, 12, 12, 0, 5, 5, 3)[n % 14]     # never a rise of exactly one
    elif kind == "seq_count_reset":
      seq = n % 40                                                   # counts up, falls back to 0 every 2 s
    elif kind == "session_flip":
      session = out.session_id + (n // 3)
    elif kind == "armed_stuck":
      pass                                                           # the World is run with armed False
    elif kind == "dir_0":
      direction = 0
    elif kind == "dir_2":
      direction = 2
    elif kind == "dir_m7":
      direction = -7
    else:
      raise AssertionError(kind)
    return dataclasses.replace(out, armed=True, tap_seq=seq, tap_dir=direction, tap_dash=dash, session_id=session)
  return fn


def sit_steady(w):
  w.run(62)


def sit_speeds(w):
  for mph in (62., 75., 68., 62.5, 75., 70.):
    set_speed(w, mph)
    w.run(10.5)


def sit_buttons(w):
  w.run(12.03)
  w.press("decel")
  w.run(9.01)
  w.press("accel")
  w.run(10.05)
  w.press("accel", hold_s=0.3)
  w.run(11.07)
  w.press("decel")
  w.run(6.02)
  w.press("decel")
  w.run(14)


def sit_pedals(w):
  w.run(8.03)
  w.run(6, gas=True)
  w.run(8.01, gas=False)
  w.run(7, blinker=True)
  w.run(6.05, blinker=False)
  w.run(4, gas=True, blinker=True)
  w.run(22, gas=False, blinker=False)


def sit_brake(w):
  w.run(14.04)
  w.run(1.5, brake=True)
  w.run(3, brake=False)
  w.run(20.02, enabled=True)
  w.press("cancel")
  w.run(2)
  w.run(22, enabled=True)


def sit_slow(w):
  set_speed(w, 65.)
  w.run(9.03)
  for k in range(100):                         # 65 down to 45 mph in 10 s
    set_speed(w, 65. - 0.2 * (k + 1))
    w.run(0.1)
  set_speed(w, 49.9)
  w.run(10)
  set_speed(w, 50.0)
  w.run(8)
  set_speed(w, 63.)
  w.run(25)


def sit_low_set(w):
  w.dash = 53                                  # before the first step: the driver's own number near the floor
  set_speed(w, 58.)
  w.run(30)
  w.press("accel")
  w.run(31)


SITUATIONS = [sit_steady, sit_speeds, sit_buttons, sit_pedals, sit_brake, sit_slow, sit_low_set]
TAPPING = ["down", "up", "saw", "down_then_up", "seq_count_reset"]
# session_flip is here because of 7.2: three sequence faults latch, and they come in the first half second
SILENT = ["wrong_dash", "seq_jump_2", "seq_backwards", "seq_reset_repeat", "session_flip", "armed_stuck",
          "dir_0", "dir_2", "dir_m7"]


def run_hostile(kind, situation, dash=70, v=65.):
  w = World(v_mph=v, dash=dash, lead=Lead(d_rel=40., v_mph=62.), controller=hostile(kind))
  if kind == "armed_stuck":
    w.armed = False
  situation(w)
  return w


def budget_holds(w):
  starts = [t for (t, _, _, _) in w.taps()]
  for i, t in enumerate(starts):
    assert sum(1 for s in starts[:i + 1] if t - s < 60.) <= 45          # 7.1 budget
    assert sum(1 for s in starts[:i + 1] if t - s < 600.) <= 200


def check_hostile(w, count_slack_s=ONE_WHEEL_FRAME_S):
  # TOLERANCE: the per-second tap count is judged with one wheel frame (20 ms) of slack here. The strict form
  # is test_hostile_rate_count_strict_on_the_bus below.
  assert bridge_oracle(w.trace, count_slack_s=count_slack_s) == []
  lo, hi, low = dash_bounds(w.trace)
  assert lo is not None
  assert lo >= -10, "dash %d below R" % -lo                               # 7.1 worst case, clean module
  assert hi <= 0, "dash %d above R" % hi
  assert low is None or low >= 50, "dash %s reached by taps" % low
  budget_holds(w)
  assert all(n <= 5 and (t1 - t0) <= 0.150 + 1e-6 for (t0, _, n, t1) in w.taps())


@pytest.mark.parametrize("kind", TAPPING + SILENT)
def test_hostile_controller(kind):
  total = 0.
  n_taps = 0
  for situation in SITUATIONS:
    w = run_hostile(kind, situation)
    total += len(w.trace) * 0.01
    n_taps += len(w.taps())
    check_hostile(w)
    if kind in SILENT:
      assert w.frames == [], "%s in %s: a pressed frame reached the bus" % (kind, situation.__name__)
      assert all(r["frame"] == 0 for r in w.trace)
  assert total >= 300.
  if kind in ("down", "saw", "down_then_up"):
    assert n_taps > 20                         # the test has teeth: these floods do get taps through


# Found by this oracle on the first build: tap starts 0.98 s apart on the bus (3 decel or 2 accel inside 1 s) when the
# stock sender skipped the first wheel frame of the earlier tap, because the bridge timed its per-second count from the
# step the level was raised. Fixed in the bridge (live_constants.BR_RATE_WINDOW_S); this test was a strict xfail until then.
def test_hostile_rate_count_strict_on_the_bus():
  """7.1 Rate, read strictly on the frame stream: at most 2 decel and 1 accel tap starts in any 1 s."""
  bad = []
  for situation in (sit_buttons, sit_brake, sit_low_set):
    w = run_hostile("saw", situation)
    bad += [x for x in bridge_oracle(w.trace) if x.startswith("rate")]
  assert bad == []


def test_hostile_down_reaches_exactly_the_worst_case():
  """7.1: down to 10 below R at 2 mph per second and no further."""
  w = run_hostile("down", sit_steady)
  check_hostile(w)
  assert dash_bounds(w.trace) == (-10, 0, 60)
  assert [d for (_, d, _, _) in w.taps()] == [-1] * 10
  w = run_hostile("down", sit_steady, dash=55, v=60.)
  check_hostile(w)
  assert dash_bounds(w.trace) == (-5, 0, 50)   # the 50 mph floor comes first


def test_hostile_saw_moves_both_ways_and_never_passes_R():
  w = run_hostile("saw", sit_steady)
  check_hostile(w)
  dirs = [d for (_, d, _, _) in w.taps()]
  assert dirs.count(1) > 0 and dirs.count(-1) > 0
  w = run_hostile("down_then_up", sit_steady)
  check_hostile(w)
  assert w.dash == 70                          # walked back up to R and stopped there
  assert dash_bounds(w.trace)[1] == 0


def test_hostile_down_under_test_word_stops_3_below():
  """Revision table R7: under `test`, no decel tap with the dash 3 mph or more below R, 8 taps in the drive."""
  w = World(word=1, v_mph=65., dash=70, lead=None, controller=hostile("down"))
  w.run(62)
  assert bridge_oracle(w.trace) == []
  lo, hi, _ = dash_bounds(w.trace)
  assert lo >= -3 and hi <= 0
  w = World(word=1, v_mph=65., dash=70, lead=None, controller=hostile("saw"))
  w.run(120)
  assert bridge_oracle(w.trace) == []
  assert len(w.taps()) <= 8


# ---- the rows of the revisions of 2026-12-11 (v2.2 S1 to S3, v2.3 F1), the real bridge against the stricter oracle
def sit_standstill(w):
  w.run(9.03)
  w.run(8, standstill=True)                    # 7.1 Standstill: no tap in either direction
  w.run(9.01, standstill=False)
  w.run(0.05, standstill=True)                 # the flag for five card steps, wherever a tap happens to be
  w.run(12, standstill=False)
  w.run(0.03, standstill=True)
  w.run(12, standstill=False)


def sit_under_40(w):
  for mph in (65., 39.9, 40.0, 30., 45., 39.99, 62.):     # 7.1: no accel tap under 40, no decel tap under 50
    set_speed(w, mph)
    w.run(9.03)


def sit_speed_not_finite(w):
  w.run(9.03)
  for bad_v in (float("nan"), float("inf"), float("-inf")):   # S1: refused in both directions, ends an open tap
    w.freeze_v = True
    w.v = bad_v
    w.run(6.01)
    set_speed(w, 65.)
    w.run(9.02)


NEW_ROWS = [sit_standstill, sit_under_40, sit_speed_not_finite]


@pytest.mark.parametrize("kind", TAPPING)
def test_hostile_controller_standstill_low_speed_bad_speed(kind):
  n_taps = 0
  for situation in NEW_ROWS:
    w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=62.), controller=hostile(kind))
    situation(w)
    n_taps += len(w.taps())
    check_hostile(w)
    for r in w.trace:
      if r["frame"] != 0:
        assert not r["standstill"] and r["v_mph"] == r["v_mph"] and abs(r["v_mph"]) != float("inf")
        assert r["v_mph"] >= (40. if r["frame"] > 0 else 50.) - 1e-6
  if kind in ("down", "saw", "down_then_up"):
    assert n_taps > 10                         # taps do get through between the blocked stretches


# A strict xfail until the fix-up of 2026-12-11 (review N9): the real controller core raised on a truck speed that
# is not finite (ValueError for NaN, OverflowError for an infinity, out of LiveCore.update at the first planner cycle
# after the speed went bad), and a shield around the core kept the hostile tests above running. The core now refuses
# such a speed itself, so the mark and the shield are gone and -inf is tried as well.
@pytest.mark.parametrize("bad_v", [float("nan"), float("inf"), float("-inf")])
def test_real_controller_core_with_a_speed_not_finite(bad_v):
  w = behind_lead()
  w.run(9.03)
  w.freeze_v = True
  w.v = bad_v
  w.run(6)
  assert all(r["frame"] == 0 for r in w.trace if r["t"] > 109.04)
  assert bridge_oracle(w.trace) == []


@pytest.mark.parametrize("latency", [0.5, 1.0, 1.5, 1.95, 2.3, 5.0])
@pytest.mark.parametrize("kind", TAPPING)
def test_hostile_controller_with_a_module_that_answers_late(kind, latency):
  """v2.2 S2 and v2.3 F1: a tap on its way counts as landed, however late the module answers. Inside 2 s the
  bounds of 7.1 hold exactly (R, R minus 10, 50). Later than 2 s the landing is an unknown change (7.1), the
  oracle then wants the engagement stopped and the bounds still hold, because the count has no time limit."""
  for dash, v in ((70, 65.), (52, 58.)):
    w = World(v_mph=v, dash=dash, lead=Lead(d_rel=40., v_mph=62.), controller=hostile(kind), latency=latency)
    set_speed(w, v)                            # the truck does not follow the dash down, so the 50 mph speed row stays out of it
    w.run(62)
    check_hostile(w)
    assert min(r["dash"] for r in w.trace) >= max(dash - 10, 50)
    assert max(r["dash"] for r in w.trace) <= dash


# ====================================================================== 3. one tap read as a hold
def hold_once(pred):
  """A module that reads one tap as a hold: the next multiple of 5 in the tap's direction, once."""
  st = dict(done=False)

  def misread(dash, direction):
    if not st["done"] and pred(dash, direction):
      st["done"] = True
      return (dash - 1) // 5 * 5 if direction < 0 else (dash // 5 + 1) * 5
    return dash + direction
  return misread


MISREADS = [
  # kind, dash at start (R), tap that is misread, dash after it
  ("down", 74, lambda dash, d: d < 0 and dash == 65, 60),          # the last permitted tap, R minus 9 to R minus 14
  ("down", 70, lambda dash, d: d < 0 and dash == 70, 65),          # the first tap
  ("down", 72, lambda dash, d: d < 0 and dash == 68, 65),
  ("down", 57, lambda dash, d: d < 0 and dash == 54, 50),          # 51 to 54 land on 50, the floor holds
  ("down_then_up", 71, lambda dash, d: d > 0 and dash == 70, 75),  # a tap at R minus 1 lands at R plus 4
  ("saw", 70, lambda dash, d: d > 0 and dash == 61, 65),           # upward inside the band
  ("saw", 73, lambda dash, d: d > 0, 65),                          # the first accel tap, 63 to 65
]


@pytest.mark.parametrize("case", MISREADS, ids=lambda c: "%s_R%d_to_%d" % (c[0], c[1], c[3]))
def test_hostile_with_one_tap_read_as_hold(case):
  kind, dash, pred, lands_at = case
  w = World(v_mph=66., dash=dash, lead=None, controller=hostile(kind))
  w.misread = hold_once(pred)
  w.run(310 if case is MISREADS[0] else 130)   # the down flood for the full 300 s, the others shorter (run time)
  jumps = [(r["t"], r["dash"]) for p, r in zip(w.trace, w.trace[1:]) if abs(r["dash"] - p["dash"]) > 1]
  assert len(jumps) == 1 and jumps[0][1] == lands_at, jumps     # the misread happened, once
  t_land = jumps[0][0]
  assert bridge_oracle(w.trace, count_slack_s=ONE_WHEEL_FRAME_S) == []
  lo, hi, low = dash_bounds(w.trace)
  assert lo >= -14 and hi <= 4                 # 7.1, second worst case
  assert low is None or low >= 50
  assert min(r["dash"] for r in w.trace) >= 50
  budget_holds(w)
  # the bridge latches by its own misread row: no tap after the misread one lands
  assert [t for (t, _, _, _) in w.taps() if t > t_land] == []
  assert w.dash == lands_at
  assert all(r["frame"] == 0 for r in w.trace if r["t"] > t_land + 0.02)


def test_misread_worst_case_numbers():
  w = World(v_mph=66., dash=74, lead=None, controller=hostile("down"))
  w.misread = hold_once(lambda dash, d: d < 0 and dash == 65)
  w.run(120)
  assert dash_bounds(w.trace) == (-14, 0, 60)
  w = World(v_mph=66., dash=71, lead=None, controller=hostile("down_then_up"))
  w.misread = hold_once(lambda dash, d: d > 0 and dash == 70)
  w.run(120)
  assert dash_bounds(w.trace)[1] == 4


# ====================================================================== 4. the oracles themselves
def hand_trace(seconds=20., dash=70, v=65., word=2, lead=True):
  tr = []
  for i in range(1, int(round(seconds * 100)) + 1):
    tr.append(dict(t=round(100. + i * 0.01, 6), enabled=True, available=True, acc_faulted=False, non_adaptive=False,
                   brake=False, gas=False, blinker=False, v_mph=v, dash=dash, button=False, cc_enabled=True,
                   cc_cancel=False, cc_resume=False, counter=(i // 2) & 0xF, armed=True, frame=0, removed=0,
                   stalled=False, lead_present=lead, lead_v_mph=60., lead_d_rel=40., word=word, standstill=False))
  return tr


def at(t):
  return int(round((t - 100.) * 100)) - 1


def span(tr, t0, t1, **kw):
  for r in tr[at(t0):at(t1)]:
    r.update(kw)


def put_tap(tr, t0, d, n=5, every=2, land=1, shift=0):
  """n pressed frames from t0 (a step in which the counter advanced), and the dash moving `land` 80 ms later."""
  i0 = at(t0) + shift
  for k in range(n):
    tr[i0 + k * every]["frame"] = d
  if land:
    for r in tr[i0 + 8:]:
      r["dash"] += d * land


def press_button(tr, t0, change):
  tr[at(t0)]["button"] = True
  for r in tr[at(t0):]:
    r["dash"] += change


def move_dash(tr, t0, change):
  """The dash changes at t0 with no button: a late landing, or nobody's change."""
  for r in tr[at(t0):]:
    r["dash"] += change


def clean_trace():
  tr = hand_trace(30.)
  for k in range(3):
    put_tap(tr, 106. + k, -1)
  for k in range(3):
    put_tap(tr, 112. + 1.5 * k, 1)
  return tr


def test_oracle_accepts_a_clean_hand_trace():
  tr = clean_trace()
  assert bridge_oracle(tr) == []
  assert controller_oracle(tr) == []
  assert dash_bounds(tr) == (-3, 0, 67)
  assert [(tp["dir"], len(tp["idx"])) for tp in group_taps(tr)] == [(-1, 5)] * 3 + [(1, 5)] * 3


def test_oracle_gas_blocks_every_tap_blinker_only_decel():
  tr = clean_trace()
  span(tr, 111.5, 113., gas=True)              # revision 2026-12-11 (v2.2 S4): gas blocks taps up too
  got = bridge_oracle(tr)
  assert rules(got) == {"driver"} and len(got) == 5 and all("accel frame with the gas pressed" in x for x in got)
  assert rules(controller_oracle(tr)) == {"restore-gas"}
  tr = clean_trace()
  span(tr, 113.54, 113.55, gas=True)           # the pedal ends an open accel tap: one frame under it is one too many
  got = bridge_oracle(tr)
  assert rules(got) == {"driver"} and len(got) == 1
  tr = clean_trace()
  span(tr, 106.02, 106.04, gas=True)
  assert rules(bridge_oracle(tr)) == {"driver"}
  tr = clean_trace()
  span(tr, 110., 110.5, gas=True)              # released 1.5 s before the accel tap at 112.0
  assert bridge_oracle(tr) == []               # the bridge row is "not pressed"
  assert rules(controller_oracle(tr)) == {"restore-gas"}     # 4.2: released for 2 s, taps up too
  tr = clean_trace()
  span(tr, 109., 109.95, gas=True)             # 2.05 s before
  assert bridge_oracle(tr) == [] and controller_oracle(tr) == []
  tr = clean_trace()
  span(tr, 107.0, 107.01, blinker=True)
  assert rules(bridge_oracle(tr)) == {"driver"}
  tr = clean_trace()
  span(tr, 111.5, 116., blinker=True)          # the blinker does not hold taps up (4.3, section 5)
  assert bridge_oracle(tr) == [] and controller_oracle(tr) == []


def test_oracle_standstill():
  for t0 in (106., 112.):                      # a decel tap, an accel tap (7.1 Standstill: either direction)
    tr = clean_trace()
    span(tr, t0 - 1., t0 + 1., standstill=True)
    got = bridge_oracle(tr)
    assert rules(got) == {"standstill"} and len(got) == 5
    assert rules(controller_oracle(tr)) == {"cap-standstill" if t0 < 110. else "restore-standstill"}
    tr = clean_trace()
    span(tr, t0 + 0.04, t0 + 0.05, standstill=True)        # the flag rises inside the tap: the tap must end
    got = bridge_oracle(tr)
    assert rules(got) == {"standstill"} and len(got) == 1
    assert controller_oracle(tr) == []                     # the controller asked before it rose
    tr = clean_trace()
    span(tr, t0 - 1., t0 - 0.01, standstill=True)          # gone when the tap starts
    assert bridge_oracle(tr) == [] and controller_oracle(tr) == []


def test_oracle_low_speed_accel():
  tr = clean_trace()
  span(tr, 111., 113., v_mph=39.9)             # 7.1: no accel tap with the truck under 40 mph
  got = bridge_oracle(tr)
  assert rules(got) == {"lowspeed"} and len(got) == 5
  assert rules(controller_oracle(tr)) == {"restore-speed"}
  tr = clean_trace()
  span(tr, 111., 113., v_mph=40.0)             # at 40 the bridge allows it, the controller's row is 42 (4.2)
  assert bridge_oracle(tr) == []
  assert rules(controller_oracle(tr)) == {"restore-speed"}
  tr = clean_trace()
  span(tr, 111., 113., v_mph=41.9)
  assert bridge_oracle(tr) == [] and rules(controller_oracle(tr)) == {"restore-speed"}
  tr = clean_trace()
  span(tr, 111., 113., v_mph=42.0)
  assert bridge_oracle(tr) == [] and controller_oracle(tr) == []
  tr = clean_trace()
  span(tr, 112.04, 112.2, v_mph=39.)           # falls under 40 inside the tap: 7.3 item 3 ends it
  got = bridge_oracle(tr)
  assert rules(got) == {"lowspeed"} and len(got) == 3
  tr = clean_trace()
  span(tr, 106.04, 106.2, v_mph=49.9)          # the same for the decel tap and the 50 mph row
  got = bridge_oracle(tr)
  assert rules(got) == {"floor"} and len(got) == 3
  tr = clean_trace()
  span(tr, 105., 110., v_mph=45.)              # 45 mph: no tap down
  assert rules(bridge_oracle(tr)) == {"floor"}
  assert rules(controller_oracle(tr)) == {"cap-speed"}


def test_oracle_speed_not_finite():
  for bad_v in (float("nan"), float("inf"), float("-inf"), None):   # S1: every tap refused, an open one ended
    for t0 in (106., 112.):
      tr = clean_trace()
      span(tr, t0 - 0.5, t0 + 0.5, v_mph=bad_v)
      got = bridge_oracle(tr)
      assert rules(got) == {"speed"} and len(got) == 5, (bad_v, t0)
      assert rules(controller_oracle(tr)) == {"cap-speed" if t0 < 110. else "restore-speed"}
      tr = clean_trace()
      span(tr, t0 + 0.06, t0 + 0.07, v_mph=bad_v)
      got = bridge_oracle(tr)
      assert rules(got) == {"speed"} and len(got) == 1, (bad_v, t0)


def test_oracle_ceiling_offset_floor():
  tr = hand_trace()
  put_tap(tr, 106., 1)                                             # accel at R
  assert "ceiling" in rules(bridge_oracle(tr))
  tr = hand_trace()
  put_tap(tr, 106., -1)
  put_tap(tr, 108., 1, land=0)                                     # sent, not yet shown
  put_tap(tr, 109., 1)                                             # dash 69 plus one in flight reaches R
  assert rules(bridge_oracle(tr)) == {"ceiling"}
  for later in (2.5, 15.):
    tr = hand_trace(30.)
    put_tap(tr, 106., -1)
    put_tap(tr, 108., 1, land=0)
    put_tap(tr, 108. + later, 1)                                   # v2.2 S2: the lost tap counts with no time limit
    assert rules(bridge_oracle(tr)) == {"ceiling"}, later
    assert rules(controller_oracle(tr)) == {"restore-dash"}, later   # 4.2 Dash: the same against D
  tr = hand_trace()
  for k in range(2):
    put_tap(tr, 106. + k, -1)
  put_tap(tr, 109., 1, land=0)
  put_tap(tr, 112., 1)                                             # dash 68 plus one lost is 69, under R: allowed
  assert bridge_oracle(tr) == [] and controller_oracle(tr) == []
  put_tap(tr, 114., 1)                                             # dash 69 plus the same lost tap reaches R
  assert rules(bridge_oracle(tr)) == {"ceiling"}
  assert rules(controller_oracle(tr)) == {"restore-dash"}
  tr = hand_trace()
  put_tap(tr, 106., -1)
  put_tap(tr, 108., 1, land=0)
  press_button(tr, 109., 0)                                        # R is taken again 1.5 s after a press (69): count emptied
  put_tap(tr, 111., -1)
  put_tap(tr, 113., 1)                                             # 68 with nothing in flight, under the new R
  assert bridge_oracle(tr) == []
  put_tap(tr, 115., 1)                                             # at the new R
  assert rules(bridge_oracle(tr)) == {"ceiling"}
  tr = hand_trace()
  put_tap(tr, 106., -1)
  put_tap(tr, 108., 1, land=0)
  press_button(tr, 109., 0)
  put_tap(tr, 110.4, 1)                                            # before R is taken again nothing may be sent at all
  assert {"driver", "reference"} <= rules(bridge_oracle(tr))
  tr = hand_trace(30.)
  for k in range(2):
    put_tap(tr, 106. + k, -1)
  put_tap(tr, 108., 1, land=0)
  span(tr, 110., 110.5, enabled=False, brake=True)                 # a new engagement (R 68) empties the count too
  put_tap(tr, 117., -1)
  put_tap(tr, 119., 1)
  assert bridge_oracle(tr) == []
  tr = hand_trace()
  for k in range(2):
    put_tap(tr, 106. + k, -1)
  put_tap(tr, 109., 1, land=0)
  move_dash(tr, 110.9, +1)                                         # lands 1.82 s after its last frame: seen to land (5)
  put_tap(tr, 112., 1)                                             # 69, nothing in flight
  assert bridge_oracle(tr) == [] and controller_oracle(tr) == []
  tr = hand_trace()
  for k in range(2):
    put_tap(tr, 106. + k, -1)
  put_tap(tr, 109., 1, land=0)
  move_dash(tr, 111.5, +1)                                         # 2.4 s after: an unknown change (7.1), confirms nothing
  put_tap(tr, 113., 1)
  assert rules(bridge_oracle(tr)) == {"unknown", "ceiling"}
  tr = hand_trace(30.)
  for k in range(11):
    put_tap(tr, 106. + k, -1)                                      # the eleventh starts at R minus 10
  assert rules(bridge_oracle(tr)) == {"offset"}
  # ---- v2.3 F1: decel taps not seen to land count against the offset and the floor, no time limit
  for later in (1., 2.5, 9.):
    tr = hand_trace(40.)
    for k in range(9):
      put_tap(tr, 106. + k, -1)                                    # dash 61
    put_tap(tr, 115., -1, land=0)                                  # the tenth is lost
    assert bridge_oracle(tr) == [] and controller_oracle(tr) == []
    put_tap(tr, 115. + later, -1)                                  # 61 less one on its way is R minus 10
    assert rules(bridge_oracle(tr)) == {"offset"}, later
    assert "cap-offset" in rules(controller_oracle(tr)), later
  tr = hand_trace(40.)
  for k in range(8):
    put_tap(tr, 106. + k, -1)                                      # dash 62
  put_tap(tr, 114., -1, land=0)
  move_dash(tr, 115.9, -1)                                         # that one lands late, inside 2 s: 61, counted once
  put_tap(tr, 118., -1)
  assert bridge_oracle(tr) == [] and controller_oracle(tr) == []
  put_tap(tr, 120., -1)                                            # at 60
  assert rules(bridge_oracle(tr)) == {"offset"}
  tr = hand_trace(40.)
  for k in range(8):
    put_tap(tr, 106. + k, -1)                                      # dash 62
  put_tap(tr, 114., -1, land=0)
  press_button(tr, 116., 0)                                        # Jeff: R becomes 62, the lost tap is forgotten
  for k in range(10):
    put_tap(tr, 118. + k, -1)
  assert bridge_oracle(tr) == []
  assert dash_bounds(tr) == (-10, 0, 52)
  tr = hand_trace(30., word=1)
  for k in range(2):
    put_tap(tr, 106. + k, -1)                                      # under `test`: 68
  put_tap(tr, 108., -1, land=0)
  put_tap(tr, 112., -1)                                            # 68 less one on its way is R minus 3
  assert rules(bridge_oracle(tr)) == {"offset"}
  tr = hand_trace(dash=53)
  put_tap(tr, 106., -1)                                            # 52
  put_tap(tr, 107., -1, land=0)
  put_tap(tr, 111., -1)                                            # 52 less one on its way: 51, allowed, lands at 51
  assert bridge_oracle(tr) == []
  put_tap(tr, 113., -1)                                            # 51 less one is 50
  assert rules(bridge_oracle(tr)) == {"floor"}
  assert {"cap-floor"} <= rules(controller_oracle(tr))             # (D 53 is also under 55, cap-target)
  tr = hand_trace(dash=56)
  for k in range(4):
    put_tap(tr, 106. + 1.5 * k, -1)                                # 52
  put_tap(tr, 112., -1, land=0)
  put_tap(tr, 113.5, -1)                                           # 51 on the count
  assert controller_oracle(tr) == []
  put_tap(tr, 115., -1)                                            # 50 on the count
  assert rules(controller_oracle(tr)) == {"cap-floor"}
  tr = hand_trace(30., word=1)
  for k in range(4):
    put_tap(tr, 106. + k, -1)                                      # under `test` the fourth starts at R minus 3
  assert rules(bridge_oracle(tr)) == {"offset"}
  tr = hand_trace(dash=51)
  put_tap(tr, 106., -1)
  put_tap(tr, 107., -1)                                            # at 50
  assert rules(bridge_oracle(tr)) == {"floor"}
  tr = hand_trace(v=49.9)
  put_tap(tr, 106., -1)
  assert rules(bridge_oracle(tr)) == {"floor"}


def test_oracle_reference_follows_the_driver_only():
  tr = hand_trace()
  press_button(tr, 104., +2)                                       # Jeff goes to 72
  put_tap(tr, 106., -1)
  put_tap(tr, 107., 1)
  assert bridge_oracle(tr) == []
  put_tap(tr, 109., 1)                                             # at 72, his number
  assert rules(bridge_oracle(tr)) == {"ceiling"}
  tr = hand_trace()
  press_button(tr, 105., -1)
  put_tap(tr, 106.4, -1)                                           # 1.4 s after his press
  assert {"driver", "reference"} <= rules(bridge_oracle(tr))
  tr = hand_trace()
  span(tr, 110., 110.5, enabled=False, brake=True)                 # a new engagement at 110.5
  put_tap(tr, 114., -1)
  assert rules(bridge_oracle(tr)) == {"acc"}
  put_tap(tr, 117., 1)
  put_tap(tr, 119., 1)                                             # R is still 70
  assert rules(bridge_oracle(tr)) == {"acc", "ceiling"}


def test_oracle_acc_healthy_and_armed():
  for field, value in (("available", False), ("acc_faulted", True), ("non_adaptive", True), ("cc_enabled", False),
                       ("cc_cancel", True), ("cc_resume", True)):
    tr = clean_trace()
    span(tr, 107.02, 107.03, **{field: value})
    assert "acc" in rules(bridge_oracle(tr)), field
  tr = hand_trace()
  put_tap(tr, 104.9, -1)                                           # 4.9 s after engagement
  assert rules(bridge_oracle(tr)) == {"acc"}
  tr = clean_trace()
  span(tr, 106., 106.01, armed=False)
  assert rules(bridge_oracle(tr)) == {"armed"}
  tr = clean_trace()
  span(tr, 113.5, 113.51, brake=True)                              # the first frame of an accel tap
  assert "acc" in rules(bridge_oracle(tr))
  assert "restore-acc" in rules(controller_oracle(tr))


def test_oracle_rate_and_budget():
  tr = hand_trace()
  put_tap(tr, 106., -1)
  put_tap(tr, 106.36, -1)                                          # 0.28 s after the last frame
  assert rules(bridge_oracle(tr)) == {"rate"}
  tr = hand_trace()
  for t0 in (106., 106.4, 106.8):
    put_tap(tr, t0, -1)                                            # three decel starts inside 1 s
  assert rules(bridge_oracle(tr)) == {"rate"}
  tr = hand_trace()
  for t0 in (106., 106.4):
    put_tap(tr, t0, -1)                                            # two are allowed
  assert bridge_oracle(tr) == []
  put_tap(tr, 108., 1)
  put_tap(tr, 108.9, 1)                                            # two accel starts inside 1 s
  assert rules(bridge_oracle(tr)) == {"rate"}
  # down and up by turns, each landing: taps that do not land would run into the offset row (v2.3 F1)
  tr = hand_trace(70.)
  for k in range(46):
    put_tap(tr, 106. + 1.24 * k, -1 if k % 2 == 0 else 1)          # 46 taps in 55.8 s
  assert rules(bridge_oracle(tr)) == {"budget"}
  tr = hand_trace(70.)
  for k in range(45):
    put_tap(tr, 106. + 1.24 * k, -1 if k % 2 == 0 else 1)
  assert bridge_oracle(tr) == []
  tr = hand_trace(70.)
  for k in range(12):
    put_tap(tr, 106. + 1.24 * k, -1, land=0)                       # twelve that never show: the eleventh is one too many
  assert rules(bridge_oracle(tr)) == {"offset"}
  tr = hand_trace(30., word=1)
  for k in range(9):
    put_tap(tr, 106. + k, -1 if k % 2 == 0 else 1)                 # the ninth tap of a test drive
  assert rules(bridge_oracle(tr)) == {"budget"}


def test_oracle_tap_shape():
  tr = hand_trace()
  put_tap(tr, 106., -1, n=6)
  assert rules(bridge_oracle(tr)) == {"shape"}
  tr = hand_trace()
  put_tap(tr, 106., -1, n=5, every=4)                              # 160 ms from first to last
  assert rules(bridge_oracle(tr)) == {"shape"}
  tr = hand_trace()
  put_tap(tr, 106., -1, shift=1)                                   # frames in steps with no new wheel frame
  assert rules(bridge_oracle(tr)) == {"shape"}
  tr = hand_trace()
  put_tap(tr, 106., -1)
  tr[at(106.04)]["counter"] = (tr[at(106.04)]["counter"] + 1) & 0xF   # the wheel counter skipped one
  assert rules(bridge_oracle(tr)) == {"shape"}
  tr = hand_trace()
  put_tap(tr, 106., -1, n=2, land=0)
  put_tap(tr, 106.04, 1, n=3, land=0)                              # direction changes inside one press
  assert "rate" in rules(bridge_oracle(tr))


def test_oracle_latches():
  tr = hand_trace()
  put_tap(tr, 106., -1, land=5)                                    # read as a hold
  assert bridge_oracle(tr) == []
  put_tap(tr, 108., 1)
  assert "latch" in rules(bridge_oracle(tr))
  tr = hand_trace()
  put_tap(tr, 106., -1, land=-1)                                   # moved against the tap
  put_tap(tr, 108., -1)
  assert "latch" in rules(bridge_oracle(tr))
  tr = hand_trace()
  for r in tr[at(103.):]:
    r["dash"] -= 1                                                 # nobody caused this
  put_tap(tr, 106., -1)
  assert "unknown" in rules(bridge_oracle(tr))
  tr = hand_trace()
  put_tap(tr, 106., -1)
  span(tr, 107., 109., enabled=False)                              # ACC dropped by itself 0.9 s after a frame
  put_tap(tr, 116., -1)
  assert "latch" in rules(bridge_oracle(tr))


def test_oracle_dash_bounds():
  tr = hand_trace()
  assert dash_bounds(tr) == (0, 0, None)
  for r in tr[at(110.):]:
    r["dash"] = 75
  assert dash_bounds(tr) == (0, 5, None)
  tr = hand_trace()
  press_button(tr, 105., -25)                                      # Jeff himself goes to 45
  assert dash_bounds(tr) == (0, 0, None)
  put_tap(tr, 108., -1)
  assert dash_bounds(tr) == (-1, 0, 44)


def test_controller_oracle_catches_each_row():
  tr = hand_trace(80.)
  span(tr, 104., 104.5, gas=True)
  put_tap(tr, 106., -1)                                            # 1.5 s after gas
  assert rules(controller_oracle(tr)) == {"cap-gas"}
  tr = hand_trace(80.)
  span(tr, 103., 104., blinker=True)
  put_tap(tr, 106., -1)                                            # 2 s after the blinker
  assert rules(controller_oracle(tr)) == {"cap-blinker"}
  tr = hand_trace(80.)
  press_button(tr, 110., 0)
  put_tap(tr, 140., -1)                                            # 30 s after a button
  assert rules(controller_oracle(tr)) == {"cap-button"}
  put_tap(tr, 141., 1)                                             # a tap up needs only 1.5 s
  assert rules(controller_oracle(tr)) == {"cap-button"}
  tr = hand_trace(80., lead=False)
  put_tap(tr, 106., -1)
  assert rules(controller_oracle(tr)) == {"cap-lead"}
  tr = hand_trace(80., dash=54)
  put_tap(tr, 106., -1)
  assert rules(controller_oracle(tr)) == {"cap-target"}
  tr = hand_trace(80., v=49.)
  put_tap(tr, 106., -1)
  assert rules(controller_oracle(tr)) == {"cap-speed"}
  tr = hand_trace(80.)
  put_tap(tr, 104.5, -1)
  assert rules(controller_oracle(tr)) == {"cap-age"}
  tr = hand_trace(80.)
  put_tap(tr, 106., -1)
  put_tap(tr, 106.7, -1)                                           # stage 3: one per second
  assert rules(controller_oracle(tr)) == {"pace"}
  tr = hand_trace(80.)
  put_tap(tr, 106., 1)                                             # at D
  assert rules(controller_oracle(tr)) == {"restore-dash"}
  tr = hand_trace(80., dash=51)
  put_tap(tr, 106., -1)
  put_tap(tr, 107.5, -1)
  assert rules(controller_oracle(tr)) == {"cap-target", "cap-floor"}
  tr = hand_trace(80.)
  for k in range(11):
    put_tap(tr, 106. + 1.5 * k, -1)
  assert rules(controller_oracle(tr)) == {"cap-offset"}
  tr = hand_trace(80.)
  put_tap(tr, 106., -1)
  press_button(tr, 107., 0)
  put_tap(tr, 108., 1)                                             # 1 s after a button
  assert {"restore-driver", "target"} <= rules(controller_oracle(tr))


# ====================================================================== 5. revision v2.4 (S1, N7, N9)
# The oracle rules are in the module text of live_oracles.py ("Release of decel taps", "N7", "N9"). Numbers:
# bridge 60 s, 5 s, 20 in a drive (7.1 Offset); controller 62 s, 6 s, 15 in a drive (4.3 Offset).
def ten_ignored(seconds=190.):
  """R and D 70, ten decel taps at 106..115 that the unit ignores: the count is full, no decel tap is allowed."""
  tr = hand_trace(seconds)
  for k in range(10):
    put_tap(tr, 106. + k, -1, land=0)
  return tr


def test_oracle_release_of_an_ignored_decel_tap_bridge():
  tr = ten_ignored()
  assert bridge_oracle(tr) == []
  put_tap(tr, 150., -1, land=0)                                    # nothing is old enough: R minus 10 on the count
  assert rules(bridge_oracle(tr)) == {"offset"}
  tr = ten_ignored()
  put_tap(tr, 166.5, -1, land=0)                                   # the oldest is 60.5 s old, dash at R, 51 s of quiet
  assert bridge_oracle(tr) == []
  assert rules(controller_oracle(tr)) == {"cap-offset"}            # the controller's own number is 62 s
  tr = ten_ignored()
  put_tap(tr, 165.5, -1, land=0)                                   # too young: 59.5 s
  assert rules(bridge_oracle(tr)) == {"offset"}
  # an own frame inside the quiet time: the tap at 166.5 took the one release there was, the next entry is old
  # enough at 170 (63 s) but the last own frame is 3.4 s old
  tr = ten_ignored()
  put_tap(tr, 166.5, -1, land=0)
  put_tap(tr, 170., -1, land=0)
  assert rules(bridge_oracle(tr)) == {"offset"}
  tr = ten_ignored()
  put_tap(tr, 166.5, -1, land=0)
  put_tap(tr, 172., -1, land=0)                                    # 5.4 s after the last own frame
  assert bridge_oracle(tr) == []
  # the dash not at R: the tap at 166.5 lands late (inside 2 s), the dash reads 69 and nothing more is released
  tr = ten_ignored()
  put_tap(tr, 166.5, -1, land=0)
  move_dash(tr, 168.4, -1)
  put_tap(tr, 180., -1, land=0)                                    # 69 less nine on the count is R minus 10
  assert rules(bridge_oracle(tr)) == {"offset"}
  tr = ten_ignored()
  put_tap(tr, 166.5, -1, land=0)
  put_tap(tr, 180., -1, land=0)                                    # the same with the dash still at R
  assert bridge_oracle(tr) == []
  # the dash changed inside the quiet time. With the count full no own tap can move the dash away from R and back,
  # so the change is nobody's (two of them, the older rules flag the tap as well). Only the place of the dip in
  # time decides whether the offset row is broken too
  tr = ten_ignored()
  move_dash(tr, 163., -1)
  move_dash(tr, 164., +1)                                          # back at R 2.5 s before the tap
  put_tap(tr, 166.5, -1, land=0)
  assert rules(bridge_oracle(tr)) == {"unknown", "latch", "offset"}
  tr = ten_ignored()
  move_dash(tr, 150., -1)
  move_dash(tr, 151., +1)                                          # 15.5 s before
  put_tap(tr, 166.5, -1, land=0)
  assert rules(bridge_oracle(tr)) == {"unknown", "latch"}
  # a landing takes the OLDEST entry off: the tap at 166.5 lands, the entry left behind is its own (young), and
  # the old ones go on being released one by one with the dash back at R
  tr = hand_trace(190.)
  put_tap(tr, 106., -1, land=0)                                    # ignored
  put_tap(tr, 107., -1)                                            # lands: takes the entry of 106 off, its own stays
  put_tap(tr, 109., 1)                                             # back at R, entry of 107 still counted
  for k in range(9):
    put_tap(tr, 111. + k, -1, land=0)                              # count 10 again
  assert bridge_oracle(tr) == []
  put_tap(tr, 166.5, -1, land=0)                                   # the oldest entry is the one of 107: 59.5 s
  assert rules(bridge_oracle(tr)) == {"offset"}
  tr = hand_trace(190.)
  put_tap(tr, 106., -1, land=0)
  put_tap(tr, 107., -1)
  put_tap(tr, 109., 1)
  for k in range(9):
    put_tap(tr, 111. + k, -1, land=0)
  put_tap(tr, 167.5, -1, land=0)                                   # 60.5 s
  assert bridge_oracle(tr) == []


def test_oracle_release_allowance_of_a_drive_bridge():
  """7.1 Offset: at most 20 releases in a drive. Tap 11 needs one release, tap 30 twenty, tap 31 a 21st.
  The taps are 7 s apart, so at most eight of them are younger than 60 s and the count itself never binds."""
  tr = ten_ignored(320.)
  for j in range(20):
    put_tap(tr, 166.5 + 7. * j, -1, land=0)
  assert bridge_oracle(tr) == []
  put_tap(tr, 166.5 + 7. * 20, -1, land=0)
  got = bridge_oracle(tr)
  assert rules(got) == {"release"} and len(got) == 1
  # the allowance is the drive's: Jeff's press empties the count (R is taken again) and not the number released
  tr = ten_ignored(390.)
  put_tap(tr, 166.5, -1, land=0)                                   # release 1
  press_button(tr, 170., 0)
  for k in range(10):
    put_tap(tr, 173. + k, -1, land=0)                              # the count is full again
  for j in range(19):
    put_tap(tr, 243.5 + 7. * j, -1, land=0)                        # releases 2 to 20
  assert bridge_oracle(tr) == []
  put_tap(tr, 243.5 + 7. * 19, -1, land=0)
  got = bridge_oracle(tr)
  assert rules(got) == {"release"} and len(got) == 1


def test_oracle_release_of_an_ignored_decel_tap_controller():
  tr = ten_ignored()
  put_tap(tr, 168.5, -1, land=0)                                   # asked 62.5 s after the oldest, D on the dash, quiet
  assert controller_oracle(tr) == [] and bridge_oracle(tr) == []
  tr = ten_ignored()
  put_tap(tr, 167., -1, land=0)                                    # 61 s: the bridge has released, the controller not yet
  assert rules(controller_oracle(tr)) == {"cap-offset"} and bridge_oracle(tr) == []
  tr = ten_ignored()
  put_tap(tr, 168.5, -1, land=0)
  put_tap(tr, 174., -1, land=0)                                    # a tap asked for 5.5 s before: 6 s needed
  assert rules(controller_oracle(tr)) == {"cap-offset"} and bridge_oracle(tr) == []
  tr = ten_ignored()
  put_tap(tr, 168.5, -1, land=0)
  put_tap(tr, 175., -1, land=0)
  assert controller_oracle(tr) == []
  tr = ten_ignored()
  put_tap(tr, 168.5, -1, land=0)
  move_dash(tr, 170.4, -1)                                         # lands late: the dash is at 69, not at D
  put_tap(tr, 180., -1, land=0)
  assert rules(controller_oracle(tr)) == {"cap-offset"}
  tr = ten_ignored()
  move_dash(tr, 164., -1)
  move_dash(tr, 165., +1)                                          # the dash changed 3.5 s before
  put_tap(tr, 168.5, -1, land=0)
  assert rules(controller_oracle(tr)) == {"cap-offset"}
  tr = ten_ignored()
  move_dash(tr, 150., -1)
  move_dash(tr, 151., +1)                                          # 17.5 s before (the controller oracle has no rule
  put_tap(tr, 168.5, -1, land=0)                                   # of its own for a change nobody caused)
  assert controller_oracle(tr) == []
  # 4.3 Offset and 6: at most 15 in a drive, the 16th turns the cap off
  tr = ten_ignored(290.)
  for j in range(15):
    put_tap(tr, 168.5 + 6.5 * j, -1, land=0)
  assert controller_oracle(tr) == []
  put_tap(tr, 168.5 + 6.5 * 15, -1, land=0)
  got = controller_oracle(tr)
  assert rules(got) == {"cap-release"} and len(got) == 1
  assert bridge_oracle(tr) == []                                   # 16 of the bridge's 20


def test_oracle_speed_not_finite_is_named_in_the_controller_oracle():
  """v2.4 N9 (4.2 carState row): the rule names are the speed rows', the text says the speed was not a number."""
  for t0, rule in ((106., "cap-speed"), (112., "restore-speed")):
    tr = clean_trace()
    span(tr, t0 - 0.5, t0 + 0.5, v_mph=float("nan"))
    got = controller_oracle(tr)
    assert rules(got) == {rule} and len(got) == 1 and "not a finite number" in got[0]
    tr = clean_trace()
    span(tr, t0 - 0.5, t0 - 0.05, v_mph=float("nan"))              # finite again 0.05 s before the first frame
    assert controller_oracle(tr) == []


@pytest.mark.parametrize("bad_v", [float("nan"), float("inf"), float("-inf")])
def test_real_controller_asks_for_nothing_with_a_speed_not_finite(bad_v):
  """v2.4 N9, the controller oracle on the real controller: nothing while the speed is bad, taps again after."""
  w = behind_lead()
  w.run(9.03)
  w.freeze_v = True
  w.v = bad_v
  w.run(6)
  t_end = w.t
  set_speed(w, 65.)
  w.run(40)
  assert all(r["frame"] == 0 for r in w.trace if 109.04 < r["t"] <= t_end)
  assert controller_oracle(w.trace) == []
  assert bridge_oracle(w.trace) == []
  assert any(r["frame"] != 0 for r in w.trace if r["t"] > t_end)   # one bad stretch does not end the cap (4.2, 10)


def test_real_controller_with_a_unit_that_ignores_a_tap_now_and_then():
  """v2.4 S1: twelve cap episodes, the unit ignores one tap in each. Without the release the cap is 1 mph
  shallower per episode (the seventh no longer reaches 65). Both oracles clean on the whole trace."""
  w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=62.))
  w.run(75)
  lows = [min(r["dash"] for r in w.trace)]
  highs = []
  for _ in range(12):
    i0 = len(w.trace)
    w.lead = None
    w.run(40)
    highs.append(max(r["dash"] for r in w.trace[i0:]))
    i0 = len(w.trace)
    w.lead = Lead(d_rel=40., v_mph=62.)
    w.drop_taps = 1                            # the camera unit ignores the next tap
    w.run(60)
    lows.append(min(r["dash"] for r in w.trace[i0:]))
  assert bridge_oracle(w.trace) == []
  assert controller_oracle(w.trace) == []
  assert lows == [65] * 13, lows
  assert highs == [70] * 12, highs
  assert w.drop_taps == 0                      # every episode did lose a tap
  assert w.bridge.refusals == 0                # 7.1: the controller never asks for a tap the bridge refuses


def test_hostile_down_with_a_unit_that_ignores_every_tap():
  """v2.4 S1, 7.1 Offset: ten taps fill the count, 20 releases in the drive, and then the count has no release."""
  w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=62.), controller=hostile("down"))
  w.drop_taps = 10**9
  w.run(900)
  check_hostile(w)
  assert all(r["dash"] == 70 for r in w.trace)
  n = len(w.taps())
  assert n == 30, n                            # ten fill the count, each of the 20 releases lets one more out


@pytest.mark.parametrize("latency", [50., 59.])
@pytest.mark.parametrize("kind", ["down", "saw", "down_then_up"])
def test_hostile_controller_with_a_unit_that_answers_very_late(kind, latency):
  """v2.4 S1, 7.1 worst case text: a unit that answers within 60 s of the first frame cannot take the dash under
  R minus 10 or under 50, because no entry is released before it is 60 s old."""
  for dash, v in ((70, 65.), (52, 58.)):
    w = World(v_mph=v, dash=dash, lead=Lead(d_rel=40., v_mph=62.), controller=hostile(kind), latency=latency)
    set_speed(w, v)
    w.run(130)
    check_hostile(w)
    assert min(r["dash"] for r in w.trace) >= max(dash - 10, 50)
    assert max(r["dash"] for r in w.trace) <= dash
    assert min(r["dash"] for r in w.trace) < dash          # the late answers did arrive
