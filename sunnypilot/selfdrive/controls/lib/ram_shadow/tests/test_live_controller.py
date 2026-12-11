"""
The live traffic cap controller in closed loop (docs/live_cap_design.md section 13, items 5, 6 and 7, and the
re-review findings R1 to R3): the real controller core, the real bridge core and frame gate, and the small world of
tests/live_sim.py. Every scenario also asserts the design's converse rule: the real controller never asks for a tap
the bridge refuses.
"""
import dataclasses

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_controller as LC
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_bridge import BL_NONE
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests.live_sim import World, Lead, MPH


def capped(lead_mph=60., dash=70, v_mph=62., seconds=30., **kw):
  """A world that has been following a slower lead long enough for the cap to have settled."""
  w = World(v_mph=v_mph, dash=dash, lead=Lead(40., lead_mph), **kw)
  w.run(seconds)
  assert w.out.state == LC.LS_CAPPING and w.out.d == dash and w.dash < dash, (w.out.state, w.dash)
  return w


def clean(w, taps_ok=True):
  """Nothing went wrong on the tap path, and the controller never asked for what the bridge refuses (R2)."""
  assert w.bridge.refusals == 0, list(w.bridge.refusal_log)
  assert w.bridge.latch == BL_NONE and not w.bridge.gate.latched and w.bridge.gate.removed_frames == 0
  assert w.core.hard_latch == LC.SC_NONE and w.core.n_miss == 0
  assert all(n == L.BR_FRAMES_PER_TAP and (t1 - t0) <= L.BR_TAP_MAX_S for t0, _, n, t1 in w.taps())
  assert w.core.n_req == w.core.n_conf == len(w.taps())


def any_message(w, i0=0):
  return any(o.message for o in w.outs[i0:])


# ------------------------------------------------------------------------------------------ the normal case
def test_cap_then_restore_to_the_drivers_number():
  w = capped()
  assert w.dash == 63                          # lead at 60 plus 3
  assert w.out.t_live == 63 and w.out.chosen == 70
  assert all(d == -1 for _, d, _, _ in w.taps())
  starts = [t for t, _, _, _ in w.taps()]
  assert all(b - a >= L.LIVE_DOWN_INTERVAL_S - 0.02 for a, b in zip(starts, starts[1:], strict=False))   # one tap per second
  w.lead = None
  w.run(40.)
  assert w.dash == 70 and w.out.state == LC.LS_WAITING and w.out.d == 70
  ups = [t for t, d, _, _ in w.taps() if d > 0]
  assert len(ups) == 7 and all(b - a >= L.LIVE_UP_INTERVAL_S - 0.02 for a, b in zip(ups, ups[1:], strict=False))
  assert ups[0] - max(t for t, d, _, _ in w.taps() if d < 0) >= L.LIVE_RESTORE_DWELL_S - 0.1
  assert not any_message(w)
  clean(w)


def test_no_cap_in_the_first_seconds_and_none_without_the_speed_band():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(4.9)
  assert not w.frames                          # engagement age 5 s, speed band 55 mph for 5 s
  w = World(v_mph=52., dash=70, lead=Lead(40., 45.))
  w.freeze_v = True
  w.run(40.)
  assert not w.frames and w.out.cap_env_mask & LC.CE_BAND     # never reached 55 mph: no live cap
  clean(w)


def test_set_speed_under_55_is_never_capped():
  w = World(v_mph=52., dash=54, lead=Lead(30., 40.))
  w.freeze_v = True
  w.v = 56. * MPH
  w.run(40.)
  assert not w.frames and w.out.cap_env_mask & LC.CE_D_MIN


def test_the_offset_and_the_floor_bound_the_cap():
  w = World(v_mph=62., dash=70, lead=Lead(40., 45.))
  w.freeze_v = True                            # the truck stays at 62 while the lead reads 45: the policy wants far less
  w.run(60.)
  assert w.dash == 60 and min(r["dash"] for r in w.trace) == 60     # 10 mph under D and no further
  clean(w)
  w = World(v_mph=57., dash=56, lead=Lead(40., 40.))
  w.freeze_v = True
  w.run(60.)
  assert w.dash == 50 and min(r["dash"] for r in w.trace) == 50     # the 50 mph floor
  clean(w)


# ------------------------------------------------------------------------------------------ section 6, every exit
def test_dip_under_50_ends_the_cap_and_the_restore_follows_the_truck_back_up():
  """The review's own scenario (blocker 1): set 70, capped, the jam takes the truck under the band, the jam clears.
  v1 left the dash where it was for ever."""
  w = capped(lead_mph=57., seconds=40.)
  low = w.dash
  assert low == 60
  w.lead.v_mph = 30.
  w.run(25.)                                   # the truck slows to 30 behind the lead
  assert w.v / MPH < 35. and w.out.state != LC.LS_CAPPING
  assert w.dash >= low                         # no tap down under 50 mph
  w.lead = None                                # the jam clears: stock ACC takes the truck back to its set speed
  w.run(120.)
  assert w.dash == 70 and w.out.d == 70        # ... and the restore walked the dash to D ahead of the truck
  assert all(r["dash"] <= 70 for r in w.trace)
  assert not any_message(w)
  clean(w)


def test_restore_is_paced_by_the_truck_and_never_taps_down():
  w = capped(lead_mph=57., seconds=40.)
  n_down = sum(1 for _, d, _, _ in w.taps() if d < 0)
  w.lead.v_mph = 30.
  w.run(25.)
  w.lead = None
  i0 = len(w.trace)
  w.run(120.)
  for r in w.trace[i0:]:
    if r["frame"] > 0:
      # never more than the margin ahead of the truck, or the watchdog's 8 mph once the dash has waited 30 s
      assert r["dash"] - r["v_mph"] <= L.LIVE_WATCHDOG_MAX_OVER_MPH + 1.01, r
  assert sum(1 for _, d, _, _ in w.taps() if d < 0) == n_down                 # the live restore sent no decel tap


def test_budget_stop_restores_then_cap_off_for_the_drive_on_the_third(monkeypatch):
  monkeypatch.setattr(L, "LIVE_BUDGET_TAPS", 3)
  monkeypatch.setattr(L, "LIVE_BUDGET_OUT_S", 25.)
  w = World(v_mph=66., dash=70, lead=Lead(40., 60.))
  w.freeze_v = True
  w.run(12.)
  assert w.core.budget_stops == 1 and w.dash == 67          # three taps, then the stop
  w.run(14.)
  assert w.dash == 70 and not any_message(w)                # restored by taps that the cap budget does not count
  w.run(120.)
  assert w.core.budget_stops == 3 and w.core.cap_off_drive
  assert any_message(w)                                     # the third stop shows the message
  n = len(w.frames)
  w.run(60.)
  assert w.dash == 70 and len([f for f in w.frames[n:] if f[1] < 0]) == 0     # restored, then quiet
  clean(w)


def test_blinker_stops_taps_down_and_not_taps_up():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(7.5)
  d0 = w.dash
  assert 63 < d0 < 70                           # in the middle of the way down
  w.run(6., blinker=True)
  assert w.dash in (d0, d0 - 1)                 # at most the tap already in flight
  assert not any(r["frame"] < 0 and r["blinker"] for r in w.trace)
  w.lead = None                                 # traffic clears with the blinker still on: the way back up is open
  w.run(30.)
  assert w.dash == 70 and any(r["frame"] > 0 and r["blinker"] for r in w.trace)
  clean(w)


def test_stale_model_ends_the_cap_and_restores():
  w = capped()
  w.run(3., md_ok=False)
  assert w.out.state != LC.LS_CAPPING
  w.run(60.)
  assert w.dash == 69                           # no model input is needed for the way back: the pace rule takes it to
                                                # 65 behind the lead at 60, then the watchdog to 8 mph above the truck
  n = len(w.frames)
  w.md_ok = True
  w.run(30.)
  assert any(d < 0 for _, d in w.frames[n:])    # and the cap may come back when the inputs do
  clean(w)


def test_with_the_switch_on_the_number_comes_back_under_the_pedal(monkeypatch):
  """Revision 2026-12-10 (question 15, route 19 at 706 s): the driver passes on the gas with the number held down.
  Switched OFF by the fix-up of 2026-12-11 (review S4) until the hand test; this is the behaviour behind the two
  constants, kept tested for the commit that turns it back on."""
  monkeypatch.setattr(L, "LIVE_TAPS_UP_UNDER_GAS", True)
  monkeypatch.setattr(L, "BR_ACCEL_UNDER_GAS", True)
  w = capped()
  assert w.dash == 63
  w.run(12., gas=True)
  assert w.dash == 70 and all(d > 0 for t, d in w.frames if t > w.trace[-1]["t"] - 12.)
  assert not any(r["frame"] < 0 and r["gas"] for r in w.trace)
  n = len(w.frames)
  w.run(1.9, gas=False)
  assert len(w.frames) == n                     # taps down wait 2 s after the pedal
  clean(w)


def test_gas_blocks_every_tap_as_built():
  """Review S4: as built, no tap in either direction under the gas pedal, on both sides, and the restore starts
  2 s after he lifts."""
  assert L.LIVE_TAPS_UP_UNDER_GAS is False and L.BR_ACCEL_UNDER_GAS is False
  w = capped()
  n = len(w.frames)
  w.run(12., gas=True)
  assert len(w.frames) == n and w.dash == 63
  w.lead = None
  w.run(12.)                                    # the road clears while he is still on the pedal: nothing
  assert len(w.frames) == n and w.dash == 63 and w.out.restore_env_mask & LC.RE_GAS
  w.run(1.9, gas=False)
  assert len(w.frames) == n                     # 2 s after the pedal
  w.run(40.)
  assert w.dash == 70 and not any(r["frame"] and r["gas"] for r in w.trace)
  clean(w)


def test_the_bridge_alone_refuses_an_accel_tap_under_the_gas_pedal():
  """The controller says it is off; the bridge does not take its word for it."""
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests.test_live_bridge import engaged
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_bridge as B
  b = engaged(below=2)
  n = len(b.raised())
  b.run(1., gas=True)
  assert not b.tap(+1) and not b.tap(-1) and len(b.raised()) == n and b.core.refusal_mask == 1 << B.BR_ROW_DRIVER
  b.run(0.1, gas=False)
  n = len(b.raised()) + 2
  b.step(ask=+1)
  while len(b.raised()) < n:
    b.step()
  b.run(1., gas=True)                           # the pedal comes down two frames into an accel tap: the tap ends
  assert len(b.raised()) == n and b.core.timing_ended == 0


def test_driver_plus_press_while_capped_makes_the_dash_his_number():
  w = capped()
  w.press("accel")
  w.run(5.)
  assert w.dash == 64 and w.out.d == 64 and w.out.chosen == 64     # question 1: the earlier 70 is forgotten
  assert w.out.state in (LC.LS_LOCKOUT, LC.LS_PAUSED) and w.bridge.R == 64
  n = len(w.frames)
  w.run(50.)
  assert len(w.frames) == n                     # lockout: no cap for 60 s after a speed button
  assert not any_message(w)
  clean(w)


def test_driver_press_during_a_tap_ends_it_within_the_step():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  while not w.frames:
    assert w.t < 130.
    w.step()
  w.step()
  w.button = "decel"                            # his thumb lands on the second frame of the first tap
  w.step()
  n = len(w.frames)
  assert n <= 3
  w.run(0.3)
  w.button = None
  w.run(5.)
  assert len(w.frames) == n                     # never resumed, and quiet afterwards
  assert w.out.d == w.dash and w.bridge.R == w.dash and w.core.hard_latch == LC.SC_NONE
  assert w.bridge.latch == BL_NONE


def test_brake_while_capped_forgets_D_and_says_nothing():
  w = capped()
  w.run(1., brake=True)
  assert not w.enabled and w.out.d == 0
  n = len(w.frames)
  w.run(3., brake=False)
  w.run(20., enabled=True)
  assert w.out.d == 63 and w.dash == 63         # question 2: RES returns to the lowered number and that is D
  assert len([f for f in w.frames[n:] if f[1] > 0]) == 0
  assert not any_message(w) and w.core.hard_latch == LC.SC_NONE


def test_cancel_ends_the_cap_for_that_engagement_only():
  w = capped()
  w.press("cancel")
  assert not w.enabled
  w.run(3.)
  i0 = len(w.outs)
  w.dash = 70                                   # he sets his number again as he re-engages
  w.run(40., enabled=True)
  assert w.core.hard_latch == LC.SC_NONE and not any_message(w)
  assert any(o.state == LC.LS_CAPPING for o in w.outs[i0:])       # a resume re-arms the cap (question 3)


# ------------------------------------------------------------------------------------------ attribution and latches
def test_two_missed_taps_hard_latch_with_the_message_and_no_corrective_tap():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(7.5)
  d0 = w.dash
  w.drop_taps = 2
  w.run(8.)
  assert w.core.hard_latch == LC.SC_TWO_MISSED and w.out.state == LC.LS_HARD_LATCHED
  assert w.core.n_miss == 2 and any_message(w)
  assert w.dash == d0 and w.core.n_req == (70 - d0) + 2     # two taps unanswered, and no third one was sent
  d1 = w.dash
  n = len(w.frames)
  w.lead = None
  w.run(60.)
  assert len(w.frames) == n and w.dash == d1    # the dash stays low, the screen said so
  assert w.out.dash == d1 and w.out.chosen == 70


def test_one_missed_tap_is_retried_from_the_real_dash():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(7.5)
  w.drop_taps = 1
  w.run(20.)
  assert w.dash == 63 and w.core.n_miss == 1 and w.core.hard_latch == LC.SC_NONE
  assert w.bridge.refusals == 0


def test_misread_tap_latches_both_sides_at_once():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.misread = lambda dash, dr: (dash // 5) * 5 if dash % 5 else dash - 5     # read as a hold: next multiple of 5 down
  w.run(12.)
  assert w.dash == 65 and len(w.taps()) == 1    # one tap, 5 mph, and nothing after it
  assert w.core.hard_latch == LC.SC_MISREAD and any_message(w)
  assert w.bridge.latch != BL_NONE              # the bridge latched by its own misread row (R6)
  w.misread = None
  w.lead = None
  w.run(30.)
  assert w.dash == 65 and len(w.taps()) == 1    # no corrective tap


def test_unknown_dash_change_stops_the_engagement_and_never_moves_D():
  """R3: an earlier wording made D the dash, which turned a capped 62 into "his" number in silence."""
  w = capped()
  n = len(w.frames)
  i0 = len(w.outs)
  w.dash -= 1                                   # the truck changes its own number: no tap, no button
  w.run(30.)
  assert w.out.state == LC.LS_ENG_STOPPED and w.out.d == 70 and w.out.chosen == 70
  assert w.core.unknown_n == 1 and w.bridge.unknown_n == 1 and w.bridge.R == 70 and w.bridge.stopped
  assert len(w.frames) == n and any_message(w, i0)
  assert w.core.hard_latch == LC.SC_NONE
  # a new engagement is a fresh start, and the message is shown once more at it
  w.press("cancel")
  w.run(2.)
  i1 = len(w.outs)
  w.run(1., enabled=True)
  assert any_message(w, i1) and not w.core.eng_stopped
  w.run(10.)
  w.dash += 1                                   # a second one in the same drive is a hard latch
  w.run(2.)
  assert w.core.hard_latch == LC.SC_UNKNOWN_TWICE and w.bridge.latch != BL_NONE


def test_acc_drop_the_driver_did_not_cause():
  w = capped()
  w.run(4.)                                     # more than 2 s after the last tap
  i0 = len(w.outs)
  w.enabled = False                             # ACC drops: no brake, no cancel button
  w.run(3.)
  assert any_message(w, i0) and w.core.hard_latch == LC.SC_NONE and w.out.chosen == 70
  i1 = len(w.outs)
  w.run(2., enabled=True)
  assert any_message(w, i1)                     # and again at the next engagement, the guaranteed showing
  # within 2 s of a tap it is a hard latch, in both processes
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(6.3)
  assert w.frames
  w.enabled = False
  w.run(3.)
  assert w.core.hard_latch == LC.SC_ACC_DROP_AFTER_TAP and w.bridge.latch != BL_NONE


def test_acc_fault_after_a_tap_and_unusable_acc():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(6.3)
  w.acc_faulted = True
  w.run(1.)
  assert w.core.hard_latch == LC.SC_ACC_FAULT_AFTER_TAP and w.bridge.latch != BL_NONE
  for attr, bad in (("non_adaptive", True), ("available", False), ("cc_enabled", False), ("cs_ok", False)):
    w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
    setattr(w, attr, bad)
    w.run(30.)
    assert not w.frames, attr


def test_icbm_on_is_a_hard_latch_with_the_message():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.icbm_on = True
  w.run(30.)
  assert not w.frames and w.core.hard_latch == LC.SC_ICBM_ON and any_message(w)


def test_planner_gap_keeps_cap_taps_out_for_a_full_window():
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(0.3)
  w.run(0.25, plan_stall=True)                  # plannerd off the CPU for 250 ms right after engaging (pre-work item 6)
  w.run(55., plan_stall=False)
  assert not w.frames and w.out.cap_env_mask & LC.CE_BUDGET
  w.run(15.)
  assert w.frames and all(d < 0 for _, d in w.frames)
  clean(w)


def test_mid_drive_disarm_with_the_dash_low_shows_the_message_and_stops():
  w = capped()
  n, i0 = len(w.frames), len(w.outs)
  w.armed = False                               # a keep file removed while driving, seen by both processes
  w.run(30.)
  assert len(w.frames) == n and w.out.state == LC.LS_DISARMED and any_message(w, i0)
  w = World(v_mph=62., dash=70, lead=None)
  w.run(10.)
  i0 = len(w.outs)
  w.run(5., armed=False)
  assert not any_message(w, i0)                 # nothing to say when the number is his


def test_watchdog_walks_the_dash_up_behind_a_steady_lead_and_is_counted_as_held_back(monkeypatch):
  """Section 6 item 4 (R4): after a cap-out behind a steady lead the pace rule waits correctly and the watchdog then
  walks the dash up, as far as 8 mph above the truck (the design's "within 8 mph of the dash", read per tap)."""
  monkeypatch.setattr(L, "LIVE_BUDGET_TAPS", 5)
  w = World(v_mph=60., dash=70, lead=Lead(40., 60.))
  w.run(16.)
  assert w.core.budget_stops == 1 and w.dash == 65
  w.run(14.)
  assert w.dash == 65                           # truck at 60, dash at 65: the pace rule waits
  w.run(19.)
  # one tap every 2 s while the dash is at most 8 mph above the truck: 65 to 69 with the truck held at 60
  assert w.dash == 69 and w.core.wd_lead == 4 and w.core.wd_near == 0
  ups = [t for t, d, _, _ in w.taps() if d > 0]
  assert all(b - a >= L.LIVE_WATCHDOG_INTERVAL_S - 0.05 for a, b in zip(ups, ups[1:], strict=False))
  clean(w)


def test_two_cycle_dash_transition_is_one_change():
  """Section 5: a 1 mph press now and then lands over two cycles. The classifier waits for the dash to settle."""
  w = World(v_mph=62., dash=70, lead=None)
  w.run(10.)
  w.button = "accel"                            # the world moves the dash 1 on the press ...
  w.run(0.05)
  w.dash += 1                                   # ... and the truck adds a second step a cycle later, same press
  w.run(0.05)
  w.button = None
  w.run(5.)
  assert w.out.d == 72 and w.core.unknown_n == 0 and w.core.hard_latch == LC.SC_NONE and w.bridge.R == 72


# ------------------------------------------------------------------------------------------ the tap test (section 14)
def test_tap_test_script_runs_once_and_ends_where_it_started():
  w = World(word=L.ARM_TEST, v_mph=65., dash=65, lead=None)
  w.run(60.)
  taps = w.taps()
  assert [d for _, d, _, _ in taps] == [-1, +1, -1, -1, -1, +1, +1, +1]
  t0 = taps[0][0] - 100.
  assert L.TEST_STEADY_S + L.LIVE_ENGAGE_AGE_S - 0.1 <= t0 <= L.TEST_STEADY_S + L.LIVE_ENGAGE_AGE_S + 0.5
  gaps = [round(b[0] - a[0], 1) for a, b in zip(taps, taps[1:], strict=False)]
  assert gaps == [5.0, 5.0, 1.1, 1.1, 5.0, 1.1, 1.1], gaps
  dashes = sorted({r["dash"] for r in w.trace})
  assert dashes == [62, 63, 64, 65] and w.dash == 65
  assert w.out.state == LC.LS_TEST_DONE and w.core.test_done and w.core.hard_latch == LC.SC_NONE
  w.lead = Lead(40., 55.)                       # the test word never runs the cap
  w.run(60.)
  assert len(w.taps()) == 8
  clean(w)


def test_once_never_runs_the_tap_script():
  w = World(word=L.ARM_ONCE, v_mph=65., dash=65, lead=None)
  w.run(60.)
  assert not w.frames


def test_tap_test_stops_when_the_first_tap_moves_more_than_one():
  w = World(word=L.ARM_TEST, v_mph=65., dash=67, lead=None)
  w.misread = lambda dash, dr: 65
  w.run(40.)
  assert len(w.taps()) == 1 and w.dash == 65 and w.core.hard_latch == LC.SC_MISREAD     # an accel tap is never tried


def test_tap_test_stops_when_the_dash_does_not_move():
  w = World(word=L.ARM_TEST, v_mph=65., dash=65, lead=None)
  w.drop_taps = 1
  w.run(40.)
  assert len(w.taps()) == 1 and w.core.hard_latch == LC.SC_TEST_MISSED


@pytest.mark.parametrize("what", ["button", "gas", "brake"])
def test_tap_test_stops_on_anything_the_driver_does(what):
  w = World(word=L.ARM_TEST, v_mph=65., dash=65, lead=None)
  w.run(17.)
  assert len(w.taps()) == 1
  if what == "button":
    w.press("accel")
  else:
    w.run(0.3, **{what: True})
    setattr(w, what, False)
  w.run(30., enabled=True)
  assert len(w.taps()) == 1 and w.core.hard_latch == LC.SC_TEST_DRIVER


def test_tap_test_waits_for_an_empty_road_at_speed():
  w = World(word=L.ARM_TEST, v_mph=65., dash=65, lead=Lead(50., 65.))
  w.run(40.)
  assert not w.frames
  w = World(word=L.ARM_TEST, v_mph=50., dash=50, lead=None)
  w.run(40.)
  assert not w.frames


# ------------------------------------------------------------------------------------------ the controller alone
def test_a_hard_latched_core_never_asks_again():
  w = capped()
  seq = w.core.seq
  w.core.latch_exception(w.t)
  w.lead = None
  w.run(60.)
  assert w.core.seq == seq and w.out.state == LC.LS_HARD_LATCHED and w.out.stop_cause == LC.SC_EXCEPTION


def test_controller_is_at_least_as_strict_as_the_bridge():
  """Section 7.1: every rule the bridge holds, the controller holds at least as tightly."""
  assert L.LIVE_FLOOR_MPH >= L.BR_FLOOR_MPH and L.LIVE_BAND_LEAVE_MPH >= L.BR_FLOOR_MPH
  assert L.LIVE_OFFSET_MAX_MPH <= L.BR_OFFSET_MAX_MPH
  assert L.LIVE_ENGAGE_AGE_S >= L.BR_ENGAGE_AGE_S and L.LIVE_ENGAGE_SETTLE_S >= L.BR_SETTLE_S
  assert L.LIVE_BUTTON_QUIET_S >= L.BR_BUTTON_QUIET_S
  assert L.LIVE_REQUEST_MIN_S >= L.BR_MIN_GAP_S + 0.1 + 0.05     # a tap is 0.1 s long and may start 0.05 s late
  assert min(L.LIVE_DOWN_INTERVAL_S, L.LIVE_UP_INTERVAL_S) >= 1.0 >= 1.0 / L.BR_MAX_UP_PER_S
  assert L.LIVE_BUDGET_TAPS + L.LIVE_OFFSET_MAX_MPH <= L.BR_BUDGET_60S
  assert L.LIVE_TAP_EXPIRE_S >= L.BR_OWN_TAP_WINDOW_S
  assert L.LIVE_REQUEST_DASH_STEADY_S >= L.BR_DASH_SETTLE_S + 0.05 - 1e-9   # steady on card's clock first, both waits on that clock
  assert not hasattr(L, "BR_UNCONFIRMED_S")                     # review S2: an unanswered accel tap counts with no time limit
  # review S1: the controller releases an ignored decel tap later than the bridge, and fewer of them in a drive
  assert L.LIVE_DOWN_RELEASE_AGE_S >= L.BR_DOWN_RELEASE_AGE_S + 1.0 and L.LIVE_DOWN_RELEASE_QUIET_S >= L.BR_DOWN_RELEASE_QUIET_S + 0.5
  assert L.LIVE_DOWN_RELEASE_MAX_DRIVE < L.BR_DOWN_RELEASE_MAX_DRIVE
  assert L.BR_DOWN_RELEASE_AGE_S >= 60.0 and L.BR_DOWN_RELEASE_QUIET_S >= 5.0   # the conservative reading of "settled"
  assert L.LIVE_TAPS_UP_UNDER_GAS == L.BR_ACCEL_UNDER_GAS
  assert len([x for x in L.TEST_SCRIPT if x]) == L.BR_TEST_MAX_TAPS
  assert L.ARM_WORDS == {"test": L.ARM_TEST, "once": L.ARM_ONCE, "keep": L.ARM_KEEP} and L.ARM_NONE == 0


def test_the_live_logic_version_is_pinned():
  """Review N1: the number moves with every change to armed behaviour. 2 = the fix-up of 2026-12-11 (S1, N7, N9).
  The stop causes it brought are appended, never renumbered."""
  assert L.LIVE_LOGIC_VERSION == 2
  assert (LC.SC_UP_UNANSWERED, LC.SC_DOWN_IGNORED_DRIVE, LC.SC_UP_UNANSWERED_DRIVE) == (21, 22, 23)
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
  assert C.LOGIC_VERSION == 51                                  # the shadow's own: no decision and no log field changed


# ------------------------------------------------------------------------------------------ review S2
def restoring(drop_at_dash):
  """Capped at 63 under D 70, the road clears, and the module ignores the accel tap sent with the dash at
  `drop_at_dash`."""
  w = capped()
  w.lead = None
  while w.dash < drop_at_dash or any(p.dir > 0 for p in w.core.pending):
    w.step()
    assert w.t < 200.
  w.drop_taps = 1
  return w


def test_an_unanswered_accel_tap_is_never_topped_up_and_the_stop_shows_the_message():
  """An accel tap the module did not answer still counts against D (the bridge counts it against R with no time
  limit). The controller does not ask for the tap the bridge would refuse, and the dash left 1 mph under the
  driver's number is a stop with the message, not a silent state."""
  w = restoring(66)
  i0 = len(w.outs)
  w.run(60.)
  assert w.dash == 69 and w.out.d == 70 and w.out.chosen == 70
  assert w.core.n_miss == 1 and w.core.hard_latch == LC.SC_NONE
  assert w.out.state == LC.LS_ENG_STOPPED and w.out.stop_cause == LC.SC_UP_UNANSWERED and any_message(w, i0)
  assert w.bridge.refusals == 0 and w.bridge.latch == BL_NONE      # the converse rule: it never asked for the refused tap
  assert max(r["dash"] for r in w.trace) == 70
  n = len(w.frames)
  w.run(60.)
  assert len(w.frames) == n                                        # nothing more in this engagement


def test_after_that_stop_a_new_engagement_starts_clean():
  w = restoring(66)
  w.run(60.)
  assert w.out.state == LC.LS_ENG_STOPPED
  w.press("cancel")
  w.run(1.)
  i0 = len(w.outs)
  w.run(8., enabled=True)                                          # he resumes: a new engagement, D is the dash
  assert any_message(w, i0)                                        # the guaranteed second showing
  assert w.out.d == 69 and w.core._up_unanswered == 0 and w.out.state != LC.LS_ENG_STOPPED
  w.lead = Lead(40., 60.)
  w.run(40.)
  assert w.out.state == LC.LS_CAPPING and w.dash < 69              # and the cap works again
  w.lead = None
  w.run(60.)
  assert w.dash == 69 and w.bridge.refusals == 0 and w.core.hard_latch == LC.SC_NONE


@pytest.mark.parametrize("button", ["accel", "decel", "resume"])
def test_after_that_stop_his_own_press_ends_it_in_the_same_engagement(button):
  """Review F2, design section 6 (exit table): after the stop for an unanswered accel tap, Jeff's own speed-button
  press makes the dash his number and ends the stop. 1.5 s after the press the controller is back, the cap works
  again after the lockout, and the message is not shown a second time."""
  w = restoring(66)
  w.run(60.)
  assert w.out.state == LC.LS_ENG_STOPPED and w.out.stop_cause == LC.SC_UP_UNANSWERED and w.dash == 69
  i0 = len(w.outs)
  w.press(button)
  w.run(1.0)
  assert w.out.state == LC.LS_ENG_STOPPED                          # not before he has stopped pressing for 1.5 s
  w.run(1.0)
  d = {"accel": 70, "decel": 68, "resume": 69}[button]
  assert w.dash == d == w.out.d == w.bridge.R and w.out.stop_cause == LC.SC_NONE
  assert w.out.state not in (LC.LS_ENG_STOPPED, LC.LS_HARD_LATCHED) and w.core._up_unanswered == 0
  n = len(w.frames)
  w.lead = Lead(40., 60.)
  w.run(L.LIVE_LOCKOUT_S - 10.)
  assert len(w.frames) == n                                        # the lockout after a press is what it always is
  w.run(50.)
  assert w.out.state == LC.LS_CAPPING and w.dash < d               # the cap works again in the same engagement
  w.lead = None
  w.run(60.)
  assert w.dash == d and w.bridge.refusals == 0 and w.core.hard_latch == LC.SC_NONE and w.bridge.latch == BL_NONE
  assert not any_message(w, i0)
  w.press("cancel")                                                # and no second showing at the next engagement
  w.run(1.)
  w.run(8., enabled=True)
  assert not any_message(w, i0)


def test_his_press_ends_no_other_stop():
  """Only the unanswered-tap stop is ended by a press. The stop for a dash change nobody asked for stays for the
  engagement, and a hard latch for the drive."""
  w = capped()
  w.dash -= 1                                                      # nobody's change: stop for this engagement
  w.run(30.)
  assert w.out.state == LC.LS_ENG_STOPPED and w.out.stop_cause == LC.SC_UNKNOWN_CHANGE
  n = len(w.frames)
  w.press("accel")
  w.run(5.)
  assert w.out.state == LC.LS_ENG_STOPPED and w.out.stop_cause == LC.SC_UNKNOWN_CHANGE and w.core.eng_stopped
  w.lead = None
  w.run(60.)
  assert len(w.frames) == n
  w = restoring(66)
  w.run(60.)
  assert w.out.stop_cause == LC.SC_UP_UNANSWERED
  w.core.latch_exception(w.t)
  w.press("accel")
  w.run(5.)
  assert w.out.state == LC.LS_HARD_LATCHED and w.core.eng_stopped


def unanswered_round(w):
  """Capped, the road clears, the unit ignores one accel tap of the restore, and the dash is left 1 mph under D.
  Returns the index of the first planner cycle of the round."""
  assert w.out.state == LC.LS_CAPPING and w.dash < w.out.d - 1
  i0 = len(w.outs)
  w.lead = None
  while w.dash < w.out.d - 2 or any(p.dir > 0 for p in w.core.pending):
    w.step()
    assert w.t < 5000.
  w.drop_taps = 1                                                  # the accel tap sent 2 mph under D is ignored
  w.run(60.)
  assert w.dash == w.out.d - 1 and w.drop_taps == 0
  return i0


def test_the_third_stop_for_an_unanswered_accel_tap_turns_the_cap_off_for_the_drive():
  """Review N7. Stop 21 had no limit on repeats: each one waits for Jeff's press, and a unit that ignores one accel
  tap per restore gave a stop and a message every cycle for the whole drive. The third one of a drive now also turns
  the cap off for the drive, with its own stop cause."""
  assert L.LIVE_UP_UNANSWERED_STOPS_DRIVE == 3 == L.LIVE_BUDGET_STOPS_DRIVE and LC.SC_UP_UNANSWERED_DRIVE == 23
  w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=62.))
  w.run(75.)
  for k in (1, 2):
    i0 = unanswered_round(w)
    assert w.out.state == LC.LS_ENG_STOPPED and w.out.stop_cause == LC.SC_UP_UNANSWERED and any_message(w, i0)
    assert w.core.up_unanswered_stops == k and not w.core.cap_off_drive
    w.press("accel")
    w.run(3.)
    assert w.out.stop_cause == LC.SC_NONE and not w.core.eng_stopped
    w.lead = Lead(d_rel=40., v_mph=62.)
    w.run(130.)
    assert w.out.state == LC.LS_CAPPING and w.dash < w.out.d       # the first two leave the cap working
  i0 = unanswered_round(w)
  assert w.out.state == LC.LS_ENG_STOPPED and w.out.stop_kind == LC.SK_ENGAGEMENT and any_message(w, i0)
  assert w.out.stop_cause == LC.SC_UP_UNANSWERED_DRIVE and w.core.cap_off_drive and w.core.up_unanswered_stops == 3
  assert w.core.hard_latch == LC.SC_NONE and w.bridge.latch == BL_NONE and w.bridge.refusals == 0
  n = len(w.frames)
  w.run(60.)
  assert len(w.frames) == n                                        # stopped: nothing more in this engagement
  w.press("accel")                                                 # his press ends the stop of the engagement as ever ...
  w.run(3.)
  d = w.dash
  assert not w.core.eng_stopped and w.out.d == d == w.bridge.R and w.out.stop_cause == LC.SC_UP_UNANSWERED_DRIVE
  assert w.out.state == LC.LS_CAP_OUT and w.out.stop_kind == LC.SK_CAP_OUT
  w.lead = Lead(d_rel=40., v_mph=62.)
  w.run(200.)
  assert len(w.frames) == n and w.dash == d                        # ... and the cap stays off for the drive
  i1 = len(w.outs)
  w.press("cancel")                                                # also in the next engagement, where the message
  w.run(1.)                                                        # is shown the second time
  w.run(200., enabled=True)
  assert len(w.frames) == n and w.dash == d and w.core.cap_off_drive and any_message(w, i1)
  assert w.out.stop_cause == LC.SC_UP_UNANSWERED_DRIVE and w.out.state == LC.LS_CAP_OUT
  assert w.core.hard_latch == LC.SC_NONE and w.bridge.latch == BL_NONE and w.bridge.refusals == 0


def test_the_third_stop_without_a_press_ends_at_the_next_engagement_and_the_cap_stays_off():
  w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=62.))
  w.run(75.)
  w.core.up_unanswered_stops = 2
  unanswered_round(w)
  assert w.out.stop_cause == LC.SC_UP_UNANSWERED_DRIVE and w.core.eng_stopped and w.core.cap_off_drive
  n = len(w.frames)
  w.press("cancel")
  w.run(1.)
  w.lead = Lead(d_rel=40., v_mph=62.)
  w.run(200., enabled=True)
  assert not w.core.eng_stopped and w.out.stop_cause == LC.SC_UP_UNANSWERED_DRIVE and w.out.state == LC.LS_CAP_OUT
  assert len(w.frames) == n and w.out.d == w.dash


def test_an_accel_tap_that_lands_late_inside_its_window_costs_nothing():
  w = capped()
  w.lead = None
  w.latency = 1.6                                                  # slow, but inside the 2 s the controller waits
  w.run(120.)
  assert w.dash == 70 and w.out.state == LC.LS_WAITING and w.core._up_unanswered == 0
  assert w.bridge.refusals == 0 and w.core.n_miss == 0 and not any_message(w)


# ------------------------------------------------------------------------------------------ review F1
def deep_cap(dash, v_mph, lead_mph, drop_at_dash):
  """The truck held at its speed behind a lead that reads far slower, so the policy wants the cap as deep as it may
  go, and a module that ignores the decel tap sent with the dash at `drop_at_dash`."""
  w = World(v_mph=v_mph, dash=dash, lead=Lead(40., lead_mph))
  w.freeze_v = True
  while w.dash > drop_at_dash or w.core.pending:
    w.step()
    assert w.t < 200.
  w.drop_taps = 1
  w.run(90.)
  return w


def test_an_unanswered_decel_tap_makes_the_cap_one_shallower_and_is_never_topped_up():
  """A decel tap the module did not answer counts against the offset as if it had landed (the bridge counts its own
  the same way against R, review F1). The controller does not ask for the tap the bridge would refuse, and nothing
  stops: a tap down is never owed."""
  w = deep_cap(70, 62., 45., drop_at_dash=65)
  assert w.dash == 61 == min(r["dash"] for r in w.trace) and w.out.d == 70
  assert w.core.n_miss == 1 and w.core._down_unanswered == 1 and w.core.hard_latch == LC.SC_NONE
  assert w.out.state == LC.LS_CAPPING and w.out.cap_env_mask & LC.CE_OFFSET and not any_message(w)
  assert w.bridge.refusals == 0 and w.bridge.latch == BL_NONE      # the converse rule
  assert len(w.bridge._down_open) == 1
  w.lead = None                                                    # and the restore brings the number back all the same
  w.run(120.)
  assert w.dash == 70 and w.bridge.refusals == 0 and w.core.hard_latch == LC.SC_NONE and not any_message(w)


def test_an_unanswered_decel_tap_counts_against_the_floor_too():
  w = deep_cap(56, 57., 40., drop_at_dash=54)
  assert w.dash == 51 == min(r["dash"] for r in w.trace)
  assert w.core.n_miss == 1 and w.out.cap_env_mask & LC.CE_FLOOR and w.bridge.refusals == 0 and w.bridge.latch == BL_NONE


def test_his_press_empties_the_decel_count_on_both_sides():
  w = deep_cap(70, 62., 45., drop_at_dash=65)
  assert w.core._down_unanswered == 1 and len(w.bridge._down_open) == 1
  w.press("accel")
  w.run(3.)
  assert w.out.d == 62 == w.bridge.R and w.core._down_unanswered == 0 and not w.bridge._down_open
  # ... and a press that does not move the dash (resume while engaged) does the same: the bridge takes R at any press
  w = deep_cap(70, 62., 45., drop_at_dash=65)
  w.press("resume")
  w.run(3.)
  assert w.dash == 61 == w.out.d == w.bridge.R and w.core._down_unanswered == 0 and not w.bridge._down_open


# ------------------------------------------------------------------------------------------ review N9
@pytest.mark.parametrize("bad_v", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize("phase", ["capping", "restoring", "free road"])
def test_the_core_itself_refuses_a_speed_that_is_not_a_finite_number(bad_v, phase):
  """Review N9. LiveCore.update raised on such a speed (ValueError or OverflowError). On the truck shadow.py replaces
  the value first and the hook turns any exception into a hard latch, so it failed closed, but the core is now safe
  on its own: no raise, no request, no latch, and it works again when the speed is a number."""
  if phase == "capping":
    w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=62.))
    while w.dash > 68:                                     # in the middle of the taps down
      w.step()
      assert w.t < 200.
  elif phase == "restoring":
    w = capped()
    w.lead = None
    while w.dash < 67:                                     # in the middle of the taps up
      w.step()
      assert w.t < 200.
    assert w.out.state == LC.LS_RESTORING
  else:
    w = World(v_mph=65., dash=70)
    w.run(20.)
  good_v = w.v
  w.run(0.3)
  i0, t0, seq = len(w.outs), w.t, w.core.seq
  w.freeze_v = True
  w.v = bad_v
  w.run(6.)                                                # raised here before, at the first planner cycle
  outs = w.outs[i0:]
  assert len(outs) == 120 and w.core.seq == seq and not any(o.requested_now for o in outs)
  assert all(o.restore_env_mask & LC.RE_CARSTATE and o.cap_env_mask & LC.CE_RESTORE_ROWS for o in outs)
  assert all(r["frame"] == 0 for r in w.trace if r["t"] > t0 + 0.2)       # a tap asked for just before may end
  assert w.core.hard_latch == LC.SC_NONE and not w.core.eng_stopped and w.bridge.latch == BL_NONE
  assert w.out.d == 70 and not any_message(w, i0) and not w.core.band
  # the speed is a number again: the controller goes on from where the dash is
  w.v = good_v
  w.freeze_v = False
  w.run(90.)
  assert w.core.hard_latch == LC.SC_NONE and w.bridge.latch == BL_NONE and w.out.d == 70
  if phase == "capping":
    assert w.out.state == LC.LS_CAPPING and w.dash == 65
  else:
    assert w.dash == 70
  assert w.bridge.refusals == 0


def test_a_bad_speed_reaches_the_core_as_one_plain_call_too():
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import ShadowInputs
  core = LC.LiveCore()
  for k, v in enumerate([20., float("nan"), float("inf"), float("-inf"), 20.]):
    b = ShadowInputs(t=100. + 0.05 * k, dt=0.05)
    b.v_ego, b.cruise_enabled, b.v_cluster, b.v_driver = v, True, 70 * MPH, 70 * MPH
    out = core.update(LC.LiveInputs(t=b.t, base=b, dash=70, armed=True))
    assert out.tap_seq == 0 and not out.requested_now and core.hard_latch == LC.SC_NONE
    assert b.v_ego is v                                    # the caller's inputs are not written to


# ------------------------------------------------------------------------------------------ review S1 (v2.4)
def episodes(n, gap_s=40., cap_s=60., on_step=None, lead_mph=62.):
  """The reviewer's probe (docs/live_cap_v0_review_findings.md, S1 of 2026-12-11): one engagement, D 70, a lead at
  62 mph that goes and comes back n times, and a camera unit that ignores the first decel tap of every cap.
  Returns the world and, per episode, the dash at the end of the cap."""
  w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=lead_mph))
  if on_step is not None:
    step = w.step

    def stepped():
      r = step()
      on_step(w)
      return r
    w.step = stepped
  w.run(75.)
  depths = []
  for _ in range(n):
    w.lead = None
    w.run(gap_s)
    w.lead = Lead(d_rel=40., v_mph=lead_mph)
    w.drop_taps = 1
    w.run(cap_s)
    depths.append(w.dash)
  return w, depths


def test_one_ignored_decel_tap_per_cap_does_not_make_the_cap_fade_out():
  """Twelve cap episodes in one engagement, one ignored decel tap in each. Before the release the cap depth went
  65, 65, 65, 65, 65, 66, 67, 68, 69, 70 and from the tenth episode there was no cap at all, with no message."""
  last = dict(dash=None, t=0.)

  def check(w):
    # the converse rule: the bridge never counts more than the controller does. Judged at every card step in which
    # the dash has stood for 0.2 s: the bridge classifies a landing 0.1 s after it, a moment after the controller
    # has, and the controller asks for nothing in that time (review F3)
    if w.dash != last["dash"]:
      last.update(dash=w.dash, t=w.t)
    if w.t - last["t"] >= 0.2:
      assert len(w.bridge._down_open) <= w.core._unconfirmed_down(), w.t

  w, depths = episodes(12, on_step=check)
  assert depths == [65] * 12, depths
  assert w.core.down_released == 12 - 1 and w.bridge.down_released == 12 - 1      # the last one is still counted
  assert w.core._down_unanswered == 1 == len(w.bridge._down_open) == len(w.core._down_t)
  assert w.out.d == 70 == w.bridge.R and w.out.state == LC.LS_CAPPING and not w.core.cap_off_drive
  assert w.bridge.refusals == 0 and w.bridge.latch == BL_NONE and not w.bridge.stopped
  assert w.core.hard_latch == LC.SC_NONE and not w.core.eng_stopped and w.core.stop_cause == LC.SC_NONE and not any_message(w)
  assert w.core.n_miss == 12 and min(r["dash"] for r in w.trace) == 65 and max(r["dash"] for r in w.trace) == 70
  w.lead = None
  w.run(60.)
  assert w.dash == 70 and w.core._down_unanswered == 0 and not w.bridge._down_open


def test_the_release_needs_an_old_tap_and_the_dash_settled_at_d_and_the_bridge_releases_first():
  seen = []

  def watch(w):
    seen.append((w.t, w.dash, len(w.bridge._down_open), w.core._down_unanswered))

  w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=62.))
  step = w.step
  w.step = lambda: (step(), watch(w))[0]
  w.run(75.)
  w.lead = None
  w.run(30.)                                               # restored to 70
  assert w.dash == 70 and w.core._down_unanswered == 0
  w.lead = Lead(d_rel=40., v_mph=62.)
  w.drop_taps = 1
  w.run(200.)                                              # a long cap: the tap is far older than 62 s, the dash is under D
  assert w.dash == 65 and w.core._down_unanswered == 1 == len(w.bridge._down_open) and w.core.down_released == 0
  w.lead = None
  t_gone = w.t
  w.run(40.)
  assert w.dash == 70 and w.core._down_unanswered == 0 and w.core.down_released == 1 == w.bridge.down_released
  t_back = next(t for t, dash, _, _ in seen if t > t_gone and dash == 70)
  t_br = next(t for t, _, nb, _ in seen if t > t_gone and nb == 0)
  t_ct = next(t for t, _, _, nc in seen if t > t_gone and nc == 0)
  assert t_br == pytest.approx(t_back + L.BR_DOWN_RELEASE_QUIET_S, abs=0.03)
  assert t_ct == pytest.approx(t_back + L.LIVE_DOWN_RELEASE_QUIET_S, abs=0.11) and t_ct > t_br + 0.5
  # ... and a tap that is not old yet waits for its age, with the dash long settled at D. The age is that of the
  # entry left in the list, which is the LAST decel tap of the cap and not the ignored one: every landing took the
  # oldest entry off (the conservative way round, see LiveCore._down_t and BridgeCore._down_open)
  w = World(v_mph=65., dash=70, lead=Lead(d_rel=40., v_mph=62.))
  w.run(75.)
  w.lead = None
  w.run(30.)
  w.lead = Lead(d_rel=40., v_mph=62.)
  w.drop_taps = 1
  w.run(14.)                                               # a short cap, then the road is clear again
  assert w.dash == 65 and w.core._down_unanswered == 1
  t_last = w.core.last_down_t
  assert w.core._down_t == [t_last] and w.bridge._down_open == [pytest.approx(t_last + 0.02, abs=0.031)]
  w.lead = None
  w.run(t_last + L.BR_DOWN_RELEASE_AGE_S + 0.5 - w.t)      # 60.5 s after it: the dash has stood at 70 for half a minute
  assert w.dash == 70 and w.core._down_unanswered == 1 and w.core.down_released == 0
  assert w.bridge._down_open == [] and w.bridge.down_released == 1      # the bridge has let it go already
  w.run(2.0)
  assert w.core._down_unanswered == 0 and w.core.down_released == 1 and w.core._down_t == []


def test_a_released_tap_that_lands_after_all_is_a_change_nobody_asked_for():
  w, depths = episodes(1, gap_s=40., cap_s=60.)
  w.lead = None
  w.run(40.)
  assert w.dash == 70 and w.core.down_released == 1 == w.bridge.down_released
  n = len(w.frames)
  w.dash -= 1                                              # the unit executes the old press after all
  w.run(30.)
  assert w.core.eng_stopped and w.core.stop_cause == LC.SC_UNKNOWN_CHANGE and w.bridge.stopped and w.out.d == 70
  assert len(w.frames) == n and any_message(w)             # no corrective tap, and he is told


def test_after_the_drives_allowance_of_released_taps_the_cap_is_off_for_the_drive_with_the_message(monkeypatch):
  monkeypatch.setattr(L, "LIVE_DOWN_RELEASE_MAX_DRIVE", 2)
  w, depths = episodes(3)
  assert depths == [65, 65, 65] and w.core.down_released == 2 and not w.core.cap_off_drive and not any_message(w)
  w.lead = None
  i0 = len(w.outs)
  w.run(40.)                                               # the third ignored tap comes up for release: none is left
  assert w.dash == 70 and w.core.cap_off_drive and w.core.stop_cause == LC.SC_DOWN_IGNORED_DRIVE == 22
  assert any_message(w, i0) and w.core.down_released == 2 and w.core._down_unanswered == 1
  assert w.out.state == LC.LS_CAP_OUT and w.core.hard_latch == LC.SC_NONE and not w.core.eng_stopped
  n = len(w.frames)
  w.lead = Lead(d_rel=40., v_mph=62.)
  w.run(120.)
  assert len(w.frames) == n and w.dash == 70               # no cap for the rest of the drive
  w.brake = True                                           # ... also in the next engagement
  w.run(1.)
  w.brake, w.enabled = False, True
  w.run(120.)
  assert len(w.frames) == n and w.dash == 70 and w.core.cap_off_drive
  assert w.bridge.refusals == 0 and w.bridge.latch == BL_NONE


# ------------------------------------------------------------------------------------------ review F3
def slow_restore_with_bunched_cycles(burst):
  """A restore with a module that answers after 1.6 s, so the next tap up is due the moment the last one is
  confirmed. Each time the dash moves, plannerd runs `burst` extra cycles on the card steps that follow (cycles that
  arrive bunched after a late one), each reading the newest carState."""
  w = capped()
  w.lead = None
  w.latency = 1.6
  seen = w.dash
  while w.dash < 70:
    w.step()
    if w.dash != seen:
      seen, w.plan_burst = w.dash, burst
    assert w.t < 400.
  w.run(5.)
  return w


@pytest.mark.parametrize("burst", [0, 3, 4, 8, 30])
def test_bunched_planner_cycles_do_not_send_a_request_the_bridge_refuses(burst):
  """Review F3. The controller waited four planner cycles of a steady dash before a request, the bridge 0.1 s on
  card's clock, and four bunched cycles span 0.03 s: the bridge refused the request as stale, and a refused accel
  request counts for good. Both waits are on card's clock now."""
  w = slow_restore_with_bunched_cycles(burst)
  assert w.dash == 70 and w.out.state == LC.LS_WAITING and w.core._up_unanswered == 0
  assert w.bridge.refusals == 0, list(w.bridge.refusal_log)
  assert w.core.n_miss == 0 and w.core.hard_latch == LC.SC_NONE and not any_message(w)


def test_the_wait_before_a_request_is_measured_on_the_car_state_stamps():
  """The core alone. A tap up is in flight; the dash answers 1.5 s later, in the first of a run of planner cycles
  10 ms apart. The next request leaves only when the carState stamp is LIVE_REQUEST_DASH_STEADY_S past the stamp of
  the first cycle that read the new value, however many cycles ran in between. With no stamp (the route simulator)
  the core counts cycles of 0.05 s, which is the rule as it was."""
  for stamps in (True, False):
    w = capped()                                                   # D 70, the dash at 63, the truck at about 60
    w.freeze_v = True
    w.lead = None
    core, seen = w.core, []
    real = core.update

    def grab(li, seen=seen, real=real):
      seen.append(li)
      return real(li)

    core.update = grab
    while not (core.pending and core.pending[-1].dir > 0):         # the restore's first tap up has just been asked for
      w.step()
      assert w.t < 200.
    core.update = real
    li0 = seen[-1]
    n, dash = core.n_req, li0.dash
    assert core.req_dir == 1 and dash <= 64

    def cycle(t, card_t, d):
      base = dataclasses.replace(li0.base, t=t, v_ego=66. * MPH)   # the truck is fast enough for the next step up
      core.update(dataclasses.replace(li0, t=t, base=base, dash=d, dash_t=(card_t if stamps else None)))
      return core.n_req - n

    t = card_t = li0.t
    for _ in range(30):                                            # 1.5 s, nothing moves
      t, card_t = round(t + 0.05, 6), round(card_t + 0.05, 6)
      assert cycle(t, card_t, dash) == 0
    asked = []
    for _ in range(20):                                            # the tap has landed; twenty cycles 10 ms apart
      t, card_t = round(t + 0.01, 6), round(card_t + 0.01, 6)
      asked.append(cycle(t, card_t, dash + 1))
    assert core.n_conf >= 1 and core.hard_latch == LC.SC_NONE and not core.eng_stopped
    # with stamps the 16th of them is 0.15 s after the first; without, the fourth cycle, as before
    assert asked.index(1) == (15 if stamps else 3), asked


def test_the_planner_hook_hands_the_core_the_car_state_stamp():
  """On the truck the stamp is carState's logMonoTime, card's clock, the one the bridge times its own settle on."""
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import test_live_planner as P
  seen = []

  def mutate(planner):
    core = planner.ram_shadow.live.core
    real = core.update
    core.update = lambda li: (seen.append(li), real(li))[1]

  planner, _ = P.run(b"once", n=40, mutate=mutate)
  assert planner.ram_shadow.live is not None and planner.ram_shadow.live.error_count == 0 and len(seen) == 40
  for i, li in enumerate(seen):
    assert li.dash_t == pytest.approx(1.0 + (i + P.SHIFT) * P.H.DT, abs=1e-9)


# ------------------------------------------------------------------------------------------ review S3
def test_the_controller_asks_for_no_tap_up_at_low_speed_or_standstill():
  """The bridge refuses an accel tap under 40 mph or at a standstill. The controller holds the same row at 42 mph, so
  it never asks for one. The dash waits low while the truck is slow (the truck is far under the dash, which
  section 6 counts as explained) and the restore runs when the truck is back at speed."""
  w = capped()
  w.lead = None
  w.freeze_v = True
  w.v = 41.9 * MPH                                                 # contrived: the truck far under a dash of 63
  n = len(w.frames)
  w.run(60.)
  assert len(w.frames) == n and w.out.restore_env_mask & LC.RE_LOW_SPEED and w.out.state == LC.LS_RESTORING
  w.v = 62. * MPH
  w.run(5., standstill=True)                                       # the flag alone holds it too
  assert len(w.frames) == n and w.out.restore_env_mask & LC.RE_LOW_SPEED
  w.run(60., standstill=False)
  assert w.dash >= 67 and all(d > 0 for _, d in w.frames[n:])
  clean(w)


def test_the_low_speed_pair_is_ordered():
  assert L.LIVE_UP_MIN_MPH >= L.BR_ACCEL_MIN_MPH + 2
  # the rule costs the real controller nothing: its own pace rules never ask for a tap up below this speed
  assert L.LIVE_FLOOR_MPH - L.LIVE_WATCHDOG_MAX_OVER_MPH >= L.LIVE_UP_MIN_MPH
  assert L.LIVE_FLOOR_MPH - (L.LIVE_RESTORE_MARGIN_MPH - 1) >= L.LIVE_UP_MIN_MPH


# ------------------------------------------------------------------------------------------ review nits N1 and N2
def test_an_acc_drop_after_a_tap_is_judged_even_if_acc_is_on_again_at_once():
  """Nit N1: the engagement edge cleared a pending drop before it was judged, so a drop within 2 s of a tap that
  was followed by a new engagement inside 0.5 s latched nothing, in either process."""
  w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
  w.run(6.3)
  assert w.frames
  w.run(0.2, enabled=False)                     # ACC drops with no brake and no cancel button ...
  w.run(3., enabled=True)                       # ... and is on again 0.2 s later
  assert w.core.hard_latch == LC.SC_ACC_DROP_AFTER_TAP and w.bridge.latch != BL_NONE and any_message(w)
  n = len(w.frames)
  w.run(30.)
  assert len(w.frames) == n


def test_a_drop_by_his_brake_or_cancel_is_still_his_when_he_is_back_at_once():
  for what in ("brake", "cancel"):
    w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
    w.run(6.3)
    assert w.frames
    if what == "brake":
      w.run(0.2, brake=True)
      w.brake = False
    else:
      w.run(0.2, button="cancel")
      w.button = None
    w.run(3., enabled=True)
    assert w.core.hard_latch == LC.SC_NONE and w.bridge.latch == BL_NONE, what


def test_the_drop_constants_are_a_pair():
  assert L.BR_DRIVER_DROP_S <= L.LIVE_DRIVER_DROP_S and L.BR_DROP_AFTER_TAP_S >= L.LIVE_DROP_AFTER_TAP_S
  import inspect
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_bridge as B
  src = inspect.getsource(B.BridgeCore)
  assert "L.LIVE_" not in src and "C.LOG_" not in src      # nit N2: the bridge core reads BR_* names only
