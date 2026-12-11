"""Scenario tests for the pure shadow policy (target.py) with the virtual tap scheduler in the loop."""

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import target as T
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import State, Reason, ShadowPolicy, ShadowInputs
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests.sim import Sim, World, MPH


def steady_follow(v_set_mph=70, v_lead_mph=50, d_rel=35.):
  """Ego already settled behind a slower lead."""
  return Sim(World(v_set=v_set_mph * MPH, v_ego=v_lead_mph * MPH, lead=True, v_lead=v_lead_mph * MPH, d_rel=d_rel))


class TestGates:
  def test_disabled_off_platform(self):
    sim = Sim(World(platform_ok=False, lead=True, v_lead=40 * MPH, v_ego=40 * MPH))
    r = sim.run_seconds(2)
    assert r["state"] == State.disabled and r["reason"] == Reason.notRamPlatform
    assert sim.trace.count_presses() == 0

  def test_disabled_param_off(self):
    sim = Sim(World(param_on=False, lead=True, v_lead=40 * MPH, v_ego=40 * MPH))
    r = sim.run_seconds(2)
    assert r["state"] == State.disabled and r["reason"] == Reason.paramOff

  def test_disabled_cruise_off_resets_offset(self):
    sim = steady_follow()
    sim.run_seconds(6)
    assert sim.trace.last()["state"] == State.trafficCap
    assert sim.trace.last()["offset"] < 0
    r = sim.run_seconds(0.5, cruise=False)
    assert r["state"] == State.disabled and r["reason"] == Reason.cruiseOff
    assert r["offset"] == 0 and r["reset"]

  def test_idle_no_lead(self):
    sim = Sim(World(lead=False))
    r = sim.run_seconds(2)
    assert r["state"] == State.idle and r["reason"] == Reason.noLead
    assert sim.trace.count_presses() == 0

  def test_lead_not_slower_is_idle(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=68 * MPH, lead=True, v_lead=68 * MPH, d_rel=50.))
    r = sim.run_seconds(3)
    assert r["state"] == State.idle and r["reason"] == Reason.leadNotSlower

  def test_far_and_low_prob_leads_ignored(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=50 * MPH, lead=True, v_lead=45 * MPH, d_rel=90.))
    r = sim.run_seconds(2)
    assert r["state"] == State.idle and r["reason"] == Reason.leadFar
    sim = Sim(World(v_set=70 * MPH, v_ego=50 * MPH, lead=True, v_lead=45 * MPH, d_rel=40., prob=0.3))
    r = sim.run_seconds(2)
    assert r["state"] == State.idle and r["reason"] == Reason.leadLowProb


class TestTrafficCap:
  def test_cap_holds_margin_above_flow(self):
    sim = steady_follow(70, 50, 35.)
    r = sim.run_seconds(5 + C.CAP_ENTER_PERSIST_S)
    assert r["state"] == State.trafficCap and r["reason"] == Reason.capping
    # flow ~50 mph -> target 53, allow 1 unit of ego drift
    assert 52 <= r["target_units"] <= 54
    # virtual dash converged to the target (tap channel at 4/s, 17 taps needed)
    assert r["virtual"] == r["target_units"]
    assert r["offset"] == r["target_units"] - 70

  def test_cap_never_above_driver_target(self):
    sim = steady_follow(55, 48, 35.)
    r = sim.run_seconds(4)
    assert r["state"] == State.trafficCap
    assert r["target_units"] <= 55
    # driver target only 2 mph above flow + margin: cap sits at the driver target
    sim = steady_follow(52, 47, 35.)
    r = sim.run_seconds(4)
    assert r["target_units"] <= 52

  def test_traffic_wave_cap_follows_then_restores(self):
    sim = steady_follow(70, 60, 45.)
    sim.run_seconds(4)
    assert sim.trace.last()["state"] == State.trafficCap
    # lead slows 60 -> 45 over 15 s (0.45 m/s2): coast triggers, then cap follows down
    sim.run_seconds(15, a_lead=-0.45)
    # the coast's last downward step comes right before the lead settles; the cap's upward move waits REVERSAL_DWELL_UP_S
    sim.run_seconds(C.COAST_EXIT_HOLD_S + C.REVERSAL_DWELL_UP_S + 1.0, a_lead=0.)
    r = sim.trace.last()
    assert r["state"] == State.trafficCap
    # flow 45 mph plus the 3 mph margin, minus up to the hysteresis band: the cap can sit where the coast left the
    # dash when that is within CAP_HYST_MPH of flow + margin (v0.2 holds at the virtual dash, not the coast target)
    assert 45 <= r["target_units"] <= 50
    # lead accelerates away to 72 mph: traffic clears, restore ramps toward 70 and completes
    sim.run_seconds(12, a_lead=0.9)
    sim.run_seconds(60, a_lead=0.)
    states = sim.trace.states()
    assert State.restore in states[-1200:]
    r = sim.trace.last()
    assert r["state"] == State.idle and r["reason"] in (Reason.restoreComplete, Reason.leadNotSlower, Reason.noLead, Reason.leadFar)
    assert r["offset"] == 0

  def test_dash_chatter_is_bounded(self):
    sim = steady_follow(70, 50, 35.)
    # lead speed wobbles +-1.5 mph around 50 for a minute
    import math
    for i in range(1200):
      sim.step(1, v_lead=(50 + 1.5 * math.sin(i / 20.)) * MPH)
    assert sim.trace.target_changes() <= 6, sim.trace.target_changes()

  def test_lead_flicker_holds_cap(self):
    sim = steady_follow(70, 50, 35.)
    sim.run_seconds(4)
    target_before = sim.trace.last()["target_units"]
    sim.run_seconds(0.6, lead=False)  # lead drops out for 0.6 s (< LEAD_LOST_HOLD_S)
    r = sim.trace.last()
    assert r["state"] == State.trafficCap
    assert r["target_units"] == target_before
    r = sim.run_seconds(2, lead=True)
    assert r["state"] == State.trafficCap

  def test_cap_does_not_flap_on_a_wandering_lead_speed(self):
    """Route 1b, 445 to 456 s: set 75, lead 71 to 73 mph, the vision lead speed wandering about 3 mph with a 4 s
    period across the enter/exit band. The cap's enter and exit tests use the slow-filtered lead speed, so the
    state does not flip in and out every few seconds (v0.1: idle, cap, coast, restore, cap and back within 10 s)."""
    import math
    v = 71 * MPH                                   # 4 mph under the set speed: inside the 2 to 5 mph enter/exit band
    sim = Sim(World(v_set=75 * MPH, v_ego=72 * MPH, lead=True, v_lead=v, d_rel=30.))
    sim.run_seconds(3)
    for i in range(int(30 / C.DT_PLANNER)):
      wobble = 2.5 * MPH * math.sin(2 * math.pi * i * C.DT_PLANNER / 6.0)
      sim.step(1, v_ego=72 * MPH, v_lead=v + wobble, a_lead=0., d_rel=30.)
    states = sim.trace.states()[-600:]
    changes = sum(1 for a, b in zip(states, states[1:], strict=False) if a != b)
    # with the 0.5 s filter this scenario gives 9 state changes in 30 s
    assert changes <= 2, (changes, sorted({s.name for s in states}))
    assert sim.trace.count_presses() <= 6, sim.trace.count_presses()

  def test_lead_pulls_away_restores_at_bounded_rate(self):
    sim = steady_follow(70, 45, 30.)
    sim.run_seconds(6 + C.CAP_ENTER_PERSIST_S)
    assert sim.trace.last()["virtual"] <= 49
    n0 = len(sim.trace.rows)
    sim.run_seconds(3, lead=False)   # lead gone
    rows = sim.trace.rows[n0:]
    assert any(r["state"] == State.restore for r in rows)
    # restore target leads ego by at most RESTORE_MARGIN (+1 unit rounding), never jumps to 70 at once
    for r in rows:
      if r["state"] == State.restore:
        assert r["target_units"] <= round(r["v_ego"] / MPH) + C.RESTORE_MARGIN_MPH + 1


class TestEarlyCoast:
  def test_lead_braking_triggers_coast_below_ego(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=55.))
    sim.run_seconds(2)
    assert sim.trace.last()["state"] == State.idle
    r = sim.run_seconds(2.0, a_lead=-1.5)
    assert r["state"] == State.earlyCoast
    assert r["reason"] in (Reason.coastClosing, Reason.coastLeadDecel, Reason.coastPredicted)
    assert r["target"] < r["v_ego"]
    assert r["target_units"] <= round(r["v_ego"] / MPH) - C.COAST_BELOW_EGO_MIN_MPH
    assert sim.trace.count_presses() > 0

  def test_cut_in_close_and_closing_coasts(self):
    v = 65 * MPH
    sim = Sim(World(v_set=70 * MPH, v_ego=v, lead=False))
    sim.run_seconds(1)
    # a car cuts in at 1.5 s headway, 8 mph slower (3.6 m/s closing, above the 2.5 m/s secondary threshold) and is
    # not decelerating: the closing trigger alone, which needs COAST_CLOSING_PERSIST_S of presence
    sim.w.lead = True
    _pinned_follow(sim, v, v - 8 * MPH, 0., C.COAST_CLOSING_PERSIST_S - 0.1)
    assert sim.trace.last()["state"] != State.earlyCoast   # trigger present but not yet held long enough
    _pinned_follow(sim, v, v - 8 * MPH, 0., 0.6)
    r = sim.trace.last()
    assert r["state"] == State.earlyCoast and r["reason"] == Reason.coastClosing
    assert r["target"] < 65 * MPH

  def test_closing_blip_shorter_than_persistence_does_not_coast(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=50.))
    sim.run_seconds(2)
    # closing well above threshold, but only for 0.6 s, then matched speed again: no coast
    sim.run_seconds(0.6, v_lead=60 * MPH)
    r = sim.run_seconds(3, v_lead=65 * MPH)
    assert State.earlyCoast not in sim.trace.states()
    assert r["state"] in (State.idle, State.trafficCap)

  def test_closing_threshold_scales_with_speed(self, monkeypatch):
    # the speed scaling mechanism, with the closing floor and persistence of v0.1 (the v0.2 floor of 2.5 m/s hides it
    # below 93 mph): 1.2 m/s closing trips the 1.0 m/s floor at 35 mph, not COAST_CLOSING_REL * v_ego = 1.9 m/s at 70 mph
    monkeypatch.setattr(C, "COAST_CLOSING_MIN_MS", 1.0)
    monkeypatch.setattr(C, "COAST_CLOSING_PERSIST_S", 0.35)
    for v_mph, expect_coast in ((35, True), (70, False)):
      v = v_mph * MPH
      sim = Sim(World(v_set=(v_mph + 5) * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
      sim.run_seconds(2)
      for _ in range(int(4 / C.DT_PLANNER)):
        # pin ego and the gap, hold the lead exactly 1.2 m/s slower (the sim's follower law would otherwise close the
        # speed difference within the persistence window)
        sim.step(1, v_ego=v, v_lead=v - 1.2, d_rel=1.5 * v)
      coasted = State.earlyCoast in sim.trace.states()
      assert coasted == expect_coast, (v_mph, coasted)

  def test_lead_flicker_during_approach_does_not_reset_persistence(self):
    """Drive 1, 213 s: the camera dropped the lead for a few frames while closing at 4 m/s; the coast must still fire."""
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=55.))
    sim.run_seconds(2)
    sim.run_seconds(0.2, v_lead=62 * MPH, a_lead=-1.5)   # lead braking: trigger present 0.2 s (< COAST_PERSIST_S)
    sim.run_seconds(0.2, lead=False)                      # lead flickers out for 4 frames (< COAST_TRIGGER_DROPOUT_S)
    r = sim.run_seconds(0.3, lead=True, d_rel=45.)        # back: the 0.2 s already earned still counts
    assert r["state"] == State.earlyCoast, sim.trace.states()[-16:]
    # the same approach with a long dropout starts the accumulated time over
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=55.))
    sim.run_seconds(2)
    sim.run_seconds(0.2, v_lead=62 * MPH, a_lead=-1.5)
    sim.run_seconds(C.COAST_TRIGGER_DROPOUT_S + 0.1, lead=False)
    sim.run_seconds(C.COAST_PERSIST_S - 0.1, lead=True, d_rel=45.)
    assert State.earlyCoast not in sim.trace.states()
    r = sim.run_seconds(0.5)
    assert r["state"] == State.earlyCoast

  def test_coast_trigger_acts_at_once_while_already_coasting(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=55.))
    sim.run_seconds(2)
    sim.run_seconds(4, a_lead=-1.2)
    assert sim.trace.last()["state"] == State.earlyCoast
    # closing stops, then resumes 0.5 s later (shorter than COAST_PERSIST_S): still earlyCoast throughout,
    # because the exit hold is 1 s and re-triggering inside earlyCoast needs no persistence
    v_now = sim.w.v_lead
    sim.run_seconds(0.5, a_lead=0., v_lead=sim.w.v_ego, d_rel=sim.w.d_rel)
    r = sim.run_seconds(1.0, a_lead=-1.2, v_lead=v_now)
    assert all(s == State.earlyCoast for s in sim.trace.states()[-30:])

  def test_cut_in_same_speed_does_not_coast(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=60 * MPH, lead=False))
    sim.run_seconds(1)
    r = sim.run_seconds(1.5, lead=True, d_rel=1.5 * 60 * MPH, v_lead=60 * MPH)
    assert r["state"] in (State.trafficCap, State.idle)

  def test_coast_exits_to_cap_after_closing_stops(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=55.))
    sim.run_seconds(2)
    sim.run_seconds(6, a_lead=-1.2)   # lead 65 -> ~49 mph
    assert sim.trace.last()["state"] == State.earlyCoast
    r = sim.run_seconds(12, a_lead=0.)
    assert r["state"] == State.trafficCap

  def test_coast_target_never_rises_inside_coast(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=55.))
    sim.run_seconds(2)
    sim.run_seconds(4, a_lead=-1.0)
    rows = [r for r in sim.trace.rows if r["state"] == State.earlyCoast]
    targets = [r["target_units"] for r in rows]
    assert targets and all(b <= a for a, b in zip(targets, targets[1:], strict=False))


def _lead_seen_before_engaging(sim, v, v_lead):
  """CAP_ENTER_PERSIST_S of the pinned lead with cruise off, then cruise on: the cap entry wait (v0.4) is already
  met on the first engaged cycle, so the cap acts before the closing trigger's own persistence, as it did in v0.3."""
  for _ in range(int(round(C.CAP_ENTER_PERSIST_S / C.DT_PLANNER))):
    sim.step(1, v_ego=v, v_lead=v_lead, a_lead=0., d_rel=1.5 * v, cruise=False)
  sim.w.cruise = True


def _pinned_follow(sim, v, v_lead, a_lead, seconds):
  """Hold ego, the gap and the lead's speed/decel fixed so only the trigger logic decides (the sim's follower law
  would otherwise close the speed difference inside the persistence window)."""
  for _ in range(int(round(seconds / C.DT_PLANNER))):
    sim.step(1, v_ego=v, v_lead=v_lead, a_lead=a_lead, d_rel=1.5 * v)


class TestTriggerPrecedence:
  """v0.2: the lead's filtered deceleration is the primary trigger and closing the secondary one with its own,
  longer persistence (batch 2 video: vision closing flickers by several mph on a steady follow)."""

  def test_lead_decel_reason_wins_when_closing_is_also_present(self):
    v = 65 * MPH
    sim = Sim(World(v_set=70 * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
    sim.run_seconds(2)
    # lead 4 m/s slower and braking hard: both conditions present, the reason must name the deceleration
    _pinned_follow(sim, v, v - 4.0, -1.5, 2.0)
    r = sim.trace.last()
    assert r["state"] == State.earlyCoast and r["reason"] == Reason.coastLeadDecel

  def test_closing_alone_needs_its_own_persistence(self, monkeypatch):
    monkeypatch.setattr(C, "COAST_CLOSING_PERSIST_S", 1.0)
    monkeypatch.setattr(C, "COAST_PERSIST_S", 0.35)
    v = 65 * MPH
    sim = Sim(World(v_set=70 * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
    sim.run_seconds(2)
    # closing 4 m/s, lead not decelerating: present for 0.8 s is not enough for the closing trigger
    _pinned_follow(sim, v, v - 4.0, 0., 0.8)
    assert State.earlyCoast not in sim.trace.states()
    # the closing filter (tau 0.5 s) needs about 0.3 s to cross the threshold, then 1.0 s of persistence
    _pinned_follow(sim, v, v - 4.0, 0., 0.8)
    r = sim.trace.last()
    assert r["state"] == State.earlyCoast and r["reason"] == Reason.coastClosing

  def test_lead_decel_alone_uses_the_short_persistence(self, monkeypatch):
    monkeypatch.setattr(C, "COAST_CLOSING_PERSIST_S", 1.0)
    monkeypatch.setattr(C, "COAST_PERSIST_S", 0.35)
    v = 65 * MPH
    sim = Sim(World(v_set=70 * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
    sim.run_seconds(2)
    # lead decelerating at 1.5 m/s2 with no closing yet (speed pinned equal): coast after COAST_PERSIST_S, not 1 s
    _pinned_follow(sim, v, v, -1.5, 0.6)
    r = sim.trace.last()
    assert r["state"] == State.earlyCoast and r["reason"] == Reason.coastLeadDecel
    coast_t = next(row["t"] for row in sim.trace.rows if row["state"] == State.earlyCoast)
    assert coast_t - 2.0 < 0.6

  def test_each_condition_keeps_its_own_accumulator(self, monkeypatch):
    monkeypatch.setattr(C, "COAST_CLOSING_PERSIST_S", 2.0)
    monkeypatch.setattr(C, "COAST_PERSIST_S", 0.35)
    monkeypatch.setattr(C, "COAST_LEAD_DECEL_MS2", 0.3)
    v = 65 * MPH
    sim = Sim(World(v_set=70 * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
    sim.run_seconds(2)
    # 0.8 s of closing without deceleration accumulates nothing for the lead-decel trigger ...
    _pinned_follow(sim, v, v - 4.0, 0., 0.8)
    assert State.earlyCoast not in sim.trace.states()
    # ... so a deceleration that then appears still has to be present for COAST_PERSIST_S on its own
    _pinned_follow(sim, v, v - 4.0, -0.5, 0.2)
    assert State.earlyCoast not in sim.trace.states()
    _pinned_follow(sim, v, v - 4.0, -0.5, 0.3)
    assert sim.trace.last()["state"] == State.earlyCoast and sim.trace.last()["reason"] == Reason.coastLeadDecel


class TestCoastDepth:
  """v0.2: a coast starts COAST_DROP_MPH under the truck's speed and deepens toward the lead's speed only while the
  trigger stays present, and leaving earlyCoast never continues the old downward motion (route 08 at 962 s: a
  1.2 s blip set the target 7 mph down, kept tapping into restore and cost 14 dash changes)."""

  def test_coast_starts_just_below_ego_and_deepens_while_triggered(self):
    v = 65 * MPH
    sim = Sim(World(v_set=70 * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
    sim.run_seconds(2)
    _pinned_follow(sim, v, v - 3.0, -1.5, 0.6)
    first = next(r for r in sim.trace.rows if r["state"] == State.earlyCoast)
    assert first["target_units"] == round(v / MPH) - C.COAST_DROP_MPH
    # trigger held for 4 more seconds: the target walks down toward the lead's speed, never up
    _pinned_follow(sim, v, v - 3.0, -1.5, 4.0)
    rows = [r for r in sim.trace.rows if r["state"] == State.earlyCoast]
    targets = [r["target_units"] for r in rows]
    assert all(b <= a for a, b in zip(targets, targets[1:], strict=False))
    assert targets[-1] < targets[0]
    assert targets[-1] >= round((v - 3.0) / MPH) - C.COAST_DROP_MPH - 1
    # the deepening is rate limited: no more than COAST_DEEPEN_MPH_PER_S per second plus the hysteresis step
    assert targets[0] - targets[-1] <= 4.6 * C.COAST_DEEPEN_MPH_PER_S + C.CAP_HYST_MPH

  def test_coast_holds_depth_once_the_trigger_is_gone(self):
    v = 65 * MPH
    sim = Sim(World(v_set=70 * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
    sim.run_seconds(2)
    _pinned_follow(sim, v, v - 3.0, -1.5, 1.5)
    assert sim.trace.last()["state"] == State.earlyCoast
    depth = sim.trace.last()["target_units"]
    # lead back at ego speed, no deceleration: still inside the exit hold, the target must not deepen further
    _pinned_follow(sim, v, v, 0., 0.8)
    rows = sim.trace.rows[-16:]
    assert all(r["state"] == State.earlyCoast for r in rows)
    assert all(r["target_units"] == depth for r in rows)

  def test_blip_costs_few_dash_changes(self):
    """A 0.6 s trigger followed by a matched lead: a couple of taps down, a couple back up, not 14."""
    v = 68 * MPH
    sim = Sim(World(v_set=70 * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
    sim.run_seconds(2)
    _pinned_follow(sim, v, v - 3.0, -1.5, 0.6)
    assert sim.trace.last()["state"] == State.earlyCoast
    _pinned_follow(sim, v, v, 0., 12.0)
    assert sim.trace.last()["state"] == State.idle
    presses = sum(1 for r in sim.trace.rows if r["press_started"])
    # down from the 70 set speed to ego minus COAST_DROP_MPH and back: 4 + 4 (v0.1 went to the lead's speed minus 2)
    assert presses <= 2 * (70 - 68 + C.COAST_DROP_MPH), presses
    assert min(r["virtual"] for r in sim.trace.rows) >= round(v / MPH) - C.COAST_DROP_MPH

  def test_shallow_coast_is_fully_restored(self):
    """Route 08 at 962 s with the ramp: set 68, ego 68, a blip coasts to 66; the 2 mph step back to the driver's
    set speed is under the 3 mph hysteresis and must still happen once the reversal dwell has passed."""
    v = 68 * MPH
    sim = Sim(World(v_set=68 * MPH, v_ego=v, lead=True, v_lead=v, d_rel=1.5 * v))
    sim.run_seconds(2)
    _pinned_follow(sim, v, v - 3.0, -1.5, 0.6)
    assert sim.trace.last()["state"] == State.earlyCoast
    _pinned_follow(sim, v, v, 0., C.REVERSAL_DWELL_UP_S + 4.0)
    r = sim.trace.last()
    assert r["state"] == State.idle and r["reason"] in (Reason.restoreComplete, Reason.leadNotSlower), r
    assert r["virtual"] == 68
    presses = sum(1 for x in sim.trace.rows if x["press_started"])
    assert presses == 2 * C.COAST_DROP_MPH, presses

  def test_leaving_coast_never_continues_the_downward_motion(self):
    """Policy alone, with the virtual dash held at the cluster speed as if no tap had landed yet: when the coast ends
    its deep target must not carry into restore (v0.1 held the previous target, so restore kept tapping down)."""
    v = 65 * MPH
    policy = ShadowPolicy()
    t = 0.

    def step(seconds, **kw):
      nonlocal t
      d = None
      for _ in range(int(round(seconds / C.DT_PLANNER))):
        args = dict(t=t, v_ego=v, cruise_enabled=True, v_cluster=70 * MPH, v_driver=70 * MPH,
                    lead_present=True, lead_d_rel=1.5 * v, lead_prob=0.95, model_lead_prob=0.95, virtual_offset_units=0)
        args.update(kw)
        d = policy.update(ShadowInputs(**args))
        t += C.DT_PLANNER
      return d

    step(2, lead_v_lead=v, lead_v_rel=0., lead_a=0., model_lead_v0=v, model_lead_v2=v)
    d = step(4, lead_v_lead=v - 6., lead_v_rel=-6., lead_a=-2., model_lead_v0=v - 6., model_lead_v2=v - 10.)
    assert d.state == State.earlyCoast
    assert d.v_shadow_target < v - (C.COAST_DROP_MPH + 2.) * MPH   # the ramp went well below ego minus 2
    d = step(0.05, lead_present=False)
    for _ in range(40):
      d = step(0.05, lead_present=False)
      if d.state != State.earlyCoast:
        break
    # the virtual dash never moved (offset 0 = 70 mph): the restore target is there, not at the coast's deep target,
    # and with nothing to restore the policy goes straight to idle (restoreComplete)
    assert d.state in (State.restore, State.idle)
    assert d.v_shadow_target >= 70 * MPH - 1e-6
    if d.state == State.idle:
      assert d.reason == Reason.restoreComplete


class TestReviewV02:
  """v0.2 independent review findings 1 to 3."""

  def test_cap_filter_survives_a_short_lead_dropout(self):
    """Finding 1: a 2-frame lead dropout must not reset the 2 s cap filter to the raw sample. Set 75, lead 70 plus or
    minus 4 mph with a 6 s period, dropout every 8 s landing on the wobble: before the fix 9 state changes and 40
    presses in 60 s against 1 and 29 without the dropout."""
    import math
    results = {}
    for flicker in (None, 8.0):
      v = 70 * MPH
      sim = Sim(World(v_set=75 * MPH, v_ego=72 * MPH, lead=True, v_lead=v, d_rel=30.))
      sim.run_seconds(3)
      n = len(sim.trace.rows)
      for i in range(int(60 / C.DT_PLANNER)):
        wobble = 4.0 * MPH * math.sin(2 * math.pi * i * C.DT_PLANNER / 6.0)
        drop = flicker is not None and (i % int(flicker / C.DT_PLANNER)) in (0, 1)
        sim.step(1, v_ego=72 * MPH, v_lead=v + wobble, a_lead=0., d_rel=30., lead=not drop)
      rows = sim.trace.rows[n:]
      st = [r["state"] for r in rows]
      results[flicker] = (sum(1 for a, b in zip(st, st[1:], strict=False) if a != b), sum(1 for r in rows if r["press_started"]))
    assert results[8.0][0] <= results[None][0] + 1, results
    assert results[8.0][1] <= results[None][1] + 2, results

  def test_lead_gone_for_the_hold_restarts_the_filters(self):
    """The other side of finding 1: after LEAD_LOST_HOLD_S without a lead the filters start from the new lead's raw
    speed, so a different car is not blended with the old one."""
    sim = steady_follow(70, 50, 35.)
    sim.run_seconds(5)
    sim.run_seconds(C.LEAD_LOST_HOLD_S + 0.5, lead=False)
    sim.step(1, lead=True, v_lead=64 * MPH, d_rel=50.)
    assert abs(sim.policy._v_lead_cap.x - 64 * MPH) < 0.5, sim.policy._v_lead_cap.x

  def _policy_steps(self):
    v = 65 * MPH
    policy = ShadowPolicy()
    t = [0.]

    def step(seconds, **kw):
      d = None
      for _ in range(int(round(seconds / C.DT_PLANNER))):
        args = dict(t=t[0], v_ego=v, cruise_enabled=True, v_cluster=70 * MPH, v_driver=70 * MPH,
                    lead_present=True, lead_d_rel=1.5 * v, lead_prob=0.95, model_lead_prob=0.95, virtual_offset_units=0)
        args.update(kw)
        d = policy.update(ShadowInputs(**args))
        t[0] += C.DT_PLANNER
      return d
    return v, policy, step

  def test_coast_after_a_gas_dab_starts_the_ramp_over(self):
    """Finding 2: a coast resumed after a gas pause starts at ego minus COAST_DROP_MPH, not at the previous coast's
    depth (E5: coast deepened to 54 at ego 65, gas dab, new gentle lead decel: first target was 54)."""
    v, policy, step = self._policy_steps()
    step(2, lead_v_lead=v, lead_v_rel=0., lead_a=0., model_lead_v0=v, model_lead_v2=v)
    d = step(5, lead_v_lead=v - 10 * MPH, lead_v_rel=-10 * MPH, lead_a=-2., model_lead_v0=v - 10 * MPH, model_lead_v2=v - 12 * MPH)
    assert d.state == State.earlyCoast
    assert d.v_shadow_target <= v - 8 * MPH
    step(1.0, gas_pressed=True, lead_v_lead=v, lead_v_rel=0., lead_a=0., model_lead_v0=v, model_lead_v2=v)
    d = step(C.PEDAL_RESUME_DELAY_S + 0.1, lead_v_lead=v, lead_v_rel=0., lead_a=0., model_lead_v0=v, model_lead_v2=v)
    assert d.state != State.pausedOverride
    d = step(C.COAST_PERSIST_S + 0.1, lead_v_lead=v - 3 * MPH, lead_v_rel=-3 * MPH, lead_a=-0.5,
             model_lead_v0=v - 3 * MPH, model_lead_v2=v - 4 * MPH)
    assert d.state == State.earlyCoast, d
    assert d.v_shadow_target >= v - C.COAST_DROP_MPH * MPH - 1e-6, d.v_shadow_target / MPH

  def test_faster_lead_easing_off_does_not_coast(self):
    """Finding 3: a lead 7 mph faster than the truck that eases off at 0.25 m/s2 inside the time gap is not a
    slowdown; before the fix it started a coast with the target 1 mph under ego, 10 taps in 3 s."""
    v, policy, step = self._policy_steps()
    vl = v + 7 * MPH
    d = None
    for _ in range(int(3 / C.DT_PLANNER)):
      d = step(C.DT_PLANNER, lead_v_lead=vl, lead_v_rel=vl - v, lead_a=-0.25, model_lead_v0=vl, model_lead_v2=vl - 0.5)
      assert d.state != State.earlyCoast and d.raw_trigger == Reason.none, d
    # control: the same easing-off by a lead already slower than the truck does trigger (the 0.5 s lead-speed
    # filter needs about half a second to come down from the faster lead's speed first)
    vl = v - 3 * MPH
    d = step(C.COAST_PERSIST_S + 1.0, lead_v_lead=vl, lead_v_rel=vl - v, lead_a=-0.3, model_lead_v0=vl, model_lead_v2=vl - 0.5)
    assert d.state == State.earlyCoast and d.reason == Reason.coastLeadDecel, d


class TestChatter:
  def test_coast_is_not_undone_by_an_instant_restore(self):
    """Drive 2, 236 s: a 9 mph coast drop was pulled all the way back 1 s after closing stopped, then coasted again."""
    sim = Sim(World(v_set=72 * MPH, v_ego=71 * MPH, lead=True, v_lead=71 * MPH, d_rel=55.))
    sim.run_seconds(2)
    sim.run_seconds(2, v_lead=60 * MPH, a_lead=-1.0)   # lead 5 m/s slower and braking: coast
    assert sim.trace.last()["state"] == State.earlyCoast
    low = sim.trace.last()["target_units"]
    coast_rows = [x for x in sim.trace.rows if x["state"] == State.earlyCoast]
    t_last_down = max([coast_rows[0]["t"]] + [b["t"] for a, b in zip(coast_rows, coast_rows[1:], strict=False)
                                                if b["target_units"] != a["target_units"]])
    sim.run_seconds(1.5, lead=False)               # lead gone (changed lanes); exit hold passes
    r = sim.trace.last()
    assert r["state"] == State.restore
    # the upward move waits REVERSAL_DWELL_UP_S after the coast's last downward move; meanwhile the target holds where
    # the virtual dash got to (taps still outstanding at the exit are dropped, v0.2), never above it
    hold = max(low, r["virtual"])
    while sim.w.t < t_last_down + C.REVERSAL_DWELL_UP_S - 0.2:
      r = sim.step(1)
      assert r["target_units"] <= hold, (sim.w.t - t_last_down, r)
    r = sim.run_seconds(4)
    assert r["target_units"] > low                   # then it does restore

  def test_coast_after_restore_is_immediate(self):
    sim = steady_follow(70, 60, 45.)
    sim.run_seconds(4)
    sim.run_seconds(4, lead=False)                   # lead gone: restore starts raising the target
    assert sim.trace.last()["state"] == State.restore
    n = len(sim.trace.rows)
    # a braking car cuts in 8 mph slower: the coast must not wait for any reversal dwell
    r = sim.run_seconds(1.0, lead=True, d_rel=1.2 * sim.w.v_ego, v_lead=sim.w.v_ego - 8 * MPH, a_lead=-1.0)
    rows = sim.trace.rows[n:]
    first = next(i for i, x in enumerate(rows) if x["state"] == State.earlyCoast)
    assert first * C.DT_PLANNER <= C.COAST_PERSIST_S + 0.3
    assert r["target"] < r["v_ego"]

  def test_cap_wobble_moves_are_sparse(self):
    """Flow oscillating +-2.5 mph with a 6 s period: at most a couple of target moves per minute."""
    import math
    sim = steady_follow(70, 55, 40.)
    sim.run_seconds(4)
    n0 = len(sim.trace.rows)
    for i in range(1200):
      sim.step(1, v_lead=(55 + 2.5 * math.sin(2 * math.pi * i * C.DT_PLANNER / 6.0)) * MPH)
    rows = sim.trace.rows[n0:]
    moves = sum(1 for a, b in zip(rows, rows[1:], strict=False) if a["allow"] and b["allow"] and a["target_units"] != b["target_units"])
    assert moves <= 4, moves


class TestDriverWins:
  def test_physical_button_pauses_and_redefines_target(self):
    sim = steady_follow(70, 50, 35.)
    sim.run_seconds(5)
    off = sim.trace.last()["offset"]
    assert off < 0
    # driver taps "-": cluster 70 -> 69, event released this cycle. The dash now reads what the driver wants:
    # the virtual offset is dropped and nothing will be restored afterwards. (A "+" tap would also start the v0.3
    # cap hold, see TestCapHoldAfterAccelPress.)
    sim.step(1, button_held=True)
    r = sim.step(1, button_held=False, button_released=True, v_set=69 * MPH)
    assert r["state"] == State.pausedOverride and r["reason"] == Reason.driverButton
    assert r["offset"] == 0 and r["reset"]
    assert r["virtual"] == 69
    r = sim.run_seconds(C.DRIVER_PRESS_HOLDOFF_S - 0.3)
    assert r["state"] == State.pausedOverride
    assert sim.trace.count_presses() == sum(1 for x in sim.trace.rows[:int(5 / C.DT_PLANNER) + 1] if x["press_started"])
    r = sim.run_seconds(2)
    assert r["state"] == State.trafficCap  # resumed against the new driver target

  def test_driver_decel_run_resumes_shadow_shortly_after_last_tap(self):
    """Drive 1: Jeff taps decel at 4 to 5 per second for 2 to 3 s; the shadow pauses during the run and must be back
    within DRIVER_PRESS_HOLDOFF_S of his last tap, with his new cluster speed as the driver target."""
    sim = steady_follow(70, 50, 35.)
    sim.run_seconds(4)
    v_set = 70
    for _ in range(10):                             # 10 taps at 5/s: 70 -> 60
      sim.step(2, button_held=True)
      v_set -= 1
      sim.step(2, button_held=False, button_released=True, v_set=v_set * MPH)
    t_last = sim.w.t
    assert sim.trace.last()["state"] == State.pausedOverride
    sim.run_seconds(C.DRIVER_PRESS_HOLDOFF_S - 0.2)
    assert sim.trace.last()["state"] == State.pausedOverride
    r = sim.run_seconds(0.5)
    assert r["state"] in (State.trafficCap, State.earlyCoast, State.restore), r["state"]
    assert sim.w.t - t_last < C.DRIVER_PRESS_HOLDOFF_S + 0.5
    assert r["target_units"] <= 60                  # never above the driver's new set speed
    # and no accel tap follows the driver's decel run (drive 1: the old offset was being "restored" upward)
    assert not any(x["press_started"] and x["press"] == 1 for x in sim.trace.rows[-int(3 / C.DT_PLANNER):])

  def test_resume_after_driver_button_uses_the_new_target_not_the_old_coast(self):
    """Review finding: the pre-override coast target survived a driver press as reversal-dwell memory, so the shadow
    resumed by holding (and tapping down to) the old coast target instead of the cap around the driver's new speed."""
    sim = Sim(World(v_set=70 * MPH, v_ego=68 * MPH, lead=True, v_lead=68 * MPH, d_rel=50.))
    sim.run_seconds(2)
    sim.run_seconds(2.5, v_lead=58 * MPH, a_lead=-1.0)   # braking lead: coast, target well below ego
    assert sim.trace.last()["state"] == State.earlyCoast
    old_target = sim.trace.last()["target_units"]
    assert old_target < 60
    # driver taps "-" (70 -> 69) while the lead has settled at 64 mph a comfortable gap ahead
    sim.step(1, button_held=True, v_lead=64 * MPH, d_rel=50., a_lead=0.)
    sim.step(1, button_held=False, button_released=True, v_set=69 * MPH)
    sim.run_seconds(C.DRIVER_PRESS_HOLDOFF_S + 0.2, v_lead=64 * MPH, d_rel=50.)
    r = sim.trace.last()
    assert r["state"] == State.trafficCap
    assert r["target_units"] >= 62, r                   # cap around the lead's speed (flow + 3), not the stale coast target
    # the cap legitimately taps down from the driver's 69 to lead + 3 (a few units), never toward the old coast target
    assert 69 - r["target_units"] <= 8 and r["planned"] >= -8, r

  def test_stale_previous_target_does_not_flip_first_move_direction(self):
    """Review finding: a target from minutes earlier made a later coast's first target count as an upward move,
    which delayed that coast's next down-step by REVERSAL_DWELL_DOWN_S instead of DWELL_DOWN_S."""
    sim = Sim(World(v_set=45 * MPH, v_ego=36 * MPH, lead=True, v_lead=36 * MPH, d_rel=30.))
    sim.run_seconds(2)
    sim.run_seconds(2, v_lead=30 * MPH, a_lead=-0.5)    # city coast behind a braking lead, target about 28
    assert sim.trace.last()["state"] == State.earlyCoast
    sim.run_seconds(2, gas=True, a_lead=0.)             # gas pause keeps the old target as "previous"
    sim.run_seconds(60, gas=False, lead=False, v_ego=0., standstill=True)   # a minute at a light
    # highway: driver 70, lead 62 mph braking, closing from 56 m
    sim.run_seconds(1, standstill=False, v_ego=70 * MPH, v_set=70 * MPH, lead=True, v_lead=70 * MPH, d_rel=56.)
    sim.run_seconds(2, v_lead=62 * MPH, a_lead=-0.5)
    assert sim.trace.last()["state"] == State.earlyCoast
    assert sim.policy._move_dir == -1                   # the first coast target counted as a DOWN move
    t0 = sim.w.t
    first = sim.trace.last()["target_units"]
    while sim.w.t < t0 + 1.5:
      r = sim.step(1, a_lead=-1.5)
      if r["target_units"] < first:
        break
    assert r["target_units"] < first, "coast did not lower its target within DWELL_DOWN_S plus margin"

  def test_trigger_accumulation_does_not_survive_a_pause(self):
    """Review finding: trigger time earned before a gas pause was still counted on resume, so earlyCoast could be
    entered on the first cycles back without re-earning COAST_PERSIST_S."""
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=55.))
    sim.run_seconds(2)
    # lead braking for less than COAST_PERSIST_S, then gas for 3 s
    sim.run_seconds(0.2, v_lead=63 * MPH, a_lead=-1.5)
    assert State.earlyCoast not in sim.trace.states()
    sim.run_seconds(3, gas=True, a_lead=0., v_lead=sim.w.v_ego, d_rel=sim.w.d_rel)
    sim.run_seconds(C.PEDAL_RESUME_DELAY_S + 0.05, gas=False, v_lead=sim.w.v_ego, d_rel=sim.w.d_rel)
    assert sim.trace.last()["state"] != State.pausedOverride
    n = len(sim.trace.rows)
    sim.run_seconds(C.COAST_PERSIST_S - 0.1, a_lead=-1.5)
    assert State.earlyCoast not in [x["state"] for x in sim.trace.rows[n:]]
    r = sim.run_seconds(0.3, a_lead=-1.5)
    assert r["state"] == State.earlyCoast

  def test_trigger_present_through_a_pause_is_warm_on_resume(self):
    """v0.2: the coast conditions are watched during a pause (no taps), so a lead that keeps braking through the
    driver's gas dab is acted on the moment the pause ends instead of COAST_PERSIST_S later."""
    sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=55.))
    sim.run_seconds(2)
    sim.run_seconds(0.1, v_lead=64 * MPH, a_lead=-1.5)
    n = len(sim.trace.rows)
    sim.run_seconds(1.0, gas=True, a_lead=-1.5)
    paused = sim.trace.rows[n:]
    assert all(r["state"] == State.pausedOverride for r in paused)
    assert not any(r["press_started"] for r in paused)
    assert all(r["raw_trigger"] == Reason.coastLeadDecel for r in paused[-10:])
    r = sim.run_seconds(C.PEDAL_RESUME_DELAY_S + 0.15, gas=False, a_lead=-1.5)
    assert r["state"] == State.earlyCoast and r["reason"] == Reason.coastLeadDecel

  def test_no_accel_taps_inside_coast(self):
    """Drive 1, 865 and 1012 s: the driver tapped the cluster below the coast target and the scheduler pressed
    accel to catch the virtual dash up to it. A coast never raises the dash."""
    sim = Sim(World(v_set=40 * MPH, v_ego=36 * MPH, lead=True, v_lead=36 * MPH, d_rel=30.))
    sim.run_seconds(2)
    sim.run_seconds(2, v_lead=30 * MPH, a_lead=-1.0)
    assert sim.trace.last()["state"] == State.earlyCoast
    n = len(sim.trace.rows)
    # cluster forced below the coast target (as if the driver had tapped it down earlier), coast continues
    sim.run_seconds(2, v_set=24 * MPH)
    rows = [x for x in sim.trace.rows[n:] if x["state"] == State.earlyCoast]
    assert rows and not any(x["press_started"] and x["press"] == 1 for x in rows)

  def test_gas_pedal_pauses_then_resumes(self):
    sim = steady_follow(70, 50, 35.)
    sim.run_seconds(5)
    n = sim.trace.count_presses()
    r = sim.run_seconds(3, gas=True)
    assert r["state"] == State.pausedOverride and r["reason"] == Reason.gasPressed
    assert sim.trace.count_presses() == n
    sim.run_seconds(C.PEDAL_RESUME_DELAY_S - 0.1, gas=False)
    assert sim.trace.last()["state"] == State.pausedOverride
    r = sim.run_seconds(3)
    assert r["state"] in (State.trafficCap, State.earlyCoast, State.restore)

  def test_brake_disables_and_resets(self):
    sim = steady_follow(70, 50, 35.)
    sim.run_seconds(5)
    r = sim.step(1, brake=True)
    assert r["state"] == State.disabled and r["reason"] == Reason.brakePressed
    assert r["offset"] == 0

  def test_cancel_disables(self):
    sim = steady_follow(70, 50, 35.)
    sim.run_seconds(5)
    r = sim.step(1, cancel=True)
    assert r["state"] == State.disabled and r["reason"] == Reason.cancel and r["offset"] == 0


class TestCoexistence:
  def test_sla_lower_than_shadow_yields(self):
    sim = steady_follow(70, 50, 35.)
    sim.run_seconds(3)
    assert sim.trace.last()["allow"]
    n = sim.trace.count_presses()
    # SLA says 45 mph, below our ~53 cap: shadow yields, logs the target, presses nothing
    r = sim.run_seconds(2, lp_source_is_cruise=False, lp_v_target=45 * MPH, sla_engaged=True)
    assert r["state"] == State.trafficCap and r["reason"] == Reason.yieldLowerSource
    assert r["yield"] and not r["allow"]
    assert 52 <= r["target_units"] <= 54
    assert sim.trace.count_presses() == n

  def test_sla_higher_than_shadow_does_not_yield(self):
    sim = steady_follow(70, 50, 35.)
    r = sim.run_seconds(3, lp_source_is_cruise=False, lp_v_target=65 * MPH, sla_engaged=True)
    assert r["state"] == State.trafficCap and not r["yield"] and r["allow"]


class TestFloor:
  def test_target_clamped_at_floor_and_decel_blocked(self):
    # lead at 15 mph, ego held at 28 mph: the coast ramp wants to go under 20 mph but the dash cannot go there
    sim = Sim(World(v_set=45 * MPH, v_ego=28 * MPH, lead=True, v_lead=15 * MPH, d_rel=25.))
    _lead_seen_before_engaging(sim, 28 * MPH, 15 * MPH)
    _pinned_follow(sim, 28 * MPH, 15 * MPH, 0., 6.0)
    r = sim.trace.last()
    assert r["state"] in (State.earlyCoast, State.trafficCap)
    assert r["target_units"] == C.V_FLOOR_MPH
    assert any(x["floor_blocked"] for x in sim.trace.rows)
    # keep going: ego falls under V_MIN_ACTIVE and the shadow parks in idle, virtual never below the floor
    r = sim.run_seconds(3)
    assert r["state"] == State.idle and r["reason"] == Reason.belowMinSpeed
    assert min(x["virtual"] for x in sim.trace.rows) >= C.V_FLOOR_MPH

  def test_below_min_active_speed_is_idle(self):
    sim = Sim(World(v_set=45 * MPH, v_ego=22 * MPH, lead=True, v_lead=15 * MPH, d_rel=20.))
    r = sim.run_seconds(2)
    assert r["state"] == State.idle and r["reason"] == Reason.belowMinSpeed
    assert sim.trace.count_presses() == 0

  def test_standstill_is_idle(self):
    sim = Sim(World(v_set=45 * MPH, v_ego=0., standstill=True, lead=True, v_lead=0., d_rel=8.))
    r = sim.run_seconds(1)
    assert r["state"] == State.idle and r["reason"] == Reason.standstill


class TestMetric:
  def test_metric_units_and_floor(self):
    sim = Sim(World(is_metric=True, v_set=110 / 3.6, v_ego=80 / 3.6, lead=True, v_lead=80 / 3.6, d_rel=40.))
    r = sim.run_seconds(5)
    assert r["state"] == State.trafficCap
    # 80 km/h flow + 3 mph (4.8 km/h) margin -> about 85 km/h
    assert 83 <= r["target_units"] <= 87
    sim = Sim(World(is_metric=True, v_set=60 / 3.6, v_ego=50 / 3.6, lead=True, v_lead=20 / 3.6, d_rel=20.))
    _lead_seen_before_engaging(sim, 50 / 3.6, 20 / 3.6)
    _pinned_follow(sim, 50 / 3.6, 20 / 3.6, 0., 8.0)
    r = sim.trace.last()
    assert r["target_units"] == C.V_FLOOR_KPH
    assert min(x["virtual"] for x in sim.trace.rows) >= C.V_FLOOR_KPH


def _policy_steps(v_set_mph=70.):
  """Policy-only stepping with every input pinned by the caller (no follower law, no scheduler): returns
  (policy, step). step(seconds, v_ego_mph, v_lead_mph, **overrides) feeds a steady lead at a 1.5 s gap unless
  overridden and returns the last decision."""
  policy = ShadowPolicy()
  t = [0.]

  def step(seconds, v_ego_mph, v_lead_mph, **kw):
    d = None
    v, vl = v_ego_mph * MPH, v_lead_mph * MPH
    for _ in range(int(round(seconds / C.DT_PLANNER))):
      args = dict(t=t[0], v_ego=v, cruise_enabled=True, v_cluster=v_set_mph * MPH, v_driver=v_set_mph * MPH,
                  lead_present=True, lead_d_rel=1.5 * v, lead_v_lead=vl, lead_v_rel=vl - v, lead_prob=0.95,
                  model_lead_prob=0.95, model_lead_v0=vl, model_lead_v2=vl, virtual_offset_units=0)
      args.update(kw)
      d = policy.update(ShadowInputs(**args))
      t[0] += C.DT_PLANNER
    return d
  return policy, step


class TestCapFollowsLead:
  """v0.3: the cap target is the lead's 2 s filtered speed plus CAP_MARGIN_MPH, limited to the truck's speed plus
  CAP_EGO_MARGIN_MPH, with its own hysteresis CAP_TARGET_HYST_MPH (docs/v0.3_recommendations.md sections 5 and 7)."""

  def test_target_is_lead_plus_margin_when_the_truck_is_slower(self):
    _, step = _policy_steps()
    d = step(3, 48, 50)       # v0.2 gave min(ego, lead) + 3 = 51
    assert d.state == State.trafficCap
    assert abs(d.v_shadow_target / MPH - (50 + C.CAP_MARGIN_MPH)) < 0.2, d.v_shadow_target / MPH

  def test_target_is_limited_to_ego_plus_the_surge_margin(self):
    _, step = _policy_steps()
    d = step(3, 40, 55)       # lead plus 3 would be 58, 18 mph over the truck
    assert d.state == State.trafficCap
    assert abs(d.v_shadow_target / MPH - (40 + C.CAP_EGO_MARGIN_MPH)) < 0.2, d.v_shadow_target / MPH

  def test_target_never_above_the_driver_set_speed_or_under_the_floor(self):
    _, step = _policy_steps(v_set_mph=57)
    d = step(3, 50, 51)       # lead plus 3 is 54: under the set speed
    assert d.state == State.trafficCap and d.v_shadow_target <= 57 * MPH + 1e-6
    _, step = _policy_steps(v_set_mph=54)
    d = step(3, 47, 47.5)     # lead plus 3 is 50.5, set 54
    assert d.v_shadow_target <= 54 * MPH + 1e-6
    _, step = _policy_steps(v_set_mph=40)
    d = step(3, 26, 16, lead_v_rel=0.)   # crawling lead: lead plus 3 is under the 20 mph floor
    assert d.state == State.trafficCap and d.floor_blocked
    assert abs(d.v_shadow_target / MPH - C.V_FLOOR_MPH) < 1e-6

  def test_cap_uses_its_own_wider_hysteresis(self):
    assert C.CAP_TARGET_HYST_MPH > C.CAP_HYST_MPH
    _, step = _policy_steps()
    d = step(3, 50, 50)
    t0 = d.v_shadow_target
    assert abs(t0 / MPH - 53) < 0.2
    # the lead 3.5 mph faster: past the coast and restore hysteresis (3), inside the cap's own (4): no move, ever
    d = step(20, 53, 53.5)
    assert d.state == State.trafficCap and d.v_shadow_target == t0 and d.hysteresis_suppressed
    # 4.5 mph faster: the target moves
    d = step(12, 53, 54.5)
    assert d.state == State.trafficCap
    # (as soon as the filtered lead speed is one hysteresis width above the old target's lead speed)
    assert 53 + C.CAP_TARGET_HYST_MPH - 1e-6 <= d.v_shadow_target / MPH <= 57.5 + 1e-6, d.v_shadow_target / MPH

  def test_cap_moves_up_while_the_truck_sits_under_its_set_speed(self, monkeypatch):
    """The closed-loop case of recommendations section 5: live, a truck held by a 53 mph set speed runs at or under
    53. v0.2's rule (lower of ego and lead, plus 3) then asked for at most 56, inside a 4 mph hysteresis, and the
    cap could not rise when the lead pulled away. The lead's own speed drives the target now.
    v0.5: this lead opens at 6 mph, so the opening rule lets the move go at DWELL_UP_S (3 s) after the cap's first
    set, when the 2 s filter has the lead at 54.1 and the target wanted is 57.1; the rest of the way to the ego
    limit (58) is inside the hysteresis. With the rule off the move waits the full reversal dwell and lands on 58,
    as in v0.3 and v0.4."""
    for open_ms, lo, hi in ((C.OPEN_CLOSING_MS, 53 + C.CAP_TARGET_HYST_MPH, 57.2), (1e9, 57.8, 58.2)):
      monkeypatch.setattr(C, "OPEN_CLOSING_MS", open_ms)
      _, step = _policy_steps()
      d = step(3, 50, 50)
      assert abs(d.v_shadow_target / MPH - 53) < 0.2
      d = step(15, 52, 58)      # truck pinned 1 mph under the 53 target, lead pulling away
      assert d.state == State.trafficCap
      assert lo <= d.v_shadow_target / MPH <= hi and d.v_shadow_target / MPH <= 52 + C.CAP_EGO_MARGIN_MPH + 1e-6, (open_ms, d.v_shadow_target / MPH)

  def test_coast_ramp_and_restore_keep_the_narrow_hysteresis(self, monkeypatch):
    """CAP_HYST_MPH still paces the coast ramp: the first deepening move comes at 3 mph, not at the cap's 4."""
    monkeypatch.setattr(C, "CAP_TARGET_HYST_MPH", 9.0)   # would freeze the ramp if the coast used it
    _, step = _policy_steps()
    step(2, 65, 65)
    d = step(C.COAST_PERSIST_S + 0.1, 65, 62, lead_a=-1.0)
    assert d.state == State.earlyCoast
    first = d.v_shadow_target
    d = step(C.CAP_HYST_MPH / C.COAST_DEEPEN_MPH_PER_S + 0.3, 65, 55, lead_a=-1.0)
    assert d.state == State.earlyCoast
    assert d.v_shadow_target <= first - C.CAP_HYST_MPH * MPH + 1e-6, (first / MPH, d.v_shadow_target / MPH)


class TestGradedLeadDecel:
  """v0.3: beyond COAST_FAR_TIME_GAP_S the lead-decel trigger needs COAST_FAR_LEAD_DECEL_MS2 (recommendations
  section 7 item 2). The closing trigger and COAST_TIME_GAP_MAX_S are the same at every gap."""

  FAR = dict(lead_d_rel=2.5 * 45 * MPH)     # 2.5 s at 45 mph, 50 m: inside LEAD_MAX_DIST_M
  NEAR = dict(lead_d_rel=1.5 * 45 * MPH)

  def test_mild_lead_decel_beyond_the_far_gap_does_not_coast(self):
    _, step = _policy_steps()
    step(2, 45, 45)
    a = -(C.COAST_LEAD_DECEL_MS2 + C.COAST_FAR_LEAD_DECEL_MS2) / 2.
    for _ in range(60):
      d = step(C.DT_PLANNER, 45, 44, lead_a=a, **self.FAR)
      assert d.lead_valid and d.time_gap > C.COAST_FAR_TIME_GAP_S
      assert d.state != State.earlyCoast and d.raw_trigger == Reason.none, d

  def test_the_same_decel_inside_the_far_gap_coasts(self):
    _, step = _policy_steps()
    step(2, 45, 45)
    a = -(C.COAST_LEAD_DECEL_MS2 + C.COAST_FAR_LEAD_DECEL_MS2) / 2.
    d = step(C.COAST_PERSIST_S + 1.0, 45, 44, lead_a=a, **self.NEAR)
    assert d.state == State.earlyCoast and d.reason == Reason.coastLeadDecel, d

  def test_hard_lead_decel_beyond_the_far_gap_still_coasts(self):
    """Drive 1 at 213 s: 41.7 mph, 54 m (2.9 s), the lead braking toward a -3.99 m/s2 stock stop. A hard 2.5 s
    ceiling on the time gap would have lost this call; the graded threshold keeps it."""
    _, step = _policy_steps()
    v = 41.7
    step(2, v, 50, lead_d_rel=54.)
    d = step(C.COAST_PERSIST_S + 1.0, v, 40, lead_a=-(C.COAST_FAR_LEAD_DECEL_MS2 + 0.1), lead_d_rel=54.)
    assert d.time_gap > C.COAST_FAR_TIME_GAP_S
    assert d.state == State.earlyCoast and d.reason == Reason.coastLeadDecel, d

  def test_far_threshold_applies_exactly_above_the_gap_constant(self):
    a = -(C.COAST_LEAD_DECEL_MS2 + C.COAST_FAR_LEAD_DECEL_MS2) / 2.
    for gap_s, expect in ((C.COAST_FAR_TIME_GAP_S - 0.05, Reason.coastLeadDecel), (C.COAST_FAR_TIME_GAP_S + 0.05, Reason.none)):
      _, step = _policy_steps()
      step(2, 45, 45)
      d = step(0.5, 45, 44, lead_a=a, lead_d_rel=gap_s * 45 * MPH)
      assert d.raw_trigger == expect, (gap_s, d)

  def test_near_threshold_is_a_quarter_of_a_metre_per_second_squared(self):
    """v0.3: COAST_LEAD_DECEL_MS2 0.2 to 0.25. A lead easing off at 0.22 m/s2 no longer starts a coast; 0.3 does."""
    assert C.COAST_LEAD_DECEL_MS2 == 0.25
    _, step = _policy_steps()
    step(2, 45, 45)
    for _ in range(60):
      d = step(C.DT_PLANNER, 45, 44, lead_a=-0.22, **self.NEAR)
      assert d.state != State.earlyCoast and d.raw_trigger == Reason.none, d
    d = step(C.COAST_PERSIST_S + 0.1, 45, 44, lead_a=-0.3, **self.NEAR)
    assert d.state == State.earlyCoast and d.reason == Reason.coastLeadDecel, d

  def test_closing_trigger_is_not_graded(self):
    _, step = _policy_steps()
    step(2, 45, 45)
    closing = C.COAST_CLOSING_MIN_MS + 1.0
    d = step(C.COAST_CLOSING_PERSIST_S + 1.0, 45, 45 - closing / MPH, lead_a=0., **self.FAR)
    assert d.state == State.earlyCoast and d.reason == Reason.coastClosing, d


class TestCapEntryPersistence:
  """v0.4: a cap may start only after the entry test on the lead has been true for CAP_ENTER_PERSIST_S without a
  break (docs/v0.4_recommendations.md section 3). Route 3c at 442.7 s: one frame of a slower car at 60 m, three
  seconds before Jeff signalled to pass it, took the virtual dash from 72 to 66."""

  N = int(round(C.CAP_ENTER_PERSIST_S / C.DT_PLANNER))

  def test_a_glimpse_of_a_slower_lead_does_not_start_a_cap(self):
    _, step = _policy_steps()
    step(2.0, 65, 0, lead_present=False)
    for seconds in (C.DT_PLANNER, 0.5, C.CAP_ENTER_PERSIST_S - C.DT_PLANNER):
      d = step(seconds, 65, 50)                    # a lead 20 mph under the set speed, well inside every gate
      assert d.state == State.idle and d.reason == Reason.leadNotSlower and not d.allow_taps, seconds
      assert abs(d.cap_entry_held_s - seconds) < 1e-6
      d = step(2.0, 65, 0, lead_present=False)
      assert d.state == State.idle and d.cap_entry_held_s == 0.

  def test_v03_started_a_cap_on_one_frame(self, monkeypatch):
    monkeypatch.setattr(C, "CAP_ENTER_PERSIST_S", 0.)
    _, step = _policy_steps()
    step(2.0, 65, 0, lead_present=False)
    assert step(C.DT_PLANNER, 65, 50).state == State.trafficCap

  def test_cap_starts_on_the_cycle_the_wait_is_met(self):
    policy, step = _policy_steps()
    step(2.0, 65, 0, lead_present=False)
    states = [step(C.DT_PLANNER, 52, 50).state for _ in range(self.N + 5)]
    assert states[:self.N - 1] == [State.idle] * (self.N - 1)
    assert states[self.N - 1:] == [State.trafficCap] * 6
    assert policy._cap_wanted_s >= C.CAP_ENTER_PERSIST_S - 1e-9

  def test_one_cycle_without_the_lead_starts_the_wait_over(self):
    _, step = _policy_steps()
    step(2.0, 65, 0, lead_present=False)
    for _ in range(4):                             # a lead that flickers at the edge of range, 0.9 s on and one frame off
      assert step(C.CAP_ENTER_PERSIST_S - 2 * C.DT_PLANNER, 52, 50).state == State.idle
      d = step(C.DT_PLANNER, 52, 50, lead_present=False)
      assert d.cap_entry_held_s == 0. and d.state == State.idle
    assert step(C.CAP_ENTER_PERSIST_S, 52, 50).state == State.trafficCap

  def test_every_part_of_the_entry_test_counts_as_a_break(self):
    for broken in (dict(lead_d_rel=C.LEAD_MAX_DIST_M + 1.), dict(lead_prob=C.LEAD_PROB_MIN - 0.1),
                   dict(lead_d_rel=(C.CAP_TIME_GAP_MAX_S + 0.2) * 20 * MPH, v_ego=20 * MPH)):
      policy, step = _policy_steps()
      assert step(0.5, 65, 50).cap_entry_held_s > 0.4
      d = step(C.DT_PLANNER, 65, 50, **broken)
      assert d.cap_entry_held_s == 0., broken
    # the lead's speed coming inside CAP_ENTER_GAP_MPH of the set speed is a break as well (through the 2 s filter)
    policy, step = _policy_steps()
    step(0.5, 65, 50)
    assert step(8.0, 65, 68).cap_entry_held_s == 0.

  def test_a_running_cap_is_not_affected(self):
    """The wait is for entry only: a lead flicker shorter than LEAD_LOST_HOLD_S inside a cap neither ends the cap
    nor makes it wait again."""
    _, step = _policy_steps()
    assert step(3.0, 50, 50).state == State.trafficCap
    d = step(0.5, 50, 50, lead_present=False)
    assert d.state == State.trafficCap and d.cap_entry_held_s == 0.
    assert step(C.DT_PLANNER, 50, 50).state == State.trafficCap

  def test_hand_over_from_a_coast_is_not_delayed(self):
    """The entry test has been true for the whole coast, so the coast still exits to the cap on the cycle
    COAST_EXIT_HOLD_S ends."""
    _, step = _policy_steps()
    step(3.0, 52, 50)
    assert step(1.0, 52, 50, lead_a=-1.0).state == State.earlyCoast
    seen = [step(C.DT_PLANNER, 52, 50).state for _ in range(int(round(C.COAST_EXIT_HOLD_S / C.DT_PLANNER)) + 2)]
    assert State.restore not in seen and seen[-1] == State.trafficCap

  def test_a_coast_behind_a_glimpsed_lead_exits_to_restore(self):
    """The other caller of _cap_enter: a coast whose lead has been back for less than the wait does not hand over
    to a cap."""
    policy, step = _policy_steps()
    step(2.0, 52, 0, lead_present=False)
    assert step(0.5, 52, 50, lead_a=-1.5).state == State.earlyCoast
    step(0.3, 52, 0, lead_present=False)           # gone: the wait starts over
    d = step(C.COAST_EXIT_HOLD_S - 0.3, 52, 50, virtual_offset_units=-2)   # back, the coast trigger is not
    assert d.state == State.earlyCoast
    d = step(C.DT_PLANNER, 52, 50, virtual_offset_units=-2)
    assert d.state == State.restore and d.cap_entry_held_s < C.CAP_ENTER_PERSIST_S

  def test_the_wait_runs_through_a_pause_and_while_disengaged(self):
    """The counter watches the lead, not the shadow's state: a lead that has been there through a gas dab or before
    engaging has passed the test, so the cap starts as soon as it is allowed to."""
    _, step = _policy_steps()
    d = step(2.0, 52, 50, cruise_enabled=False)
    assert d.state == State.disabled and d.cap_entry_held_s >= 2.0 - 1e-6
    assert step(C.DT_PLANNER, 52, 50).state == State.trafficCap
    _, step = _policy_steps()
    d = step(2.0, 52, 50, gas_pressed=True)
    assert d.state == State.pausedOverride
    assert step(C.PEDAL_RESUME_DELAY_S - C.DT_PLANNER, 52, 50).state == State.pausedOverride
    assert step(2 * C.DT_PLANNER, 52, 50).state == State.trafficCap

  def test_the_accel_hold_still_keeps_the_cap_out(self):
    """The capHold reason names the hold, not the wait: it shows from the first frame of a slower lead."""
    policy, step = _policy_steps(66.)
    assert step(3.0, 45, 45).state == State.trafficCap
    new = dict(v_driver=72 * MPH, v_cluster=72 * MPH)
    step(C.DT_PLANNER, 45, 45, cruise_button_held=True, **new)     # the press pauses the shadow and ends the cap
    assert policy._accel_hold
    d = step(5.0, 45, 45, **new)
    assert d.state == State.idle and d.reason == Reason.capHold and d.cap_entry_held_s >= 5.0
    d = step(0.5, 45, 0, lead_present=False, **new)                # a flicker shorter than LEAD_LOST_HOLD_S
    assert policy._accel_hold and d.cap_entry_held_s == 0.
    d = step(C.DT_PLANNER, 45, 45, **new)
    assert d.reason == Reason.capHold and d.cap_entry_held_s == C.DT_PLANNER

  def test_counter_saturates_and_is_cleared_by_a_clock_jump(self):
    policy, step = _policy_steps()
    d = step(C.CAP_ENTER_HELD_MAX_S + 5., 50, 50)
    assert d.cap_entry_held_s == C.CAP_ENTER_HELD_MAX_S
    d = policy.update(ShadowInputs(t=-1000., cruise_enabled=True, v_ego=50 * MPH, v_cluster=70 * MPH, v_driver=70 * MPH,
                                   lead_present=True, lead_d_rel=30., lead_v_lead=50 * MPH, lead_prob=0.95))
    assert d.cap_entry_held_s == C.DT_PLANNER and policy._cap_wanted_s == C.DT_PLANNER


class TestCandidateBitsAreLogOnly:
  """v0.4: the lead-speed-drop and tight-gap candidates (docs/v0.4_recommendations.md section 5) are computed into
  ShadowDecision.raw_conditions bits 4 and 5 and act on nothing."""

  DROP, TIGHT = T.RAW_SPEED_DROP, T.RAW_TIGHT_GAP

  @staticmethod
  def _drop_run(gap_s=1.2, v_ego=60, prob=0.95, **kw):
    """Lead and truck at v_ego for 3 s, then the lead's speed steps down 5 mph (2.2 m/s) with no reported
    deceleration and no closing speed, so no acting trigger and (set speed 5 over the lead) no cap. Returns the
    decisions of the 3 s after the step."""
    policy, step = _policy_steps(60.)
    v = v_ego * MPH
    base = dict(lead_d_rel=gap_s * v, lead_v_rel=0., lead_prob=prob)
    step(3.0, v_ego, 60, **base)
    base.update(kw)
    return [step(C.DT_PLANNER, v_ego, 55, **base) for _ in range(60)]

  def test_speed_drop_bit_is_set_and_nothing_acts(self):
    out = self._drop_run()
    on = [i for i, d in enumerate(out) if d.raw_conditions & self.DROP]
    assert on and on == list(range(on[0], on[-1] + 1))
    # the filtered lead speed is 2.0 m/s under its 1.5 s maximum from about 1.1 s after the step, for about a second
    assert 18 <= on[0] <= 26 and 5 <= len(on) <= 30, (on[0], len(on))
    for d in out:
      assert d.state == State.idle and d.reason == Reason.leadNotSlower and not d.allow_taps
      assert d.raw_trigger == Reason.none and d.trigger_held_s == 0. and not (d.raw_conditions & T.RAW_TRIGGER_BITS)

  def test_speed_drop_gates(self):
    assert not any(d.raw_conditions & self.DROP for d in self._drop_run(gap_s=C.LOG_VDROP_TIME_GAP_S + 0.1))
    assert not any(d.raw_conditions & self.DROP for d in self._drop_run(prob=C.COAST_PROB_MIN - 0.05))
    assert not any(d.raw_conditions & self.DROP for d in self._drop_run(v_ego=50))        # the lead is faster than the truck
    # a smaller drop than LOG_VDROP_MS never sets it
    policy, step = _policy_steps(60.)
    step(3.0, 60, 60, lead_d_rel=32., lead_v_rel=0.)
    assert not any(step(C.DT_PLANNER, 60, 56.5, lead_d_rel=32., lead_v_rel=0.).raw_conditions & self.DROP for _ in range(60))

  def test_speed_drop_window_starts_over_on_another_car_or_a_lost_lead(self):
    # a 6 m range step 0.5 s after the speed step: another car, its speed is not a drop
    policy, step = _policy_steps(60.)
    step(3.0, 60, 60, lead_d_rel=32., lead_v_rel=0.)
    step(0.5, 60, 55, lead_d_rel=32., lead_v_rel=0.)
    seen = [step(C.DT_PLANNER, 60, 55, lead_d_rel=26., lead_v_rel=0.).raw_conditions & self.DROP for _ in range(60)]
    assert not any(seen)
    # the lead gone for 0.2 s 0.5 s after the step: the window starts over as well
    policy, step = _policy_steps(60.)
    step(3.0, 60, 60, lead_d_rel=32., lead_v_rel=0.)
    step(0.5, 60, 55, lead_d_rel=32., lead_v_rel=0.)
    step(0.2, 60, 55, lead_present=False)
    seen = [step(C.DT_PLANNER, 60, 55, lead_d_rel=32., lead_v_rel=0.).raw_conditions & self.DROP for _ in range(60)]
    assert not any(seen)
    assert len(policy._vdrop_hist) <= int(C.LOG_VDROP_WINDOW_S / C.DT_PLANNER) + 2 <= C.LOG_VDROP_HISTORY_MAX

  def test_tight_gap_bit_is_set_and_nothing_acts(self):
    policy, step = _policy_steps(62.)
    v = 60 * MPH
    out = [step(C.DT_PLANNER, 60, 60, lead_d_rel=0.85 * v, lead_v_rel=-(C.LOG_TIGHT_CLOSING_MS + 0.1)) for _ in range(60)]
    assert all(d.raw_conditions & self.TIGHT for d in out)
    for d in out:
      assert d.state == State.idle and not d.allow_taps and d.raw_trigger == Reason.none
      assert not (d.raw_conditions & T.RAW_TRIGGER_BITS)

  def test_tight_gap_gates(self):
    v = 60 * MPH
    for kw in (dict(lead_d_rel=(C.LOG_TIGHT_TIME_GAP_S + 0.05) * v, lead_v_rel=-2.0),
               dict(lead_d_rel=0.85 * v, lead_v_rel=-(C.LOG_TIGHT_CLOSING_MS - 0.1)),
               dict(lead_d_rel=0.85 * v, lead_v_rel=-2.0, lead_prob=C.COAST_PROB_MIN - 0.05)):
      policy, step = _policy_steps(62.)
      assert not any(step(C.DT_PLANNER, 60, 60, **kw).raw_conditions & self.TIGHT for _ in range(40)), kw

  def test_bits_are_not_computed_while_disengaged_and_survive_a_clock_jump(self):
    policy, step = _policy_steps(62.)
    v = 60 * MPH
    kw = dict(lead_d_rel=0.85 * v, lead_v_rel=-2.0)
    assert step(1.0, 60, 60, cruise_enabled=False, **kw).raw_conditions == 0
    assert step(1.0, 60, 60, **kw).raw_conditions & self.TIGHT
    d = policy.update(ShadowInputs(t=-500., cruise_enabled=True, v_ego=v, v_cluster=62 * MPH, v_driver=62 * MPH, lead_present=True,
                                   lead_d_rel=0.85 * v, lead_v_lead=v, lead_v_rel=-2.0, lead_prob=0.95))
    assert len(policy._vdrop_hist) == 1 and d.raw_conditions & self.TIGHT

  def test_a_coast_starts_at_the_same_cycle_with_the_candidates_forced_on(self, monkeypatch):
    """The same approach twice, the second time with both candidate bits forced on from the first frame: the
    decisions are identical cycle for cycle."""
    def run():
      sim = Sim(World(v_set=70 * MPH, v_ego=65 * MPH, lead=True, v_lead=65 * MPH, d_rel=30.))
      sim.run_seconds(3)
      sim.run_seconds(6, a_lead=-1.0)
      sim.run_seconds(6, a_lead=0.5)
      return [(r["state"], r["reason"], r["target_units"], r["allow"], r["press"], r["offset"]) for r in sim.trace.rows]
    base = run()
    for name, value in (("LOG_VDROP_MS", -1.), ("LOG_VDROP_TIME_GAP_S", 99.), ("LOG_VDROP_MIN_SAMPLES", 1),
                        ("LOG_TIGHT_TIME_GAP_S", 99.), ("LOG_TIGHT_CLOSING_MS", -99.)):
      monkeypatch.setattr(C, name, value)
    assert run() == base and State.earlyCoast in {x[0] for x in base}


class TestCapHoldAfterAccelPress:
  """v0.3: after the driver raises the set speed the cap stays out until traffic has cleared once or
  CAP_ACCEL_HOLD_S has passed (recommendations section 6, option C). Route 25 at 288 s: 1.5 s after an accel press
  from 66 to 72 behind a 45 mph lead the cap tapped the virtual dash 20 mph back down."""

  @staticmethod
  def _capped_then_pressed(set_from=66, set_to=72, lead=45):
    sim = steady_follow(set_from, lead, 30.)
    sim.run_seconds(6)
    assert sim.trace.last()["state"] == State.trafficCap
    sim.run_seconds(0.5, button_held=True, v_set=set_to * MPH)
    sim.step(1, button_held=False, button_released=True)
    return sim, len(sim.trace.rows)

  def test_cap_stays_out_after_an_accel_press(self):
    sim, n = self._capped_then_pressed()
    sim.run_seconds(20)
    rows = sim.trace.rows[n:]
    assert State.trafficCap not in {r["state"] for r in rows}
    assert not any(r["press_started"] for r in rows)       # the dash stays where the driver put it
    assert rows[-1]["virtual"] == 72 and rows[-1]["state"] == State.idle

  def test_without_the_hold_the_cap_overrules_the_press(self, monkeypatch):
    """The v0.2 behaviour, with the hold switched off: the cap is back DRIVER_PRESS_HOLDOFF_S after the press."""
    monkeypatch.setattr(C, "CAP_ACCEL_HOLD_S", 0.)
    sim, n = self._capped_then_pressed()
    sim.run_seconds(C.DRIVER_PRESS_HOLDOFF_S + 3.0)
    rows = sim.trace.rows[n:]
    assert rows[-1]["state"] == State.trafficCap
    assert sum(1 for r in rows if r["press_started"]) >= 5

  def test_hold_times_out(self, monkeypatch):
    monkeypatch.setattr(C, "CAP_ACCEL_HOLD_S", 8.)
    sim, n = self._capped_then_pressed()
    t_press = sim.policy._accel_press_t
    sim.run_seconds(6.5)
    assert State.trafficCap not in {r["state"] for r in sim.trace.rows[n:]}
    sim.run_seconds(3.0)
    assert sim.trace.last()["state"] == State.trafficCap, sim.trace.last()
    first = next(x for x in sim.trace.rows[n:] if x["state"] == State.trafficCap)
    assert abs(first["t"] - t_press - 8.0) <= 0.11, first["t"] - t_press

  def test_the_limit_is_thirty_seconds_from_the_press(self):
    """v0.4 (docs/v0.4_recommendations.md section 4, option B): the limit as shipped, not a patched one. Behind a
    lead that stays slower the cap is back 30 s after the press, where v0.3 waited 60 s."""
    assert C.CAP_ACCEL_HOLD_S == 30.0
    sim, n = self._capped_then_pressed()
    t_press = sim.policy._accel_press_t
    sim.run_seconds(C.CAP_ACCEL_HOLD_S - 1.0)
    assert sim.policy._accel_hold and State.trafficCap not in {r["state"] for r in sim.trace.rows[n:]}
    assert sim.trace.last()["state"] == State.idle and sim.trace.last()["reason"] == Reason.capHold
    sim.run_seconds(1.5)
    first = next(x for x in sim.trace.rows[n:] if x["state"] == State.trafficCap)
    assert abs(first["t"] - t_press - C.CAP_ACCEL_HOLD_S) <= 0.11, first["t"] - t_press
    assert not sim.policy._accel_hold

  def test_hold_ends_once_the_lead_has_come_up_to_the_set_speed(self):
    sim, n = self._capped_then_pressed()
    sim.run_seconds(3)
    assert sim.policy._accel_hold
    # the lead runs up to the new set speed: traffic has cleared once
    sim.run_seconds(15, a_lead=1.0)
    sim.run_seconds(10, a_lead=0., v_lead=72 * MPH)
    assert not sim.policy._accel_hold
    assert State.trafficCap not in {r["state"] for r in sim.trace.rows[n:]}
    # a new, much slower lead well inside the time limit: the cap is free to act again
    sim.run_seconds(C.LEAD_LOST_HOLD_S + 0.1, lead=False)
    sim.run_seconds(12, lead=True, v_lead=55 * MPH, d_rel=40., v_ego=57 * MPH)
    assert State.trafficCap in {r["state"] for r in sim.trace.rows[n:]}

  def test_hold_ends_when_the_lead_is_gone_for_the_lost_hold(self):
    sim, n = self._capped_then_pressed()
    sim.run_seconds(3)
    sim.run_seconds(C.LEAD_LOST_HOLD_S - 0.3, lead=False)
    assert sim.policy._accel_hold                      # a flicker does not end it
    sim.run_seconds(0.5, lead=False)
    assert not sim.policy._accel_hold

  def test_early_coast_still_acts_during_the_hold(self):
    sim, n = self._capped_then_pressed()
    sim.run_seconds(3)
    sim.run_seconds(2.0, a_lead=-1.5)
    r = sim.trace.last()
    assert sim.policy._accel_hold
    assert r["state"] == State.earlyCoast and r["reason"] == Reason.coastLeadDecel, r
    # when the coast ends the hold still keeps the cap out: the exit goes to restore
    sim.run_seconds(C.COAST_EXIT_HOLD_S + 0.5, a_lead=0.)
    after = [x["state"] for x in sim.trace.rows[n:]]
    assert State.trafficCap not in after and after[-1] in (State.restore, State.idle)

  def test_decel_press_does_not_start_a_hold(self):
    sim = steady_follow(72, 45, 30.)
    sim.run_seconds(6)
    sim.run_seconds(0.5, button_held=True, v_set=66 * MPH)
    sim.step(1, button_held=False, button_released=True)
    assert not sim.policy._accel_hold
    r = sim.run_seconds(C.DRIVER_PRESS_HOLDOFF_S + 1.0)
    assert r["state"] == State.trafficCap

  def test_engaging_or_resuming_is_not_a_press(self):
    sim = steady_follow(66, 45, 30.)
    sim.run_seconds(3)
    sim.run_seconds(2, cruise=False, v_set=0.)          # disengaged, dash blank
    sim.run_seconds(0.1, cruise=True, v_set=72 * MPH)   # resumes at a higher set speed than before
    assert not sim.policy._accel_hold
    r = sim.run_seconds(4)
    assert r["state"] == State.trafficCap

  def test_set_speed_arriving_after_the_engaged_flag_is_not_a_press(self):
    """v0.3 review finding 2. On the truck the set speed can reach carState a cycle after the engaged flag: 15 of
    161 engagements on the 40 routes showed the previous value on the first engaged cycle and the new one 0.05 s
    later (route 00000006 at 429.2 s: 42.9 then 55.3 mph), one took 0.10 s. A resume to 55 mph behind a 45 mph lead
    read that step as an accel press and kept the cap out for 60 s."""
    for lag_cycles in (1, 2, 3):
      sim = steady_follow(43, 45, 30.)
      sim.run_seconds(3)
      sim.run_seconds(2, cruise=False)                       # disengaged, the dash keeps the old 43
      sim.step(lag_cycles, cruise=True)                      # engaged flag first, set speed still the old value
      sim.step(1, v_set=55 * MPH)                            # the resumed set speed arrives
      assert not sim.policy._accel_hold and sim.policy._accel_press_count == 0, lag_cycles
      n = len(sim.trace.rows)
      sim.run_seconds(4)
      rows = sim.trace.rows[n:]
      assert Reason.capHold not in {r["reason"] for r in rows}
      first_cap = next(i for i, r in enumerate(rows) if r["state"] == State.trafficCap)
      assert first_cap * C.DT_PLANNER <= 2.5, (lag_cycles, first_cap)   # the cap filter's own delay, not the 60 s hold

  def test_a_press_after_the_settle_window_still_starts_the_hold(self):
    """The earliest real accel tap after an engagement on the 40 routes came 0.25 s after the edge."""
    sim = steady_follow(66, 45, 30.)
    sim.run_seconds(3)
    sim.run_seconds(2, cruise=False)
    sim.run_seconds(0.25, cruise=True)
    assert not sim.policy._accel_hold
    sim.step(1, v_set=67 * MPH)
    assert sim.policy._accel_hold and sim.policy._accel_press_count == 1

  def test_settle_window_is_per_engagement_and_ends(self):
    assert 2 * C.DT_PLANNER < C.CAP_ENGAGE_SETTLE_S <= 0.25       # past the measured lag, short of the first real tap
    policy, step = _policy_steps(66.)
    step(1.0, 45, 45)
    assert policy._engaged_t == 0.
    step(0.5, 45, 45, cruise_enabled=False)
    assert policy._engaged_t is None
    step(C.DT_PLANNER, 45, 45)
    assert abs(policy._engaged_t - 1.5) < 1e-6
    step(C.DT_PLANNER, 45, 45, v_driver=72 * MPH)             # inside the window: ignored
    assert not policy._accel_hold
    step(0.5, 45, 45, v_driver=72 * MPH)
    step(C.DT_PLANNER, 45, 45, v_driver=73 * MPH)             # after it: a press
    assert policy._accel_hold

  def test_press_count_counts_presses_not_km_h_steps(self):
    """v0.3 review nit 6. vCruise is whole km/h: one 1 mph press can arrive as two 1 km/h steps on consecutive
    cycles and is one press; taps 0.15 s apart or more are separate presses. Log only, the hold is the same."""
    KPH = C.KPH_TO_MS
    policy, step = _policy_steps(66.)
    step(1.0, 45, 45)
    v = 66 * MPH
    step(C.DT_PLANNER, 45, 45, v_driver=v + 1 * KPH)
    step(C.DT_PLANNER, 45, 45, v_driver=v + 2 * KPH)           # same press, second half
    assert policy._accel_press_count == 1
    step(0.10, 45, 45, v_driver=v + 2 * KPH)
    step(C.DT_PLANNER, 45, 45, v_driver=v + 4 * KPH)           # next tap, 0.15 s after the first
    step(0.15, 45, 45, v_driver=v + 4 * KPH)
    d = step(C.DT_PLANNER, 45, 45, v_driver=v + 5 * KPH)
    assert policy._accel_press_count == 3 and d.driver_accel_press_count == 3
    assert policy._accel_hold and abs(policy._accel_press_t - (1.0 + 8 * C.DT_PLANNER)) < 1e-6   # re-armed by the last one

  def test_every_press_restarts_the_time_limit(self, monkeypatch):
    """v0.3 review nit 5, by design: CAP_ACCEL_HOLD_S runs from the last press, each press is a new request."""
    monkeypatch.setattr(C, "CAP_ACCEL_HOLD_S", 8.)
    sim, n = self._capped_then_pressed()
    sim.run_seconds(5)
    sim.run_seconds(0.5, button_held=True, v_set=73 * MPH)
    sim.step(1, button_held=False, button_released=True)
    sim.run_seconds(6)                                        # 11.5 s after the first press, 6.5 s after the second
    assert sim.policy._accel_hold and State.trafficCap not in {r["state"] for r in sim.trace.rows[n:]}
    sim.run_seconds(3)
    assert not sim.policy._accel_hold and sim.trace.last()["state"] == State.trafficCap

  def test_hold_is_not_logged_while_disengaged(self):
    """v0.3 review nit 8: the latch outlives a disengagement (decisions unchanged), the log fields do not show it."""
    policy, step = _policy_steps(66.)
    step(6.0, 45, 45)
    d = step(C.DT_PLANNER, 45, 45, v_driver=72 * MPH)
    assert policy._accel_hold and d.cap_hold_active and d.cap_hold_remaining_s > C.CAP_ACCEL_HOLD_S - 1.
    d = step(1.0, 45, 45, v_driver=72 * MPH, cruise_enabled=False)
    assert policy._accel_hold and not d.cap_hold_active and d.cap_hold_remaining_s == 0.
    assert not (d.cap_gate_mask & T.KG_ACCEL_HOLD)            # the gate bit is masked the same way (v0.4, fix-up nit 4)
    d = step(1.0, 45, 45, v_driver=72 * MPH, brake_pressed=True)
    assert policy._accel_hold and not d.cap_hold_active
    d = step(C.DT_PLANNER, 45, 45, v_driver=72 * MPH)
    assert d.cap_hold_active and d.reason == Reason.capHold and d.cap_gate_mask & T.KG_ACCEL_HOLD

  def test_remaining_time_never_reads_above_the_limit(self):
    """v0.3 fix-up review nit 5: after a backward clock step under 1 s the press time is in the future."""
    policy, step = _policy_steps(66.)
    step(3.0, 45, 45)
    step(C.DT_PLANNER, 45, 45, v_driver=72 * MPH)
    assert policy._accel_hold
    d = policy.update(ShadowInputs(t=policy._accel_press_t - 0.5, cruise_enabled=True, v_ego=45 * MPH, v_cluster=72 * MPH,
                                   v_driver=72 * MPH, lead_present=True, lead_d_rel=30., lead_v_lead=45 * MPH, lead_prob=0.95))
    assert d.cap_hold_active and d.cap_hold_remaining_s == C.CAP_ACCEL_HOLD_S

  def test_hold_survives_a_disengagement_but_not_its_time_limit(self, monkeypatch):
    monkeypatch.setattr(C, "CAP_ACCEL_HOLD_S", 10.)
    sim, n = self._capped_then_pressed()
    sim.run_seconds(2, cruise=False)
    sim.run_seconds(4, cruise=True)
    assert sim.policy._accel_hold
    assert State.trafficCap not in {r["state"] for r in sim.trace.rows[n:]}
    sim.run_seconds(6)
    assert not sim.policy._accel_hold and sim.trace.last()["state"] == State.trafficCap

  def test_clock_jump_releases_the_hold(self):
    sim, n = self._capped_then_pressed()
    sim.run_seconds(1)
    assert sim.policy._accel_hold
    sim.w.t -= 100.
    sim.step(1)
    assert not sim.policy._accel_hold


class TestRangeCollapse:
  """v0.3 cut-in trigger: the range falls to CUTIN_GAP_RATIO of the largest range of the last CUTIN_WINDOW_S, with
  the lead not opening and the collapsed gap at or under CUTIN_TIME_GAP_MAX_S. A coast it starts carries the reason
  coastCutIn (its own enumerant since the v0.3 logging commit) and the raw condition is on ShadowDecision.cut_in."""

  V = 68.          # mph, video event 12 (route 2a at 1756 s): 37 m to 18 m in about 2.5 s at 68 mph
  KW = dict(lead_v_rel=-1.5, lead_a=0.)    # closing at 1.5 m/s: under the closing trigger, no lead deceleration

  def _collapse(self, step, d_from, d_to, seconds, v=None, **kw):
    v = self.V if v is None else v
    args = dict(self.KW)
    args.update(kw)
    n = int(round(seconds / C.DT_PLANNER))
    out = []
    for i in range(n):
      out.append(step(C.DT_PLANNER, v, v - 3.4, lead_d_rel=d_from + (d_to - d_from) * (i + 1) / n, **args))
    return out

  def test_cut_in_starts_a_coast(self):
    _, step = _policy_steps(v_set_mph=72)
    d = step(5, self.V, self.V - 3.4, lead_d_rel=37., **self.KW)
    assert d.state != State.earlyCoast and not d.cut_in and abs(d.gap_ref - 37.) < 1e-6
    ds = self._collapse(step, 37., 18., 2.5)
    first = next(i for i, x in enumerate(ds) if x.cut_in)
    # the raw condition appears when the range crosses 0.6 of the held gap: 22.2 m, 1.95 s into the slide
    assert abs(first * C.DT_PLANNER - 1.95) <= 0.1, first * C.DT_PLANNER
    coast = next(i for i, x in enumerate(ds) if x.state == State.earlyCoast)
    assert 0. < (coast - first) * C.DT_PLANNER <= C.CUTIN_PERSIST_S + 0.06
    assert ds[coast].reason == Reason.coastCutIn and ds[coast].raw_trigger == Reason.coastCutIn
    assert ds[coast].closing < ds[coast].closing_threshold     # the closing trigger itself is not what fired
    assert ds[coast].v_shadow_target <= (self.V - C.COAST_DROP_MPH) * MPH + 1e-6

  def test_steady_tight_follow_is_not_a_collapse(self):
    """Route 19: 64 to 72 mph with a steady 20 m gap at stock distance setting 0, where the absolute tight-gap
    trigger of the first sweep fired six times."""
    import math
    _, step = _policy_steps(v_set_mph=72)
    for i in range(int(40 / C.DT_PLANNER)):
      gap = 20. + 3. * math.sin(i / 7.) + 1.5 * math.sin(i / 1.3)
      d = step(C.DT_PLANNER, 70, 69, lead_d_rel=gap, lead_v_rel=-0.8 * math.cos(i / 7.), lead_a=0.)
      assert not d.cut_in and d.state != State.earlyCoast, (i, d)

  def test_collapse_that_leaves_a_normal_gap_is_ignored(self):
    _, step = _policy_steps(v_set_mph=72)
    v = 60.
    step(5, v, v - 3.4, lead_d_rel=58., **self.KW)
    gap_after = (C.CUTIN_TIME_GAP_MAX_S + 0.15) * v * MPH       # about half the range, still over the ceiling
    assert gap_after <= C.CUTIN_GAP_RATIO * 58.
    ds = self._collapse(step, 58., gap_after, 2.0, v=v) + [step(1.0, v, v - 3.4, lead_d_rel=gap_after, **self.KW)]
    assert not any(x.cut_in for x in ds)

  def test_car_that_cuts_in_and_pulls_away_is_ignored(self):
    _, step = _policy_steps(v_set_mph=72)
    step(5, self.V, self.V, lead_d_rel=37., lead_v_rel=0., lead_a=0.)
    ds = self._collapse(step, 37., 18., 2.0, lead_v_rel=1.0)
    ds.append(step(1.0, self.V, self.V + 2, lead_d_rel=19., lead_v_rel=1.0, lead_a=0.))
    assert not any(x.cut_in for x in ds)

  def test_lead_arriving_on_an_open_road_has_no_reference(self):
    _, step = _policy_steps(v_set_mph=72)
    step(5, self.V, self.V, lead_d_rel=37., lead_v_rel=0., lead_a=0.)
    d = step(C.CUTIN_WINDOW_S + 0.2, self.V, self.V, lead_present=False)
    assert d.gap_ref == 0.
    d = step(1.0, self.V, self.V - 3.4, lead_d_rel=16., **self.KW)
    assert not d.cut_in and abs(d.gap_ref - 16.) < 1e-6

  def test_condition_ends_when_the_old_gap_leaves_the_window(self):
    _, step = _policy_steps(v_set_mph=72)
    step(5, self.V, self.V - 3.4, lead_d_rel=37., **self.KW)
    ds = self._collapse(step, 37., 18., 2.5)
    assert ds[-1].cut_in
    d = step(C.CUTIN_WINDOW_S + 0.1, self.V, self.V - 3.4, lead_d_rel=18., **self.KW)
    assert not d.cut_in and abs(d.gap_ref - 18.) < 1e-6

  def test_low_probability_lead_is_ignored(self):
    _, step = _policy_steps(v_set_mph=72)
    step(5, self.V, self.V - 3.4, lead_d_rel=37., **self.KW)
    ds = self._collapse(step, 37., 18., 2.5, lead_prob=(C.LEAD_PROB_MIN + C.COAST_PROB_MIN) / 2.)
    assert not any(x.cut_in for x in ds)

  def test_ratio_zero_switches_the_trigger_off(self, monkeypatch):
    monkeypatch.setattr(C, "CUTIN_GAP_RATIO", 0.)
    _, step = _policy_steps(v_set_mph=72)
    step(5, self.V, self.V - 3.4, lead_d_rel=37., **self.KW)
    ds = self._collapse(step, 37., 18., 2.5)
    assert not any(x.cut_in or x.state == State.earlyCoast for x in ds)

  def test_history_is_bounded_and_cleared_by_a_clock_jump(self):
    policy = ShadowPolicy()
    t = 100.
    for i in range(3000):                      # 100 Hz, far more samples per window than the buffer holds
      policy.update(ShadowInputs(t=t, dt=0.01, cruise_enabled=True, v_ego=30., v_cluster=32., v_driver=32.,
                                 lead_present=True, lead_d_rel=30., lead_v_lead=30., lead_prob=0.95))
      t += 0.01
    assert len(policy._gap_hist) == C.CUTIN_HISTORY_MAX
    assert policy._gap_hist[-1][0] - policy._gap_hist[0][0] <= C.CUTIN_WINDOW_S
    policy.update(ShadowInputs(t=5., cruise_enabled=True, v_ego=30., v_cluster=32., v_driver=32.))
    assert len(policy._gap_hist) == 0


class TestBlinkerHoldsCutIn:
  """v0.5: the range-collapse condition is false while the truck's own blinker is on and for CUTIN_BLINKER_HOLD_S
  after it goes off (the driver's own lane change into a shorter gap). The slide is TestRangeCollapse's: 37 m to
  18 m in 2.5 s at 68 mph, which without a blinker starts a coastCutIn coast."""

  V = TestRangeCollapse.V
  KW = TestRangeCollapse.KW

  def _slide(self, step, **kw):
    return TestRangeCollapse()._collapse(step, 37., 18., 2.5, **kw)

  def _follow(self, step, seconds, **kw):
    return step(seconds, self.V, self.V - 3.4, lead_d_rel=37., **self.KW, **kw)

  def test_no_cut_in_while_the_blinker_is_on(self):
    _, step = _policy_steps(v_set_mph=72)
    self._follow(step, 5)
    ds = self._slide(step, blinker_on=True)
    assert not any(x.cut_in or x.state == State.earlyCoast for x in ds)
    held = [x for x in ds if x.raw_conditions & T.RAW_CUTIN_BLINKER]
    # the condition itself was there for the last half second of the slide, as in test_cut_in_starts_a_coast
    assert len(held) >= 10 and held[-1] is ds[-1]
    assert all(not (x.raw_conditions & T.RAW_CUT_IN) and x.cutin_held_s == 0. and x.raw_trigger == Reason.none for x in held)

  def test_the_same_slide_without_a_blinker_coasts(self):
    _, step = _policy_steps(v_set_mph=72)
    self._follow(step, 5)
    ds = self._slide(step)
    assert any(x.state == State.earlyCoast and x.reason == Reason.coastCutIn for x in ds)
    assert not any(x.raw_conditions & T.RAW_CUTIN_BLINKER for x in ds)

  def test_held_for_two_seconds_after_the_blinker_goes_off(self):
    """A quicker slide (37 m to 18 m in 1.0 s, the condition from about 0.8 s) right after the blinker goes off is
    held back; the same slide starting CUTIN_BLINKER_HOLD_S after the blinker went off is not."""
    for wait_s, coasts in ((0., False), (C.CUTIN_BLINKER_HOLD_S, True)):
      _, step = _policy_steps(v_set_mph=72)
      self._follow(step, 5, blinker_on=True)
      if wait_s:
        self._follow(step, wait_s)
      ds = TestRangeCollapse()._collapse(step, 37., 18., 1.0)
      assert any(x.state == State.earlyCoast and x.reason == Reason.coastCutIn for x in ds) == coasts, wait_s
      assert any(x.raw_conditions & T.RAW_CUTIN_BLINKER for x in ds) == (not coasts), wait_s

  def test_hold_ends_exactly_at_the_constant(self):
    policy, step = _policy_steps(v_set_mph=72)
    self._follow(step, 5, blinker_on=True)
    t_off = policy._blinker_t                      # the last cycle the blinker was on
    d = self._follow(step, C.DT_PLANNER)
    n = 1
    while policy._blinker_recent(ShadowInputs(t=t_off + n * C.DT_PLANNER), C.CUTIN_BLINKER_HOLD_S):
      n += 1
    assert n == int(round(C.CUTIN_BLINKER_HOLD_S / C.DT_PLANNER)) and d is not None

  def test_the_other_triggers_are_not_held(self):
    """A lead that brakes while the blinker is on is still answered: only the range collapse is held back."""
    _, step = _policy_steps(v_set_mph=72)
    self._follow(step, 5, blinker_on=True)
    d = step(1.0, self.V, self.V - 3.4, lead_d_rel=37., lead_v_rel=-1.5, lead_a=-1.5, blinker_on=True)
    assert d.state == State.earlyCoast and d.reason == Reason.coastLeadDecel

  def test_blinker_seen_while_disengaged_still_counts(self):
    _, step = _policy_steps(v_set_mph=72)
    self._follow(step, 5)
    self._follow(step, 0.5, blinker_on=True, cruise_enabled=False)
    ds = TestRangeCollapse()._collapse(step, 37., 18., 1.0)       # the condition comes inside the 2 s hold
    assert any(x.raw_conditions & T.RAW_CUTIN_BLINKER for x in ds) and not any(x.cut_in for x in ds)

  def test_negative_hold_switches_the_rule_off(self, monkeypatch):
    monkeypatch.setattr(C, "CUTIN_BLINKER_HOLD_S", -1.)
    _, step = _policy_steps(v_set_mph=72)
    self._follow(step, 5)
    ds = self._slide(step, blinker_on=True)
    assert any(x.state == State.earlyCoast and x.reason == Reason.coastCutIn for x in ds)
    assert not any(x.raw_conditions & T.RAW_CUTIN_BLINKER for x in ds)

  def test_zero_hold_means_only_while_the_blinker_is_on(self, monkeypatch):
    monkeypatch.setattr(C, "CUTIN_BLINKER_HOLD_S", 0.)
    policy, step = _policy_steps(v_set_mph=72)
    self._follow(step, 1, blinker_on=True)
    assert policy._blinker_recent(ShadowInputs(t=policy._blinker_t, blinker_on=True), 0.)
    assert not policy._blinker_recent(ShadowInputs(t=policy._blinker_t + C.DT_PLANNER), 0.)

  def test_clock_jump_forgets_the_blinker(self):
    policy, step = _policy_steps(v_set_mph=72)
    self._follow(step, 5, blinker_on=True)
    assert policy._blinker_t > 0.
    policy.update(ShadowInputs(t=1., cruise_enabled=True, v_ego=30., v_cluster=32., v_driver=32.))
    assert policy._blinker_t == -1e9

  def test_a_policy_without_the_input_behaves_as_before(self, monkeypatch):
    """blinker_on defaults to False, so inputs recorded before v0.5 (the replay caches) carry no blinker and neither
    blinker rule can act on them. A differential (v0.5 review nit 6): over a drive with a cap, the cut-in slide and
    the coast it starts, every decision is the same, field for field, as with both blinker rules switched off. The
    control is the same drive with the blinker on, which the rules do change, and which with the rules off is the
    plain drive again: the input reaches nothing but the two rules."""
    assert ShadowInputs(t=0.).blinker_on is False

    def drive(**kw):
      _, step = _policy_steps(v_set_mph=72)
      ds = [step(C.DT_PLANNER, self.V, self.V - 3.4, lead_d_rel=37., **self.KW, **kw) for _ in range(120)]
      ds += self._slide(step, **kw)
      ds += [step(C.DT_PLANNER, self.V, self.V - 3.4, lead_d_rel=18., **self.KW, **kw) for _ in range(120)]
      return ds

    plain = drive()                            # no blinker_on argument at all: the field's default
    assert len(plain) == 290
    assert any(x.state == State.trafficCap for x in plain)
    assert any(x.state == State.earlyCoast and x.reason == Reason.coastCutIn for x in plain)
    assert not any(x.raw_conditions & (T.RAW_CUTIN_BLINKER | T.RAW_CAP_BLINKER) for x in plain)
    signalled = drive(blinker_on=True)
    assert signalled != plain
    assert not any(x.state == State.trafficCap or x.reason == Reason.coastCutIn for x in signalled)
    monkeypatch.setattr(C, "CUTIN_BLINKER_HOLD_S", -1.)
    monkeypatch.setattr(C, "CAP_BLINKER_HOLD_S", -1.)
    assert drive() == plain                    # rules off, no blinker: nothing changes on a drive without the input
    assert drive(blinker_on=True) == plain     # rules off, blinker on: the input has no other reader


class TestBlinkerHoldsCapStart:
  """v0.5: no cap starts while the blinker is on or for CAP_BLINKER_HOLD_S after it goes off. A running cap is left
  alone. Set speed 72, truck and lead at 60 mph, 1.5 s gap: the cap entry test passes from the first cycle."""

  N_WAIT = int(round(C.CAP_ENTER_PERSIST_S / C.DT_PLANNER))
  N_HOLD = int(round(C.CAP_BLINKER_HOLD_S / C.DT_PLANNER))
  # index of the first cap row in a run that starts one cycle after the last blinker cycle: the hold ends N_HOLD
  # cycles after that cycle; the test clock adds 0.05 s steps, so the difference can read just under 3.0 there
  FIRST = (N_HOLD - 1, N_HOLD)

  @staticmethod
  def _run(step, seconds, **kw):
    return [step(C.DT_PLANNER, 60, 60, **kw) for _ in range(int(round(seconds / C.DT_PLANNER)))]

  def test_cap_waits_for_the_blinker_and_three_seconds_more(self):
    _, step = _policy_steps(v_set_mph=72)
    on = self._run(step, 4.0, blinker_on=True)
    assert not any(x.state == State.trafficCap for x in on)
    # idle behind a slower lead, the same row as during the entry wait, with bit 7 once the wait itself is met
    assert all(x.state == State.idle and x.reason == Reason.leadNotSlower for x in on)
    assert [bool(x.raw_conditions & T.RAW_CAP_BLINKER) for x in on] == [i >= self.N_WAIT - 1 for i in range(len(on))]
    off = self._run(step, C.CAP_BLINKER_HOLD_S + 0.5)
    first = next(i for i, x in enumerate(off) if x.state == State.trafficCap)
    assert first in self.FIRST
    assert all(x.raw_conditions & T.RAW_CAP_BLINKER for x in off[:first])
    assert not any(x.raw_conditions & T.RAW_CAP_BLINKER for x in off[first:])
    assert off[first].reason == Reason.capping and off[first].v_shadow_target < 72 * MPH

  def test_without_a_blinker_the_cap_starts_when_the_wait_is_met(self):
    _, step = _policy_steps(v_set_mph=72)
    ds = self._run(step, 2.0)
    assert next(i for i, x in enumerate(ds) if x.state == State.trafficCap) == self.N_WAIT - 1
    assert not any(x.raw_conditions & T.RAW_CAP_BLINKER for x in ds)

  def test_a_running_cap_is_left_alone(self):
    _, step = _policy_steps(v_set_mph=72)
    before = self._run(step, 3.0)[-1]
    assert before.state == State.trafficCap
    ds = self._run(step, 5.0, blinker_on=True) + self._run(step, 4.0)
    assert all(x.state == State.trafficCap and x.v_shadow_target == before.v_shadow_target for x in ds)
    assert not any(x.raw_conditions & T.RAW_CAP_BLINKER for x in ds)

  def test_no_cap_if_traffic_has_cleared_when_the_hold_ends(self):
    _, step = _policy_steps(v_set_mph=72)
    self._run(step, 2.0, blinker_on=True)
    ds = self._run(step, C.CAP_BLINKER_HOLD_S + 2.0, lead_present=False)     # the lane he moved into is open
    assert not any(x.state == State.trafficCap or x.raw_conditions & T.RAW_CAP_BLINKER for x in ds)

  def test_the_entry_wait_runs_during_the_hold(self):
    """A lead first seen while the blinker is on is capped when the hold ends, without a second wait."""
    _, step = _policy_steps(v_set_mph=72)
    step(2.0, 60, 60, lead_present=False, blinker_on=True)
    ds = self._run(step, C.CAP_BLINKER_HOLD_S + 0.5)
    assert next(i for i, x in enumerate(ds) if x.state == State.trafficCap) in self.FIRST

  def test_a_coast_that_ends_under_the_blinker_hands_over_to_restore_then_cap(self):
    _, step = _policy_steps(v_set_mph=72)
    self._run(step, 1.0)
    d = step(1.0, 60, 56, lead_a=-1.5)
    assert d.state == State.earlyCoast
    ds = self._run(step, C.COAST_EXIT_HOLD_S + 1.0, blinker_on=True, virtual_offset_units=-3)
    assert ds[-1].state == State.restore and not any(x.state == State.trafficCap for x in ds)
    assert ds[-1].raw_conditions & T.RAW_CAP_BLINKER
    ds = self._run(step, C.CAP_BLINKER_HOLD_S + 0.5, virtual_offset_units=-3)
    assert next(i for i, x in enumerate(ds) if x.state == State.trafficCap) in self.FIRST

  def test_the_early_coast_is_not_held(self):
    _, step = _policy_steps(v_set_mph=72)
    self._run(step, 2.0, blinker_on=True)
    d = step(1.0, 60, 56, lead_a=-1.5, blinker_on=True)
    assert d.state == State.earlyCoast and d.reason == Reason.coastLeadDecel

  def test_bit_is_the_blinker_alone(self):
    """Not set when the accel hold or the entry wait is what keeps the cap out, and not while disengaged."""
    policy, step = _policy_steps(v_set_mph=72)
    self._run(step, 2.0, blinker_on=True, cruise_enabled=False)
    d = step(C.DT_PLANNER, 60, 60, blinker_on=True, cruise_enabled=False)
    assert not d.raw_conditions and d.cap_entry_held_s >= C.CAP_ENTER_PERSIST_S
    d = step(C.DT_PLANNER, 60, 60, blinker_on=True)
    assert d.raw_conditions & T.RAW_CAP_BLINKER
    policy._accel_hold, policy._accel_press_t = True, policy._now
    d = step(C.DT_PLANNER, 60, 60, blinker_on=True)
    assert not (d.raw_conditions & T.RAW_CAP_BLINKER) and d.reason == Reason.capHold

  def test_negative_hold_switches_the_rule_off(self, monkeypatch):
    monkeypatch.setattr(C, "CAP_BLINKER_HOLD_S", -1.)
    _, step = _policy_steps(v_set_mph=72)
    ds = self._run(step, 2.0, blinker_on=True)
    assert next(i for i, x in enumerate(ds) if x.state == State.trafficCap) == self.N_WAIT - 1
    assert not any(x.raw_conditions & T.RAW_CAP_BLINKER for x in ds)


class TestOpeningRule:
  """v0.5: inside trafficCap or restore, while the lead pulls away at OPEN_CLOSING_MS or more, an upward move after a
  downward one waits REVERSAL_DWELL_UP_OPEN_S in place of REVERSAL_DWELL_UP_S. Set speed 72, truck pinned at 62 mph
  behind a 60 mph lead: the cap's first target (63) is a downward move. Then the lead runs at 68 and the cap wants
  67 or more about 1.4 s later."""

  def _rise(self, v_rel_after):
    """Seconds from the cap's downward first set to its first upward move, and the decisions after the first set."""
    _, step = _policy_steps(v_set_mph=72)
    t_down, ds = None, []
    for i in range(int(round(12. / C.DT_PLANNER))):
      if t_down is None:
        d = step(C.DT_PLANNER, 62, 60)
        if d.state == State.trafficCap:
          t_down, v0 = i, d.v_shadow_target
          assert v0 < 72 * MPH
        continue
      d = step(C.DT_PLANNER, 62, 68, lead_v_rel=v_rel_after)
      ds.append(d)
      assert d.state == State.trafficCap
      if d.v_shadow_target > v0 + 0.1:
        return len(ds) * C.DT_PLANNER, ds
    raise AssertionError("the cap target never moved up")

  def test_up_move_waits_two_seconds_while_the_lead_opens(self):
    # the plain dwell for an upward move (DWELL_UP_S, 3 s) still applies, so the move comes about 3 s after the
    # downward one, where v0.4 held it for 6 s
    s, ds = self._rise(2.0)
    assert C.DWELL_UP_S - 0.11 <= s <= C.DWELL_UP_S + 0.11 and s < C.REVERSAL_DWELL_UP_S, s
    assert ds[-1].move_block_mask & T.MB_OPEN_WAIT and not (ds[-1].move_block_mask & T.MB_REVERSAL)
    assert ds[-1].closing <= -C.OPEN_CLOSING_MS
    assert not any(x.move_block_mask & T.MB_OPEN_WAIT for x in ds[:-1])

  def test_a_lead_that_opens_slowly_keeps_the_long_wait(self):
    s, ds = self._rise(C.OPEN_CLOSING_MS - 0.2)
    assert C.REVERSAL_DWELL_UP_S - 0.11 <= s <= C.REVERSAL_DWELL_UP_S + 0.11, s
    assert not any(x.move_block_mask & T.MB_OPEN_WAIT for x in ds)
    assert any(x.move_block_mask & T.MB_REVERSAL for x in ds)

  def test_switched_off_it_is_v04(self, monkeypatch):
    monkeypatch.setattr(C, "OPEN_CLOSING_MS", 1e9)
    s, ds = self._rise(2.0)
    assert C.REVERSAL_DWELL_UP_S - 0.11 <= s <= C.REVERSAL_DWELL_UP_S + 0.11, s
    assert not any(x.move_block_mask & T.MB_OPEN_WAIT for x in ds)

  def test_the_short_wait_itself_is_kept(self, monkeypatch):
    monkeypatch.setattr(C, "DWELL_UP_S", 0.)          # leave only the reversal wait
    s, ds = self._rise(4.0)
    assert C.REVERSAL_DWELL_UP_OPEN_S - 0.06 <= s <= C.REVERSAL_DWELL_UP_OPEN_S + 0.11, s
    assert any(x.move_block_mask & T.MB_REVERSAL for x in ds[:-1])

  def test_only_upward_moves_in_cap_and_restore(self):
    policy = ShadowPolicy()
    policy._move_dir, policy._move_t, policy._lead_opening = -1, 100., True
    mid = ShadowInputs(t=100. + (C.REVERSAL_DWELL_UP_OPEN_S + C.REVERSAL_DWELL_UP_S) / 2.)
    for state, blocked in ((State.trafficCap, False), (State.restore, False), (State.earlyCoast, True),
                           (State.idle, True), (State.pausedOverride, True)):
      policy.state = state
      policy._open_wait_used = False
      assert policy._reversal_blocked(mid, +1) == blocked, state
      assert policy._open_wait_used == (not blocked)
    policy.state = State.trafficCap
    assert policy._reversal_blocked(ShadowInputs(t=100. + C.REVERSAL_DWELL_UP_OPEN_S - 0.1), +1)
    assert not policy._reversal_blocked(mid, -1)                       # same direction as the last move
    policy._open_wait_used = False
    assert not policy._reversal_blocked(ShadowInputs(t=100. + C.REVERSAL_DWELL_UP_S + 0.1), +1)
    assert not policy._open_wait_used                                  # the long wait had passed anyway: not flagged
    policy._move_dir = +1                                              # a downward move after an upward one: unchanged
    assert policy._reversal_blocked(ShadowInputs(t=100. + C.REVERSAL_DWELL_DOWN_S - 0.1), -1)
    assert not policy._reversal_blocked(ShadowInputs(t=100. + C.REVERSAL_DWELL_DOWN_S + 0.1), -1)
    policy._lead_opening, policy._move_dir = False, -1
    assert policy._reversal_blocked(mid, +1)

  def test_opening_needs_a_valid_lead(self):
    policy, step = _policy_steps(v_set_mph=72)
    step(1.0, 62, 68, lead_v_rel=2.0)
    assert policy._lead_opening
    step(C.DT_PLANNER, 62, 68, lead_v_rel=2.0, lead_d_rel=C.LEAD_MAX_DIST_M + 5.)
    assert not policy._lead_opening
    step(1.0, 62, 68, lead_v_rel=-(C.OPEN_CLOSING_MS + 1.0))
    assert not policy._lead_opening


def test_policy_is_deterministic_and_pure():
  """Two policies fed the same inputs produce identical decisions (no hidden global state)."""
  a, b = ShadowPolicy(), ShadowPolicy()
  for i in range(200):
    inp = ShadowInputs(t=i * 0.05, cruise_enabled=True, v_ego=60 * MPH, v_cluster=70 * MPH, v_driver=70 * MPH,
                       lead_present=True, lead_d_rel=35., lead_v_rel=-2., lead_v_lead=55 * MPH, lead_prob=0.9)
    da, db = a.update(inp), b.update(inp)
    assert da == db
