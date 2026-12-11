"""
Hard constraint 1: the shadow must not change anything that can reach the car.

Runs the real LongitudinalPlanner (upstream planner + LongitudinalPlannerSP) over an identical synthetic
Ram drive (every phase of planner_harness.Scenario, N_CYCLES_FULL cycles) in nine configurations and asserts that longitudinalPlan, longitudinalPlanSP (minus the ramShadow
sub-struct) and the ICBM outputs computed from longitudinalPlanSP are byte-identical:

  A. shadow active (Ram platform, param on), its DASM tap running on the scenario's `can` feed
  B. shadow param off
  C. shadow code absent (update_and_fill replaced by a no-op), i.e. the tree before this feature
  D. shadow raising an exception every cycle (fail-safe path)
  E. the logging block (the v0.3 and v0.4 fields, and v0.5's blinkerOn) raising every cycle (it has its own guard: the decision data of the row must survive)
  F. the live traffic cap's arming file appearing mid-run (ignored until the next start: live cap design section 4.4)
  G. no DASM tap at all (the shadow as ram-shadow-v0.5 runs it)
  H. the DASM tap raising on every poll (docs/dasm_logging_design.md section 4.5, its configuration F)
  I. the DASM tap handing back junk in every field (its configuration G)

The DASM tap is log only. Beyond the planner's outputs, every field of ramShadow that existed before the tap must be
the same row for row with the tap running, absent, raising or handing back junk (test_dasm_tap_changes_no_older_field).

The live traffic cap is DISARMED in all nine: no arming file exists when the planner is built. Disarmed, the planner's
outputs, its event list included, must be what ram-shadow-v0.5 publishes, and every live field of ramShadow stays
at its default. The armed cases are in test_live_planner.py and the card stage in test_live_card.py.

Native modules missing on the test machine are replaced by stubs (tests/stubs.py); on device the real ones load.
"""
import os
import tempfile

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H  # installs stubs if needed
from cereal import log, custom
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import shadow as shadow_mod
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import target as T
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import IntelligentCruiseButtonManagement

N_CYCLES = H.N_CYCLES_FULL


def _plan_dict(lp_bytes):
  with log.Event.from_bytes(lp_bytes) as ev:
    d = ev.longitudinalPlan.to_dict()
    valid = ev.valid
  d.pop('processingDelay', None)      # wall clock
  d.pop('solverExecutionTime', None)  # wall clock
  return valid, d


def _plan_sp_dict_and_bytes(lpsp_bytes):
  with log.Event.from_bytes(lpsp_bytes) as ev:
    d = ev.longitudinalPlanSP.to_dict()
    valid = ev.valid
  shadow = d.pop('ramShadow', None)
  canonical = custom.LongitudinalPlanSP.new_message(**d).to_bytes()
  return valid, d, canonical, shadow


def _icbm_trace(lpsp_bytes_list):
  """Run the ICBM controller over the longitudinalPlanSP stream with a fixed, matching carState/carControl."""
  CP = H.make_cp()
  CP_SP = H.make_cp_sp(pcm_cruise_speed=False)   # ICBM only runs when pcmCruiseSpeed is false
  icbm = IntelligentCruiseButtonManagement(CP, CP_SP)
  scen = H.Scenario()
  trace = []
  for i, lpsp in enumerate(lpsp_bytes_list):
    _, msgs = scen.step(i)
    CS = msgs['carState'].as_reader().carState
    CC = msgs['carControl'].as_reader().carControl
    with log.Event.from_bytes(lpsp) as ev:
      icbm.run(CS, CC, ev.longitudinalPlanSP, is_metric=False)
    trace.append((int(icbm.state), int(icbm.cruise_button), icbm.v_target, icbm.v_cruise_cluster))
  return trace


KILL_FILE = os.path.join(tempfile.mkdtemp(prefix="ram_shadow_kill_"), "ram_shadow_disabled")
ARM_FILE = os.path.join(os.path.dirname(KILL_FILE), "ram_live_cap_armed")   # absent when every planner here is built
ARM_APPEARS_AT = 600            # config F: the cycle on which the arming file is created (30 s, inside the long cap)
DISARMED_CONFIGS = ("param_off", "absent", "faulting", "log_faulting", "arm_file_mid_run", "dasm_off", "dasm_raising",
                    "dasm_garbage")
DASM_MODE = {"dasm_off": "off", "dasm_raising": "raising", "dasm_garbage": "garbage"}


def _run(config):
  CP = H.make_cp()
  CP_SP = H.make_cp_sp()
  C.KILL_FILE = KILL_FILE   # read at controller construction; keeps the test off /data
  L.ARM_FILE = ARM_FILE     # the same for the live cap's arming file
  assert not os.path.exists(ARM_FILE)
  if config == "param_off":
    with open(KILL_FILE, "wb") as f:
      f.write(b"")

  def factory():
    planner = LongitudinalPlanner(CP, CP_SP)
    if config == "absent":
      planner.ram_shadow.update_and_fill = lambda sm, pl, msg: None
    elif config == "faulting":
      def boom(sm, pl, msg, _orig=planner.ram_shadow._gather):
        raise RuntimeError("injected shadow fault")
      planner.ram_shadow._gather = boom
    elif config == "log_faulting":
      def log_boom(inp, d, tap, msg):
        raise RuntimeError("injected logging fault")
      planner.ram_shadow._fill_log_fields = log_boom
    return planner

  scenario = H.Scenario
  if config == "arm_file_mid_run":
    class scenario(H.Scenario):
      def step(self, i):
        if i == ARM_APPEARS_AT:
          with open(ARM_FILE, "wb") as f:
            f.write(b"keep")
        return super().step(i)

  try:
    planner, out = H.run_planner(factory, scenario, N_CYCLES, dasm=DASM_MODE.get(config, "feed"))
    assert planner.ram_shadow.live is None and planner.ram_shadow.live_event is False
  finally:
    if os.path.exists(ARM_FILE):
      assert config == "arm_file_mid_run"
      os.remove(ARM_FILE)
    if config == "param_off":
      try:
        os.remove(KILL_FILE)
      except FileNotFoundError:
        pass
  return planner, out


@pytest.fixture(scope="module")
def runs():
  return {cfg: _run(cfg) for cfg in ("active",) + DISARMED_CONFIGS}


def test_shadow_was_actually_active(runs):
  """The byte-identity proof only covers the shadow code the scenario actually runs. Every path named here must be
  reached, and for long enough, or a later change to the scenario or to a constant silently takes it out of the
  proof (v0.2 review finding 5, v0.3 review finding 1: the v0.3 scenario had 19 cap cycles against v0.2's 160 and
  never fired the cut-in trigger)."""
  planner, out = runs["active"]
  rows = []
  for _, lpsp in out:
    _, _, _, sh = _plan_sp_dict_and_bytes(lpsp)
    assert sh is not None and sh['enabled'] is True
    rows.append(sh)
  assert planner.ram_shadow.error_count == 0
  n_state = {s: sum(1 for r in rows if r['state'] == s) for s in ('trafficCap', 'earlyCoast', 'restore', 'pausedOverride')}
  n_reason = {x: sum(1 for r in rows if r['reason'] == x) for x in ('capping', 'coastLeadDecel', 'coastCutIn', 'capHold')}
  # a long stay in the cap (v0.2's scenario had 160 cycles), a real coast, a restore and the driver pauses
  assert n_state['trafficCap'] >= 300, n_state
  assert n_state['earlyCoast'] >= 100 and n_state['restore'] >= 50 and n_state['pausedOverride'] >= 100, n_state
  assert sum(1 for r in rows if r['intendedPress'] != 'none') >= 100
  # both coast triggers that exist on the truck's data: lead deceleration (phase 1) and the range collapse (phase 2)
  assert n_reason['coastLeadDecel'] >= 20 and n_reason['coastCutIn'] >= 20, n_reason
  assert any(r['rawConditions'] & 8 for r in rows) and max(r['cutInHeldS'] for r in rows) >= C.CUTIN_PERSIST_S
  # the in-cap target rule ran more than once: inside one cap episode the target moved up with the lead
  ups = 0
  for a, b in zip(rows, rows[1:], strict=False):
    if a['state'] == b['state'] == 'trafficCap' and a['episodeId'] == b['episodeId'] and b['vShadowTarget'] > a['vShadowTarget'] + 0.1:
      ups += 1
  assert ups >= 1
  # the cap hold: set by all three "+" taps, the reason logged while it keeps the cap out
  assert rows[-1]['driverAccelPressCount'] == 3
  hold = [i for i, r in enumerate(rows) if r['capHoldActive']]
  assert len(hold) >= 200 and n_reason['capHold'] >= 20, (len(hold), n_reason)
  # ... cleared twice by its two traffic-cleared paths: after each of the first two taps the hold has ended well
  # inside CAP_ACCEL_HOLD_S and the cap is back afterwards (phase 1 ends it through the lead going away, phase 2
  # through the lead coming up to the set speed while still valid)
  for t_tap in (4.0, 34.0):
    i_tap = int(round(t_tap / H.DT))
    seg = [i for i in hold if i >= i_tap and (i == i_tap or i < i_tap + int(C.CAP_ACCEL_HOLD_S / H.DT))]
    seg = [i for i in seg if all(rows[k]['capHoldActive'] for k in range(seg[0], i + 1))]
    assert seg and seg[0] <= i_tap + 4, (t_tap, seg[:3])
    i_end = seg[-1] + 1
    assert (i_end - i_tap) * H.DT < C.CAP_ACCEL_HOLD_S - 10., (t_tap, i_end)
    assert not rows[i_end]['capHoldActive']
    assert any(r['state'] == 'trafficCap' for r in rows[i_end:i_end + 200]), t_tap
  i2 = max(i for i in hold if i < int(round(66.0 / H.DT)))
  assert rows[i2]['leadValid'] and rows[i2 + 1]['leadValid']   # phase 2: cleared with the lead still there
  hold = [i for i in hold if i < int(round(66.0 / H.DT))]
  i1 = max(i for i in hold if i < int(round(20.0 / H.DT)))
  assert not rows[i1]['leadValid'] and not rows[i1 + 1]['leadValid']   # phase 1: by the lead going away (v0.3 review nit 2)
  # the cap entry wait (v0.4). No cap in the whole run starts before the entry test has held for CAP_ENTER_PERSIST_S;
  # the half-second glimpse at 60.0 s passes the entry test on each of its frames (v0.3 capped on the first) and
  # starts nothing; the lead that stays from 62.0 s is capped on the frame the wait is met.
  need = C.CAP_ENTER_PERSIST_S - 1e-6
  n_wait = int(round(C.CAP_ENTER_PERSIST_S / H.DT))
  entries = [i for i in range(1, len(rows)) if rows[i]['state'] == 'trafficCap' and rows[i - 1]['state'] != 'trafficCap']
  assert len(entries) >= 4 and all(rows[i]['capEntryHeldS'] >= need for i in entries), entries
  entry_test = T.KG_NO_LEAD | T.KG_TIME_GAP | T.KG_NOT_ENTER_GAP | T.KG_ACCEL_HOLD
  i_g0, i_g1, i_stay = (int(round(t / H.DT)) for t in (60.0, 60.5, 62.0))
  glimpse = rows[i_g0:i_g1]
  assert all(r['leadValid'] and not (r['capGateMask'] & entry_test) for r in glimpse)
  assert [round(r['capEntryHeldS'] / H.DT) for r in glimpse] == list(range(1, len(glimpse) + 1))
  assert rows[i_g1]['capEntryHeldS'] == 0. and not rows[i_g1]['leadValid']
  i_gone = int(round((57.0 + C.LEAD_LOST_HOLD_S) / H.DT))        # the cap behind the cut-in car has ended by here
  assert not any(r['state'] == 'trafficCap' for r in rows[i_gone:i_stay + n_wait - 1])
  i_cap = i_stay + n_wait - 1
  assert i_cap in entries and rows[i_cap - 1]['capEntryHeldS'] < need
  assert not (rows[i_cap - 1]['capGateMask'] & entry_test)       # the frame before: the entry test passes, the wait holds
  # ... and once by the time limit (v0.4: 30 s). After the 66 s tap the lead stays valid and more than
  # CAP_EXIT_GAP_MPH under the set speed on every row, so neither traffic-cleared path can end the hold: it is
  # active without a break until CAP_ACCEL_HOLD_S after the press (the set speed steps at 66.1 s), the capHold
  # reason is logged while it keeps the cap out, and the cap is back on the first row after it.
  i_press = int(round(66.1 / H.DT))
  i_limit = i_press + int(round(C.CAP_ACCEL_HOLD_S / H.DT))
  assert i_limit + 20 < len(rows)
  h3 = [i for i, r in enumerate(rows) if r['capHoldActive'] and i >= i_press]
  assert h3[0] == i_press and h3 == list(range(i_press, h3[-1] + 1)), (h3[0], h3[-1], len(h3))
  assert abs(h3[-1] + 1 - i_limit) <= 1, (h3[-1], i_limit)
  assert all(rows[i]['leadValid'] and not (rows[i]['capGateMask'] & T.KG_CLEARED) for i in range(i_press, i_limit + 2))
  assert rows[h3[0]]['capHoldRemainingS'] == pytest.approx(C.CAP_ACCEL_HOLD_S, abs=H.DT + 1e-3)
  assert rows[h3[-1]]['capHoldRemainingS'] <= 2 * H.DT and rows[h3[-1] + 1]['capHoldRemainingS'] == 0.
  n_held_out = sum(1 for i in h3 if rows[i]['state'] == 'idle' and rows[i]['reason'] == 'capHold')
  assert n_held_out >= int((C.CAP_ACCEL_HOLD_S - C.DRIVER_PRESS_HOLDOFF_S - 0.5) / H.DT), n_held_out
  assert rows[h3[-1]]['state'] == 'idle' and rows[h3[-1] + 1]['state'] == 'trafficCap'
  assert rows[h3[-1] + 1]['capEntryHeldS'] >= C.CAP_ACCEL_HOLD_S - 1.   # the entry wait was met long before: no second wait
  # the two candidate triggers of v0.4 (rawConditions bits 4 and 5) are computed inside the proof and are log only:
  # rawTrigger, the persistence it reports and the state only ever follow bits 0 to 3. The lead dropping back at
  # 44 s sets the speed-drop bit alone for two seconds with the shadow idle; the cut-in at 52 s sets both.
  n_drop = sum(1 for r in rows if r['rawConditions'] & T.RAW_SPEED_DROP)
  n_tight = sum(1 for r in rows if r['rawConditions'] & T.RAW_TIGHT_GAP)
  assert n_drop >= 40 and n_tight >= 8, (n_drop, n_tight)
  for r in rows:
    assert (r['rawTrigger'] != 'none') == bool(r['rawConditions'] & T.RAW_TRIGGER_BITS)
  only = [r for r in rows if r['rawConditions'] and not (r['rawConditions'] & T.RAW_TRIGGER_BITS)]
  assert len(only) >= 30 and all(r['rawTrigger'] == 'none' and r['triggerHeldS'] == 0. for r in only)
  assert sum(1 for r in only if r['state'] == 'idle' and r['plannedTaps'] == 0 and r['intendedPress'] == 'none') >= 30
  assert not any(r['state'] == 'earlyCoast' and r['episodeAgeS'] == 0. for r in only)   # none of them starts a coast
  # v0.5, phase 4: the blinker input is read (blinkerOn is the scenario's blinker, row for row) and the range collapse
  # of the truck's own lane change at 101.5 s is held back by it: the condition is present (bit 6) for half a second
  # or more with bit 3 clear and its persistence at zero, and no coast starts, where the same collapse at 52 s without
  # a blinker started one. Bit 6 is log only like bits 4 and 5: rawTrigger does not follow it (checked above).
  assert [i for i, r in enumerate(rows) if r['blinkerOn']] == [i for i in range(len(rows)) if H.Scenario.blinker(i * H.DT)]
  i_p4 = int(round(100.0 / H.DT))
  held_back = [i for i, r in enumerate(rows) if r['rawConditions'] & T.RAW_CUTIN_BLINKER]
  assert len(held_back) >= 10 and held_back[0] >= i_p4, (len(held_back), held_back[:1])
  assert all(not (rows[i]['rawConditions'] & T.RAW_CUT_IN) and rows[i]['cutInHeldS'] == 0. for i in held_back)
  assert all(rows[i]['blinkerOn'] or (i - max(k for k in range(i) if rows[k]['blinkerOn'])) * H.DT < C.CUTIN_BLINKER_HOLD_S
             for i in held_back)
  assert not any(r['episodeEntryReason'] == 'coastCutIn' and r['state'] == 'earlyCoast' for r in rows[i_p4:i_p4 + 200])
  assert any(r['episodeEntryReason'] == 'coastCutIn' and r['state'] == 'earlyCoast' for r in rows[:i_p4])
  # ... and no cap starts under the blinker. The lead is gone from 110 s (the cap ends, a restore runs), the blinker
  # is on from 111 to 113 s, and the slower lead is back at 112 s. The entry test passes and its wait is met at
  # 113 s (capGateMask clear, capEntryHeldS at the wait): v0.4 started the cap there. The blinker rule holds it out
  # (bit 7 on every such row, which are restore or idle rows, never cap rows) and the cap starts on the first row
  # CAP_BLINKER_HOLD_S after the last blinker row. The cap that was running when the blinker came on at 101 s and
  # at 111 s was not ended by it.
  i_off = max(i for i, r in enumerate(rows) if r['blinkerOn'])
  i_cap = i_off + int(round(C.CAP_BLINKER_HOLD_S / H.DT))
  assert i_cap in entries and i_cap + 20 < len(rows), (i_cap, entries)
  cap_held = [i for i, r in enumerate(rows) if r['rawConditions'] & T.RAW_CAP_BLINKER]
  assert cap_held == list(range(cap_held[0], i_cap)) and len(cap_held) >= int(C.CAP_BLINKER_HOLD_S / H.DT), (cap_held[:1], i_cap)
  for i in cap_held:
    assert rows[i]['state'] in ('restore', 'idle') and not (rows[i]['capGateMask'] & entry_test), i
    assert rows[i]['capEntryHeldS'] >= need
  assert not any(i_p4 < i < i_cap for i in entries)
  for t_on in (101.0, 111.0):
    i_on = int(round(t_on / H.DT))
    assert rows[i_on]['blinkerOn'] and all(r['state'] == 'trafficCap' for r in rows[i_on - 5:i_on + 8]), t_on
  # v0.5, the opening rule. The cap that starts at i_cap sets its first target under the restore's (a downward move).
  # From 117 s the lead pulls away; the cap's target moves up between REVERSAL_DWELL_UP_OPEN_S and REVERSAL_DWELL_UP_S
  # after that downward move, on a row with the lead opening at OPEN_CLOSING_MS or more, flagged by moveBlockMask
  # bit 7 with the reversal bit clear. v0.4 held this move until 6 s had passed.
  assert rows[i_cap]['shadowTargetMph'] < rows[i_cap - 1]['shadowTargetMph']
  opened = [i for i, r in enumerate(rows) if r['moveBlockMask'] & T.MB_OPEN_WAIT and i > i_cap]
  assert len(opened) == 1, opened
  i_up = opened[0]
  assert C.REVERSAL_DWELL_UP_OPEN_S <= (i_up - i_cap) * H.DT < C.REVERSAL_DWELL_UP_S, (i_up - i_cap) * H.DT
  assert rows[i_up]['state'] == 'trafficCap' and rows[i_up]['shadowTargetMph'] > rows[i_up - 1]['shadowTargetMph']
  assert rows[i_up]['closing'] <= -C.OPEN_CLOSING_MS and not (rows[i_up]['moveBlockMask'] & T.MB_REVERSAL)
  assert all(rows[i]['shadowTargetMph'] == rows[i_cap]['shadowTargetMph'] for i in range(i_cap, i_up))
  # the other v0.4 log fields moved: offsets were thrown away and counted, the brake relabel has nothing to do in
  # phases 1 to 4 (the same rows this line covered before phase 5 was appended)
  i_p5 = H.N_CYCLES_V05
  assert rows[-1]['offsetDiscardCount'] >= 3 and 'driverBrake' not in {r['lastExitCause'] for r in rows[:i_p5]}
  # phase 5, the brake (v0.4 review finding 3, v0.5 review nit 9). The logged brake switch and cruise state are the
  # scenario's, row for row. Each of the three presses ends a running cap: the rows are disabled with no tap wanted
  # until stock ACC is back, one offset is thrown away and counted, and the cap restarts on the first engaged row
  # (its entry wait kept counting while ACC was off).
  assert [i for i, r in enumerate(rows) if r['brakePressed']] == [i for i in range(len(rows)) if H.Scenario.brake(i * H.DT)]
  assert [i for i, r in enumerate(rows) if not r['cruiseEnabled']] == [i for i in range(len(rows)) if not H.Scenario.cruise_on(i * H.DT)]
  assert len(H.Scenario.BRAKES) == 3 and sum(1 for r in rows if r['brakePressed']) >= 25
  seen = []
  for b0, _, c0, c1 in H.Scenario.BRAKES:
    i_b, i_c, i_on = (int(round(t / H.DT)) for t in (b0, c0, c1))
    i_exit = min(i_b, i_c)
    assert i_exit >= i_p5 and i_on + 5 < len(rows)
    assert rows[i_exit - 1]['state'] == 'trafficCap' and rows[i_exit - 1]['cruiseEnabled'] and not rows[i_exit - 1]['brakePressed']
    assert rows[i_exit]['offsetDiscardCount'] == rows[i_exit - 1]['offsetDiscardCount'] + 1
    for r in rows[i_exit:i_on]:
      assert r['state'] == 'disabled' and r['reason'] in ('brakePressed', 'cruiseOff')
      assert r['lastExitState'] == 'trafficCap' and r['intendedPress'] == 'none' and r['plannedTaps'] == 0
    assert i_on in entries and rows[i_on]['episodeId'] == rows[i_exit - 1]['episodeId'] + 1
    if i_b < i_c:
      # the brake switch first, cruise still on: the policy's own brake gate, and the exit is a brake exit at once
      assert rows[i_b]['reason'] == 'brakePressed' and rows[i_b]['cruiseEnabled'] and rows[i_b]['lastExitCause'] == 'driverBrake'
      assert all(r['reason'] == 'cruiseOff' for r in rows[i_c:i_on])
      seen.append('brakeGate')
    elif i_b == i_c:
      # both on one cycle: the cruise-off gate is first, so the exit is cruiseOff, relabelled on the same row
      assert rows[i_b]['reason'] == 'cruiseOff' and rows[i_b]['brakePressed'] and rows[i_b]['lastExitCause'] == 'driverBrake'
      seen.append('relabelSameRow')
    else:
      # cruise off first: the rows before the brake log cruiseOff, and the brake inside LOG_BRAKE_EXIT_S renames it
      assert 0 < (i_b - i_c) * H.DT <= C.LOG_BRAKE_EXIT_S
      assert all(r['reason'] == 'cruiseOff' and r['lastExitCause'] == 'cruiseOff' and not r['brakePressed'] for r in rows[i_c:i_b])
      assert rows[i_b]['reason'] == 'cruiseOff' and rows[i_b]['lastExitCause'] == 'driverBrake'
      seen.append('relabelLater')
    assert all(r['lastExitCause'] == 'driverBrake' for r in rows[max(i_b, i_c):i_on + 5])
  assert seen == ['brakeGate', 'relabelSameRow', 'relabelLater'], seen
  # the DASM tap ran inside the proof (design 4.5 item 4): running on every row, both frames read, the target's bytes
  # in the log, a needed decel above zero while closing, the stale, malformed and backlog cases of the feed reached
  tap = planner.ram_shadow._dasm
  assert tap is not None and tap.sample.state == 1 and tap.errors == 2 and rows[-1]['dasmTapDropped'] == 35
  assert all(r['dasmTapState'] == 1 for r in rows)
  assert sum(1 for r in rows if r['dasmFlags'] & 4) >= 0.7 * len(rows) and sum(1 for r in rows if r['dasmFlags'] & 8) >= 0.95 * len(rows)
  assert {254, 255} <= {r['dasmRangeM'] for r in rows} and len({r['dasmRangeM'] for r in rows}) >= 20
  assert len({r['dasmTargetKph'] for r in rows}) >= 20 and {r['dasmFlags'] & 0x33 for r in rows} >= {0, 0x10, 0x23, 0x33}
  assert max(r['dasmNeededDecel'] for r in rows) > 0.8 and sum(1 for r in rows if r['dasmNeededDecel'] > 0.) >= 100
  assert max(r['dasmRangeAgeMs'] for r in rows) >= 1900 and max(r['dasmSpeedAgeMs'] for r in rows) >= 900
  # the cap's exits and the coast's exits that were reached, as logged
  causes = {r['lastExitCause'] for r in rows}
  assert {'capToCoast', 'driverButton', 'driverGas', 'coastTriggerGoneToRestore', 'coastTriggerGoneToCap', 'restoreToCap'} <= causes, causes
  assert {'driverBrake', 'cruiseOff'} <= causes, causes   # phase 5


def test_param_off_disables(runs):
  """With the kill file present nothing is gathered or computed; only the gate result is logged."""
  _, out = runs["param_off"]
  for _, lpsp in out:
    _, _, _, sh = _plan_sp_dict_and_bytes(lpsp)
    assert sh['enabled'] is False and sh['state'] == 'disabled' and sh['reason'] == 'paramOff'
    assert sh['intendedPress'] == 'none' and sh['plannedTaps'] == 0
    assert sh['vEgo'] == 0.0 and sh.get('leadOne', {}).get('present', False) is False   # inputs were never read


def test_faulting_shadow_is_contained(runs):
  planner, out = runs["faulting"]
  assert planner.ram_shadow.error_count == N_CYCLES
  _, _, _, sh = _plan_sp_dict_and_bytes(out[-1][1])
  assert sh['errorCount'] == N_CYCLES
  assert sh['lastError'].startswith("RuntimeError: injected shadow fault")
  assert sh['state'] == 'disabled' and sh['reason'] == 'error'


def test_faulting_logging_block_keeps_the_decision_data(runs):
  """The v0.3 logging fields are written under their own guard: a fault there is counted with a "log: " prefix and
  the state, reason, target and tap stream of every row are what the healthy run logged."""
  planner, out = runs["log_faulting"]
  assert planner.ram_shadow.error_count == N_CYCLES
  new_fields = None
  for i, ((_, sp_a), (_, sp_b)) in enumerate(zip(runs["active"][1], out, strict=True)):
    _, _, _, a = _plan_sp_dict_and_bytes(sp_a)
    _, _, _, b = _plan_sp_dict_and_bytes(sp_b)
    assert b['lastError'].startswith("log: RuntimeError: injected logging fault") and b['errorCount'] == i + 1
    differ = {k for k in a if a[k] != b[k]} - {'monoTime', 'computeTimeUs', 'errorCount', 'lastError'}
    new_fields = differ if new_fields is None else new_fields | differ
    assert b['state'] == a['state'] and b['reason'] == a['reason'], i
  # only v0.3 and v0.4 logging fields may differ, and the version pair is not among them (it has its own guard)
  ordinals = {f.name: n for n, f in enumerate(custom.RamShadowLog.schema.node.struct.fields)}
  assert new_fields and all(ordinals[k] >= 94 for k in new_fields), sorted(new_fields)
  _, _, _, last = _plan_sp_dict_and_bytes(out[-1][1])
  assert last['logicVersion'] == C.LOGIC_VERSION and last['episodeId'] == 0


@pytest.mark.parametrize("other", DISARMED_CONFIGS)
def test_longitudinal_plan_identical(runs, other):
  a = runs["active"][1]
  b = runs[other][1]
  assert len(a) == len(b) == N_CYCLES
  for i, ((lp_a, _), (lp_b, _)) in enumerate(zip(a, b, strict=False)):
    assert _plan_dict(lp_a) == _plan_dict(lp_b), f"longitudinalPlan differs at cycle {i} (active vs {other})"


@pytest.mark.parametrize("other", DISARMED_CONFIGS)
def test_longitudinal_plan_sp_identical_outside_shadow(runs, other):
  a = runs["active"][1]
  b = runs[other][1]
  for i, ((_, sp_a), (_, sp_b)) in enumerate(zip(a, b, strict=False)):
    va, da, ca, _ = _plan_sp_dict_and_bytes(sp_a)
    vb, db, cb, _ = _plan_sp_dict_and_bytes(sp_b)
    assert va == vb
    assert da == db, f"longitudinalPlanSP differs at cycle {i} (active vs {other})"
    assert ca == cb, f"canonical longitudinalPlanSP bytes differ at cycle {i} (active vs {other})"


def test_vtarget_and_source_match_sp_arbitration(runs):
  """The published vTarget/source are exactly the planner's own min() result, never the shadow's target."""
  planner, out = runs["active"]
  for _, lpsp in out:
    with log.Event.from_bytes(lpsp) as ev:
      sp = ev.longitudinalPlanSP
      sh = sp.ramShadow
      # with no SLA/SCC in the scenario the source is cruise and vTarget is the driver's set speed
      assert str(sp.longitudinalPlanSource) == 'cruise'
      assert abs(sp.vTarget - sh.vDriver) < 1e-3
      if sh.state in ('trafficCap', 'earlyCoast'):
        assert sh.vShadowTarget < sp.vTarget - 0.1   # the shadow wanted less, and the planner ignored it


@pytest.mark.parametrize("other", DISARMED_CONFIGS)
def test_icbm_outputs_identical(runs, other):
  ta = _icbm_trace([sp for _, sp in runs["active"][1]])
  tb = _icbm_trace([sp for _, sp in runs[other][1]])
  assert ta == tb


def test_disarmed_live_cap_leaves_no_trace(runs):
  """Disarmed at start, in every configuration and with an arming file appearing mid-run: the event list is what the
  planner publishes without the feature (the live cap's event name never appears), every live field of ramShadow is
  at its default, and the run with the file appearing is the active run row for row, wall-clock fields aside."""
  live_fields = [f for f in custom.RamShadowLog.schema.fieldnames if f.startswith("live")]
  assert len(live_fields) == 36
  for cfg, (_, out) in runs.items():
    for i, (_, lpsp) in enumerate(out):
      with log.Event.from_bytes(lpsp) as ev:
        assert all(str(e.name) != "ramLiveCapOff" for e in ev.longitudinalPlanSP.events), (cfg, i)
        rs = ev.longitudinalPlanSP.ramShadow
        assert not any(getattr(rs, f) for f in live_fields), (cfg, i)
  wall = {'monoTime', 'computeTimeUs'}
  for i, ((_, a), (_, b)) in enumerate(zip(runs["active"][1], runs["arm_file_mid_run"][1], strict=True)):
    sa, sb = _plan_sp_dict_and_bytes(a)[3], _plan_sp_dict_and_bytes(b)[3]
    assert {k: v for k, v in sa.items() if k not in wall} == {k: v for k, v in sb.items() if k not in wall}, i


def test_dasm_tap_changes_no_older_field(runs):
  """Design 4.5 item 3. The tap is log only: every field of ramShadow that existed before it (ordinals 0 to 165: the
  decision, the tap stream, every older log field, the live cap's fields) is the same row for row whether the tap is
  running on its feed, absent, or handing back junk, wall-clock fields aside. With the tap raising, the same holds
  apart from the three counted faults in errorCount and lastError. In each of those runs the dasm fields are what
  that run should log."""
  names = list(custom.RamShadowLog.schema.fieldnames)
  dasm = [n for n in names if n.startswith("dasm")]
  assert len(dasm) == 10 and names.index(dasm[0]) == 166 and names[-10:] == dasm
  wall = {'monoTime', 'computeTimeUs'}

  def older(sh, drop=()):
    return {k: v for k, v in sh.items() if k not in wall and k not in dasm and k not in drop}

  rows = {cfg: [_plan_sp_dict_and_bytes(sp)[3] for _, sp in runs[cfg][1]] for cfg in ("active",) + tuple(DASM_MODE)}
  for i, a in enumerate(rows["active"]):
    assert older(a) == older(rows["dasm_off"][i]), i
    assert older(a) == older(rows["dasm_garbage"][i]), i
    assert older(a, ('errorCount', 'lastError')) == older(rows["dasm_raising"][i], ('errorCount', 'lastError')), i
    assert a['errorCount'] == 0 and a['lastError'] == ''
  assert all(not any(r[n] for n in dasm) for r in rows["dasm_off"])
  assert runs["dasm_off"][0].ram_shadow._dasm is None
  # raising: three counted faults, then the tap is dropped for the drive and the state says so on every row
  rs = runs["dasm_raising"][0].ram_shadow
  assert rs.error_count == C.DASM_ERROR_LIMIT == 3 and rs._dasm is None and rs.last_error.startswith("dasm: RuntimeError: injected tap fault")
  assert [r['errorCount'] for r in rows["dasm_raising"][:4]] == [1, 2, 3, 3] and rows["dasm_raising"][-1]['errorCount'] == 3
  assert all(r['dasmTapState'] == 3 and r['dasmRangeM'] == 0 and r['dasmNeededDecel'] == 0. for r in rows["dasm_raising"])
  # junk: nothing raised, every value landed inside its type, and the junk did reach the log
  assert runs["dasm_garbage"][0].ram_shadow.error_count == 0
  assert len({r['dasmRangeM'] for r in rows["dasm_garbage"]}) >= 4 and len({r['dasmTapState'] for r in rows["dasm_garbage"]}) >= 3


def test_shadow_module_has_no_actuation_imports():
  """
  Static guard over the shadow package source (AST, not text): no import of anything that can build or send
  CAN or drive the car controller / ICBM, and no call to a publish/send method. Docstrings may mention them.
  """
  import ast
  pkg_dir = os.path.dirname(shadow_mod.__file__)
  banned_import_prefixes = ("opendbc.can", "opendbc.car.chrysler", "opendbc.car.interfaces", "opendbc.sunnypilot",
                            "openpilot.selfdrive.car", "openpilot.selfdrive.pandad", "openpilot.selfdrive.controls.controlsd",
                            "openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management",
                            "openpilot.sunnypilot.selfdrive.controls.controlsd_ext")
  banned_calls = ("send", "pub_sock", "PubMaster", "create_cruise_buttons", "make_can_msg")
  for fn in os.listdir(pkg_dir):
    if not fn.endswith(".py"):
      continue
    tree = ast.parse(open(os.path.join(pkg_dir, fn)).read(), filename=fn)
    for node in ast.walk(tree):
      if isinstance(node, ast.Import):
        for a in node.names:
          assert not a.name.startswith(banned_import_prefixes), f"{fn} imports {a.name}"
      elif isinstance(node, ast.ImportFrom) and node.module:
        assert not node.module.startswith(banned_import_prefixes), f"{fn} imports from {node.module}"
        for a in node.names:
          assert a.name not in banned_calls, f"{fn} imports {a.name}"
      elif isinstance(node, ast.Call):
        f = node.func
        name = f.attr if isinstance(f, ast.Attribute) else (f.id if isinstance(f, ast.Name) else None)
        assert name not in banned_calls, f"{fn} calls {name}()"


def test_update_targets_unmodified_by_shadow():
  """update_targets never sees the shadow: its source has no reference to ram_shadow."""
  import inspect
  from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
  src = inspect.getsource(LongitudinalPlannerSP.update_targets)
  assert "ram_shadow" not in src and "shadow" not in src.lower()
