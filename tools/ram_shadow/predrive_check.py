#!/usr/bin/env python3
"""
Parked, on-device pre-drive check for the Ram shadow. Run over ssh before the first drive:

    cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 tools/ram_shadow/predrive_check.py

It imports the real planner stack (on the device: real msgq, Params, acados), confirms the running cereal
schema carries ramShadow, reports the kill-file state, drives LongitudinalPlanner through the 133 s synthetic
Ram scenario of the safety test (planner_harness.Scenario, all N_CYCLES_FULL cycles, no CAN, nothing
published to the car) and prints the shadow's errorCount, computeTimeUs, state histogram and coverage counts.

The scenario has to reach every path the shadow can take on the road: a traffic cap, an early coast, a restore,
a cap started after the v0.4 entry wait, and both log-only candidate bits of rawConditions (bit 4 lead speed drop,
bit 5 tight gap), and the v0.5 paths listed in V05_PATHS below. Until v0.4 review finding 1 the check ran the first 400 cycles only, which under the v0.4 entry
wait hold no cap and neither bit, so a fault in those lines on the device's Python would have gone unseen. Exit
code 0 means all checks passed. Nothing here touches the car. About 4 s on a laptop.
"""
import collections
import os
import statistics
import sys
import time

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO_ROOT)

RAW_SPEED_DROP, RAW_TIGHT_GAP = 1 << 4, 1 << 5     # rawConditions bits 4 and 5 (log only, cereal/custom.capnp @103)
RAW_CUTIN_BLINKER, RAW_CAP_BLINKER = 1 << 6, 1 << 7   # rawConditions bits 6 and 7 (v0.5, log only)
MB_OPEN_WAIT = 1 << 7                                 # moveBlockMask bit 7 (v0.5, log only)
REQUIRED_STATES = ('trafficCap', 'earlyCoast', 'restore')
# v0.5 paths the scenario must reach: (key of the counts dict, what it counts, message when it was never reached)
V05_PATHS = (
  ("blinker_rows", "blinkerOn rows", "blinkerOn never set on the synthetic scenario (the blinker input is not read)"),
  ("cutin_blinker_rows", "rawConditions bit 6 rows",
   "rawConditions bit 6 (range collapse held back by the blinker, v0.5) never set on the synthetic scenario"),
  ("cap_blinker_rows", "rawConditions bit 7 rows",
   "rawConditions bit 7 (cap start held back by the blinker, v0.5) never set on the synthetic scenario"),
  ("cap_entries_after_blinker", "cap entries on the row after bit 7",
   "no traffic cap started on the cycle the blinker hold ended (v0.5)"),
  ("open_wait_rows", "moveBlockMask bit 7 rows",
   "moveBlockMask bit 7 (upward move let past the reversal wait by the opening rule, v0.5) never set on the synthetic scenario"),
)


def coverage_failures(states, speed_drop_rows, tight_gap_rows, cap_entries_after_wait, entry_wait_s, v05):
  """What the synthetic scenario failed to exercise, as a list of messages (empty when everything was reached).
  v05: counts by the keys of V05_PATHS. Only meaningful with the shadow switched on (no kill file, param on)."""
  out = [f"shadow never reached {s} on the synthetic scenario" for s in REQUIRED_STATES if not states.get(s)]
  if not speed_drop_rows:
    out.append("rawConditions bit 4 (lead speed drop, log only) never set on the synthetic scenario")
  if not tight_gap_rows:
    out.append("rawConditions bit 5 (tight gap, log only) never set on the synthetic scenario")
  if not cap_entries_after_wait:
    out.append(f"no traffic cap started with the {entry_wait_s:.1f} s entry wait met (capEntryHeldS)")
  out += [msg for key, _, msg in V05_PATHS if not v05.get(key)]
  return out


def live_cap_section(planner) -> list:
  """Live traffic cap (docs/live_cap_design.md sections 13 item 13 and 14). Prints what the next start would arm, and
  runs the real controller core, bridge core and frame gate in memory against the small world of tests/live_sim.py
  (a cap behind a slower lead, then the restore): frame counts, the longest press, and the bridge's step time on this
  machine. Nothing is published and nothing can reach the car from here. Returns the failures."""
  failures = []
  try:
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_arming import read_arm_word
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests.live_sim import World, Lead
    word = read_arm_word(L.ARM_FILE)
    name = {v: k for k, v in L.ARM_WORDS.items()}.get(word, "none")
    live = getattr(planner.ram_shadow, "live", None) if planner.ram_shadow is not None else None
    print(f"live cap: arming file {L.ARM_FILE} word={name} -> the next start of plannerd and card is "
          f"{'ARMED (' + name + ')' if word else 'DISARMED'}; this check's planner ran {'armed' if live is not None else 'disarmed'}")
    w = World(v_mph=62., dash=70, lead=Lead(40., 60.))
    step_us = []
    real_step = w.bridge.step

    def timed(s):
      t = time.perf_counter()
      r = real_step(s)
      step_us.append((time.perf_counter() - t) * 1e6)
      return r

    w.bridge.step = timed
    w.run(30.)
    w.lead = None
    w.run(40.)
    taps = w.taps()
    worst_n = max((n for _, _, n, _ in taps), default=0)
    worst_ms = max(((t1 - t0) * 1000. for t0, _, _, t1 in taps), default=0.)
    print(f"live cap harness: taps={len(taps)} frames={len(w.frames)} longest press {worst_n} frames, {worst_ms:.0f} ms "
          f"(limits {L.BR_FRAMES_PER_TAP}, {L.BR_TAP_MAX_S * 1000:.0f}); requests={w.core.n_req} confirmed={w.core.n_conf} "
          f"missed={w.core.n_miss} bridge refusals={w.bridge.refusals} latch={w.bridge.latch} gate removed={w.bridge.gate.removed_frames}")
    p99 = sorted(step_us)[int(0.99 * (len(step_us) - 1))]
    print(f"live cap bridge step us median={statistics.median(step_us):.0f} p99={p99:.0f} max={max(step_us):.0f} over "
          f"{len(step_us)} steps (card runs one every 10000; BridgeCore.step only, not the carState reads of the real hook)")
    if not taps or w.dash != 70:
      failures.append("live cap harness: the cap and restore scenario did not run to the end")
    if worst_n > L.BR_FRAMES_PER_TAP or worst_ms > L.BR_TAP_MAX_S * 1000. + 1e-6:
      failures.append(f"live cap harness: a press of {worst_n} frames, {worst_ms:.0f} ms")
    if w.bridge.refusals or w.bridge.latch or w.bridge.gate.latched or w.core.hard_latch or w.core.n_miss:
      failures.append("live cap harness: a refusal, a latch or a missed tap in the clean scenario")
    # judged on the 99th percentile (review nit N6): one garbage-collection pause on the comma must not fail a check
    if p99 > 2000.:
      failures.append(f"live cap bridge step p99 {p99:.0f} us is too slow for card's 10 ms step")
  except Exception as e:
    failures.append(f"live cap section raised {type(e).__name__}: {e}")
  return failures


def real_can_subscriber(planner):
  """Whether the real `can` subscriber opened, without holding it. The controller asks for it once, when it is built
  (dasm_tap._real_asked: msgq has 15 reader slots per queue, none is ever given back, and the 16th subscriber evicts
  all the others). This check takes that one tap's answer and lets its socket go at once, before the synthetic drive.
  It never opens a second subscriber. Returns "opened", "no socket", or "not asked" (shadow off, or the device is
  onroad: see main)."""
  try:
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import dasm_tap as D
    rs = getattr(planner, "ram_shadow", None)
    tap = getattr(rs, "_dasm", None)
    if tap is None:
      return "not asked"
    opened = tap.sample.state == D.TS_RUNNING
    tap.close()
    rs._dasm = None
    return "opened" if opened else "no socket"
  except Exception as e:
    return f"error {type(e).__name__}: {e}"


def dasm_report(tap_rows, events, stubs, real="not asked") -> list:
  """The DASM tap (docs/dasm_logging_design.md, log only). tap_rows: (dasmTapState, dasmFlags, dasmTapUs, dasmRangeAgeMs,
  dasmSpeedAgeMs) per cycle of the synthetic drive, in which the tap read a `can` feed of the truck's shape (five
  messages of about sixty frames per cycle) through its real decode on this machine. Prints the cost per planner
  cycle and gates on it: the check fails when the median is above the budget the tap itself enforces on the road
  (DASM_BUDGET_MEDIAN_US). Then the worst case, ten messages all decoded, and whether the real `can` subscriber
  opened when the controller was built (real, from real_can_subscriber). Nothing is published and nothing can reach
  the car from here. Returns the failures."""
  failures = []
  try:
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import dasm_tap as D
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H
    states = collections.Counter(r[0] for r in tap_rows)
    us = sorted(r[2] for r in tap_rows if r[0] == D.TS_RUNNING)
    if not us:
      print(f"dasm tap: not running on the synthetic drive (states {dict(states)})")
      return ["dasm tap: never ran on the synthetic drive"]
    med, p99 = us[len(us) // 2], us[int(0.99 * (len(us) - 1))]
    both = sum(1 for r in tap_rows if r[1] & (D.FL_DAS4_NEW | D.FL_DAS5_NEW))
    fresh = sum(1 for r in tap_rows if r[3] < 100 and r[4] < 100)
    print(f"dasm tap: states={dict(states)} cost per cycle us median={med} p99={p99} max={us[-1]} over {len(us)} cycles "
          f"(budget: median {C.DASM_BUDGET_MEDIAN_US}); messages decoded per cycle mean={sum(events) / max(1, len(events)):.2f} "
          f"max={max(events)}; rows with a new frame {both}, with both ages under 100 ms {fresh}")
    if med > C.DASM_BUDGET_MEDIAN_US:
      failures.append(f"dasm tap median cost {med} us per cycle is above its budget of {C.DASM_BUDGET_MEDIAN_US} us")
    if states.get(D.TS_RUNNING, 0) != len(tap_rows):
      failures.append(f"dasm tap did not stay running on the synthetic drive: {dict(states)}")
    if both < 0.9 * len(tap_rows) or fresh < 0.9 * len(tap_rows):
      failures.append("dasm tap: the frames of the synthetic feed were not read on most cycles")
    # review N5: a fault the tap counted shows as flag bit 6 on its row. The synthetic feed holds exactly two messages
    # that are no `can` event, in two different cycles
    fault_rows = sum(1 for r in tap_rows if r[1] & D.FL_FAULT)
    print(f"dasm tap: rows with a counted fault (dasmFlags bit 6) {fault_rows} (the synthetic feed injects 2)")
    if fault_rows != 2:
      failures.append(f"dasm tap: {fault_rows} fault rows on the synthetic drive, the feed injects exactly 2")
    # worst case: every one of the ten kept messages decoded (each holds both frame headers, cut short, so none is usable)
    sock = H.FakeCanSock()
    tap = D.DasmTap(sock=sock, clock=lambda: 0)
    msgs = [H.can_message(k, [(0x100 + j, bytes(8), 0) for j in range(58)] + [(H.DAS_4, bytes(3), 2), (H.DAS_5, bytes(1), 2)])
            for k in range(C.DASM_MAX_EVENTS)]
    worst = []
    for _ in range(200):
      sock.q.extend(msgs)
      worst.append(tap.poll().poll_us)
    worst.sort()
    print(f"dasm tap worst case ({C.DASM_MAX_EVENTS} messages decoded in one cycle) us median={worst[100]} max={worst[-1]} "
          f"(a call over {C.DASM_SLOW_POLL_US} counts toward switching the tap off)")
    if real == "not asked":
      print("dasm tap: the real `can` subscriber was not asked for (the device is onroad, or the shadow was off when "
            "the controller was built)")
    else:
      opened = real == "opened"
      print(f"dasm tap: the real `can` subscriber {'opens' if opened else 'does NOT open'} here ({real}; one reader "
            "slot of the `can` queue, let go at once)" + (" (expected: msgq is a stub on this machine)" if "msgq" in stubs else ""))
      if not opened and "msgq" not in stubs:
        failures.append("dasm tap: cannot open the `can` subscriber; on the road the dasm fields would stay empty (state 2)")
  except Exception as e:
    failures.append(f"dasm tap section raised {type(e).__name__}: {e}")
  return failures


def main() -> int:
  failures = []
  t0 = time.perf_counter()
  try:
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H
  except Exception as e:
    print(f"FAIL: cannot import the test harness: {type(e).__name__}: {e}")
    return 2
  print(f"import stubs in use: {H.STUBS_INSTALLED or 'none (real native modules)'}")

  from cereal import log
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
  import openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner as lp_sp
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

  fields = list(log.Event.new_message().init("longitudinalPlanSP").schema.fields.keys())
  has_field = "ramShadow" in fields
  print(f"schema has longitudinalPlanSP.ramShadow: {has_field}")
  if not has_field:
    failures.append("running cereal schema lacks ramShadow (wrong branch or partial checkout)")
  print(f"RamShadowController importable: {lp_sp.RamShadowController is not None}")
  if lp_sp.RamShadowController is None:
    failures.append("shadow package failed to import; plannerd would run as stock")
  print(f"kill file {C.KILL_FILE}: {'PRESENT (shadow off)' if os.path.exists(C.KILL_FILE) else 'absent (shadow on)'}")

  # The controller opens its one real `can` subscriber when it is built. With the device onroad that would take a
  # reader slot of the live queue next to plannerd's and card's (review N2), so there the check does not ask at all.
  onroad = False
  try:
    from openpilot.common.params import Params
    onroad = bool(Params().get_bool("IsOnroad"))
  except Exception:
    onroad = False
  if onroad:
    try:
      from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import dasm_tap
      dasm_tap._real_asked = True
      print("device is ONROAD: the real `can` subscriber is not opened by this check")
    except Exception:
      pass
  CP, CP_SP = H.make_cp(), H.make_cp_sp()
  planner = LongitudinalPlanner(CP, CP_SP)
  real = real_can_subscriber(planner)
  if onroad:
    real = "not asked"
  if planner.ram_shadow is None:
    failures.append("controller construction failed (see cloudlog)")
    print("FAIL: planner.ram_shadow is None")
  else:
    rs = planner.ram_shadow
    print(f"controller: platform_ok={rs.platform_ok} param_on={rs.param_on} is_metric={rs.is_metric}")

  scen = H.Scenario()
  sm = H.FakeSubMaster()
  # the DASM tap reads a synthetic `can` feed of the truck's shape through its real decode, timed by its own stopwatch
  can_sock = H.attach_dasm(planner, "feed", filler=58, timed=True)
  tap_rows, tap_events = [], []
  states = collections.Counter()
  compute = []
  cycle_us = []
  n_cycles = H.N_CYCLES_FULL
  speed_drop_rows = tight_gap_rows = cap_entries = cap_entries_after_wait = 0
  v05 = collections.Counter()
  prev_state = None
  prev_raw = 0
  for i in range(n_cycles):
    mono, msgs = scen.step(i)
    H.feed_dasm(can_sock, scen, i, mono)
    sm.frame = i
    for s, e in msgs.items():
      sm.set(s, e, mono)
    pm = H.FakePubMaster()
    c0 = time.perf_counter()
    planner.update(sm)
    planner.publish(sm, pm)
    cycle_us.append((time.perf_counter() - c0) * 1e6)
    with log.Event.from_bytes(dict(pm.sent)['longitudinalPlanSP']) as ev:
      sh = ev.longitudinalPlanSP.ramShadow
      try:
        state = str(sh.state)
      except Exception:                    # an enumerant this checkout's schema does not know (v0.3 review nit 6)
        state = str(int(sh.state.raw))
      states[state] += 1
      raw = int(sh.rawConditions)
      speed_drop_rows += bool(raw & RAW_SPEED_DROP)
      tight_gap_rows += bool(raw & RAW_TIGHT_GAP)
      v05["blinker_rows"] += bool(sh.blinkerOn)
      v05["cutin_blinker_rows"] += bool(raw & RAW_CUTIN_BLINKER)
      v05["cap_blinker_rows"] += bool(raw & RAW_CAP_BLINKER)
      v05["cap_entries_after_blinker"] += bool(state == 'trafficCap' and prev_state != 'trafficCap' and prev_raw & RAW_CAP_BLINKER)
      v05["open_wait_rows"] += bool(int(sh.moveBlockMask) & MB_OPEN_WAIT)
      prev_raw = raw
      if state == 'trafficCap' and prev_state != 'trafficCap':
        cap_entries += 1
        cap_entries_after_wait += float(sh.capEntryHeldS) >= C.CAP_ENTER_PERSIST_S - 1e-6
      prev_state = state
      compute.append(int(sh.computeTimeUs))
      tap_rows.append((int(sh.dasmTapState), int(sh.dasmFlags), int(sh.dasmTapUs), int(sh.dasmRangeAgeMs), int(sh.dasmSpeedAgeMs)))
      tap_events.append(int(sh.dasmTapEvents))
      err = int(sh.errorCount)
      last = str(sh.lastError)
  print(f"{n_cycles} synthetic cycles: states={dict(states)}")
  print(f"coverage: trafficCap={states.get('trafficCap', 0)} earlyCoast={states.get('earlyCoast', 0)} "
        f"restore={states.get('restore', 0)} cycles; cap entries={cap_entries} ({cap_entries_after_wait} with the "
        f"{C.CAP_ENTER_PERSIST_S:.1f} s entry wait met); rawConditions bit 4 (speed drop) on {speed_drop_rows} rows, "
        f"bit 5 (tight gap) on {tight_gap_rows} rows")
  print("coverage v0.5: " + ", ".join(f"{what} {v05[key]}" for key, what, _ in V05_PATHS))
  print(f"shadow computeTimeUs median={statistics.median(compute):.0f} p99={sorted(compute)[int(0.99 * len(compute))]} max={max(compute)}")
  print(f"whole planner cycle us median={statistics.median(cycle_us):.0f} max={max(cycle_us):.0f} (budget 50000)")
  print(f"shadow errorCount={err} lastError={last!r} publish hook errors={planner.ram_shadow_publish_errors}")
  if err:
    failures.append(f"shadow raised {err} times: {last}")
  if planner.ram_shadow_publish_errors:
    failures.append(f"publish hook failed {planner.ram_shadow_publish_errors} times")
  if planner.ram_shadow is not None and planner.ram_shadow.param_on:
    failures.extend(coverage_failures(states, speed_drop_rows, tight_gap_rows, cap_entries_after_wait, C.CAP_ENTER_PERSIST_S,
                                      v05))
  elif planner.ram_shadow is not None:
    print("shadow is switched off (kill file or param): coverage of the scenario not judged")
  if max(compute) > 20000:
    failures.append(f"shadow compute max {max(compute)} us is too close to the 50 ms planner budget")

  if planner.ram_shadow is not None and planner.ram_shadow.param_on:
    failures.extend(dasm_report(tap_rows, tap_events, H.STUBS_INSTALLED, real))
  failures.extend(live_cap_section(planner))

  print(f"done in {time.perf_counter() - t0:.1f} s")
  if failures:
    print("RESULT: FAIL")
    for f in failures:
      print("  -", f)
    return 1
  print("RESULT: OK, safe to drive; then run extract_shadow_log.py on the first route's qlogs")
  return 0


if __name__ == "__main__":
  sys.exit(main())
