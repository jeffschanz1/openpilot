#!/usr/bin/env python3
"""
Parked, on-device pre-drive check for the Ram shadow. Run over ssh before the first drive:

    cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 tools/ram_shadow/predrive_check.py

It imports the real planner stack (on the device: real msgq, Params, acados), confirms the running cereal
schema carries ramShadow, reports the kill-file state, drives LongitudinalPlanner through the 125 s synthetic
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

  CP, CP_SP = H.make_cp(), H.make_cp_sp()
  planner = LongitudinalPlanner(CP, CP_SP)
  if planner.ram_shadow is None:
    failures.append("controller construction failed (see cloudlog)")
    print("FAIL: planner.ram_shadow is None")
  else:
    rs = planner.ram_shadow
    print(f"controller: platform_ok={rs.platform_ok} param_on={rs.param_on} is_metric={rs.is_metric}")

  scen = H.Scenario()
  sm = H.FakeSubMaster()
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
