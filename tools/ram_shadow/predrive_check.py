#!/usr/bin/env python3
"""
Parked, on-device pre-drive check for the Ram shadow. Run over ssh before the first drive:

    cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 tools/ram_shadow/predrive_check.py

It imports the real planner stack (on the device: real msgq, Params, acados), confirms the running cereal
schema carries ramShadow, reports the kill-file state, drives LongitudinalPlanner through a 20 s synthetic
Ram scenario (400 cycles, no CAN, nothing published to the car) and prints the shadow's errorCount,
computeTimeUs and state histogram. Exit code 0 means all checks passed. Nothing here touches the car.
"""
import collections
import os
import statistics
import sys
import time

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO_ROOT)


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
  for i in range(400):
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
      compute.append(int(sh.computeTimeUs))
      err = int(sh.errorCount)
      last = str(sh.lastError)
  print(f"400 synthetic cycles: states={dict(states)}")
  print(f"shadow computeTimeUs median={statistics.median(compute):.0f} p99={sorted(compute)[395]} max={max(compute)}")
  print(f"whole planner cycle us median={statistics.median(cycle_us):.0f} max={max(cycle_us):.0f} (budget 50000)")
  print(f"shadow errorCount={err} lastError={last!r} publish hook errors={planner.ram_shadow_publish_errors}")
  if err:
    failures.append(f"shadow raised {err} times: {last}")
  if planner.ram_shadow_publish_errors:
    failures.append(f"publish hook failed {planner.ram_shadow_publish_errors} times")
  if planner.ram_shadow is not None and planner.ram_shadow.param_on and not ({'trafficCap', 'earlyCoast'} & set(states)):
    failures.append("shadow never left idle on the synthetic scenario")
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
