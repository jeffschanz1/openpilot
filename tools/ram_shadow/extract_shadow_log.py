#!/usr/bin/env python3
"""
Extract the Ram shadow log (longitudinalPlanSP.ramShadow) from rlogs or qlogs into one CSV.

  # on the device: /usr/local/venv/bin/python3 (the system python3 has no pycapnp)
  python3 tools/ram_shadow/extract_shadow_log.py -o day1.csv /data/media/0/realdata/ROUTE--0/qlog.zst ROUTE--1/qlog.zst
  python3 tools/ram_shadow/extract_shadow_log.py -o route.csv --with-can ROUTE--*/rlog.zst

Accepts .zst, .bz2 or raw files, in any order (rows are sorted by logMonoTime). rlogs give 20 Hz rows,
qlogs 2 Hz. --with-can also joins the DAS_4 follow-distance setting (ACC_DISTANCE_CONFIG_2, not available
in carState) and the raw dash set speed from the camera, decoded from the can stream with the Ram DT DBC.
Prints a short health summary: rows, enabled fraction, state histogram, errorCount, computeTimeUs.

Reads files only. Needs pycapnp (and zstandard for .zst); no native build.
"""
import argparse
import collections
import csv
import os
import statistics
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO_ROOT)

from openpilot.tools.ram_shadow.shadow_csv import iter_events, flatten, shadow_from_event, COLUMNS

DAS_4_ADDR = 0xE8   # Ram DT
CRUISE_BUTTONS_ADDR = 0xB1


def _das4_fields(dat: bytes):
  """
  Minimal DAS_4 decode for Ram DT, from opendbc _stellantis_common.dbc (big-endian signals):
  ACC_SET_SPEED_KPH 15|8@0+ -> byte 1, ACC_SET_SPEED_MPH 23|8@0+ -> byte 2,
  ACC_STATE 38|3@0+ -> byte 4 bits 4..6, ACC_DISTANCE_CONFIG_2 41|2@0+ -> byte 5 bits 0..1.
  Returns (set_kph, set_mph, acc_state, distance_config_2) or None if the frame is short.
  """
  if len(dat) < 8:
    return None
  return dat[1], dat[2], (dat[4] >> 4) & 0x7, dat[5] & 0x3


def extract(paths, out_csv, with_can=False):
  rows = []
  t0 = None
  can_state = {"das4_set_kph": "", "das4_set_mph": "", "das4_acc_state": "", "das4_dist": ""}
  health = collections.Counter()
  compute = []
  dasm_us = []
  for path in paths:
    for ev in iter_events(path, health):
      which = ev.which()
      if which == "initData":
        # Schema caveat: ramShadow is field @8 of this fork's LongitudinalPlanSP. A log from another branch
        # that later defines its own @8 would decode here as garbage, so record what produced the log.
        try:
          health["branch:" + str(ev.initData.gitBranch)] += 1
          health["commit:" + str(ev.initData.gitCommit)[:12]] += 1
        except Exception:
          pass
        continue
      if with_can and which == "can":
        for c in ev.can:
          if c.address == DAS_4_ADDR and c.src == 2:
            f = _das4_fields(bytes(c.dat))
            if f:
              (can_state["das4_set_kph"], can_state["das4_set_mph"],
               can_state["das4_acc_state"], can_state["das4_dist"]) = f
        continue
      rs = shadow_from_event(ev)
      if rs is None:
        continue
      if t0 is None or ev.logMonoTime < t0:
        t0 = ev.logMonoTime
      row = flatten(rs, ev.logMonoTime, 0)
      row.update(can_state)
      row["file"] = os.path.basename(os.path.dirname(path)) or path
      rows.append(row)
      health["rows"] += 1
      health["enabled"] += int(row["enabled"]) if row["enabled"] != "" else 0
      health["state:" + row["state"]] += 1
      health["errorCount_max"] = max(health["errorCount_max"], int(row["errorCount"] or 0))
      health["press_cycles"] += row["intendedPress"] != "none"
      health[f"logicVersion:{row['logicVersion']}"] += 1          # 0 = a v0.1 or v0.2 log: the v0.3 columns are absent, not zero
      if str(row["logicVersion"]) != "0":
        health[f"constantsCrc:{int(row['constantsCrc']):08x}"] += 1
      health["inputsClamped_max"] = max(health["inputsClamped_max"], int(row["inputsClamped"] or 0))
      if row["computeTimeUs"]:
        compute.append(int(row["computeTimeUs"]))
      health[f"dasmTapState:{row.get('dasmTapState', 0) or 0}"] += 1   # 0 off or an older log, 1 running, 2 no socket, 3 errors, 4 over budget
      if int(row.get("dasmFlags", 0) or 0) & 64:    # review N5: the tap counted a fault on this row and runs on
        health["dasmTapFaultRows"] += 1
      if str(row.get("dasmTapState", "")) == "1":
        dasm_us.append(int(row["dasmTapUs"] or 0))
        health["dasmTapDropped_last"] = int(row["dasmTapDropped"] or 0)
  rows.sort(key=lambda r: r["logMonoTime"])
  for r in rows:
    r["t_s"] = f"{(r['logMonoTime'] - (t0 or 0)) / 1e9:.3f}"
  cols = COLUMNS + ["das4_set_kph", "das4_set_mph", "das4_acc_state", "das4_dist", "file"]
  with open(out_csv, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=cols)
    w.writeheader()
    w.writerows(rows)
  if compute:
    health["computeTimeUs_median"] = int(statistics.median(compute))
    health["computeTimeUs_max"] = max(compute)
  if dasm_us:                                    # the DASM tap's own cost (rlog rows; the qlog has every tenth)
    dasm_us.sort()
    health["dasmTapUs_median"] = dasm_us[len(dasm_us) // 2]
    health["dasmTapUs_p99"] = dasm_us[int(0.99 * (len(dasm_us) - 1))]
    health["dasmTapUs_max"] = dasm_us[-1]
  return health


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("logs", nargs="+")
  ap.add_argument("-o", "--out", default="ram_shadow.csv")
  ap.add_argument("--with-can", action="store_true", help="also decode DAS_4 set speed / follow distance from the can stream")
  args = ap.parse_args()
  health = extract(args.logs, args.out, args.with_can)
  if health["rows"] == 0:
    print("no ramShadow rows found: is this a log from the ram-shadow branch, and is longitudinalPlanSP present?")
    sys.exit(1)
  for k in sorted(health):
    print(f"{k}: {health[k]}")
  branches = [k[len("branch:"):] for k in health if k.startswith("branch:")]
  if branches and not any("ram-shadow" in b for b in branches):
    msg = f"WARNING: log was written by branch {branches}; ramShadow (LongitudinalPlanSP @8) is only meaningful"
    print(msg + " for ram-shadow branches and may be mis-decoded here")
  for what in ("logicVersion", "constantsCrc"):
    seen = sorted(k for k in health if k.startswith(what + ":"))
    if len(seen) > 1:
      print(f"WARNING: more than one {what} in these logs: {seen}")
  frac = health["enabled"] / max(1, health["rows"])
  print(f"enabled fraction: {frac:.3f}")
  print(f"wrote {args.out}")


if __name__ == "__main__":
  main()
