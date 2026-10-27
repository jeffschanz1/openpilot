"""
End-to-end check of the two offline tools on a synthetic rlog written from the planner harness:
tools/ram_shadow/extract_shadow_log.py (reads ramShadow rows) and tools/ram_shadow/replay_shadow.py
(re-runs the shadow over the logged inputs). Also proves the log is readable with the stock reader path.
"""
import csv
import os

import zstandard

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H
from cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.tools.ram_shadow.extract_shadow_log import extract
from openpilot.tools.ram_shadow.replay_shadow import replay


def _write_synthetic_rlog(path, n_cycles=200):
  CP, CP_SP = H.make_cp(), H.make_cp_sp()
  planner = LongitudinalPlanner(CP, CP_SP)
  scen = H.Scenario()
  sm = H.FakeSubMaster()
  chunks = []
  cp_ev = log.Event.new_message()
  cp_ev.logMonoTime = int(1e9)
  cp_ev.init('carParams')
  cp_ev.carParams.carFingerprint = "RAM_1500_5TH_GEN"
  chunks.append(cp_ev.to_bytes())
  for i in range(n_cycles):
    mono, msgs = scen.step(i)
    sm.frame = i
    for s, e in msgs.items():
      sm.set(s, e, mono)
      chunks.append(e.to_bytes())
    pm = H.FakePubMaster()
    planner.update(sm)
    planner.publish(sm, pm)
    for _, b in pm.sent:
      chunks.append(b)
  raw = b"".join(chunks)
  with open(path, "wb") as f:
    f.write(zstandard.ZstdCompressor().compress(raw))
  return planner


def test_extract_and_replay_roundtrip(tmp_path):
  rlog = str(tmp_path / "rlog.zst")
  planner = _write_synthetic_rlog(rlog, 200)
  assert planner.ram_shadow.error_count == 0

  out = str(tmp_path / "extract.csv")
  health = extract([rlog], out, with_can=False)
  assert health["rows"] == 200
  assert health["errorCount_max"] == 0
  rows = list(csv.DictReader(open(out)))
  assert len(rows) == 200
  assert {r["enabled"] for r in rows} == {"1"}
  states = {r["state"] for r in rows}
  assert {"trafficCap", "earlyCoast"} & states
  assert float(rows[-1]["vEgoMph"]) > 30
  assert rows[0]["t_s"] == "0.000"

  out2 = str(tmp_path / "replay.csv")
  stats = replay([rlog], force_platform=False, out_csv=out2)   # gate taken from the logged carParams
  assert stats["rows"] == 200
  assert stats["last_error"] == ""
  assert stats["fingerprint:RAM_1500_5TH_GEN"] == 1
  rrows = list(csv.DictReader(open(out2)))
  # the replayed decisions match the on-device ones cycle for cycle (same inputs, same code)
  mism = sum(1 for a, b in zip(rows, rrows, strict=False) if a["state"] != b["state"] or a["shadowTargetMph"] != b["shadowTargetMph"])
  assert mism == 0, f"{mism} cycles differ between logged and replayed shadow"


def test_extract_ignores_logs_without_shadow(tmp_path):
  p = str(tmp_path / "plain.zst")
  e = log.Event.new_message()
  e.logMonoTime = 5
  e.init('carState')
  with open(p, "wb") as f:
    f.write(zstandard.ZstdCompressor().compress(e.to_bytes()))
  health = extract([p], str(tmp_path / "o.csv"))
  assert health["rows"] == 0
  assert os.path.exists(str(tmp_path / "o.csv"))
