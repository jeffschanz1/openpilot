"""
End-to-end check of the two offline tools on a synthetic rlog written from the planner harness:
tools/ram_shadow/extract_shadow_log.py (reads ramShadow rows) and tools/ram_shadow/replay_shadow.py
(re-runs the shadow over the logged inputs). Also proves the log is readable with the stock reader path.
"""
import collections
import csv
import os
import struct

import capnp
import pytest
import zstandard

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H
from cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.tools.ram_shadow.extract_shadow_log import extract
from openpilot.tools.ram_shadow.replay_shadow import replay
from openpilot.tools.ram_shadow.shadow_csv import iter_events, read_log_bytes


def _write_synthetic_rlog(path, n_cycles=200, model_last=False):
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
    # model_last writes modelV2 after the other inputs of its cycle: plannerd runs on modelV2 with everything that
    # arrived before it, and the replay tool steps on modelV2 the same way. In dict order (modelV2 before
    # selfdriveStateSP) the replay sees each button event one cycle late, which matters to the roundtrip test now
    # that the scenario's press falls inside its 200 cycles (v0.3). The framing tests keep the dict order.
    for s, e in (sorted(msgs.items(), key=lambda kv: kv[0] == 'modelV2') if model_last else msgs.items()):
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
  return planner, raw


def test_extract_and_replay_roundtrip(tmp_path):
  rlog = str(tmp_path / "rlog.zst")
  planner, _ = _write_synthetic_rlog(rlog, 200, model_last=True)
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
  # v0.2 columns are carried and the enum renders as its name (review finding 6)
  from openpilot.tools.ram_shadow.shadow_csv import COLUMNS
  for col in ("triggerHeldS", "closingThreshold", "rawTrigger"):
    assert col in COLUMNS and col in rows[0], col
  assert {r["rawTrigger"] for r in rows} <= {"none", "coastClosing", "coastLeadDecel", "coastPredicted", "coastCutIn"}, \
    {r["rawTrigger"] for r in rows}
  # v0.3 logging columns are carried, enums render as names, counters as integers
  for col in ("logicVersion", "constantsCrc", "episodeId", "lastExitCause", "vLeadCap", "capHoldActive", "tapRunCount",
              "coastGateMask", "tPolicyNs", "gapRef", "cutInHeldS"):
    assert col in COLUMNS and col in rows[0], col
  assert {r["logicVersion"] for r in rows} == {str(C.LOGIC_VERSION)}
  # v0.4 columns
  for col in ("capEntryHeldS", "offsetDiscardCount"):
    assert col in COLUMNS and col in rows[0], col
  assert max(float(r["capEntryHeldS"]) for r in rows) >= C.CAP_ENTER_PERSIST_S and int(rows[-1]["offsetDiscardCount"]) >= 1
  assert "driverButton" in {r["lastExitCause"] for r in rows} and int(rows[-1]["tapRunCount"]) >= 1
  assert int(rows[-1]["episodeId"]) >= 2 and {r["inputsClamped"] for r in rows} == {"0"}
  assert health[f"logicVersion:{C.LOGIC_VERSION}"] == 200 and health["inputsClamped_max"] == 0
  assert "coastLeadDecel" in {r["rawTrigger"] for r in rows} or "coastClosing" in {r["rawTrigger"] for r in rows}
  assert all(float(r["closingThreshold"]) >= 0. and float(r["triggerHeldS"]) >= 0. for r in rows)

  out2 = str(tmp_path / "replay.csv")
  stats = replay([rlog], force_platform=False, out_csv=out2)   # gate taken from the logged carParams
  assert stats["rows"] == 200
  assert stats["last_error"] == ""
  assert stats["fingerprint:RAM_1500_5TH_GEN"] == 1
  rrows = list(csv.DictReader(open(out2)))
  # the replayed decisions match the on-device ones cycle for cycle (same inputs, same code)
  mism = sum(1 for a, b in zip(rows, rrows, strict=False) if a["state"] != b["state"] or a["shadowTargetMph"] != b["shadowTargetMph"])
  assert mism == 0, f"{mism} cycles differ between logged and replayed shadow"


def test_flatten_keeps_a_row_with_an_enum_value_this_schema_does_not_know():
  """v0.3 review finding 3: a reader built from an older schema raises on str() of an enumerant added later
  (pycapnp: "Member was null"). The CSV row is kept and carries the raw number instead."""
  from openpilot.tools.ram_shadow import shadow_csv

  class Unknown:
    raw = 37

    def __str__(self):
      raise RuntimeError("Member was null.")

  class Known:
    raw = 12

    def __str__(self):
      return "coastLeadDecel"

  assert shadow_csv._enum(Unknown()) == "37"
  assert shadow_csv._enum(Known()) == "coastLeadDecel"
  from cereal import custom
  rs = custom.RamShadowLog.new_message()
  rs.reason = "coastCutIn"
  rs.rawTrigger = "capHold"
  row = shadow_csv.flatten(rs.as_reader(), 0)
  assert row["reason"] == "coastCutIn" and row["rawTrigger"] == "capHold" and row["lastExitCause"] == "none"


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


def _message_boundaries(raw: bytes) -> list[int]:
  """Byte offset of the end of every complete capnp message in a stream (segment table: u32 count-1, u32 sizes,
  padded to 8 bytes, then the segments). Independent oracle for how many events a cut prefix still holds."""
  ends, off = [], 0
  while off + 4 <= len(raw):
    nseg = struct.unpack_from("<I", raw, off)[0] + 1
    hdr = 4 + 4 * nseg
    hdr += hdr % 8
    if off + hdr > len(raw):
      break
    body = 8 * sum(struct.unpack_from(f"<{nseg}I", raw, off + 4))
    off += hdr + body
    if off > len(raw):
      break
    ends.append(off)
  return ends


def _write_zst(path, data):
  with open(path, "wb") as f:
    f.write(zstandard.ZstdCompressor().compress(data))


def test_truncated_final_segment_ends_iteration_cleanly(tmp_path):
  """The last segment of every drive is cut mid-message. Every complete event before the cut must still be read,
  the file's iteration must end instead of raising, and both tools must finish and report the truncation."""
  full = str(tmp_path / "full.zst")
  _, raw = _write_synthetic_rlog(full, 60)
  ends = _message_boundaries(raw)
  assert ends[-1] == len(raw) and len(ends) == sum(1 for _ in iter_events(full))

  k = len(ends) - 7                       # cut inside the message that follows ends[k]; k+1 complete messages remain
  cuts = {
    "mid_body": ends[k] + (ends[k + 1] - ends[k]) // 2,
    "one_byte_short": ends[k + 1] - 1,
    "partial_header_3_bytes": ends[k] + 3,
    "header_only_8_bytes": ends[k] + 8,
  }
  for name, cut in cuts.items():
    p = str(tmp_path / f"{name}.zst")
    _write_zst(p, raw[:cut])
    stats = collections.Counter()
    got = [ev.logMonoTime for ev in iter_events(p, stats)]
    assert len(got) == k + 1, (name, len(got), k + 1)
    assert stats["truncated_files"] == 1, name

  # both tools run to completion on a truncated file and say so
  p = str(tmp_path / "mid_body.zst")
  n_plan_sp = sum(1 for ev in iter_events(p) if ev.which() == "longitudinalPlanSP")
  health = extract([p], str(tmp_path / "e.csv"))
  assert health["truncated_files"] == 1 and health["rows"] == n_plan_sp > 0
  stats = replay([p], force_platform=False, out_csv=str(tmp_path / "r.csv"))
  assert stats["truncated_files"] == 1 and stats["rows"] > 0 and stats["last_error"] == ""

  # a truncated file in the middle of a list does not stop the following files
  health = extract([p, full], str(tmp_path / "e2.csv"))
  assert health["truncated_files"] == 1 and health["rows"] == n_plan_sp + 60


def test_corrupt_tail_is_not_mistaken_for_truncation(tmp_path):
  full = str(tmp_path / "full.zst")
  _, raw = _write_synthetic_rlog(full, 20)
  p = str(tmp_path / "junk.zst")
  _write_zst(p, raw + b"\xff" * 16)
  with pytest.raises(capnp.KjException, match="corrupt capnp data after"):
    list(iter_events(p))


def test_mid_file_framing_corruption_raises_instead_of_truncating(tmp_path):
  """Review finding: a damaged segment-size or segment-count word mid-file produces the same capnp wording as a tail
  cut. The reader must re-parse the framing and refuse to call it truncation when most of the file is still there."""
  full = str(tmp_path / "full.zst")
  _, raw = _write_synthetic_rlog(full, 50)
  ends = _message_boundaries(raw)
  off = ends[9]                                   # start of message 10
  # (a damaged segment-COUNT word that happens to yield a plausible claimed size larger than the bytes left is
  # indistinguishable from a cut by framing alone and is not tested here)
  for name, word_off, value in (
    ("size_huge", off + 4, 0x7FFFFFF0),
    ("size_plus3", off + 4, struct.unpack_from("<I", raw, off + 4)[0] + 3),
    ("size_zero", off + 4, 0),
  ):
    bad = bytearray(raw)
    struct.pack_into("<I", bad, word_off, value)
    p = str(tmp_path / f"{name}.zst")
    _write_zst(p, bytes(bad))
    stats = collections.Counter()
    with pytest.raises(capnp.KjException, match="corrupt capnp"):
      list(iter_events(p, stats))
    assert stats["truncated_files"] == 0, name
  # a message whose claimed size runs just past the end of the file is indistinguishable from a cut and is accepted
  stats = collections.Counter()
  p = str(tmp_path / "tail.zst")
  _write_zst(p, raw[: ends[-1] - 40])
  n = sum(1 for _ in iter_events(p, stats))
  assert n == len(ends) - 1 and stats["truncated_files"] == 1 and stats["truncated_bytes"] > 0


def test_truncated_zstd_frame_is_tolerated(tmp_path):
  """Cut the compressed file itself (not just the payload): everything that decodes is used."""
  full = str(tmp_path / "full.zst")
  _, raw = _write_synthetic_rlog(full, 60)
  comp = open(full, "rb").read()
  p = str(tmp_path / "cut.zst")
  with open(p, "wb") as f:
    f.write(comp[: len(comp) * 2 // 3])
  stats = collections.Counter()
  data = read_log_bytes(p, stats)
  assert 0 < len(data) < len(raw) and raw.startswith(data)
  n = sum(1 for _ in iter_events(p, stats))
  assert 0 < n < 60 * 10
  # zstandard hands back the partial frame without raising, so the cut surfaces as a capnp truncation; the
  # ZstdError branch in read_log_bytes is a fallback for versions that do raise. Either way it is reported once.
  assert stats["truncated_files"] + stats["truncated_zstd_files"] == 1


def test_predrive_check_reaches_every_path_and_reports_it(capsys):
  """v0.4 review finding 1: the parked pre-drive check has to run the cap, the coast, the restore, a cap entry after
  the entry wait and both log-only rawConditions bits, say so, and fail when one of them is not reached."""
  from openpilot.tools.ram_shadow import predrive_check as P
  assert P.main() == 0
  out = capsys.readouterr().out
  assert f"{H.N_CYCLES_FULL} synthetic cycles" in out and "RESULT: OK" in out
  cov = next(line for line in out.splitlines() if line.startswith("coverage:"))
  nums = [int(x) for x in __import__("re").findall(r"(?:=|on )(\d+)", cov)]
  assert len(nums) == 6 and all(n > 0 for n in nums), cov            # cap, coast, restore cycles, cap entries, bit 4, bit 5
  assert "errorCount=0" in out
  cov5 = next(line for line in out.splitlines() if line.startswith("coverage v0.5:"))
  nums5 = [int(x) for x in __import__("re").findall(r" (\d+)(?:,|$)", cov5)]
  assert len(nums5) == len(P.V05_PATHS) and all(n > 0 for n in nums5), cov5   # every v0.5 path was reached
  # the live cap section: what the next start would arm (nothing, on a machine with no arming file), and the armed
  # harness in memory with its frame counts, longest press and bridge step time
  arm = next(line for line in out.splitlines() if line.startswith("live cap: arming file"))
  assert "word=none" in arm and "DISARMED" in arm and "ran disarmed" in arm, arm
  har = next(line for line in out.splitlines() if line.startswith("live cap harness:"))
  assert "taps=14 frames=70 longest press 5 frames, 80 ms" in har and "bridge refusals=0 latch=0 gate removed=0" in har, har
  assert any(line.startswith("live cap bridge step us median=") for line in out.splitlines())

  # the judgement itself: everything reached is clean, each missing item is named
  full = {'trafficCap': 5, 'earlyCoast': 5, 'restore': 5, 'idle': 5}
  v05 = {key: 1 for key, _, _ in P.V05_PATHS}
  assert P.coverage_failures(full, 1, 1, 1, 1.0, v05) == []
  for missing in P.REQUIRED_STATES:
    fails = P.coverage_failures({k: v for k, v in full.items() if k != missing}, 1, 1, 1, 1.0, v05)
    assert len(fails) == 1 and missing in fails[0]
  assert "bit 4" in P.coverage_failures(full, 0, 1, 1, 1.0, v05)[0]
  assert "bit 5" in P.coverage_failures(full, 1, 0, 1, 1.0, v05)[0]
  assert "entry wait" in P.coverage_failures(full, 1, 1, 0, 1.0, v05)[0]
  # each v0.5 path that was not reached is named (v0.5: the blinker input and the rules that read it)
  for key, _, msg in P.V05_PATHS:
    assert P.coverage_failures(full, 1, 1, 1, 1.0, {k: v for k, v in v05.items() if k != key}) == [msg]
  # the first 400 cycles alone (what the check ran before v0.4's review) would fail: no cap and neither bit in them
  assert len(P.coverage_failures({'idle': 74, 'earlyCoast': 114, 'pausedOverride': 71, 'restore': 141}, 0, 0, 0, 1.0, v05)) == 4
