"""
v0.3 and v0.4 logging fields (custom.capnp RamShadowLog ordinals 92 and up).

Three things are checked: the schema change is append-only and both directions of old/new reading work (a
subprocess loads the v0.2 schema, the check the v0.2 review made by hand); the new fields are filled with what the
policy and the scheduler really did; and the bookkeeping behind them (episodes, exit causes, counters) behaves
across pauses, the kill switch and a clock reset. None of these fields is read by a decision, which
test_no_actuation_change.py covers together with a faulting logging block.
"""
import json
import os
import shutil
import subprocess
import sys

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H  # installs stubs if needed
from cereal import log, custom
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import target as T
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.shadow import constants_crc
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import ExitCause, Reason, ShadowInputs, ShadowPolicy, State
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests.sim import Sim, World, MPH
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.virtual_press import VirtualTapScheduler

V02_COMMIT = "ea8bc57"          # ram-shadow-v0.2: RamShadowLog fields 0 to 91
N_OLD_FIELDS = 92
V03_COMMIT = "998643906"        # ram-shadow-v0.3: RamShadowLog fields 0 to 126
N_V03_FIELDS = 127
V04_FIELDS = ["capEntryHeldS", "offsetDiscardCount"]  # appended by v0.4, in ordinal order from 127
V04_COMMIT = "f3abc32dc"        # ram-shadow-v0.4: RamShadowLog fields 0 to 128
N_V04_FIELDS = 129
V05_FIELDS = ["blinkerOn"]      # appended by v0.5, in ordinal order from 129
# appended by the live traffic cap (stage 0), in ordinal order from 130. No enumerant: every one is a number or a Bool
LIVE_FIELDS = [
  "liveLogicVersion", "liveArmed", "liveArmWord", "liveSessionId", "liveTapSeq", "liveTapDir", "liveTapPurpose",
  "liveTapDashMph", "liveState", "liveStopKind", "liveStopCause", "liveCapEnvMask", "liveRestoreEnvMask",
  "liveDashMph", "liveDMph", "liveChosenMph", "liveTMph", "livePolicyState", "livePolicyTargetMph",
  "liveTapsRequested", "liveTapsConfirmed", "liveTapsLate", "liveTapsMissed", "liveLastLatencyMs",
  "liveUnknownChanges", "liveBudgetUsed", "liveReversals", "liveBudgetStops", "liveLockoutLeftS", "liveLowNoCapS",
  "liveWatchdogNear", "liveWatchdogLead", "liveWatchdogCap", "liveMessage", "liveErrorCount", "liveTestStep",
]
# appended by the DASM tap (log only), in ordinal order from 166. No enumerant
DASM_FIELDS = ["dasmRangeM", "dasmTargetKph", "dasmFlags", "dasmRangeAgeMs", "dasmSpeedAgeMs", "dasmTapState",
               "dasmTapEvents", "dasmTapDropped", "dasmTapUs", "dasmNeededDecel"]
V05_COMMIT = "c0105441a"        # ram-shadow-v0.5: RamShadowLog fields 0 to 129
N_V05_FIELDS = 130
LIVE_COMMIT = "fbe536351"       # the live cap stage 0 build after its fix-up: fields 0 to 165
N_LIVE_FIELDS = 166
N_CYCLES = 400
PINNED_V05 = (50, 0x4AF3F349)
PINNED = (51, 0xFFEABC87)       # (LOGIC_VERSION, constants CRC). v0.5 was (50, 0x4AF3F349), v0.4 was (40, 0x2342F4FD), v0.3 with its review fixes (31, 0x0522BC68)


def _field_table(struct_schema):
  """name -> (ordinal, type, data offset) for every field of a struct schema: what the wire format depends on."""
  out = {}
  for i, f in enumerate(struct_schema.node.struct.fields):
    slot = f.slot
    out[f.name] = (f.ordinal.explicit if f.ordinal.which() == "explicit" else i, str(slot.type.which()), int(slot.offset))
  return out


def _enum_table(enum_schema):
  return {name: int(v) for name, v in enum_schema.enumerants.items()}


@pytest.fixture(scope="module")
def shadow_rows():
  """The synthetic drive through the real planner: (planner, [ramShadow reader dicts], [raw longitudinalPlanSP bytes])."""
  CP, CP_SP = H.make_cp(), H.make_cp_sp()
  planner, out = H.run_planner(lambda: LongitudinalPlanner(CP, CP_SP), H.Scenario, N_CYCLES)
  rows = []
  for _, lpsp in out:
    with log.Event.from_bytes(lpsp) as ev:
      rows.append(ev.longitudinalPlanSP.ramShadow.to_dict())
  return planner, rows, [b for _, b in out]


# ------------------------------------------------------------------------------------------ schema
OLD_READER = r'''
import json, sys
import cereal
from cereal import log, custom
S = custom.RamShadowLog
fields = {}
for i, f in enumerate(S.schema.node.struct.fields):
  fields[f.name] = (f.ordinal.explicit if f.ordinal.which() == "explicit" else i, str(f.slot.type.which()), int(f.slot.offset))
enums = {n: {k: int(v) for k, v in getattr(S, n).schema.enumerants.items()}
         for n in ("State", "Reason", "Press", "ExitCause") if hasattr(S, n)}
new_bytes = bytes.fromhex(open(sys.argv[1]).read())
read = []
for chunk in new_bytes.split(b"\x00SPLIT\x00"):
  with log.Event.from_bytes(chunk) as ev:
    rs = ev.longitudinalPlanSP.ramShadow
    try:
      reason = str(rs.reason)
    except Exception as e:
      reason = "EXC " + type(e).__name__
    read.append({"vEgo": rs.vEgo, "state": str(rs.state), "reason": reason, "reason_raw": int(rs.reason.raw),
                 "frame": rs.frame, "vShadowTarget": rs.vShadowTarget, "virtualMph": rs.virtualMph,
                 "triggerHeldS": rs.triggerHeldS, "leadOne_dRel": rs.leadOne.dRel, "lastError": str(rs.lastError),
                 "modelVel": list(rs.modelVel), "enabled": bool(rs.enabled)})
    for k in ("logicVersion", "episodeId", "rawConditions", "capGateMask", "cutInHeldS", "leadSwitchCount"):   # v0.3 fields
      if hasattr(rs, k):
        read[-1][k] = getattr(rs, k)
    if hasattr(rs, "lastExitCause"):
      read[-1]["lastExitCause_raw"] = int(rs.lastExitCause.raw)
old = log.Event.new_message()
old.logMonoTime = 77
sp = old.init("longitudinalPlanSP")
sp.ramShadow.enabled = True
sp.ramShadow.frame = 1234
sp.ramShadow.vEgo = 21.5
sp.ramShadow.state = "earlyCoast"
sp.ramShadow.reason = "coastLeadDecel"
sp.ramShadow.rawTrigger = "coastLeadDecel"
sp.ramShadow.triggerHeldS = 0.75
sp.ramShadow.leadOne.dRel = 33.0
sp.ramShadow.lastError = "none here"
print(json.dumps({"cereal": cereal.__file__, "fields": fields, "enums": enums, "read": read,
                  "old_message_hex": old.to_bytes().hex()}))
'''


def _old_schema_run(tmp_path_factory, shadow_rows, commit):
  """Run OLD_READER under the custom.capnp of an older commit with two messages of this tree to read: one from the
  synthetic drive and one carrying the two Reason enumerants v0.3 added."""
  if shutil.which("git") is None:
    pytest.skip("needs git to fetch the old schema")
  repo = H.REPO_ROOT
  old_schema = subprocess.run(["git", "-C", repo, "show", f"{commit}:cereal/custom.capnp"], capture_output=True, text=True)
  if old_schema.returncode != 0:
    pytest.skip(f"commit {commit} not in this clone")
  tmp = tmp_path_factory.mktemp("old_schema")
  cereal_copy = tmp / "cereal"
  shutil.copytree(os.path.join(repo, "cereal"), cereal_copy, symlinks=False, ignore=shutil.ignore_patterns("gen", "__pycache__"))
  (cereal_copy / "custom.capnp").write_text(old_schema.stdout)

  _, rows, raw = shadow_rows
  pick = next(i for i, r in enumerate(rows) if r["state"] == "earlyCoast")
  new = log.Event.new_message()
  new.logMonoTime = 5
  rs = new.init("longitudinalPlanSP").ramShadow
  rs.vEgo = 12.5
  rs.frame = 99
  rs.state = "idle"
  rs.reason = "capHold"
  rs.rawTrigger = "coastCutIn"
  rs.episodeId = 65535
  rs.tPolicyNs = 2 ** 63
  rs.lastExitCause = "capLeadCleared"
  rs.cutInHeldS = 1.25
  rs.rawConditions = 0x3F          # v0.4 uses bits 4 and 5 of this v0.3 field
  rs.capEntryHeldS = 0.75          # v0.4
  rs.blinkerOn = True              # v0.5
  (tmp / "new.hex").write_text((raw[pick] + b"\x00SPLIT\x00" + new.to_bytes()).hex())

  env = dict(os.environ)
  inherited = [d for d in os.environ.get("PYTHONPATH", "").split(os.pathsep) if d]
  env["PYTHONPATH"] = os.pathsep.join([str(tmp), repo] + inherited)
  r = subprocess.run([sys.executable, "-c", OLD_READER, str(tmp / "new.hex")], capture_output=True, text=True, env=env,
                     timeout=300, cwd=str(tmp))
  assert r.returncode == 0, r.stderr[-3000:]
  res = json.loads(r.stdout.strip().splitlines()[-1])
  assert str(tmp) in res["cereal"], res["cereal"]          # the old schema really was loaded
  return res, rows[pick]


@pytest.fixture(scope="module")
def old_schema_run(tmp_path_factory, shadow_rows):
  return _old_schema_run(tmp_path_factory, shadow_rows, V02_COMMIT)


@pytest.fixture(scope="module")
def v03_schema_run(tmp_path_factory, shadow_rows):
  return _old_schema_run(tmp_path_factory, shadow_rows, V03_COMMIT)


@pytest.fixture(scope="module")
def v04_schema_run(tmp_path_factory, shadow_rows):
  return _old_schema_run(tmp_path_factory, shadow_rows, V04_COMMIT)


def test_schema_is_append_only(old_schema_run):
  """Every v0.2 field keeps its name, ordinal, type and data offset; the new ones follow with contiguous ordinals;
  enumerants are only appended."""
  res, _ = old_schema_run
  old = {k: tuple(v) for k, v in res["fields"].items()}
  new = _field_table(custom.RamShadowLog.schema)
  assert len(old) == N_OLD_FIELDS and sorted(v[0] for v in old.values()) == list(range(N_OLD_FIELDS))
  for name, spec in old.items():
    assert new.get(name) == spec, (name, spec, new.get(name))
  added = sorted((v[0], k) for k, v in new.items() if k not in old)
  assert [o for o, _ in added] == list(range(N_OLD_FIELDS, len(new))), added
  assert added[0] == (92, "logicVersion") and added[N_V03_FIELDS - N_OLD_FIELDS - 1] == (126, "cutInHeldS"), added
  S = custom.RamShadowLog
  for enum_name in ("State", "Reason", "Press"):
    now = _enum_table(getattr(S, enum_name).schema)
    for k, v in res["enums"][enum_name].items():
      assert now[k] == v, (enum_name, k)
    extra = sorted(v for k, v in now.items() if k not in res["enums"][enum_name])
    assert extra == list(range(len(res["enums"][enum_name]), len(now))), (enum_name, extra)
  assert _enum_table(S.Reason.schema)["coastCutIn"] == 22 and _enum_table(S.Reason.schema)["capHold"] == 23


def test_v04_schema_only_appends_to_v03(v03_schema_run):
  """Every v0.3 field keeps its name, ordinal, type and data offset, the v0.4 fields follow from ordinal 127 in the
  order listed here, and v0.4 adds no enumerant: a v0.3 reader can name every enum value a v0.4 log carries."""
  res, _ = v03_schema_run
  old = {k: tuple(v) for k, v in res["fields"].items()}
  new = _field_table(custom.RamShadowLog.schema)
  assert len(old) == N_V03_FIELDS and sorted(v[0] for v in old.values()) == list(range(N_V03_FIELDS))
  for name, spec in old.items():
    assert new.get(name) == spec, (name, spec, new.get(name))
  added = sorted((v[0], k) for k, v in new.items() if k not in old)
  assert added == list(enumerate(V04_FIELDS + V05_FIELDS + LIVE_FIELDS + DASM_FIELDS, N_V03_FIELDS)), added
  S = custom.RamShadowLog
  assert set(res["enums"]) == {"State", "Reason", "Press", "ExitCause"}
  for enum_name, old_enum in res["enums"].items():
    assert _enum_table(getattr(S, enum_name).schema) == old_enum, enum_name


def test_v05_schema_only_appends_to_v04(v04_schema_run):
  """Every v0.4 field keeps its name, ordinal, type and data offset, the v0.5 fields follow from ordinal 129 in the
  order listed here, and v0.5 adds no enumerant: the prebuilt release and a v0.4 reader read a v0.5 log."""
  res, _ = v04_schema_run
  old = {k: tuple(v) for k, v in res["fields"].items()}
  new = _field_table(custom.RamShadowLog.schema)
  assert len(old) == N_V04_FIELDS and sorted(v[0] for v in old.values()) == list(range(N_V04_FIELDS))
  for name, spec in old.items():
    assert new.get(name) == spec, (name, spec, new.get(name))
  added = sorted((v[0], k) for k, v in new.items() if k not in old)
  assert added == list(enumerate(V05_FIELDS + LIVE_FIELDS + DASM_FIELDS, N_V04_FIELDS)), added
  S = custom.RamShadowLog
  assert set(res["enums"]) == {"State", "Reason", "Press", "ExitCause"}
  for enum_name, old_enum in res["enums"].items():
    assert _enum_table(getattr(S, enum_name).schema) == old_enum, enum_name


@pytest.fixture(scope="module")
def v05_schema_run(tmp_path_factory, shadow_rows):
  return _old_schema_run(tmp_path_factory, shadow_rows, V05_COMMIT)


@pytest.fixture(scope="module")
def live_schema_run(tmp_path_factory, shadow_rows):
  return _old_schema_run(tmp_path_factory, shadow_rows, LIVE_COMMIT)


@pytest.mark.parametrize("which", ["v05", "live"])
def test_dasm_fields_only_append_to_v05_and_to_the_live_cap_schema(which, request):
  """Every field of ram-shadow-v0.5 (what is on the truck) and of the live cap build keeps its name, ordinal, type
  and data offset; the DASM fields follow from ordinal 166 in the order listed here, and add no enumerant. A reader
  built from either older schema reads a row of this tree, tap running, with every older field unchanged."""
  res, row = request.getfixturevalue(which + "_schema_run")
  n_old = N_V05_FIELDS if which == "v05" else N_LIVE_FIELDS
  old = {k: tuple(v) for k, v in res["fields"].items()}
  new = _field_table(custom.RamShadowLog.schema)
  assert len(old) == n_old and sorted(v[0] for v in old.values()) == list(range(n_old))
  for name, spec in old.items():
    assert new.get(name) == spec, (name, spec, new.get(name))
  added = sorted((v[0], k) for k, v in new.items() if k not in old)
  assert added == list(enumerate((LIVE_FIELDS if which == "v05" else []) + DASM_FIELDS, n_old)), added
  assert added[-len(DASM_FIELDS)] == (166, "dasmRangeM") and len(new) == 176
  S = custom.RamShadowLog
  for enum_name, old_enum in res["enums"].items():
    assert _enum_table(getattr(S, enum_name).schema) == old_enum, enum_name
  assert row["dasmTapState"] == 1 and row["dasmTargetKph"] > 0        # the row the old reader was given has the tap's values
  got = res["read"][0]
  assert got["enabled"] is True and got["state"] == "earlyCoast" and got["reason"] == row["reason"]
  for k in ("vEgo", "frame", "vShadowTarget", "virtualMph", "triggerHeldS", "logicVersion", "episodeId", "rawConditions",
            "capGateMask", "cutInHeldS", "leadSwitchCount"):
    assert got[k] == pytest.approx(row[k]), k
  with log.Event.from_bytes(bytes.fromhex(res["old_message_hex"])) as ev:   # and this reader reads the older message
    d = ev.longitudinalPlanSP.ramShadow.to_dict()
  assert d["frame"] == 1234 and all(d[name] in (0, 0.0, False) for name in DASM_FIELDS)


def test_v04_reader_reads_a_v05_message_and_this_reader_a_v04_one(v04_schema_run):
  """A reader built from the v0.4 schema gets every v0.4 field of a v0.5 message back unchanged (rawConditions with
  the v0.5 bits as a plain number), and a message written with the v0.4 schema reads here with every v0.5 field 0
  and every v0.5 column in the extractor's row."""
  from openpilot.tools.ram_shadow.shadow_csv import COLUMNS, flatten, decode_masks
  res, row = v04_schema_run
  got = res["read"][0]
  assert got["enabled"] is True and got["state"] == "earlyCoast" and got["reason"] == row["reason"]
  for k in ("vEgo", "frame", "vShadowTarget", "virtualMph", "triggerHeldS", "logicVersion", "episodeId", "rawConditions",
            "capGateMask", "cutInHeldS", "leadSwitchCount"):
    assert got[k] == pytest.approx(row[k]), k
  assert got["logicVersion"] == C.LOGIC_VERSION and res["read"][1]["reason"] == "capHold"
  with log.Event.from_bytes(bytes.fromhex(res["old_message_hex"])) as ev:
    rs = ev.longitudinalPlanSP.ramShadow
    assert rs.frame == 1234 and str(rs.reason) == "coastLeadDecel" and rs.triggerHeldS == pytest.approx(0.75)
    d = rs.to_dict()
    old_row = flatten(rs, ev.logMonoTime)
  for name in V05_FIELDS:
    assert d[name] in (0, 0.0, False), (name, d[name])
    assert name in COLUMNS and name in old_row, name
  assert decode_masks({"rawConditions": "64"})["rawConditions_cutInBlinkerHeld"] == 1
  assert decode_masks({"rawConditions": "63"})["rawConditions_cutInBlinkerHeld"] == 0
  assert decode_masks({"rawConditions": "128"})["rawConditions_capBlinkerHeld"] == 1
  assert decode_masks({"moveBlockMask": "128"})["moveBlockMask_openWait"] == 1


def test_v03_reader_reads_a_v04_message(v03_schema_run):
  """A reader built from the v0.3 schema gets every v0.3 field of a v0.4 message back unchanged, and str() of its
  enums works (no new enumerant). rawConditions arrives with the two v0.4 bits set, as a plain number."""
  res, row = v03_schema_run
  got = res["read"][0]
  assert got["enabled"] is True and got["state"] == "earlyCoast" and got["reason"] == row["reason"]
  for k in ("vEgo", "frame", "vShadowTarget", "virtualMph", "triggerHeldS", "logicVersion", "episodeId", "rawConditions",
            "capGateMask", "cutInHeldS", "leadSwitchCount"):
    assert got[k] == pytest.approx(row[k]), k
  assert got["logicVersion"] == C.LOGIC_VERSION
  second = res["read"][1]
  assert second["reason"] == "capHold" and second["rawConditions"] == 0x3F and second["cutInHeldS"] == pytest.approx(1.25)
  assert second["episodeId"] == 65535 and second["lastExitCause_raw"] == int(ExitCause.capLeadCleared)


def test_this_reader_reads_a_v03_message(v03_schema_run):
  """A message written with the v0.3 schema reads with this one: v0.3 fields intact, every v0.4 field 0, and the
  extractor's row carries every v0.4 column."""
  from openpilot.tools.ram_shadow.shadow_csv import COLUMNS, flatten
  res, _ = v03_schema_run
  with log.Event.from_bytes(bytes.fromhex(res["old_message_hex"])) as ev:
    rs = ev.longitudinalPlanSP.ramShadow
    assert rs.frame == 1234 and str(rs.reason) == "coastLeadDecel" and rs.triggerHeldS == pytest.approx(0.75)
    d = rs.to_dict()
    row = flatten(rs, ev.logMonoTime)
  for name in V04_FIELDS:
    assert d[name] in (0, 0.0, False), (name, d[name])
    assert name in COLUMNS and name in row, name


def test_python_enums_match_the_schema():
  S = custom.RamShadowLog
  for py, cap in ((State, S.State), (Reason, S.Reason), (ExitCause, S.ExitCause)):
    assert {m.name: int(m) for m in py} == _enum_table(cap.schema), py.__name__


def test_v02_reader_reads_a_v03_message(old_schema_run):
  """A reader built from the v0.2 schema gets the old fields of a v0.3 message back unchanged."""
  res, row = old_schema_run
  got = res["read"][0]
  assert got["enabled"] is True and got["state"] == "earlyCoast" and got["reason"] == row["reason"]
  for k in ("vEgo", "frame", "vShadowTarget", "virtualMph", "triggerHeldS"):
    assert got[k] == pytest.approx(row[k]), k
  assert got["leadOne_dRel"] == pytest.approx(row["leadOne"]["dRel"])
  assert got["modelVel"] == pytest.approx(row["modelVel"])
  # the enumerants v0.2 does not know arrive as their raw number, whatever that reader's str() makes of them
  second = res["read"][1]
  assert second["reason_raw"] == 23 and second["state"] == "idle" and second["vEgo"] == pytest.approx(12.5)


def test_this_reader_reads_a_v02_message(old_schema_run):
  """A message written with the v0.2 schema reads with this one: old fields intact, new fields 0 / none / false."""
  res, _ = old_schema_run
  with log.Event.from_bytes(bytes.fromhex(res["old_message_hex"])) as ev:
    rs = ev.longitudinalPlanSP.ramShadow
    assert rs.frame == 1234 and rs.vEgo == pytest.approx(21.5) and str(rs.state) == "earlyCoast"
    assert str(rs.reason) == "coastLeadDecel" and str(rs.rawTrigger) == "coastLeadDecel"
    assert rs.leadOne.dRel == pytest.approx(33.0) and rs.lastError == "none here"
    d = rs.to_dict()
  old_names = set(res["fields"])
  for name in _field_table(custom.RamShadowLog.schema):
    if name in old_names:
      continue
    v = d[name]
    assert v in (0, 0.0, False, "none", "disabled"), (name, v)
  # and the extractor's row for it carries every new column
  from openpilot.tools.ram_shadow.shadow_csv import COLUMNS, flatten, decode_masks
  with log.Event.from_bytes(bytes.fromhex(res["old_message_hex"])) as ev:
    row = flatten(ev.longitudinalPlanSP.ramShadow, ev.logMonoTime)
  for name in _field_table(custom.RamShadowLog.schema):
    if name not in old_names:
      assert name in COLUMNS and name in row, name
  assert row["logicVersion"] == 0 and row["lastExitCause"] == "none" and row["episodeEntryReason"] == "none"
  assert set(decode_masks(row).values()) == {0}
  assert {"rawConditions_speedDropCand", "rawConditions_tightGapCand"} <= set(decode_masks(row))
  assert decode_masks({"rawConditions": "48"})["rawConditions_speedDropCand"] == 1
  assert decode_masks({"rawConditions": "32"})["rawConditions_tightGapCand"] == 1


# ------------------------------------------------------------------------------------------ version
def test_logic_version_and_constants_crc_are_pinned():
  """Changing a constant (or the logic) without bumping LOGIC_VERSION and this pair fails here, so two logs with the
  same logicVersion and constantsCrc ran on the same numbers."""
  assert C.LOGIC_VERSION >= 30
  assert (C.LOGIC_VERSION, constants_crc()) == PINNED, (C.LOGIC_VERSION, hex(constants_crc()))


def test_every_constant_of_v05_is_what_v05_ran_on(monkeypatch):
  """Version 51 changes no decision: with the DASM tap's own constants taken out and the version number put back,
  the checksum is the one ram-shadow-v0.5 logs."""
  for name in [n for n in vars(C) if n.startswith("DASM_")]:
    monkeypatch.delattr(C, name)
  monkeypatch.setattr(C, "LOGIC_VERSION", PINNED_V05[0])
  assert constants_crc() == PINNED_V05[1], hex(constants_crc())


def test_constants_crc_follows_the_numbers_only(monkeypatch):
  before = constants_crc()
  monkeypatch.setattr(C, "KILL_FILE", "/somewhere/else")
  assert constants_crc() == before
  monkeypatch.setattr(C, "CAP_TARGET_HYST_MPH", C.CAP_TARGET_HYST_MPH + 1.0)
  assert constants_crc() != before


# ------------------------------------------------------------------------------------------ fields populate
def test_new_fields_are_filled_on_the_synthetic_drive(shadow_rows):
  planner, rows, _ = shadow_rows
  assert planner.ram_shadow.error_count == 0
  assert {r["logicVersion"] for r in rows} == {C.LOGIC_VERSION}
  assert {r["constantsCrc"] for r in rows} == {constants_crc()}
  # the clock the policy ran on is the harness's modelV2 logMonoTime
  assert [r["tPolicyNs"] for r in rows[:3]] == [int(1e9 + i * C.DT_PLANNER * 1e9) for i in range(3)]

  # episodes: the id steps by one at every entry to an active state and the age restarts there
  active = ("trafficCap", "earlyCoast", "restore")
  entries = 0
  for a, b in zip(rows, rows[1:], strict=False):
    if b["state"] in active and (a["state"] != b["state"]):
      entries += 1
      assert b["episodeId"] == a["episodeId"] + 1 and b["episodeAgeS"] == pytest.approx(0.), (a["frame"], b["frame"])
      assert b["episodePrevState"] == a["state"]
    else:
      assert b["episodeId"] == a["episodeId"]
    if b["state"] in active and a["state"] == b["state"]:
      assert b["episodeAgeS"] == pytest.approx(a["episodeAgeS"] + C.DT_PLANNER, abs=1e-3)
    if b["state"] not in active:
      assert b["episodeAgeS"] == 0.
  assert entries >= 3 and rows[-1]["episodeId"] == entries
  causes = {r["lastExitCause"] for r in rows}
  assert "driverButton" in causes                          # the 4 s "+" tap ended the first episode
  assert "coastTriggerGoneToRestore" in causes             # the coast ended inside the accel hold: no cap
  assert {r["episodeEntryReason"] for r in rows if r["state"] == "earlyCoast"} <= {"coastLeadDecel", "coastClosing",
                                                                                   "coastPredicted", "coastCutIn"}

  # the accel press and the hold it starts
  assert rows[-1]["driverAccelPressCount"] == 1
  held = [r for r in rows if r["capHoldActive"]]
  assert held and held[0]["capHoldRemainingS"] == pytest.approx(C.CAP_ACCEL_HOLD_S, abs=0.11)
  assert all(r["capGateMask"] & T.KG_ACCEL_HOLD for r in held) and not any(r["state"] == "trafficCap" for r in held)
  assert any(r["reason"] == "capHold" for r in held)
  assert any(r["offsetDiscardedMph"] < 0 for r in rows)    # the press threw the shadow's negative offset away
  # ... and every such discard is counted once, on the row that carries it (v0.4)
  steps = [i for i in range(1, len(rows)) if rows[i]["offsetDiscardCount"] != rows[i - 1]["offsetDiscardCount"]]
  assert steps and rows[0]["offsetDiscardCount"] == 0 and rows[-1]["offsetDiscardCount"] == len(steps)
  for i in steps:
    assert rows[i]["offsetDiscardCount"] == rows[i - 1]["offsetDiscardCount"] + 1
    assert rows[i]["virtualOffsetPendingMph"] != 0 and rows[i]["offsetDiscardedMph"] == rows[i]["virtualOffsetPendingMph"]
    assert rows[i]["virtualOffsetMph"] == 0
  # the cap entry counter runs on every row and no cap starts before it reaches the wait (v0.4)
  assert all(0. <= r["capEntryHeldS"] <= C.CAP_ENTER_HELD_MAX_S for r in rows) and max(r["capEntryHeldS"] for r in rows) > 5.

  # values the decision used
  for r in rows:
    if r["leadValid"]:
      assert r["vLeadCap"] > 0. and r["gapRef"] >= r["leadOne"]["dRel"] - 1e-3 and 0. < r["gapRatio"] <= 1.0 + 1e-6
    if r["state"] in active:
      assert r["vTargetWanted"] > 0.
    assert r["leadDecelThreshold"] in (pytest.approx(C.COAST_LEAD_DECEL_MS2), pytest.approx(C.COAST_FAR_LEAD_DECEL_MS2))
    assert r["decelHeldS"] >= 0. and r["closingHeldS"] >= 0. and r["predHeldS"] >= 0. and r["cutInHeldS"] >= 0.
    assert bool(r["rawConditions"] & T.RAW_TRIGGER_BITS) == (r["rawTrigger"] != "none")   # bits 4, 5: v0.4 candidates
  assert any(r["rawConditions"] & T.RAW_DECEL for r in rows)
  assert any(r["coastGateMask"] & T.CG_DRIVER_PAUSE for r in rows if r["state"] == "pausedOverride")
  assert all(r["coastGateMask"] & T.CG_NO_LEAD for r in rows if not r["leadValid"] and r["state"] != "disabled")
  assert any(r["moveBlockMask"] for r in rows)
  assert rows[-1]["leadSwitchCount"] >= 1 and all(0. <= r["leadAgeS"] <= C.LOG_LEAD_AGE_MAX_S for r in rows)

  # the chatter counters equal what shadow_eval derives from the pressActive edges of the same rows
  starts = [(i * C.DT_PLANNER, b["intendedPress"]) for i, (a, b) in enumerate(zip(rows, rows[1:], strict=False), 1)
            if b["pressActive"] and not a["pressActive"]]
  if rows[0]["pressActive"]:
    starts.insert(0, (0., rows[0]["intendedPress"]))
  runs = []
  for t, direction in starts:
    if runs and t - runs[-1][0] < 1.0 and runs[-1][1] == direction:
      runs[-1] = (t, direction)
    else:
      runs.append((t, direction))
  last = rows[-1]
  assert len(starts) > 5
  assert last["tapStartsAccel"] == sum(1 for _, d in starts if d == "accel")
  assert last["tapStartsDecel"] == sum(1 for _, d in starts if d == "decel")
  assert last["tapRunCount"] == len(runs)
  assert last["tapReversalCount"] == sum(1 for a, b in zip(runs, runs[1:], strict=False) if a[1] != b[1])
  assert last["forcedReleaseCount"] == 0


def test_inputs_clamped_reads_zero_when_nothing_is_clamped(shadow_rows):
  """v0.1 and v0.2 counted the three "no opinion" SLA/SCC targets (V_CRUISE_UNSET, above the logged speed range) on
  every cycle, so inputsClamped never read 0. They are logged as before and no longer counted."""
  _, rows, _ = shadow_rows
  assert {r["inputsClamped"] for r in rows} == {0}
  assert {r["slaVTarget"] for r in rows} == {150.0}        # still clamped into the logged range


def test_real_bad_inputs_are_still_counted():
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.shadow import _Sanitizer
  san = _Sanitizer()
  assert san.target(C.V_CRUISE_UNSET) == 150.0 and san.target(40.0) == 40.0 and san.count == 0
  assert san.target(float("nan")) == 0. and san.count == 1
  assert san.target(float("inf")) == 150.0 and san.count == 2
  assert san.target(1e9) == 150.0 and san.count == 3
  assert san.target(-50.) == -10.0 and san.count == 4
  assert san.target("x") == 0. and san.count == 5


def test_relative_speed_is_not_clamped_at_minus_ten():
  """v0.5: the lead's relative speed has its own range, -60 to 60 m/s. Until v0.4 it went through the speed range
  (-10 to 150), so a closing speed above 10 m/s reached the policy and the log as exactly -10 and was counted in
  inputsClamped. Every other input keeps its range."""
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import shadow as SH
  assert SH.REL_SPEED == (-60., 60.) and SH.SPEED == (-10., 150.)
  planner = LongitudinalPlanner(H.make_cp(), H.make_cp_sp())
  sm, scen = H.FakeSubMaster(), H.Scenario()
  for v_rel, want, clamped in ((-9., -9., 0), (-10., -10., 0), (-12.5, -12.5, 0), (-25., -25., 0), (-60., -60., 0),
                               (-75., -60., 3), (70., 60., 3), (float("nan"), 0., 3)):
    mono, msgs = scen.step(100)                       # 5 s into the scenario: a lead is present
    rs = msgs['radarState'].radarState
    rs.leadOne.vRel = v_rel
    rs.leadTwo.status = True
    rs.leadTwo.vRel = v_rel
    for s, e in msgs.items():
      sm.set(s, e, mono)
    ev = log.Event.new_message()
    msg = ev.init('longitudinalPlanSP').ramShadow
    inp = planner.ram_shadow._gather(sm, planner, msg)
    assert inp.lead_v_rel == pytest.approx(want), v_rel
    assert msg.leadOne.vRel == pytest.approx(want) and msg.leadTwo.vRel == pytest.approx(want), v_rel
    assert msg.inputsClamped == clamped, (v_rel, msg.inputsClamped)    # three reads: leadOne as input and as snapshot, leadTwo


def test_closing_speed_above_ten_reaches_the_policy():
  """The filtered closing speed follows a 15 m/s approach (it stopped at 10 before v0.5)."""
  policy = ShadowPolicy()
  d = None
  for i in range(60):
    d = policy.update(ShadowInputs(t=i * C.DT_PLANNER, cruise_enabled=True, v_ego=30., v_cluster=32., v_driver=32.,
                                   lead_present=True, lead_d_rel=55., lead_v_lead=15., lead_v_rel=-15., lead_prob=0.95))
  assert d.closing == pytest.approx(15., abs=1e-3)


def test_plan_has_lead_equals_lead_one_present(shadow_rows):
  _, rows, _ = shadow_rows
  assert all(r["planHasLead"] == r["leadOne"]["present"] for r in rows)
  assert {r["planHasLead"] for r in rows} == {True, False}


def test_counters_survive_the_kill_switch(tmp_path):
  """Switching the shadow off and on rebuilds the policy; the cumulative counters and the episode id carry on, and
  the episode that was running is closed with shadowOff."""
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.shadow import RamShadowController
  kill = str(tmp_path / "ram_shadow_disabled")
  ctrl = RamShadowController(H.make_cp(), H.make_cp_sp(), kill_file=kill)
  sim = Sim(World(v_set=70 * MPH, v_ego=50 * MPH, lead=True, v_lead=50 * MPH, d_rel=35.))
  ctrl.policy, ctrl.scheduler = sim.policy, sim.sched
  sim.run_seconds(6)
  assert sim.policy.state == State.trafficCap
  eid, taps, switches = sim.policy._episode_id, sim.sched.tap_starts_decel, sim.policy._lead_switch_count
  assert eid >= 1 and taps > 5 and switches >= 1
  offset = sim.sched.offset_units_pending
  assert offset < 0 and ctrl._offset_discard_count == 0
  ctrl._reset_runtime_state()
  assert ctrl._offset_discard_count == 1 and ctrl._offset_discarded == offset   # the switch-off threw the offset away (v0.4)
  ctrl._reset_runtime_state()
  assert ctrl._offset_discard_count == 1                                         # nothing left to throw away
  assert ctrl.policy is not sim.policy
  assert ctrl.policy._episode_id == eid and ctrl.policy._lead_switch_count == switches
  assert (ctrl.policy._last_exit_cause, ctrl.policy._last_exit_state) == (ExitCause.shadowOff, State.trafficCap)
  assert ctrl.scheduler.tap_starts_decel == taps and ctrl.scheduler.offset_units == 0


# ------------------------------------------------------------------------------------------ policy bookkeeping
def _follow(v_set=70, v_lead=50, d_rel=35.):
  sim = Sim(World(v_set=v_set * MPH, v_ego=v_lead * MPH, lead=True, v_lead=v_lead * MPH, d_rel=d_rel))
  sim.run_seconds(6)
  assert sim.policy.state == State.trafficCap
  return sim


def _last_exit(sim):
  return sim.policy._last_exit_cause, sim.policy._last_exit_state


class TestExitCause:
  def test_cap_lead_cleared(self):
    sim = _follow()
    seen = []
    v = sim.w.v_ego
    for i in range(int(25 / C.DT_PLANNER)):      # the lead runs up to the set speed with the truck and the gap pinned
      sim.step(1, v_ego=v, d_rel=35., a_lead=0., v_lead=min(70., 50. + i * C.DT_PLANNER) * MPH)
      if not seen or seen[-1] != _last_exit(sim):
        seen.append(_last_exit(sim))
    assert (ExitCause.capLeadCleared, State.trafficCap) in seen, seen

  def test_cap_lead_absent_far_and_time_gap(self):
    sim = _follow()
    sim.run_seconds(C.LEAD_LOST_HOLD_S + 0.2, lead=False)
    assert _last_exit(sim) == (ExitCause.capLeadAbsent, State.trafficCap)
    sim = _follow()
    for _ in range(int((C.LEAD_LOST_HOLD_S + 0.2) / C.DT_PLANNER)):
      sim.step(1, d_rel=C.LEAD_MAX_DIST_M + 10.)
    assert _last_exit(sim) == (ExitCause.capLeadFar, State.trafficCap)
    sim = _follow(70, 30, 20.)
    v0 = sim.w.v_ego
    gap = (C.CAP_TIME_GAP_MAX_S + 0.3) * v0
    assert gap < C.LEAD_MAX_DIST_M
    for _ in range(int((C.LEAD_LOST_HOLD_S + 0.2) / C.DT_PLANNER)):
      sim.step(1, d_rel=gap, v_ego=v0)      # pinned: the sim's follower would speed up into the open gap
    assert _last_exit(sim) == (ExitCause.capTimeGap, State.trafficCap)

  def test_cap_exit_cause_is_what_started_the_lost_timer(self):
    """v0.3 review nit 7: a lead that is far for most of LEAD_LOST_HOLD_S and absent on the last cycle is logged
    as far, and the other way round as absent. A lead that comes back in between starts the cause over."""
    n = int((C.LEAD_LOST_HOLD_S + 0.2) / C.DT_PLANNER)
    sim = _follow()
    for _ in range(n - 6):
      sim.step(1, d_rel=C.LEAD_MAX_DIST_M + 10.)
    assert sim.policy.state == State.trafficCap
    sim.step(6, lead=False)
    assert _last_exit(sim) == (ExitCause.capLeadFar, State.trafficCap)
    sim = _follow()
    sim.step(n - 6, lead=False)
    assert sim.policy.state == State.trafficCap
    for _ in range(6):
      sim.step(1, lead=True, d_rel=C.LEAD_MAX_DIST_M + 10.)
    assert _last_exit(sim) == (ExitCause.capLeadAbsent, State.trafficCap)
    sim = _follow()
    for _ in range(10):
      sim.step(1, d_rel=C.LEAD_MAX_DIST_M + 10.)
    sim.step(5, d_rel=35.)                         # back inside: the timer and its cause start over
    assert sim.policy._cap_lost_cause == ExitCause.none
    sim.step(n, lead=False)
    assert _last_exit(sim) == (ExitCause.capLeadAbsent, State.trafficCap)

  def test_cap_to_coast_then_back_to_cap(self):
    sim = _follow(70, 60, 45.)
    sim.run_seconds(3, a_lead=-1.0)
    assert sim.policy.state == State.earlyCoast and _last_exit(sim) == (ExitCause.capToCoast, State.trafficCap)
    sim.run_seconds(C.COAST_EXIT_HOLD_S + 1.0, a_lead=0.)
    assert sim.policy.state == State.trafficCap
    assert _last_exit(sim) == (ExitCause.coastTriggerGoneToCap, State.earlyCoast)

  def test_coast_to_restore_and_restore_complete(self):
    sim = Sim(World(v_set=70 * MPH, v_ego=68 * MPH, lead=True, v_lead=68 * MPH, d_rel=50.))
    sim.run_seconds(2)
    sim.run_seconds(2, v_lead=63 * MPH, a_lead=-1.0)
    assert sim.policy.state == State.earlyCoast
    sim.run_seconds(C.COAST_EXIT_HOLD_S + 0.6, lead=False)
    assert sim.policy.state == State.restore
    assert _last_exit(sim) == (ExitCause.coastTriggerGoneToRestore, State.earlyCoast)
    sim.run_seconds(40)
    assert sim.policy.state == State.idle and _last_exit(sim) == (ExitCause.restoreComplete, State.restore)

  def test_driver_and_disengage_causes(self):
    for kw, cause in ((dict(button_held=True), ExitCause.driverButton), (dict(gas=True), ExitCause.driverGas),
                      (dict(brake=True), ExitCause.driverBrake), (dict(cancel=True), ExitCause.cancel),
                      (dict(cruise=False), ExitCause.cruiseOff), (dict(standstill=True), ExitCause.standstill),
                      (dict(param_on=False), ExitCause.shadowOff)):
      sim = _follow()
      sim.step(1, **kw)
      assert _last_exit(sim) == (cause, State.trafficCap), kw
    sim = _follow(70, 30, 20.)
    sim.step(1, v_ego=20 * MPH)
    assert _last_exit(sim) == (ExitCause.belowMinSpeed, State.trafficCap)

  def test_cause_is_latched_until_the_next_exit(self):
    sim = _follow()
    sim.step(1, gas=True)
    sim.run_seconds(3, gas=False)
    assert sim.policy.state == State.trafficCap and _last_exit(sim) == (ExitCause.driverGas, State.trafficCap)


class TestEpisodes:
  def test_id_counts_entries_and_survives_pause_and_clock_reset(self):
    sim = _follow()
    assert sim.policy._episode_id == 1
    sim.run_seconds(1.0, gas=True)
    assert sim.policy._episode_id == 1
    sim.run_seconds(C.PEDAL_RESUME_DELAY_S + 0.5, gas=False)
    assert sim.policy.state == State.trafficCap and sim.policy._episode_id == 2
    d = sim.policy.update(ShadowInputs(t=sim.w.t - 500., cruise_enabled=True, v_ego=sim.w.v_ego, v_cluster=sim.w.v_set,
                                       v_driver=sim.w.v_set, lead_present=True, lead_d_rel=35., lead_v_lead=sim.w.v_lead,
                                       lead_prob=0.95))
    assert d.episode_id == 2 and d.state == State.trafficCap and 0. <= d.episode_age_s < 1.0

  def test_decision_carries_the_episode_fields(self):
    sim = _follow()
    d = sim.policy.update(ShadowInputs(t=sim.w.t, cruise_enabled=True, v_ego=sim.w.v_ego, v_cluster=sim.w.v_set,
                                       v_driver=sim.w.v_set, lead_present=True, lead_d_rel=sim.w.d_rel,
                                       lead_v_lead=sim.w.v_lead, lead_prob=0.95))
    assert d.episode_id == 1 and d.episode_entry_reason == Reason.capping and d.episode_prev_state in (State.idle, State.disabled)
    assert d.episode_age_s == pytest.approx(6.0 - C.CAP_ENTER_PERSIST_S, abs=0.2)
    assert d.last_exit_cause == ExitCause.none

  def test_counters_wrap_instead_of_growing(self):
    p = ShadowPolicy()
    p._episode_id = 65535
    p._enter(State.trafficCap, Reason.capping, 1.0)
    assert p._episode_id == 0


class TestLeadIdentity:
  """leadSwitchCount, leadAgeS, leadJumpM under the v0.4 rule (medians over two 0.5 s windows). Log only."""

  @staticmethod
  def _steady():
    sim = Sim(World(v_set=70 * MPH, v_ego=60 * MPH, lead=True, v_lead=60 * MPH, d_rel=40.))
    for _ in range(60):
      sim.step(1, v_ego=60 * MPH, d_rel=40.)
    assert sim.policy._lead_switch_count == 1 and sim.policy._lead_jump_m == 0.     # the first lead "came back"
    return sim

  def test_a_range_step_is_counted_once_about_half_a_window_later(self):
    sim = self._steady()
    counts = []
    for _ in range(40):                                                              # 12 m closer and staying there
      sim.step(1, v_ego=60 * MPH, d_rel=28.)
      counts.append(sim.policy._lead_switch_count)
    assert counts[0] == 1 and counts[-1] == 2                                        # not on the frame, and once
    assert 4 <= counts.index(2) <= 7                                                 # when the recent median has moved
    assert -13. < sim.policy._lead_jump_m < -11.

  def test_frame_to_frame_range_flicker_is_not_a_switch(self):
    """Route 3c in rain: the range of one lead flickers by several metres from frame to frame. v0.3 counted 351
    switches in 4 minutes there."""
    sim = self._steady()
    for i in range(200):
      sim.step(1, v_ego=60 * MPH, d_rel=40. + (9. if i % 4 == 0 else 0.))            # every fourth frame 9 m off
    assert sim.policy._lead_switch_count == 1

  def test_a_steady_approach_is_explained_by_the_relative_speed(self):
    policy = ShadowPolicy()
    v, vl = 30., 24.                                                                 # closing at 6 m/s: 3 m per window
    for i in range(100):
      policy.update(ShadowInputs(t=i * C.DT_PLANNER, cruise_enabled=True, v_ego=v, v_cluster=31., v_driver=31., lead_present=True,
                                 lead_d_rel=59. - 6. * i * C.DT_PLANNER, lead_v_lead=vl, lead_v_rel=vl - v, lead_prob=0.95))
    assert policy._lead_switch_count == 1

  def test_only_a_lead_gone_for_the_lost_hold_comes_back_as_a_new_one(self):
    sim = self._steady()
    sim.run_seconds(0.2, lead=False, v_ego=60 * MPH)
    sim.run_seconds(2.0, lead=True, v_ego=60 * MPH, d_rel=40.)
    assert sim.policy._lead_switch_count == 1                                        # v0.3 counted every revalidation
    sim.run_seconds(C.LEAD_LOST_HOLD_S + 0.1, lead=False, v_ego=60 * MPH)
    sim.step(1, lead=True, v_ego=60 * MPH, d_rel=40.)
    assert sim.policy._lead_switch_count == 2 and sim.policy._lead_jump_m == 0.
    d = sim.policy.update(ShadowInputs(t=sim.w.t, cruise_enabled=True, v_ego=sim.w.v_ego, v_cluster=sim.w.v_set, v_driver=sim.w.v_set,
                                       lead_present=True, lead_d_rel=40., lead_v_lead=sim.w.v_lead, lead_prob=0.95))
    assert d.lead_switch_count == 2 and 0. <= d.lead_age_s <= 0.11

  def test_buffer_is_bounded_and_cleared_by_a_clock_jump(self):
    sim = self._steady()
    assert 0 < len(sim.policy._lead_hist) <= 2 * int(C.LOG_LEAD_WINDOW_S / C.DT_PLANNER) + 1 <= C.LOG_LEAD_HISTORY_MAX
    sim.w.t -= 100.
    sim.step(1, v_ego=60 * MPH, d_rel=40.)
    assert len(sim.policy._lead_hist) == 1


class TestBrakeExitCause:
  """v0.4, log only: a brake press that ends an episode is logged as driverBrake whichever signal arrives first. The
  gates keep their order, so the row's state and reason are what v0.3 logged."""

  def test_brake_on_the_exit_cycle(self):
    for kw, reason in ((dict(cruise=False, brake=True), Reason.cruiseOff), (dict(brake=True), Reason.brakePressed),
                       (dict(cancel=True, brake=True), Reason.brakePressed)):
      sim = _follow()
      r = sim.step(1, **kw)
      assert _last_exit(sim) == (ExitCause.driverBrake, State.trafficCap), kw
      assert r["state"] == State.disabled and r["reason"] == reason and r["reset"], kw

  def test_brake_shortly_after_a_cruise_off_or_cancel_exit(self):
    n = int(round(C.LOG_BRAKE_EXIT_S / C.DT_PLANNER))
    for first in (dict(cruise=False), dict(cancel=True)):
      sim = _follow()
      sim.step(1, **first)
      assert _last_exit(sim)[0] in (ExitCause.cruiseOff, ExitCause.cancel)
      sim.step(n - 2, cancel=False)
      assert _last_exit(sim)[0] in (ExitCause.cruiseOff, ExitCause.cancel)
      sim.step(1, brake=True)
      assert _last_exit(sim) == (ExitCause.driverBrake, State.trafficCap), first

  def test_a_later_brake_and_other_causes_are_left_alone(self):
    n = int(round(C.LOG_BRAKE_EXIT_S / C.DT_PLANNER))
    sim = _follow()
    sim.step(1, cruise=False)
    sim.step(n + 2)
    sim.step(5, brake=True)
    assert _last_exit(sim) == (ExitCause.cruiseOff, State.trafficCap)
    for kw, cause in ((dict(gas=True), ExitCause.driverGas), (dict(button_held=True), ExitCause.driverButton),
                      (dict(param_on=False), ExitCause.shadowOff), (dict(standstill=True), ExitCause.standstill)):
      sim = _follow()
      sim.step(1, **kw)
      sim.step(2, brake=True, **kw)
      assert _last_exit(sim) == (cause, State.trafficCap), kw

  def test_clock_jump_forgets_the_exit_time(self):
    sim = _follow()
    sim.step(1, cruise=False)
    sim.w.t -= 100.
    sim.step(1, brake=True)
    assert _last_exit(sim)[0] == ExitCause.cruiseOff


def test_candidate_bits_change_nothing_but_their_own_bits(monkeypatch):
  """rawConditions bits 4 and 5 (v0.4) are logged only. The whole synthetic drive through the real planner, once
  with the candidates as shipped and once with both forced on whenever a lead is usable: every ramShadow field of
  every row is the same except rawConditions (and the wall-clock and constants-CRC fields)."""
  CP, CP_SP = H.make_cp(), H.make_cp_sp()

  def run():
    planner, out = H.run_planner(lambda: LongitudinalPlanner(CP, CP_SP), H.Scenario, 1300)
    rows = []
    for _, lpsp in out:
      with log.Event.from_bytes(lpsp) as ev:
        rows.append(ev.longitudinalPlanSP.ramShadow.to_dict())
    assert planner.ram_shadow.error_count == 0
    return rows

  base = run()
  for name, value in (("LOG_VDROP_MS", -1.), ("LOG_VDROP_TIME_GAP_S", 99.), ("LOG_VDROP_MIN_SAMPLES", 1),
                      ("LOG_TIGHT_TIME_GAP_S", 99.), ("LOG_TIGHT_CLOSING_MS", -99.)):
    monkeypatch.setattr(C, name, value)
  forced = run()
  skip = {"rawConditions", "monoTime", "computeTimeUs", "constantsCrc"}
  n_base = sum(1 for r in base if r["rawConditions"] & (T.RAW_SPEED_DROP | T.RAW_TIGHT_GAP))
  n_forced = sum(1 for r in forced if r["rawConditions"] & T.RAW_TIGHT_GAP)
  assert 20 <= n_base < n_forced and n_forced >= 500, (n_base, n_forced)
  for i, (a, b) in enumerate(zip(base, forced, strict=True)):
    assert {k: v for k, v in a.items() if k not in skip} == {k: v for k, v in b.items() if k not in skip}, i
    assert (a["rawConditions"] & T.RAW_TRIGGER_BITS) == (b["rawConditions"] & T.RAW_TRIGGER_BITS), i


class TestSchedulerCounters:
  @staticmethod
  def _tap(s, t, target):
    return s.update(t=t, target_units=target, cluster_units=70, floor_units=20, allow=True, reset=False)

  def test_runs_and_reversals_follow_the_shadow_eval_rule(self):
    s = VirtualTapScheduler()
    t = 0.
    for _ in range(40):                 # three decel taps toward 67
      self._tap(s, t, 67)
      t += C.DT_PLANNER
    assert (s.tap_starts_decel, s.tap_starts_accel, s.tap_run_count, s.tap_reversal_count) == (3, 0, 1, 0)
    for _ in range(40):                 # more than a second later, same direction: a second run, no reversal
      self._tap(s, t, 66)
      t += C.DT_PLANNER
    assert (s.tap_starts_decel, s.tap_run_count, s.tap_reversal_count) == (4, 2, 0)
    for _ in range(40):                 # back up to 68: a third run and one reversal
      out = self._tap(s, t, 68)
      t += C.DT_PLANNER
    assert (s.tap_starts_accel, s.tap_run_count, s.tap_reversal_count) == (2, 3, 1)
    assert (out.tap_starts_accel, out.tap_starts_decel, out.tap_run_count, out.tap_reversal_count) == (2, 4, 3, 1)
    s.reset()                           # a reset forgets the offset, not the counters
    assert (s.tap_starts_decel, s.tap_run_count) == (4, 3) and s.offset_units == 0

  def test_block_bits_name_the_reason_no_tap_started(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import virtual_press as VP
    s = VirtualTapScheduler()
    out = s.update(t=0., target_units=72, cluster_units=70, floor_units=20, allow=True, reset=False, allow_up=False)
    assert out.block_mask == VP.SB_ACCEL_NOT_ALLOWED and out.rate_limited
    out = s.update(t=0.05, target_units=18, cluster_units=20, floor_units=20, allow=True, reset=False)
    assert out.block_mask == VP.SB_FLOOR and out.floor_blocked
    for target, bit in ((40, VP.SB_TAP_GAP), (100, VP.SB_CADENCE)):   # decel is paced by the tap gap, accel by its 2 per second
      s = VirtualTapScheduler()
      seen = 0
      for i in range(60):
        seen |= s.update(t=i * C.DT_PLANNER, target_units=target, cluster_units=70, floor_units=20, allow=True, reset=False).block_mask
      assert seen & bit, (target, seen)
