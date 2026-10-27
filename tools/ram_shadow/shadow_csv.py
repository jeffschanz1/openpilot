"""
Shared helpers for the Ram shadow tools: open an rlog/qlog, iterate events, flatten a RamShadowLog
reader into one CSV row. Pure Python plus pycapnp; no msgq, no Params.
"""
import bz2

from cereal import log  # schema loaded from this tree's cereal/*.capnp (pycapnp, no native build needed)

MPH = 0.44704


def read_log_bytes(path: str) -> bytes:
  with open(path, "rb") as f:
    raw = f.read()
  if path.endswith(".bz2"):
    return bz2.decompress(raw)
  if path.endswith(".zst"):
    import zstandard
    return zstandard.ZstdDecompressor().stream_reader(raw).read()
  return raw


def iter_events(path: str):
  raw = read_log_bytes(path)
  yield from log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1)


# Column order for the CSV. Sub-structs and lists are flattened with a suffix.
SCALARS = [
  "enabled", "frame", "monoTime", "computeTimeUs", "errorCount", "lastError", "isMetric",
  "vEgo", "aEgo", "standstill", "gear", "gasPressed", "brakePressed", "cruiseEnabled", "cruiseAvailable",
  "vCluster", "vDriver", "buttonsPressedMask", "buttonsReleasedMask", "buttonsEventMask",
  "accelHeldMs", "decelHeldMs", "lastReleasedHoldMs", "clusterChanged", "clusterDeltaMph",
  "modelLeadProb", "modelLeadX0", "modelLeadV0", "modelLeadA0", "modelLeadXStd0", "modelLeadVStd0",
  "modelLeadX2", "modelLeadV2", "modelLeadV4",
  "planATarget", "planSource", "planHasLead",
  "slaState", "slaEnabled", "slaVTarget", "sccVisionState", "sccVisionVTarget", "sccVisionCurLatAcc",
  "sccVisionMaxPredLatAcc", "sccMapState", "sccMapVTarget", "lpSource", "lpVTarget",
  "icbmState", "icbmSendButton", "icbmVTarget", "icbmAvailable",
  "leadValid", "vFlow", "vLeadFilt", "closing", "timeGap", "vLeadPred2",
  "state", "reason", "vDriverTarget", "vShadowTarget", "shadowTargetMph", "vVirtual", "virtualMph",
  "virtualOffsetMph", "deltaTapsNow", "plannedTaps", "intendedPress", "pressActive", "tapsInFlight",
  "timeSinceLastPress", "timeSinceLastRelease", "tapsLastSecond",
  "floorBlocked", "hysteresisSuppressed", "rateLimited", "wouldConflictSla", "wouldConflictScc",
  "yieldToLowerSource", "driverOverrideActive", "leadFar", "leadLowProb", "timeGapForcedRelease", "inputsClamped",
]
LEAD_FIELDS = ["present", "dRel", "vRel", "vLead", "aLeadK", "aLeadTau", "modelProb"]
MODEL_VEL_T = ("0", "1", "2", "4", "6")
PLAN_T = ("0", "0p5", "1", "2", "2p5")

COLUMNS = (["logMonoTime", "t_s"] + SCALARS
           + [f"leadOne_{f}" for f in LEAD_FIELDS] + [f"leadTwo_{f}" for f in LEAD_FIELDS]
           + [f"modelVel_{t}" for t in MODEL_VEL_T] + [f"planSpeed_{t}" for t in PLAN_T]
           + ["vEgoMph", "vClusterMph", "vShadowTargetMphF", "vVirtualMph"])


def _val(v):
  if isinstance(v, bool):
    return int(v)
  if isinstance(v, float):
    return f"{v:.4g}"
  if hasattr(v, "raw") and hasattr(v, "_as_str"):
    return str(v)
  return v


def flatten(rs, log_mono_time: int, t0_ns: int | None = None) -> dict:
  """rs: a RamShadowLog reader (longitudinalPlanSP.ramShadow). Returns a CSV row dict."""
  row = {"logMonoTime": log_mono_time, "t_s": f"{(log_mono_time - (t0_ns or 0)) / 1e9:.3f}"}
  for k in SCALARS:
    v = getattr(rs, k)
    row[k] = _val(v) if not hasattr(v, "raw") else str(v)
  for name, sub in (("leadOne", rs.leadOne), ("leadTwo", rs.leadTwo)):
    for f in LEAD_FIELDS:
      row[f"{name}_{f}"] = _val(getattr(sub, f))
  mv = list(rs.modelVel)
  for i, t in enumerate(MODEL_VEL_T):
    row[f"modelVel_{t}"] = _val(float(mv[i])) if i < len(mv) else ""
  ps = list(rs.planSpeeds)
  for i, t in enumerate(PLAN_T):
    row[f"planSpeed_{t}"] = _val(float(ps[i])) if i < len(ps) else ""
  row["vEgoMph"] = f"{rs.vEgo / MPH:.2f}"
  row["vClusterMph"] = f"{rs.vCluster / MPH:.2f}"
  row["vShadowTargetMphF"] = f"{rs.vShadowTarget / MPH:.2f}"
  row["vVirtualMph"] = f"{rs.vVirtual / MPH:.2f}"
  return row


def shadow_from_event(ev):
  """Return (ramShadow reader) if this Event carries one in either known location, else None."""
  which = ev.which()
  if which == "longitudinalPlanSP":
    return ev.longitudinalPlanSP.ramShadow
  if which == "ramShadowSP":  # future dedicated service (v1 on a buildable branch)
    return ev.ramShadowSP
  return None
