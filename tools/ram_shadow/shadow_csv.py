"""
Shared helpers for the Ram shadow tools: open an rlog/qlog, iterate events, flatten a RamShadowLog
reader into one CSV row. Pure Python plus pycapnp; no msgq, no Params.
"""
import bz2
import io
import os
import sys

import capnp
from cereal import log  # schema loaded from this tree's cereal/*.capnp (pycapnp, no native build needed)

MPH = 0.44704

# capnp's wording when a message is cut off: body shorter than the segment table says, or a segment table of
# fewer than 8 bytes. The same wording appears for a corrupted segment-size word mid-file, so the text alone is
# not trusted: _walk_frames() re-parses the segment tables and only a cut that lands in the final, incomplete
# message with a plausible claimed size is accepted as truncation. Anything else is re-raised as corruption.
_TRUNCATION_MARKERS = ("ends prematurely", "did not contain a root pointer")
MAX_PLAUSIBLE_MESSAGE_BYTES = 32 << 20   # a cereal Event is kilobytes; a claimed size beyond this is a damaged size word


def _walk_frames(raw: bytes, max_messages: int):
  """Walk capnp framing (u32 segment count-1, u32 sizes, pad to 8, segments). Returns (offset of the first message
  that does not fit, claimed size of that message in bytes or None if even its segment table is incomplete,
  number of complete messages before it). Stops after max_messages complete messages."""
  import struct
  off, n = 0, 0
  while n < max_messages and off + 4 <= len(raw):
    nseg = struct.unpack_from("<I", raw, off)[0] + 1
    hdr = 4 + 4 * nseg
    hdr += hdr % 8
    if nseg > 512 or off + hdr > len(raw):
      return off, None, n
    body = 8 * sum(struct.unpack_from(f"<{nseg}I", raw, off + 4))
    if off + hdr + body > len(raw):
      return off, hdr + body, n
    off += hdr + body
    n += 1
  return off, None, n


def _note(stats, key: str, msg: str):
  if stats is not None:
    stats[key] += 1
  print(msg, file=sys.stderr)


def read_log_bytes(path: str, stats=None) -> bytes:
  """Whole decompressed log. A .zst whose last frame was cut mid-write (the car shut off while the logger was
  writing) yields everything that decodes and is counted in stats["truncated_zstd_files"]."""
  with open(path, "rb") as f:
    raw = f.read()
  if path.endswith(".bz2"):
    return bz2.decompress(raw)
  if path.endswith(".zst"):
    import zstandard
    out = io.BytesIO()
    with zstandard.ZstdDecompressor().stream_reader(io.BytesIO(raw)) as reader:
      while True:
        try:
          chunk = reader.read(1 << 20)
        except zstandard.ZstdError as e:
          _note(stats, "truncated_zstd_files", f"{path}: zstd frame cut short ({e}); using the {out.tell()} bytes that decoded")
          break
        if not chunk:
          break
        out.write(chunk)
    return out.getvalue()
  return raw


def iter_events(path: str, stats=None):
  """Yield every complete cereal Event in the file. The last segment of every drive is cut mid-message when the
  car shuts off; that ends this file's iteration (counted in stats["truncated_files"]) instead of raising."""
  raw = read_log_bytes(path, stats)
  gen = log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1)
  n = 0
  while True:
    try:
      ev = next(gen)
    except StopIteration:
      return
    except capnp.KjException as e:
      msg = str(e)
      name = f"{os.path.basename(os.path.dirname(path)) or path}/{os.path.basename(path)}"
      if any(m in msg for m in _TRUNCATION_MARKERS):
        off, claimed, n_frames = _walk_frames(raw, n + 1)
        remaining = len(raw) - off
        plausible = (claimed is None) or (remaining < claimed <= MAX_PLAUSIBLE_MESSAGE_BYTES)
        if n_frames == n and plausible:
          if stats is not None:
            stats["truncated_bytes"] += remaining
          _note(stats, "truncated_files", f"{name}: cut mid-message after {n} events; {remaining} trailing bytes dropped"
                + (f" (message claimed {claimed} bytes)" if claimed else ""))
          return
        raise capnp.KjException(f"{path}: corrupt capnp framing after {n} events at byte {off}: message claims "
                                f"{claimed} bytes with {remaining} bytes left in the file: {msg}") from e
      raise capnp.KjException(f"{path}: corrupt capnp data after {n} events: {msg}") from e
    n += 1
    yield ev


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
  "triggerHeldS", "closingThreshold", "rawTrigger",   # v0.2
  # v0.3 logging: all of these read 0 / none / False on a v0.1 or v0.2 log (logicVersion 0 says so)
  "logicVersion", "constantsCrc", "episodeId", "episodeAgeS", "episodeEntryReason", "episodePrevState",
  "lastExitCause", "lastExitState", "vLeadCap", "vTargetWanted", "leadDecelThreshold", "rawConditions",
  "coastGateMask", "capGateMask", "moveBlockMask", "decelHeldS", "closingHeldS", "predHeldS",
  "capHoldActive", "capHoldRemainingS", "driverAccelPressCount", "tapStartsAccel", "tapStartsDecel",
  "tapRunCount", "tapReversalCount", "leadSwitchCount", "leadAgeS", "leadJumpM", "tPolicyNs",
  "virtualOffsetPendingMph", "offsetDiscardedMph", "forcedReleaseCount", "gapRef", "gapRatio", "cutInHeldS",
  # v0.4: read 0 on a v0.3 or older log (logicVersion below 38 says so)
  "capEntryHeldS", "offsetDiscardCount",
  # v0.5: reads 0 on a v0.4 or older log (logicVersion below 47 says so)
  "blinkerOn",
  # live traffic cap, stage 0: all 0 / False on a v0.5 or older log and on every drive that was not armed at start
  "liveLogicVersion", "liveArmed", "liveArmWord", "liveSessionId", "liveTapSeq", "liveTapDir", "liveTapPurpose",
  "liveTapDashMph", "liveState", "liveStopKind", "liveStopCause", "liveCapEnvMask", "liveRestoreEnvMask",
  "liveDashMph", "liveDMph", "liveChosenMph", "liveTMph", "livePolicyState", "livePolicyTargetMph",
  "liveTapsRequested", "liveTapsConfirmed", "liveTapsLate", "liveTapsMissed", "liveLastLatencyMs",
  "liveUnknownChanges", "liveBudgetUsed", "liveReversals", "liveBudgetStops", "liveLockoutLeftS", "liveLowNoCapS",
  "liveWatchdogNear", "liveWatchdogLead", "liveWatchdogCap", "liveMessage", "liveErrorCount", "liveTestStep",
  # DASM tap, log only: all 0 on a log from before the tap (logicVersion below 51, dasmTapState 0)
  "dasmRangeM", "dasmTargetKph", "dasmFlags", "dasmRangeAgeMs", "dasmSpeedAgeMs", "dasmTapState", "dasmTapEvents",
  "dasmTapDropped", "dasmTapUs", "dasmNeededDecel",
]

# Bit names of the three v0.3 masks, lowest bit first (None = unused). See the comments in cereal/custom.capnp.
MASK_BITS = {
  "rawConditions": ("leadDecel", "closing", "predicted", "cutIn", "speedDropCand", "tightGapCand",   # 4, 5: v0.4, log only
                    "cutInBlinkerHeld", "capBlinkerHeld"),                                             # 6, 7: v0.5, log only
  "coastGateMask": ("noLead", "timeGap", "leadFaster", "lowProb", "decelUnder", "closingUnder", "predUnder",
                    "persistence", "driverPause", "belowMinSpeed", "farThreshold"),
  "capGateMask": ("noLead", "timeGap", "notEnterGap", "cleared", "accelHold", "lostTimer", "egoLimit", "driverLimit"),
  "moveBlockMask": ("hysteresis", "dwell", "reversal", "firstSetHeld", "coastNoUp", "floor", "yield", "openWait",   # 7: v0.5
                    "tapGap", "cadence", "accelNotAllowed", "schedFloor"),
  "dasmFlags": ("bit30", "bit42", "das4New", "das5New", "distance", "target", "fault"),   # the DASM tap, log only
}


def decode_masks(row: dict) -> dict:
  """Named 0/1 columns for the v0.3 bit masks of one CSV row, e.g. {"coastGateMask_persistence": 1, ...}. The CSV
  itself keeps the integers."""
  out = {}
  for col, names in MASK_BITS.items():
    try:
      v = int(float(row.get(col) or 0))
    except (TypeError, ValueError):
      v = 0
    for bit, name in enumerate(names):
      if name:
        out[f"{col}_{name}"] = (v >> bit) & 1
  return out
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
  if isinstance(v, int):
    return v
  if hasattr(v, "raw") and hasattr(v, "_as_str"):
    return str(v)
  return v


def _enum(v):
  """Name of an enum value, or its number as text when this checkout's schema does not know it. A log written by
  a later branch can carry enumerants added after this schema (v0.3 added reasons 22 and 23 and a v0.2 reader
  raised "Member was null" on str() of them, v0.3 review finding 3); the row is kept and the raw number says
  which value it was."""
  try:
    return str(v)
  except Exception:
    return str(int(v.raw))


def flatten(rs, log_mono_time: int, t0_ns: int | None = None) -> dict:
  """rs: a RamShadowLog reader (longitudinalPlanSP.ramShadow). Returns a CSV row dict."""
  row = {"logMonoTime": log_mono_time, "t_s": f"{(log_mono_time - (t0_ns or 0)) / 1e9:.3f}"}
  for k in SCALARS:
    v = getattr(rs, k)
    row[k] = _val(v) if not hasattr(v, "raw") else _enum(v)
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
