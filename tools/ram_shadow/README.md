# Ram 1500 passive longitudinal shadow (v0, log only)

Branch `ram-shadow-v0` on top of sunnypilot release-mici v2026.002.002. The shadow computes what a
cruise-button traffic cap and early coast would do and writes it to `longitudinalPlanSP.ramShadow`
every planner cycle (20 Hz in rlog, 2 Hz in qlog). It sends nothing to the truck.

Code: `sunnypilot/selfdrive/controls/lib/ram_shadow/` (constants, target policy, virtual tap scheduler,
controller). Design and provenance of every constant: `constants.py`.

## Turning it off and on

The gate is `RamShadowEnabled`, default on. On this prebuilt branch the key is not compiled into Params,
so write the file Params would use:

    ssh comma@<device> 'echo -n 0 > /data/params/d/RamShadowEnabled'   # off, picked up within 3 s
    ssh comma@<device> 'rm /data/params/d/RamShadowEnabled'            # back to default (on)

The shadow is also inert on any car other than RAM_1500_5TH_GEN.

## Reading the log

    python3 tools/ram_shadow/extract_shadow_log.py -o day1.csv ROUTE--0/qlog.zst ROUTE--1/qlog.zst
    python3 tools/ram_shadow/extract_shadow_log.py -o route.csv --with-can ROUTE--*/rlog.zst

Prints rows, enabled fraction, state histogram, errorCount, compute time, and writes one CSV row per
planner cycle. `--with-can` joins the camera's DAS_4 set speed and follow-distance setting from the
raw CAN stream. Column reference: `tools/ram_shadow/shadow_csv.py` (`COLUMNS`).

Day-1 health check: `enabled fraction` close to 1 while ACC is on, `errorCount_max` 0, `state`
cycling through idle / trafficCap / earlyCoast / restore in traffic, `vClusterMph` equal to the dash.

## Replaying and tuning offline

    python3 tools/ram_shadow/replay_shadow.py -o replay.csv ROUTE--*/rlog.zst

Re-runs the shadow over the logged inputs with the current code and constants. Given the same inputs
it reproduces the on-device decisions cycle for cycle (tested), so edit `constants.py`, replay, and
compare CSVs to tune without driving. `--force-platform` runs on logs from other cars.

## Tests

    python3 -m pytest sunnypilot/selfdrive/controls/lib/ram_shadow/tests

On a machine without the native build (x86 with the prebuilt tree) add
`--noconftest -p no:randomly -p no:xdist -c /dev/null` and set `PYTHONPATH` to the repo root; the
tests install pure-Python stand-ins for msgq, Params and the MPC when the real modules fail to import.
