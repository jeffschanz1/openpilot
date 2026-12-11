# Ram 1500 passive longitudinal shadow (v0, log only)

Branch `ram-shadow-v0.5` (local only until Jeff approves a push to `github.com/jeffschanz1/openpilot`; v0.4, v0.3,
v0.2 and v0.1 are the pushed `ram-shadow-v0.4`, `ram-shadow-v0.3`, `ram-shadow-v0.2` and `ram-shadow-v0.1`) on top of
sunnypilot release-mici v2026.002.002. Install on the comma with `installer.comma.ai/jeffschanz1/ram-shadow-v0.5` once
pushed (v0.4: `.../ram-shadow-v0.4`). v0.3 made the cap target follow the lead's 2 s filtered speed with its own 4 mph hysteresis,
graded the lead-deceleration threshold by time gap, kept the cap out after a driver accel press until traffic clears,
added a range-collapse (cut-in) coast trigger, and appended 35 log fields. v0.4 (`logicVersion` 40) starts a cap only
after its entry test on the lead has held for 1.0 s without a break (`capEntryHeldS`), shortens the cap hold's time
limit from 60 s to 30 s after the last press, and fixes the log: two candidate coast triggers are logged and act on
nothing (`rawConditions` bits 4 and 5), `leadSwitchCount` no longer counts range flicker, a brake that ends an episode
is logged as `driverBrake`, and discarded offsets are counted (`offsetDiscardCount`). v0.5 (`logicVersion` 50) reads
the truck's blinker and uses it twice: the cut-in (range-collapse) coast trigger is off while the blinker is on and for
2 s after, and no traffic cap starts while it is on or for 3 s after (a running cap is left alone). An upward move of
the target waits 2 s instead of 6 s after a downward one while the lead is pulling away at 1.0 m/s or more. The lead's
relative speed is no longer limited to -10 m/s.
The shadow computes what a
cruise-button traffic cap and early coast would do and writes it to `longitudinalPlanSP.ramShadow`
every planner cycle (20 Hz in rlog, 2 Hz in qlog). It sends nothing to the truck.

Code: `sunnypilot/selfdrive/controls/lib/ram_shadow/` (constants, target policy, virtual tap scheduler,
controller). Design and provenance of every constant: `constants.py`.

## Live traffic cap (branch `ram-live-cap-v0`, stage 0, DISARMED unless armed)

This branch also carries the first live step of `docs/live_cap_design.md` (in the project folder, not in this repo): single
accel and decel button taps that hold the set speed a few mph above slower traffic at highway speed and take it back to the
driver's number. It is a laptop build. It has not been pushed, installed or driven, and nothing may arm it on the
truck before the review of hard rule 3 and Jeff's go-ahead for each stage of the design's section 14. (Reviewed once,
`docs/live_cap_v0_review_findings.md`: fit for a disarmed install, not for an armed stage. The fix-up commits that
followed need their own focused review.)

- Disarmed is the default and needs nothing: with no file `/data/ram_live_cap_armed` when plannerd and card start, no live
  object is built in either process, card's control step and the planner's outputs are what `ram-shadow-v0.5` publishes
  (`test_no_actuation_change.py`, `test_live_card.py`), and every `live*` field of the log reads 0.
- Arming is that file with one word, read once by each process when it starts: `test` (the scripted eight-tap test only),
  `once` (the cap, this drive; card removes the file after 60 s and the drive stays armed), `keep` (until the file is removed,
  which disarms within 3 s). The code never creates the file. The kill file below switches everything off, live cap included.
- The kill file is a parked action. Seen in the middle of a drive it stops the shadow before the live step runs, so a cap
  in progress is left where it is, below the driver's number, with no message on the screen.
- A `once` or `test` file can outlive its drive: when the drive ended inside 60 s, when card built no bridge (ICBM on, not a
  Ram, an error), or when the removal failed. plannerd would then be armed again at the next start. After every armed drive
  check that the file is gone (the pre-drive check prints the word).
- As built, no tap is sent in either direction while the gas pedal is pressed, and none at a standstill or (taps up) under
  40 mph. Taps up under the pedal are behind two constants that stay off until Jeff's hand test.
- Read the log of an armed drive with this checkout: a reader on the v0.5 schema raises on the event name `ramLiveCapOff`
  when it formats an event list that holds it. Disarmed drives never hold it.
- Code: `live_constants.py` (every number), `live_arming.py`, `live_policy.py` and `live_controller.py` (plannerd: the request),
  `live_hook.py` (its glue in `shadow.py`), `live_bridge.py` and `live_frame_gate.py` (card: the bridge's own limits and the
  frame gate). Outside this package: the hook in `selfdrive/car/card.py`, eight lines in `longitudinal_planner.py` and one
  alert in `sunnypilot/selfdrive/selfdrived/events.py` ("Traffic cap off").
- Log: `liveArmed`, `liveState`, `liveDMph`, `liveTMph`, `liveTapSeq` and the other `live*` columns of the CSV (comments in
  `cereal/custom.capnp`); the bridge's own state is `carStateSP.ramLiveCapBridge`, written only when card was armed.

## Turning it off and on: the kill file

The switch is the presence of `/data/ram_shadow_disabled`. It is checked every 3 s by the planner; while it
exists the shadow reads no inputs and computes nothing, and every log row carries
`enabled=0, state=disabled, reason=paramOff`.

    ssh comma@<device> 'touch /data/ram_shadow_disabled'   # off, picked up within 3 s, survives reboots
    ssh comma@<device> 'rm /data/ram_shadow_disabled'      # back on

Why a file under `/data` and not a Param: on this prebuilt branch no new Params key is compiled in, and
manager's `Params.clearAll()` deletes every file in `/data/params/d` whose key is unknown, at boot and on
each onroad/offroad transition. A `RamShadowEnabled` file there would vanish on the next start and the
shadow would come back on. `/data` persists across reboots and sunnypilot updates. When a buildable
branch compiles the `RamShadowEnabled` key in, that Param is honoured too.

The shadow is also inert on any car other than RAM_1500_5TH_GEN, and the planner keeps running as stock if
the shadow package fails to import, its constructor raises, or the running schema has no `ramShadow` field
(the hook is wrapped and counted in `cloudlog`).

## Pre-drive check (parked, over ssh)

On the device the interpreter with pycapnp is `/usr/local/venv/bin/python3` (what manager runs); the bare
`python3` on the ssh path lacks it. The `python3` in the commands below means that venv on the device.

    cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 tools/ram_shadow/predrive_check.py

Imports the real planner stack on the device, confirms the schema carries `ramShadow`, reports the kill-file
state, runs the planner through the 2660 synthetic cycles of the safety test's scenario (133 s of driving, a few
seconds to run on a laptop and roughly 20 s on the comma, no CAN) and prints the shadow's `errorCount` (must be 0),
`computeTimeUs`, state histogram and two coverage lines. With the shadow on it fails unless the run reached trafficCap,
earlyCoast, restore, a cap started with the 1.0 s entry wait met, both log-only `rawConditions` bits (4 and 5), and
the v0.5 paths: the blinker input, a range collapse held back by the blinker (`rawConditions` bit 6), a cap start held
back by the blinker (bit 7) with the cap starting when the hold ends, and an upward move let through by the opening
rule (`moveBlockMask` bit 7). Exit code 0 means go. Then, with the truck running but parked, `tmux a`
should show plannerd with no traceback.

## The DASM tap (log only, from logicVersion 51)

The shadow also listens to the `can` service with one read-only subscriber of its own (`ram_shadow/dasm_tap.py`,
design `docs/dasm_logging_design.md` option C) and logs the camera and radar module's own target from two frames on
bus 2: `dasmRangeM` (DAS_4 byte 7, metres, 254 or 255 = no target), `dasmTargetKph` (DAS_5 byte 3), `dasmFlags`
(bit 0 the module has a target, bit 1 target inside about 80 m, bits 2 and 3 a new DAS_4 or DAS_5 frame this cycle,
bit 4 the distance setting, bit 5 target present, bit 6 the tap counted a fault in this cycle and runs on), the age
of each frame, and `dasmNeededDecel`. No decision reads
any of it: the shadow decides exactly as v0.5. `dasmTapState` says what the tap is doing: 1 running, 2 no socket,
3 a fault (after three, off for the drive), 4 switched off because its own cost went over budget (median above 2 ms
per planner cycle over 10 s, or three single calls over 10 ms), 0 off with the shadow. `dasmTapUs` is its cost on
every row. The kill file switches the tap off with the rest, and removing it brings back the same tap in the state
it had: a tap that had switched itself off (3 or 4) stays off until plannerd starts again. The subscriber is opened once, when plannerd starts,
and never again in that process: msgq has 15 reader slots per queue, none is ever given back, and a 16th subscriber
evicts all the others. So a plannerd that starts with the kill file present has no tap until it starts again, also
if the file is removed in between. The pre-drive check runs the tap over a synthetic `can`
feed of the truck's shape, prints its cost per cycle on that machine, and fails if the median is above the budget
or if the real `can` subscriber cannot be opened on the device. It opens that subscriber once and lets it go at
once, and with the device onroad it does not open it at all. Run it offroad, as the install script does. `extract_shadow_log.py` prints the `dasmTapState`
histogram, the count of rows with a tap fault (`dasmTapFaultRows`, flag bit 6; the rlog has every row, the qlog every tenth) and the median, 99th percentile and maximum of `dasmTapUs`. An offline replay has no tap (its dasm columns
are 0).

## Reading the log

    python3 tools/ram_shadow/extract_shadow_log.py -o day1.csv ROUTE--0/qlog.zst ROUTE--1/qlog.zst
    python3 tools/ram_shadow/extract_shadow_log.py -o route.csv --with-can ROUTE--*/rlog.zst

Prints rows, enabled fraction, state histogram, errorCount, compute time, the branch and commit that wrote
the log, and writes one CSV row per planner cycle. `--with-can` joins the camera's DAS_4 set speed,
ACC state and follow-distance setting from the raw CAN stream. Column reference:
`tools/ram_shadow/shadow_csv.py` (`COLUMNS`).

Day-1 health check: `enabled fraction` close to 1 while ACC is on, `errorCount_max` 0, `inputsClamped`
almost always 0, `timeGapForcedRelease` rare, `state` cycling through idle / trafficCap / earlyCoast /
restore in traffic, `vClusterMph` equal to the dash.

Read v0.3 logs with a v0.3 (or later) checkout. v0.3 appends 35 fields and two `reason` values (`coastCutIn`,
`capHold`) to the schema. An older checkout reads every old field of a v0.3 row, but pycapnp built from the v0.2
or v0.1 schema raises `RuntimeError: Member was null` on `str()`, `repr()` or `to_dict()` of a row whose `reason`
or `rawTrigger` is one of the two new values, so its extractor and every `tools/analysis` script stop at the
first such row. Nothing on the comma is affected (the device loads the branch's own `custom.capnp`). From v0.3 on
`shadow_csv.flatten` writes the raw number of an enum value its schema does not know instead of raising, so a v0.3
checkout reading a later log keeps every row; a number in the `state`, `reason`, `rawTrigger` or `lastExitCause`
column means "newer than this checkout". `logicVersion` is 0 on v0.1 and v0.2 logs, 31 on v0.3, 40 on v0.4 and 50
on v0.5.

v0.4 appends two fields (`capEntryHeldS`, `offsetDiscardCount`) and no enum value, so a v0.3 checkout reads a v0.4
log without trouble; it only lacks the two columns. Reading the v0.4 columns:

- `rawConditions` bits 4 (16, lead speed drop) and 5 (32, tight gap) are candidate triggers that are logged only.
  `rawTrigger`, `triggerHeldS` and every decision follow bits 0 to 3. Use `rawConditions & 15` where a v0.3 script
  tested the field for "any raw trigger". `shadow_csv.decode_masks` names them `speedDropCand` and `tightGapCand`.
- During the cap entry wait the row reads `state` idle, `reason` `leadNotSlower`, although the lead is slower and the
  cap is only waiting. `capEntryHeldS` above 0 and under 1.0 marks those rows (v0.4 review nit 5). The counter also
  runs while ACC is off, against whatever set speed the dash holds, so it can already be 1.0 on the first engaged row.
- `capHoldActive` is the latch: it stays 1 from the accel press until the hold ends, whether or not a cap was due.
  The time the hold actually kept a cap out is the rows with `reason` `capHold` (batch 4: latch 392 s, effect 185 s).
- `leadSwitchCount`, `leadAgeS` and `leadJumpM` changed their rule in v0.4 (medians over two 0.5 s windows, and a
  lead counts as new only after 1.5 s without one). Do not compare the counts across `logicVersion` 31 and 40.
- `lastExitCause` is `driverBrake` from v0.4 when the brake is pressed on the exit cycle or within 0.5 s after an
  exit logged as `cruiseOff` or `cancel`; v0.3 logged whichever signal arrived first.
- `capGateMask` bit 4 (accel hold) is clear on disengaged rows from v0.4, like `capHoldActive`.

v0.5 appends one field (`blinkerOn`) and no enum value, so a v0.4 or v0.3 checkout reads a v0.5 log; it only lacks
the column. Reading the v0.5 columns:

- `blinkerOn` is the left or right blinker from `carState`, the input behind both blinker rules. It reads 0 on every
  older log, whatever the blinker did.
- `rawConditions` bit 6 (64, `cutInBlinkerHeld`): the range-collapse condition was present and the blinker rule held it
  back (blinker on, or off for less than 2 s). Bit 3 is clear on such a row and `cutInHeldS` does not run.
- `rawConditions` bit 7 (128, `capBlinkerHeld`): no cap is running, the cap start test passes (entry test, 1.0 s entry
  wait, no accel hold) and the blinker is recent (on, or off for less than 3 s). That is all it records. It is set on
  every engaged row where that holds, so also through a driver pause (`pausedOverride`), during a coast (`earlyCoast`)
  and under the minimum speed, where no cap could have started anyway: on the 92 replayed routes that is three of
  every four rows with the bit (1,575 rows: 153 idle, 227 restore, 643 pausedOverride, 552 earlyCoast). "The blinker
  rule alone kept a cap out" is bit 7 on a row with `state` idle and `reason` `leadNotSlower`, or `state` restore.
  Count and score it on those rows only; a count over all rows comes out about four times too high. The bit sits in
  `rawConditions` because `capGateMask` is full. As before, use `rawConditions & 15` for "any raw trigger"; bits 4 to
  7 start nothing.
- `moveBlockMask` bit 7 (128, `openWait`) is not a block: the target moved up on this row because of the opening rule
  (the lead pulling away at 1.0 m/s or more, 2 s since the last downward move, less than the usual 6 s).
- `leadOne_vRel`, `leadTwo_vRel` and `closing` can now read beyond 10 m/s of approach. On v0.4 and older logs the two
  `vRel` columns stop at -10 and `closing` stops at 10 (the old upper limit of `vRel` was 150, so only an approach was
  cut off), and such a row added to `inputsClamped`.

Schema caveat: `ramShadow` is field `@8` of this fork's `LongitudinalPlanSP`. If upstream sunnypilot later
adds its own `@8`, logs from that branch would decode here as nonsense and this fork's logs would decode
wrongly there. The extractor prints the writing branch and warns when it is not a `ram-shadow` branch;
check it before trusting a CSV.

## Replaying and tuning offline

    python3 tools/ram_shadow/replay_shadow.py -o replay.csv ROUTE--*/rlog.zst

Re-runs the shadow over the logged inputs with the current code and constants, ignoring the device kill
file. Given the same inputs it reproduces the on-device decisions cycle for cycle (tested), so edit
`constants.py`, replay, and compare CSVs to tune without driving. `--force-platform` runs on logs from
other cars.

The last segment of every drive is cut mid-message when the car shuts off. Both tools read every complete
event before the cut, end that file's iteration, print one line to stderr and report `truncated_files: 1`
and `truncated_bytes` (the dropped tail, a few hundred bytes on Jeff's drives) in the summary. The reader
re-parses the capnp framing before accepting a cut: a damaged size word mid-file raises with the byte offset
and the claimed size instead of silently dropping the rest of the file.

## Tests

    python3 -m pytest sunnypilot/selfdrive/controls/lib/ram_shadow/tests

On a machine without the native build (x86 with the prebuilt tree) add
`--noconftest -p no:randomly -p no:xdist -c /dev/null` and set `PYTHONPATH` to the repo root; the
tests install pure-Python stand-ins for msgq, Params and the MPC when the real modules fail to import.
