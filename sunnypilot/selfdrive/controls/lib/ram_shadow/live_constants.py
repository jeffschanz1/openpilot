"""
Every number of the live traffic cap (docs/live_cap_design.md, v2 with its revisions up to v2.4 of 2026-12-11), in one place.

Kept apart from constants.py on purpose: constants.py is checksummed into the shadow's log (constantsCrc) and pinned
by a test together with LOGIC_VERSION, and the shadow instance must stay exactly what ram-shadow-v0.5 ran. Nothing
in this file is read unless the live cap was armed when the process started.

Two processes use this file and must not share a decision: the controller in plannerd reads the LIVE_* names, the
tap bridge in card reads the BR_* names. Where both hold the same limit the two names are separate constants so
that a change to one side is a visible change (the design's rule is that the controller is at least as strict as
the bridge, tests/test_live_bridge.py checks the pairs).

This module imports nothing.
"""

LIVE_LOGIC_VERSION = 2          # logged as liveLogicVersion on armed rows. 1 = the stage 0 laptop build through its first
                                # fix-up and the findings F1 to F3 (never driven, never armed). 2 = with the fix-up of
                                # 2026-12-11 after the review of F1 to F4: the release of ignored decel taps (S1), the cap
                                # off for the drive after the third stop 21 (N7) and stop causes 22 and 23, the core's own
                                # refusal of a speed that is not finite (N9). Bump it with every change to armed behaviour
                                # or to a LIVE_* or BR_* constant; tests/test_live_controller.py pins it.

# --- arming (section 4.4) -------------------------------------------------------------------
ARM_FILE = "/data/ram_live_cap_armed"   # one word: test, once or keep. Never created by this code. Outside
                                        # /data/params/d for the reason given at constants.KILL_FILE.
ARM_NONE, ARM_TEST, ARM_ONCE, ARM_KEEP = 0, 1, 2, 3
ARM_WORDS = {"test": ARM_TEST, "once": ARM_ONCE, "keep": ARM_KEEP}
ARM_FILE_MAX_BYTES = 16         # a longer file is not an arming word
ARM_CONSUME_AFTER_S = 60.0      # card removes a test or once file this long after card started
ARM_KEEP_POLL_S = 3.0           # a keep arming is disarmed within this long of the file going away (plannerd side)

# --- stage (section 14). Stage 4 numbers need their own reviewed commit ---------------------
LIVE_LOCKOUT_S = 60.0           # no cap for this long after a physical speed button (stage 3. Stage 4: 30)
LIVE_DOWN_INTERVAL_S = 1.0      # one tap down per second (stage 3. Stage 4: 0.5)
LIVE_UP_INTERVAL_S = 1.1        # one tap up per second. 1.1 and not 1.0: the bridge's own limit is one accel tap in any
                                # 1.0 s, measured on card's clock from the step the tap really started (up to 0.05 s after
                                # the request), so at exactly 1.0 s a request can be refused on timing jitter alone
LIVE_REQUEST_MIN_S = 0.5        # never two requests closer than this, whatever the intervals say (bridge: 0.30)

# --- envelopes (sections 4.2 and 4.3) --------------------------------------------------------
LIVE_ENGAGE_AGE_S = 5.0         # no tap in the first 5 s of an engagement
LIVE_ENGAGE_SETTLE_S = 0.2      # D is the dash after this long (pre-work item 5: the number never moved later)
LIVE_BAND_ENTER_MPH = 55.0      # speed band: enter at 55 mph or more ...
LIVE_BAND_ENTER_S = 5.0         # ... held this long
LIVE_BAND_LEAVE_MPH = 50.0      # ... leave below 50 mph. Also: no tap down with the truck under this
LIVE_D_MIN_MPH = 55             # the driver's target must be at least this for a cap
LIVE_FLOOR_MPH = 50             # T never below, no tap down with the dash at or below
LIVE_UP_MIN_MPH = 42            # review S3: no tap up with the truck under this or at a standstill (bridge: 40). It is
                                # LIVE_FLOOR_MPH minus LIVE_WATCHDOG_MAX_OVER_MPH, the lowest speed at which the pace
                                # rules below could ask for one anyway, made a rule of its own
LIVE_OFFSET_MAX_MPH = 10        # D minus dash never more than this
LIVE_LEAD_CONT_S = 2.0          # the lead must have been valid without a break this long before a cap can start
LIVE_BLINKER_HOLD_S = 3.0       # no tap down with the blinker on or within this long of it
LIVE_BUTTON_QUIET_S = 1.5       # no tap within this long of a physical cruise button
LIVE_GAS_QUIET_S = 2.0          # no tap down within this long of the gas pedal
LIVE_TAPS_UP_UNDER_GAS = False  # OFF since the fix-up of 2026-12-11 (review S4): no tap at all under the gas pedal, and
                                # none until LIVE_GAS_QUIET_S after release. The revision of 2026-12-10 had it on (Jeff's
                                # answer to question 15: taps up toward D continue under the pedal). Nobody knows what the
                                # camera module does with an accel press while the pedal holds the truck above the set
                                # speed. On several makes that press stores the current speed, which would put the dash
                                # above D in one step. Jeff's hand test (docs/jeff_backlog.md) decides. Turning it back
                                # on is its own reviewed commit, together with BR_ACCEL_UNDER_GAS
LIVE_INPUT_MAX_AGE_S = 0.2      # carState, radarState and modelV2 must each be younger than this
LIVE_INPUT_BAD_CAP_OUT_S = 1.0  # stale or invalid radarState or modelV2 for longer than this ends the cap
LIVE_PLANNER_GAP_S = 0.15       # a planner cycle longer than this: no request, cap taps out for LIVE_BUDGET_OUT_S
LIVE_DASH_SETTLE_CYCLES = 2     # the dash must read the same for this many planner cycles before a change is classified
LIVE_REQUEST_DASH_STEADY_S = 0.15  # ... and for this long before a tap is asked for, ON CARD'S CLOCK: the stamp of the
                                # carState this cycle read, minus the stamp of the carState in which the new value was
                                # first seen (review F3; it was four planner cycles, and planner cycles that arrive
                                # bunched after a late one can span far less than that). The bridge classifies a change
                                # BR_DASH_SETTLE_S (0.1 s) after it on the same clock and refuses a request that comes
                                # sooner. Found in the fix-up of review S2: with a module that answers after 1.6 s the
                                # next request left in the cycle that confirmed the last tap and was refused as stale,
                                # and a refused accel request now counts for good. 0.05 s more than the bridge's 0.1:
                                # the planner first sees a change in a carState stamped at or after the card step in
                                # which the bridge saw it, and the bridge's own clock reading of that step is taken a
                                # moment after the stamp

# --- taps, attribution and latches (sections 5, 8 and 10) -----------------------------------
LIVE_CONFIRM_DOWN_S = 1.0       # the next tap down waits for confirmation or this long
LIVE_CONFIRM_UP_S = 2.0         # the next tap up waits for confirmation or this long
LIVE_TAP_EXPIRE_S = 2.0         # a tap with no matching dash change after this long is a missed tap (either direction)
LIVE_MISSES_IN_A_ROW = 2        # hard latch
LIVE_UNKNOWN_LATCH_N = 2        # a second unknown dash change in one drive is a hard latch
# Review S2: an accel tap that was never seen to land counts against D for the rest of the engagement (the bridge
# counts it against R the same way). When that leaves the dash under D with no tap up left to ask for, the engagement
# is stopped with the message. There is no constant for it: the count has no time limit.
LIVE_UP_UNANSWERED_STOPS_DRIVE = 3   # review N7: the third such stop in one drive also turns the cap off for the drive
                                # (stop cause 23), as the third budget stop does. Each stop needs Jeff's press, so a unit
                                # that keeps ignoring an accel tap would otherwise give a stop and a message every cycle
# Review F1: a decel tap that was never seen to land counts against the offset and the floor the same way. Review S1
# (2026-12-11, v2.4): that count is released again, one tap at a time, when the tap is old and the dash is settled
# back at D, so a camera unit that ignores a tap now and then does not make the cap fade out over a long engagement:
LIVE_DOWN_RELEASE_AGE_S = 62.0  # ... the oldest entry of the list of decel taps not seen to land was asked for at least
                                # this long ago (bridge: 60 s from its first frame). A landing always takes the OLDEST
                                # entry off the list, so with one ignored tap the entry left is the LAST decel tap of
                                # that cap: the wait is counted from the newest tap that could still be out ...
LIVE_DOWN_RELEASE_QUIET_S = 6.0 # ... and the dash has read D, unchanged, with no tap asked for and none waiting, for this
                                # long (bridge: 5 s at R). Both numbers are above the bridge's so that the bridge has
                                # always released first and the controller never asks for a tap the bridge refuses
LIVE_DOWN_RELEASE_MAX_DRIVE = 15   # at most this many released in one drive (bridge: 20). With the limit reached and
                                # one more old tap to release, the cap is off for the drive with the message (stop
                                # cause 22): a unit that ignored 16 taps down is not one to go on tapping at
LIVE_DROP_AFTER_TAP_S = 2.0     # ACC dropping or faulting this soon after a tap, not by the driver, is a hard latch
LIVE_DRIVER_DROP_S = 1.0        # an ACC drop within this long of a brake press or a physical cancel is the driver's
LIVE_BUDGET_TAPS = 30           # cap budget: this many cap taps ...
LIVE_BUDGET_REVERSALS = 4       # ... or this many reversals among them ...
LIVE_BUDGET_WINDOW_S = 60.0     # ... in any window of this length ...
LIVE_BUDGET_OUT_S = 60.0        # ... puts the cap out for this long
LIVE_BUDGET_STOPS_DRIVE = 3     # the third budget stop turns the cap off for the drive (after the restore)

# --- restore (section 6) ---------------------------------------------------------------------
LIVE_RESTORE_MARGIN_MPH = 5.0   # the dash is raised to at most the truck's speed plus this (the shadow's RESTORE_MARGIN_MPH)
LIVE_RESTORE_STEP_MPH = 3.0     # a step is taken when that target is this far above the dash, or reaches D
LIVE_RESTORE_DWELL_S = 6.0      # no tap up for this long after the last tap down (the shadow's REVERSAL_DWELL_UP_S)
LIVE_WATCHDOG_S = 30.0          # dash below D outside a cap for this long with no tap up: the watchdog taps up ...
LIVE_WATCHDOG_INTERVAL_S = 2.0  # ... one tap every 2 s ...
LIVE_WATCHDOG_MAX_OVER_MPH = 8.0   # ... while the dash is at most this far above the truck
LIVE_WATCHDOG_NEAR_MPH = 3.0    # logged apart: firings with the dash within this of the truck mean the margin is wrong
LIVE_CAP_WATCHDOG_S = 20.0      # section 9.1 item 3: T below D this long with only the truck-speed limit in the way ...
LIVE_CAP_WATCHDOG_MAX_MPH = 6   # ... allows one move to at most this far above the dash, once per LIVE_CAP_WATCHDOG_S

# --- screen message (section 10) --------------------------------------------------------------
LIVE_MESSAGE_S = 0.5            # the event is published this long; the alert itself stays 6 s (events.py)

# --- tap test (section 14, arming word test) --------------------------------------------------
TEST_STEADY_S = 10.0            # steady ACC, 55 mph or more, no lead, no press, before the first tap
TEST_PAUSE_S = 5.0              # wait between the groups of the script
TEST_INTERVAL_S = 1.1           # taps inside a group (see LIVE_UP_INTERVAL_S for the 0.1)
TEST_SCRIPT = (-1, 0, +1, 0, -1, -1, -1, 0, +1, +1, +1)   # 0 is a pause of TEST_PAUSE_S; eight taps in all

# --- the bridge's own limits (section 7.1), read in card only ---------------------------------
BR_SETTLE_S = 0.2               # R is the dash this long after ACC engaged
BR_ENGAGE_AGE_S = 5.0           # no tap in the first 5 s of an engagement
BR_BUTTON_QUIET_S = 1.5         # no tap within this long of a physical cruise button; R is retaken at its end
BR_FLOOR_MPH = 50               # no decel tap with the dash at or below this, or the truck under it
BR_OFFSET_MAX_MPH = 10          # no decel tap with the dash this far or more below R
BR_ACCEL_MIN_MPH = 40           # review S3: no accel tap with the truck under this, and no tap at all at a standstill
                                # (cruiseState.standstill or carState.standstill). Where the number comes from: a dash
                                # lowered by a tap is at BR_FLOOR_MPH or more, and the controller's restore and watchdog
                                # keep the dash at most 8 mph above the truck, so the real controller never asks for an
                                # accel tap under 42 mph (LIVE_UP_MIN_MPH). 2 mph of room for the two clocks
BR_ACCEL_UNDER_GAS = False      # OFF since the fix-up of 2026-12-11 (review S4, see LIVE_TAPS_UP_UNDER_GAS): the gas
                                # pedal blocks every tap and ends an open one. True: it blocks decel taps only
BR_MIN_GAP_S = 0.30             # between the start of two taps
BR_MAX_DOWN_PER_S = 2
BR_MAX_UP_PER_S = 1
BR_RATE_WINDOW_S = 1.03         # the "per second" of the two limits above, on the bridge's clock. Taps are timed from the
                                # step the level was raised, and the stock sender can put the first frame on the bus one
                                # wheel frame (20 ms) later, so a window of exactly 1.0 s let two accel taps start 0.98 s
                                # apart on the bus (found by the independent oracle, tests/test_live_oracles.py)
# (review S2: there is no BR_UNCONFIRMED_S any more. An own accel tap that has not been seen to land counts against R
# until R is taken again, with no time limit.)
# Review S1 (2026-12-11, v2.4): an own decel tap not seen to land is released from the count of the offset and floor
# rows when ALL of this holds. The entry at the head of the list (see BridgeCore._down_open: a landing always takes
# the oldest entry off, so the entries left are never older than the taps that are really still out) is at least
# BR_DOWN_RELEASE_AGE_S old. The dash reads R and has not changed for BR_DOWN_RELEASE_QUIET_S. No own tap of either
# direction had a frame in that time and none is open or waiting. The bridge is not stopped or latched.
# What it keeps of review F1: with a camera unit that answers a tap within BR_DOWN_RELEASE_AGE_S of its first frame,
# or never, own taps cannot take the dash under R minus BR_OFFSET_MAX_MPH or under BR_FLOOR_MPH, whatever the
# controller asks, because every tap that can still land is still counted. A unit that answers LATER than that (the
# measured answer time is 0.08 s) can exceed the two limits by at most BR_DOWN_RELEASE_MAX_DRIVE mph in a whole drive,
# and its first late landing is an unknown change that stops the engagement, the second a latch.
BR_DOWN_RELEASE_AGE_S = 60.0
BR_DOWN_RELEASE_QUIET_S = 5.0
BR_DOWN_RELEASE_MAX_DRIVE = 20  # taps released in one drive, at most. After that the count of review F1 has no release
BR_OWN_TAP_WINDOW_S = 2.0       # a dash change this soon after an own tap is that tap's (or a misread)
BR_BUDGET_60S = 45
BR_BUDGET_600S = 200
BR_UNKNOWN_LATCH_N = 2
BR_SEQ_FAULT_LATCH_N = 3
BR_TIMING_END_LATCH_N = 3
BR_DROP_AFTER_TAP_S = 2.0
BR_DRIVER_DROP_S = 1.0          # an ACC drop within this long of a brake press or a physical cancel is the driver's
BR_DROP_JUDGE_S = 0.5           # ... judged this long after the drop, when the brake has had time to show (or at once,
                                # if ACC is engaged again before that). Review nit N2: the bridge read LIVE_DRIVER_DROP_S
                                # and the shadow's LOG_BRAKE_EXIT_S for these two
BR_REQUEST_MAX_AGE_S = 0.2      # a longitudinalPlanSP message older than this asks for nothing
BR_START_WAIT_S = 0.05          # an accepted request must meet a wheel-counter step within this long, or it lapses
BR_FRAMES_PER_TAP = 5           # the frame gate's count of pressed frames really in the frame list closes the tap
BR_STEPS_PER_TAP_MAX = 6        # the first half's own count: steps in which it raised the level. One more than the frames,
                                # because the stock sender skips a step when the wheel counter happens to equal the counter
                                # of the last frame it sent (always the case for taps 2.0 s apart: 100 wheel frames, and
                                # 100 minus the 4 of a tap is a multiple of 16)
BR_STEP_GAP_MAX_S = 0.025       # a card step later than this ends an open tap for good (placeholder sized by pre-work
                                # item 10: no gap over 25 ms in 1.74 million engaged steps. 30 ms is an open question)
BR_TAP_MAX_S = 0.150            # an open tap is ended this long after its first step
BR_DASH_SETTLE_S = 0.1          # the dash must read the same this long before the bridge classifies a change
BR_TEST_MAX_TAPS = 8            # arming word test: at most this many taps in the drive ...
BR_TEST_OFFSET_MAX_MPH = 3      # ... and no decel tap with the dash this far or more below R
BR_ADDR_BUTTONS = 0xB1
BR_BUS_BUTTONS = 2
