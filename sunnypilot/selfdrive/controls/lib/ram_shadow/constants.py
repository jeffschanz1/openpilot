"""
Every threshold, margin and timing used by the Ram shadow, in one place.

Provenance tags on each value:
  [fleet]       measured from 2,417 commaCarSegments Ram 1500 segments
                (scratchpad/ccs/res/*.csv, summary.json; see ram1500_passive_longitudinal_brief.md section 3)
  [feasibility] handoff/feasibility_report.md (section letter given)
  [redneck]     handoff/redneck_comparison.md, StarPilot Redneck Cruise used as a design reference only
  [vision]      camera-vs-radar lead accuracy table in the brief, section 4 (sedans, not a Ram)
  [sunnypilot]  value already used by sunnypilot code
  [guess]       no data yet; tune from Jeff's passive-phase logs

This module has no imports from openpilot so the pure logic can run anywhere.
"""

MPH_TO_MS = 0.44704
KPH_TO_MS = 1.0 / 3.6
MS_TO_MPH = 1.0 / MPH_TO_MS
MS_TO_KPH = 3.6

DT_PLANNER = 0.05  # s. plannerd runs on modelV2 at 20 Hz. [sunnypilot] common/realtime.py DT_MDL

# --- set-speed authority -------------------------------------------------------------------
V_FLOOR_MPH = 20.0              # [fleet] minimum set speed ever observed while engaged (summary.json min_set_mph_active);
                                # matches sunnypilot ICBM get_minimum_set_speed (30 km/h metric).
V_FLOOR_KPH = 30.0              # [sunnypilot] ICBM metric floor.
V_MIN_ACTIVE_MPH = 25.0         # [guess] floor plus a 5 mph band where set-speed changes have no authority
                                # (feasibility F.5: "nothing in traffic below about 25 mph").
V_CRUISE_UNSET = 255.0          # [sunnypilot] cruise.py; the planner treats 255 km/h as "no opinion".

# --- virtual tap channel (what a real sender would have to do) -----------------------------
TAP_PRESS_S = 0.10              # [fleet] press >= 100 ms accepted 98% of the time (feasibility C, n=440).
TAP_GAP_S = 0.15                # [fleet] interval >= 150 ms between taps accepted 95 to 98%; < 150 ms only 60%.
TAP_PRESS_MAX_S = 0.30          # [fleet] a held button snaps to the next multiple of 5 mph at ~0.78 s; the brief says never
                                # exceed ~0.7 s. 0.3 s leaves a wide margin and is asserted, not just clipped.
TAP_LATENCY_S = 0.08            # [fleet] wheel press to DAS_4 set-speed change: median 80 ms, p95 101 ms, max 440 ms.
TAPS_PER_SECOND_MAX = 4         # [fleet] derived: 0.10 on + 0.15 off = 0.25 s per tap; feasibility C ceiling "4 to 5".
TAPS_PER_SECOND_MAX_ACCEL = 2   # [drive 2] raising the set speed is never urgent; half cadence halves the dash flicker of a
                                # restore and slows the surge it would cause. Decel taps keep TAPS_PER_SECOND_MAX.
TAP_STEP_UNITS = 1              # [fleet] 533/584 accel taps and 227/243 decel taps moved the set speed by exactly 1 mph.

# --- lead gating ---------------------------------------------------------------------------
LEAD_PROB_MIN = 0.5             # [sunnypilot] radard publishes a vision lead only above 0.5; brief: treat low prob cautiously.
LEAD_MAX_DIST_M = 60.0          # [vision] median range error 1.5 m to 60 m, 3.3 m at 60 to 80 m, 7.7 m beyond 80 m.
LEAD_V_FILTER_TAU_S = 0.5       # [guess] vLead noise 0.6 to 0.9 m/s inside 60 m [vision]; smooth before thresholding.
LEAD_LOST_HOLD_S = 1.5          # [guess] radard decays lead prob with a 0.2 s tau; wait longer before calling traffic clear.
CAP_LEAD_FILTER_TAU_S = 2.0     # [batch 2] lead speed filter for the cap's enter and exit tests only (the cap target keeps
                                # LEAD_V_FILTER_TAU_S). On route 1b the 0.5 s filter wandered about 3 mph on a steady follow
                                # and flipped the cap in and out every few seconds. Set by the v0.2 sweep (docs/v0.2_progress.md).

# --- traffic set-speed cap -----------------------------------------------------------------
CAP_MARGIN_MPH = 3.0            # [fleet] set-raise events: truck within ~6 mph below set -> median accel 0.15 m/s2, peak 0.43;
                                # 6 to 10 mph below -> median 0.40, peak ~0.99. 3 mph plus the 2 mph hysteresis stays inside 6.
                                # [redneck] departure boost is 1.25 to 3.0 mph, consistent.
CAP_ENTER_GAP_MPH = 6.0         # [batch 2] only cap when the lead is at least this much slower than the driver's target. Was 5
                                # [guess]; the v0.2 sweep (tau 2 s filter) gives moves 2.2 to 1.95 and reversals 1.0 to 0.87 per
                                # ACC minute at 6, with the exit gap at 2 or 3 making no difference. Coast metrics unchanged.
CAP_EXIT_GAP_MPH = 2.0          # [guess] hysteresis against CAP_ENTER_GAP: traffic is "clear" once the lead is within 2 mph.
CAP_TIME_GAP_MAX_S = 3.5        # [guess] between Redneck's 1.8 s departure headway and its 4.0 s coast headway.
CAP_HYST_MPH = 3.0              # [feasibility F.4] "hysteresis (several mph)" so the dash does not chatter. [drive 2] at 2 mph the
                                # cap followed a wobbling flow in 2 mph steps every 3 to 7 s (349 to 391 s); 3 mph is one tap more
                                # per move and roughly half the moves.
CAP_EGO_MARGIN_MPH = 6.0        # [batch 3] the cap target follows the lead (2 s filter) plus CAP_MARGIN_MPH and is limited to the
                                # truck's own speed plus this, the surge limit. v0.2 used the lower of ego and lead plus 3,
                                # which in closed loop cannot move up once the hysteresis is wider than the margin, because a
                                # truck held by its set speed never runs above it (docs/v0.3_recommendations.md section 5).
CAP_TARGET_HYST_MPH = 4.0       # [batch 3] hysteresis for target moves inside trafficCap only; the coast ramp and the restore
                                # keep CAP_HYST_MPH. Batch 3 (88% highway): the cap spent 40% of ACC time following traffic
                                # waves at 3.3 moves and 1.4 reversals per ACC minute. Sweep results/v0.3_sweep: 4 gives about
                                # 2.3 and 1.0 on that batch, 5 gives 2.0 and 0.9. Jeff chose 4 (tighter tracking).
CAP_ACCEL_HOLD_S = 30.0         # [batch 4] 30 s since v0.4, was 60. On v0.3 the hold was mostly started by Jeff engaging at the
                                # truck's speed and tapping up to his number (12 of 14 holds within 3 s of engaging, 88 of 105
                                # presses within 5 s), which kept the cap out for a minute behind slower traffic. Replay over
                                # 56 routes with the entry wait (docs/v0.4_recommendations.md section 4, option B, Jeff's
                                # choice 2026-11-25): surge coverage 0.78 to 0.82, cap wanted but held out 626 to 395 s, no
                                # added pull-down right after a press, moves 1.52 to 1.59 and reversals 0.57 to 0.61 per ACC
                                # minute, coast lines unchanged. The cost: 6 cap entries with a first drop of 10 mph or more
                                # against 4, and on route 25 (event 24) the cap returns 30 s after the press with a 6 mph
                                # drop where the 60 s limit gave none. 15 s was rejected (13 mph drop there).
                                # [batch 3] after the driver raises the set speed the cap stays out until traffic has cleared once
                                # (lead within CAP_EXIT_GAP_MPH of the set speed, or no lead for LEAD_LOST_HOLD_S) or this long
                                # has passed. Route 25 at 288 s (video event 24): 1.5 s after Jeff pressed accel 66 to 72 behind
                                # a 45 mph lead in a releasing jam, the cap tapped the virtual dash 20 mph back down. 21 such
                                # drops of 5 mph or more in 206 presses over 228 ACC minutes. Jeff chose the latch with a time
                                # limit (60 s in v0.3) over a plain 10 s hold-off (v0.3 recommendations section 6, option C). Early coast is not
                                # held. 0 switches the hold off. The limit runs from the LAST press: each further press is a
                                # new request and re-arms it (replay over 40 routes at 60 s: 80 holds, median 4.6 s, 9 ran to
                                # the limit, longest 78.8 s).
CAP_ENGAGE_SETTLE_S = 0.2       # [batch 1 to 3] set-speed steps in the first 0.2 s of an engagement are not accel presses. On
                                # the truck the set speed can reach carState after the engaged flag: of 161 engagements on the
                                # 40 routes, 15 showed the previous value on the first engaged cycle and the new one 0.05 s
                                # later (20 more went 0 to the set speed the same way) and one took 0.10 s; the earliest real
                                # accel tap after an engagement came at 0.25 s. Without the window a resume to 55 mph behind
                                # a 45 mph lead read as a press and held the cap out for 60 s (v0.3 review finding 2).
CAP_ENTER_PERSIST_S = 1.0       # [batch 4] a cap may start only after the entry test on the lead (valid, inside the time gap,
                                # CAP_ENTER_GAP_MPH slower than the set speed) has been true on every cycle for this long. v0.3
                                # started a cap on one 0.05 s frame of a lead hovering at LEAD_MAX_DIST_M or glimpsed in a lane
                                # change: route 3c at 442.7 s on video (set speed 72 to 66 three seconds before Jeff signalled
                                # to pass) and route 42 at 886.7 s (three taps down and three up). Replay over 56 routes
                                # (docs/v0.4_recommendations.md section 3): cap episodes of 8 s or less on a mostly invalid lead
                                # 14 to 2, all seven batch 4 events gone, moves 1.62 to 1.52 and reversals 0.67 to 0.57 per ACC
                                # minute, cap time down 4%, no coast number changed. Flat from 1.0 to 2.0 s; 0.5 s leaves route
                                # 3c. Staying in a cap and the cap target are unchanged. 0 switches the wait off.
CAP_ENTER_HELD_MAX_S = 60.0     # the counter behind CAP_ENTER_PERSIST_S (logged as capEntryHeldS) stops counting here.
CAP_BLINKER_HOLD_S = 3.0        # [batch 6] no cap may START while the truck's own blinker is on or for this long after it goes
                                # off. Route 65 at 1065.2 s on video: Jeff signalled left at 1064.0 s and at 1065.5 s the cap came
                                # in and tapped the virtual dash 69 to 65 while he was changing lanes. The live-cap design's
                                # envelope already refuses a cap start within 3 s of a blinker, so with this the shadow's log
                                # shows what the live cap would do. Replay over 92 routes (docs/v0.6_recommendations.md section
                                # 4.2): caps started within 3 s of a blinker 16 to 0, cap time 111.1 to 110.3 minutes, moves
                                # 1.75 to 1.74 and reversals 0.69 to 0.68 per ACC minute, no exit line moves. A running cap is
                                # left alone: ending a cap on a blinker was rejected twice (v0.4, v0.5) because Jeff signals
                                # often while staying behind the same traffic. A negative value switches the rule off.
DWELL_DOWN_S = 1.0              # [feasibility F.4] "minimum dwell between changes (seconds, not frames)"; drop faster than raise.
DWELL_UP_S = 3.0                # [feasibility C] a slower restore than drop is the mechanism that reduces the surge.
REVERSAL_DWELL_UP_S = 6.0       # [drive 2] an upward target move must wait this long after the last downward move, across
                                # states. Replay showed coast drops of 7 to 9 mph undone by a full restore 1 to 2 s later,
                                # then another coast (236 to 291 s, 400 to 406 s): three reversals in 50 s.
REVERSAL_DWELL_UP_OPEN_S = 2.0  # [batch 6] the opening rule's wait: while the lead is opening (see OPEN_CLOSING_MS just below), an
                                # upward move after a downward one waits this long in place of REVERSAL_DWELL_UP_S.
OPEN_CLOSING_MS = 1.0           # [batch 6] the opening rule's test: inside trafficCap or restore, the lead is "opening" while it
                                # is valid and its filtered closing speed is at or under minus this (it pulls away at 1.0 m/s
                                # or more). Then an upward move after a downward one waits REVERSAL_DWELL_UP_OPEN_S, and an
                                # upward first set of the state is held only that long. Route 71 at 811 s on video: a close
                                # cut-in, the coast walked the virtual dash 71 to 59, the car pulled away at 1.0 to 1.8 m/s and
                                # the cap that took over wanted 67 to 69 at once, but the number stayed at 59 for 6 s. Replay
                                # over 92 routes (docs/v0.6_recommendations.md section 4.3): seconds with the cap target 3 mph or
                                # more under the truck and the lead not closing 78 to 46, moves 1.75 to 1.76 per ACC minute,
                                # reversals unchanged, no exit line moves. Flat from 2 to 3 s of wait; at 0.5 m/s reversals
                                # start to move, at 1.5 m/s the gain is half. The weakest evidence of the v0.5 changes (one video
                                # event and a replay metric). OPEN_CLOSING_MS of 1e9 switches the rule off.
REVERSAL_DWELL_DOWN_S = 3.0     # [drive 2] a downward move inside trafficCap or restore after an upward one waits this long.
                                # The first target of a newly entered state is never held downward, so entering earlyCoast
                                # (or a cap below a just-restored target) is immediate and coast timing is unchanged.

# --- early coast ---------------------------------------------------------------------------
COAST_TIME_GAP_MAX_S = 4.0      # [redneck] proactive-coast headway; redneck_comparison section 2: "about right" given DASM lag.
COAST_CLOSING_MIN_MS = 2.5      # [batch 2] closing is the secondary trigger since v0.2. Was 1.0 [redneck comparison: Redneck's
                                # 0.5 mph sits below vision rel-speed noise]. On the truck the vision relative speed flickers
                                # by 1 to 3 m/s on a steady follow (routes 0d, 1b, 08 on video), which made 76 of 93 coasts
                                # false. Sweep results/v0.2/coast_trigger_sweep.md: at 2.5 m/s for COAST_CLOSING_PERSIST_S the
                                # closing trigger adds one false coast to the lead-decel trigger and keeps the approach case.
COAST_CLOSING_REL = 0.06        # [drive 2] closing threshold also scales with ego speed: max(MIN_MS, REL * v_ego). At 70 mph
                                # 15 highway coast calls fired at closing 1.00 to 1.11 m/s and stock never braked; the five
                                # city calls that stock did brake after were at 5.6 to 22% of ego speed, the highway ones at 3%.
                                # 0.06 * 31 m/s = 1.9 m/s at 70 mph, 1.1 m/s at 40 mph; below 37 mph the 1.0 m/s floor applies.
                                # Replay sweep (results/v0.1/sweep*.csv): 0.06 kept all five city true positives; 0.07 started
                                # to delay them.
COAST_PERSIST_S = 0.35          # [drive 1+2] a coast trigger must be present for this much accumulated time before earlyCoast
                                # is entered (once in earlyCoast it acts at once). The brief asked for ~1 s; the replay showed
                                # 1 s turns the 0.75 s lead on the 1043 s brake event into a late call and loses one of five
                                # city true positives, while 0.35 s still removes the sub-0.2 s highway blips (7 of 15 calls).
COAST_CLOSING_PERSIST_S = 1.0   # [batch 2] persistence for the closing trigger alone; the lead-decel and predicted triggers use
                                # COAST_PERSIST_S. Sweep: 0.5 s lets twice the false coasts through at 2.5 m/s, 1.5 s gains nothing.
COAST_TRIGGER_DROPOUT_S = 0.4   # [drive 1] a trigger gap shorter than this does not reset the accumulated time. The lead
                                # flickers invalid during real approaches when it sits near LEAD_MAX_DIST_M (drive 1 at 213 s,
                                # the hard -4 m/s2 stop: valid runs of 2 to 7 frames, gaps up to 6 frames = 0.3 s).
COAST_LEAD_DECEL_MS2 = 0.25     # [batch 3] was 0.2 in v0.2. Over 228 ACC minutes 0.25 keeps all 36 called onsets and removes 19
                                # false coasts, at the cost of 0.25 to 0.5 s of median lead time (1.5 to 1.25 s on batch 3); Jeff
                                # accepted that trade and the lead-time exit line moved to 1.2 s. 0.3 loses 5 catches (rejected
                                # twice). On this truck aLeadK is the model's own lead acceleration (vision-only radard copies
                                # modelV2.leadsV3.a[0]), so its lag is the model's.
                                # [batch 2] primary trigger since v0.2 (checked before closing). Was 0.75 [guess], which never
                                # fired in time on the truck. radard's aLeadK sat near zero on every steady follow that fooled
                                # the closing trigger and read -0.3 to -1.2 a second or more before the stock brake onsets.
                                # Sweep over 79 ACC minutes (results/v0.2/coast_trigger_sweep.md): 0.2 catches 16 of 40 stock
                                # onsets (v0.1: 15) with 19 false coasts (76); 0.3 reaches precision 0.55 but drops to 12 caught.
COAST_FAR_TIME_GAP_S = 2.0      # [batch 3] beyond this time gap the lead-decel trigger needs COAST_FAR_LEAD_DECEL_MS2. No true coast
                                # on batch 3 started above a 2.0 s gap and Jeff's town following gap is about 2.1 s
                                # (results/following_gap.md), so far-gap blips of aLeadK were false coasts: 15 fewer over 228 ACC
                                # minutes with no true coast and no catch lost. A boundary with a mechanism, not a wide plateau:
                                # 2.25 s gives 7 fewer, 2.5 s gives 5, 1.75 s starts losing true coasts (v0.3 recommendations).
COAST_FAR_LEAD_DECEL_MS2 = 0.5  # [batch 3] the far-gap threshold; flat from 0.5 to 0.8 in the sweep. A hard time-gap ceiling of
                                # 2.5 s was rejected: it loses the coast ahead of the -3.99 m/s2 stop on drive 1 (41.7 mph, 54 m,
                                # 2.9 s gap, aLeadK well past 0.5), which this graded rule keeps. COAST_TIME_GAP_MAX_S and the
                                # closing trigger are unchanged.
COAST_LEAD_FASTER_MARGIN_MS = 0.5  # [v0.2 review] the lead-decel trigger needs the filtered lead speed at or under ego plus this:
                                # a faster lead that eases off is not a slowdown, and the ego-minus-1 clamp would otherwise put
                                # the coast target well under the lead's speed (0 of 45 coast entries on the batch were affected).
CUTIN_WINDOW_S = 2.5            # [batch 3] range-collapse (cut-in) trigger, v0.3. The reference is the largest range to a valid
                                # lead over this window, "the gap being held". On video events 12, 13 and 14 (routes 2a and 21)
                                # the vision range slid from the old lead to the cutting-in car over 2 to 3 s.
CUTIN_GAP_RATIO = 0.6           # [batch 3] the condition is range <= this share of the reference: 37 to 18 m, 25 to 11 m and 48 to
                                # 21 m on the three events. Relative on purpose: the absolute 0.7 s time-gap trigger tried first
                                # fired six times on route 19's steady 20 m follow at stock distance setting 0. Sweep over all 40
                                # routes (results/v0.3_sweep/cutin/): 0.65 alone gives 22 coasts, 9 true and 11 false; 0.60 gives
                                # 13, 7 true and 5 false; 0.55 loses one of the true ones. 0 switches the trigger off.
CUTIN_CLOSING_MIN_MS = 0.5      # [batch 3] and the filtered closing speed at least this: a car that cuts in and pulls away needs
                                # no lift. Takes the 13 coasts at ratio 0.60 to 10 (7 true, 2 false, 1 late).
CUTIN_TIME_GAP_MAX_S = 1.0      # [batch 3] and the collapsed gap no longer than this. A second gate, not the definition: it is
                                # Jeff's highway following gap (results/following_gap.md, distance setting 1), so a range that
                                # halves and still leaves more than the gap he holds anyway is not acted on. Takes the 10 coasts
                                # to 8 (7 true, 1 false, none on routes 19 or 1a beyond one true each). Thin evidence: it removes
                                # one false and one late coast at 1.01 and 1.03 s.
CUTIN_PERSIST_S = 0.25          # [guess] presence needed before the trigger may start a coast; the three events were called 0.7,
                                # 0.9 and 1.45 s ahead of the stock brake, which comes one to two seconds after the cut-in.
CUTIN_HISTORY_MAX = 128         # samples kept for the reference: 2.5 s at 20 Hz is 50. A hard bound on the buffer whatever dt is.
CUTIN_BLINKER_HOLD_S = 2.0      # [batch 5, batch 6] the range-collapse condition is false while the truck's own blinker is on and
                                # for this long after it goes off: a range that collapses during Jeff's own lane change is the gap
                                # he chose. Replay over 92 routes (docs/v0.6_recommendations.md section 4.1): cut-in coasts 20 to
                                # 12, their noise coasts 8 to 2, moves 1.75 to 1.72 and reversals 0.69 to 0.66 per ACC minute, no
                                # exit line moves; all six blinker events on the batch 6 video were his own lane changes. 0 s
                                # and 2 s replay the same; 2 s covers a blinker that cancels as the wheel straightens. The other
                                # three coast triggers are not held (stopping every trigger under a blinker lost six scored
                                # coasts and one called onset). A negative value switches the rule off.
COAST_PROB_MIN = 0.7            # [guess] stricter than LEAD_PROB_MIN for the lead-decel trigger.
COAST_PRED_DROP_MS = 1.0        # [guess] model predicts the lead to lose this much speed over the next 2 s (leadsV3 v[2 s] - v[0]).
                                # Uses the model's own delta, not its absolute speed: in the 2021 Toyota replay logs the model's lead
                                # speed read a median 0.77 m/s below radar, which would have tripped an absolute test on bias alone.
COAST_DROP_MPH = 2.0            # [redneck] coast buffer 1.0 mph base plus up to 3.0; [fleet] a set-speed drop yields only
                                # 0.1 to 0.5 m/s2 so magnitude matters less than timing. [batch 2] the coast target starts
                                # this far under the truck's own speed (v0.1 started it under the lead's speed, 7 mph down
                                # for a 1.2 s flicker on route 08) and ends no lower than this far under the lead's speed.
COAST_DEEPEN_MPH_PER_S = 2.0    # [batch 2] the coast target walks down at this rate while a trigger stays present; with the
                                # 3 mph hysteresis that is one 3 mph move every 1.5 s of sustained trigger. Nothing moves
                                # once the trigger is gone, so a blip costs COAST_DROP_MPH of taps and no more.
COAST_BELOW_EGO_MIN_MPH = 1.0   # [guess] the coast target must sit below current speed or the DASM has nothing to coast toward.
                                # By design: inside earlyCoast the target follows a slowing truck down in 1 mph steps with no
                                # hysteresis or dwell, and each step counts as a downward move for REVERSAL_DWELL_UP_S
                                # (v0.2 review finding 4).
COAST_EXIT_HOLD_S = 1.0         # [guess] closing must be gone this long before leaving earlyCoast.

# --- restore -------------------------------------------------------------------------------
RESTORE_MARGIN_MPH = 5.0        # [fleet] keep set minus ego under ~6 mph while recovering (median 0.15 m/s2 vs 0.40 above).
                                # By design: if the truck slowed more than this under the virtual dash before the coast ended,
                                # the restore's first target is under the dash and begins with decel taps (v0.2 review finding 10).

# --- driver always wins --------------------------------------------------------------------
PEDAL_RESUME_DELAY_S = 1.0      # [guess] wait after gas release before re-evaluating.
DRIVER_PRESS_HOLDOFF_S = 1.5    # [drive 1] Jeff's own decel runs come at 4 to 5 taps/s, so 1.5 s of silence means he is done.
                                # Was 5.0 [guess]: in 6 of 12 city stock-brake events he was tapping decel in the seconds before
                                # and a 5 s holdoff kept the shadow paused through exactly the situations it is for. Still far
                                # above ICBM's 0.4 s re-entry; the resumed target uses the new cluster speed as the driver target.

# --- logging (v0.3 to v0.5) ------------------------------------------------------------------
LOGIC_VERSION = 51              # logged as logicVersion: 30 = v0.3.0 (the build before its review, never driven), 31 = v0.3 with
                                # the review fixes, the first v0.3 on the truck. 38 and 39 = v0.4 in the making (38 the cap entry
                                # wait, 39 with the 30 s hold limit; never driven). 40 = v0.4: both, plus the logging fixes. 47, 48, 49 = v0.5 in the making (47 the blinker input and
                                # the cut-in trigger held back under it, 48 with the relative-speed range fix, 49 with no cap start
                                # under a blinker; never driven). 50 = v0.5: those three plus the opening rule. 51 = v0.5's
                                # logic unchanged (the decisions of every row are v0.5's), plus the DASM tap's log-only
                                # fields (docs/dasm_logging_design.md, section 4.3: the number moves so a log says which
                                # code wrote it). 0 is what a v0.1 or v0.2 log reads, so it is
                                # never a valid version. Bump it with every change to the logic or to a constant in this file:
                                # tests/test_logging.py pins the pair (LOGIC_VERSION, constants CRC) and fails otherwise.
LOG_LEAD_JUMP_M = 4.0           # [batch 3, batch 4] smallest range step that is logged as a lead switch, and the one-cycle step
                                # that starts the speed-drop candidate's window over. v0.3 counted every single cycle whose
                                # range moved this much more than the relative speed explains: 15.9 per minute of lead time on
                                # batch 4 and 351 in 4 minutes on route 3c in rain, where the range flickers frame to frame.
                                # From v0.4 the test is on medians, see LOG_LEAD_WINDOW_S. Log only.
LOG_LEAD_WINDOW_S = 0.5         # [batch 4] lead switch, v0.4 rule: the median range of the last LOG_LEAD_WINDOW_S against the
                                # median of the window before it, less what the mean relative speed explains over one window,
                                # differs by more than max(LOG_LEAD_JUMP_M, LOG_LEAD_JUMP_REL of the range); or the lead comes
                                # back after LEAD_LOST_HOLD_S without one. One-frame range flicker does not move a median.
                                # Checked in replay over 56 routes before it was built (results/v0.4_sweep/v0.4_final.md).
                                # The step is seen about half a window after it happens. Log only.
LOG_LEAD_JUMP_REL = 0.15        # [batch 4] see LOG_LEAD_WINDOW_S.
LOG_LEAD_MIN_SAMPLES = 5        # both windows need this many valid-lead samples (half a window at 20 Hz).
LOG_LEAD_HISTORY_MAX = 64       # hard bound on the two-window buffer (20 samples at 20 Hz) whatever dt is.
LOG_LEAD_AGE_MAX_S = 600.0      # leadAgeS saturates here.
LOG_PRESS_MERGE_S = 0.075       # driverAccelPressCount: a set-speed step up on the cycle after another one is the same press
                                # (vCruise is whole km/h, so a 1 mph press is 1 or 2 km/h and now and then lands over two
                                # cycles). With this the counter gave 741 on the 40 routes, the number of accel button
                                # presses in the same logs; the fastest real taps are 0.10 s apart or more. Log only.
LOG_BRAKE_EXIT_S = 0.5          # [batch 4] lastExitCause: a brake press on the cycle an episode ends, or within this long after an
                                # exit logged as cruiseOff or cancel, makes the cause driverBrake. On the truck a brake that ends
                                # a coast arrives as cruise off, the brake switch or cancel, whichever is first. Log only: the
                                # gates keep their order.
# Candidate coast triggers, v0.4: computed and logged as rawConditions bits 4 and 5, read by no decision. They are the
# two settings of docs/v0.4_recommendations.md section 5 that came closest to free in replay; neither is acted on
# until the truck has logged them at 20 Hz for about 30 scoreable onsets.
LOG_VDROP_MS = 2.0              # bit 4, lead speed drop: the lead's filtered speed is this far under its highest value of the
LOG_VDROP_WINDOW_S = 1.5        # last LOG_VDROP_WINDOW_S, the same lead for the whole window (it starts over on a one-cycle
LOG_VDROP_TIME_GAP_S = 1.5      # range step of LOG_LEAD_JUMP_M or when the lead was gone for more than LOG_VDROP_LEAD_GAP_S),
LOG_VDROP_LEAD_GAP_S = 0.15     # at a time gap of at most LOG_VDROP_TIME_GAP_S, with at least LOG_VDROP_MIN_SAMPLES samples,
LOG_VDROP_MIN_SAMPLES = 5       # lead probability at least COAST_PROB_MIN and the lead not faster than the truck (the
LOG_VDROP_HISTORY_MAX = 64      # lead-decel trigger's own margin). The buffer holds 31 samples at 20 Hz; this bounds it.
LOG_TIGHT_TIME_GAP_S = 0.9      # bit 5, tight gap: time gap at or under this with the filtered closing speed at or above
LOG_TIGHT_CLOSING_MS = 1.5      # LOG_TIGHT_CLOSING_MS, lead probability at least COAST_PROB_MIN. Route 36 at 304 s (the hardest
                                # stock brake of batch 4, -2.47 m/s2 at a 0.8 s gap, lead decel never under -0.12) is the event
                                # both are for.
LOG_TAP_RUN_GAP_S = 1.0         # tap starts in one direction less than this apart are one run (one set-speed move), the rule
                                # tools/analysis/shadow_eval.py uses for moves and reversals per ACC minute. Log only.

# --- DASM tap, log only (docs/dasm_logging_design.md, option C; dasm_tap.py) -------------------
# A read-only `can` subscriber in plannerd. No decision reads any of this.
DASM_BUS = 2                    # the camera side of the harness
DASM_DAS4_ADDR = 0x0E8          # DAS_4: byte 7 target range (m), byte 3 mask 0x40, byte 5 masks 0x04 and 0x01. 16.7 Hz
DASM_DAS5_ADDR = 0x0A3          # DAS_5: byte 3 target speed (kph). 50 Hz
DASM_MAX_EVENTS = 10            # [design 4.1] `can` messages kept per planner cycle (100 ms of CAN, a DAS_4 frame comes every
                                # 60 ms); older ones of a backlog are dropped undecoded and counted
DASM_MAX_DRAIN = 1024           # hard bound on messages taken off the queue in one cycle (five arrive in a normal one); a
                                # larger backlog is worked off over the next cycles
DASM_MAX_FRAMES = 512           # hard bound on frames looked at in one `can` message (a real one holds about 60)
DASM_ERROR_LIMIT = 3            # [design 4.1] the tap switches itself off for the drive after this many faults
DASM_BUDGET_MEDIAN_US = 2000    # [design 7, risk 1; Jeff 2026-12-10] ... or when the median of its own cost over
DASM_BUDGET_WINDOW = 200        # this many cycles (10 s) is above the budget. Also the pre-drive check's gate
DASM_SLOW_POLL_US = 10000       # ... or after DASM_SLOW_LIMIT single calls slower than this (a fifth of the planner cycle)
DASM_SLOW_LIMIT = 3
DASM_STALE_MS = 300             # dasmNeededDecel is 0 when either frame is older than this (five DAS_4 periods)
DASM_GAP_S = 1.0                # dasmNeededDecel: the gap behind the target the decel is worked out to, and its pad
DASM_GAP_PAD_M = 4.0            # (tools/analysis/dasm_fields.py GAP_S and GAP_PAD_M, the replay's numbers)

# --- housekeeping --------------------------------------------------------------------------
PARAMS_UPDATE_PERIOD_S = 3.0    # [sunnypilot] sunnypilot/__init__.py PARAMS_UPDATE_PERIOD.
MAX_ERRORS_LOGGED = 5           # [guess] first N exceptions go to cloudlog in full, then only the counter moves.
LAST_ERROR_MAX_CHARS = 120
MODEL_VEL_SAMPLE_T = (0.0, 1.0, 2.0, 4.0, 6.0)      # s, sampled from modelV2.velocity.x (33 points over 10 s)
PLAN_SPEED_SAMPLE_T = (0.0, 0.5, 1.0, 2.0, 2.5)     # s, sampled from longitudinalPlan speeds (17 points over 2.5 s)

PARAM_KEY = "RamShadowEnabled"  # bool; only honoured once a buildable branch compiles it into params_keys.h
KILL_FILE = "/data/ram_shadow_disabled"  # presence turns the shadow off. Lives outside /data/params/d on purpose:
                                         # manager's Params.clearAll() deletes every file there whose key is not
                                         # compiled in (params.cc), at boot and on each onroad/offroad transition.
                                         # /data persists across reboots and sunnypilot updates. See shadow.read_enabled().
RAM_PLATFORMS = ("RAM_1500_5TH_GEN",)
