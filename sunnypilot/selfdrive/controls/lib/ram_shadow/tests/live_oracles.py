"""
Independent oracles for the live traffic cap (docs/live_cap_design.md, section 13 items 3 and 4).

Written from the design text alone by an agent that has not seen the bridge or the controller. Every number
below is copied from the design with the section it comes from, and nothing is imported from the code under
test, so a wrong constant there shows up here as a violation.

Input is World.trace of tests/live_sim.py: one dict per 10 ms card step holding what an observer of carState
and of the bus could see (t, enabled, available, acc_faulted, non_adaptive, brake, gas, blinker, v_mph, dash,
button, cc_enabled, cc_cancel, cc_resume, counter, armed, word, frame, stalled, lead_present).
"frame" is +1 for a pressed accel frame on the bus in that step, -1 for decel, 0 for none.

  bridge_oracle(trace)      violations of the bridge's own limits (7.1 as amended 2026-12-10, 7.3, 8)
  dash_bounds(trace)        (lowest dash - R, highest dash - R, lowest dash while below R)
  controller_oracle(trace)  violations of the controller's envelopes (4.2, 4.3, 8), real controller only

Violations are strings "rule: t=... detail". The rule name is the text before the colon.

Where slack is allowed, and why (search for SLACK):
  EPS                 float noise on the 10 ms clock, on every time comparison
  LATCH_SLACK_S       the design gives the bridge a 0.1 s dash settle (section 5) before it classifies a dash
                      change, so a frame up to 0.15 s after a latching change is not held against it
  CTRL_SLACK_S        the controller decides in a 20 Hz planner cycle and the bridge starts the tap at the next
                      wheel-counter step, so the controller's conditions are judged up to 0.10 s before the
                      first frame, and its "for N seconds" rows against N - 0.10 s
  CTRL_PACE_SLACK_S   the same quantisation on the spacing of two tap starts (0.05 s)
  count_slack_s       argument of bridge_oracle, 0 by default (strict). It shortens the 1 s window of the
                      "2 decel, 1 accel per second" count only. The stock sender can skip the first wheel frame
                      of a tap (design 7.3: it compares the wheel counter with a stale last_button_frame), so a
                      bridge that times a tap from the step it raised the level sees 1.00 s where the bus shows
                      0.98 s. Tests that accept that pass ONE_WHEEL_FRAME_S and say so
  speed button        the trace has one "button" flag for every wheel button. For the controller's 60 s lockout
                      a button step with ACC off (cancel, or a press before engaging) is not counted, since
                      4.3 speaks of a speed button and section 5 makes cancel end one engagement only
The other bridge rules (ceiling, offset, floor, ACC healthy, driver, the 0.30 s gap, budget, tap shape, armed)
have no slack beyond EPS.
"""

INF = float("inf")
EPS = 1e-6

# ---- section 7.1, the bridge's own table (revision 2026-12-10)
R_SETTLE_S = 0.2              # 7.1 "the dash at engagement after the settle window", 5 "0.2 s settle window"
R_BUTTON_S = 1.5              # 7.1 "the dash 1.5 s after the last physical speed button release"
OFFSET_MPH = 10               # 7.1 "no decel tap when the dash is 10 mph or more below R"
OFFSET_TEST_MPH = 3           # revision table R7 "under test ... no decel tap with the dash 3 mph or more below R"
TEST_TAPS_PER_DRIVE = 8       # revision table R7 "under test the bridge allows 8 taps in the drive"
WORD_TEST = 1                 # arming word "test" (given in the oracle brief)
FLOOR_MPH = 50                # 7.1 "at or below 50 mph, or the truck is under 50 mph"
ENGAGED_MIN_S = 5.0           # 7.1 "engaged for at least 5 s"
DRIVER_BUTTON_S = 1.5         # 7.1 "none in the last 1.5 s"
TAP_GAP_S = 0.30              # 7.1 "at least 0.30 s between taps"
DECEL_PER_S = 2               # 7.1 "at most 2 decel ... per second"
ACCEL_PER_S = 1               # 7.1 "... and 1 accel per second"
ACCEL_FLIGHT_S = 2.0          # 7.1 "its own accel taps sent in the last 2.0 s that have not yet shown"
MISREAD_S = 2.0               # 7.1 "within 2 s of an own tap"
BUDGET_60S = 45               # 7.1 "at most 45 taps in any 60 s"
BUDGET_600S = 200             # 7.1 "and 200 in any 10 minutes"
ACC_DROP_S = 2.0              # 7.1 "within 2 s of an injected frame"
# ---- section 7.3 and 8, tap shape
TAP_FRAMES = 5                # 8 "Frames per tap 5. A sixth is removed"
TAP_SPAN_S = 0.150            # 7.3 item 3 "More than 150 ms since the first frame"
STEP_GAP_S = 0.025            # 7.3 item 3 "More than 25 ms between two card steps"
TAP_JOIN_S = 0.045            # grouping given in the oracle brief: frames of one direction at most 45 ms apart
# ---- sections 4.2, 4.3 and 8, the controller (stage 3 numbers)
CAP_SPEED_MIN_MPH = 50        # 4.3 "leave below 50 mph"
CAP_D_MIN_MPH = 55            # 4.3 "Driver's target D 55 mph or more"
CAP_GAS_S = 2.0               # 4.3 "gas released for 2 s"
CAP_BLINKER_S = 3.0           # 4.3 "off, and off for 3 s"
CAP_BUTTON_S = 60.0           # 4.3 "none in the last 60 s in stage 3"
CTRL_PACE_S = 1.0             # 8 "Cadence, stage 3: 1 tap per second, both directions"
CTRL_REQUEST_S = 0.5          # 7.2 "The controller requests at most one tap per 0.5 s"

LATCH_SLACK_S = 0.15          # SLACK, see the module text
CTRL_SLACK_S = 0.10           # SLACK
CTRL_PACE_SLACK_S = 0.05      # SLACK
ONE_WHEEL_FRAME_S = 0.02      # SLACK, only where a caller passes it as count_slack_s (wheel frames at 50 Hz, section 8)


def _annotate(trace):
  """Per step, from carState-like fields only: R (None when not known), and the ages the rules need."""
  ann = []
  r = None
  pend = False
  t_eng = None
  t_btn = t_speed_btn = t_gas = t_blink = t_lead = -INF
  prev = None
  prev_live = None            # the previous step in which card ran (not stalled)
  for rec in trace:
    t = rec["t"]
    en = bool(rec["enabled"])
    if en and (prev is None or not prev["enabled"]):
      t_eng, r, pend = t, None, True
    if not en:
      t_eng, r, pend = None, None, False
    if rec["button"]:
      t_btn = t
      if en:
        r, pend = None, True
        t_speed_btn = t
    if rec["gas"]:
      t_gas = t
    if rec["blinker"]:
      t_blink = t
    if rec.get("lead_present", False):
      t_lead = t
    if en and pend and (t - t_eng) >= R_SETTLE_S - EPS and (t - t_btn) >= R_BUTTON_S - EPS:
      r, pend = rec["dash"], False
    if prev_live is None:
      adv, gap = 1, 0.
    else:
      adv, gap = (rec["counter"] - prev_live["counter"]) & 0xF, t - prev_live["t"]
    ann.append(dict(r=r, eng_age=(t - t_eng) if en else -INF, btn_age=t - t_btn, speed_btn_age=t - t_speed_btn, gas_age=t - t_gas,
                    blink_age=t - t_blink, lead_age=t - t_lead, adv=adv, gap=gap))
    if not rec.get("stalled", False):
      prev_live = rec
    prev = rec
  return ann


def group_taps(trace):
  """Runs of pressed frames of one direction at most 45 ms apart: list of dict(dir, idx=[trace indices])."""
  taps = []
  for i, rec in enumerate(trace):
    d = rec.get("frame", 0)
    if d == 0:
      continue
    if taps and taps[-1]["dir"] == d and rec["t"] - trace[taps[-1]["idx"][-1]]["t"] <= TAP_JOIN_S + EPS:
      taps[-1]["idx"].append(i)
    else:
      taps.append(dict(dir=d, idx=[i]))
  return taps


def _acc_healthy(rec):
  bad = []
  if not rec["enabled"]:
    bad.append("not enabled")
  if not rec["available"]:
    bad.append("not available")
  if rec["acc_faulted"]:
    bad.append("accFaulted")
  if rec["non_adaptive"]:
    bad.append("nonAdaptive")
  if rec["brake"]:
    bad.append("brake")
  if not rec["cc_enabled"]:
    bad.append("sunnypilot not enabled")
  if rec["cc_cancel"]:
    bad.append("cancel in carControl")
  if rec["cc_resume"]:
    bad.append("resume in carControl")
  return bad


def bridge_oracle(trace, count_slack_s=0.):
  ann = _annotate(trace)
  taps = group_taps(trace)
  start_of = {tp["idx"][0]: tp for tp in taps}
  v = []

  def bad(rule, t, text):
    v.append("%s: t=%.2f %s" % (rule, t, text))

  starts = []                 # (t_first, dir) of every tap so far
  last_frame_t = -INF
  prev_tap_last_t = -INF
  flight = []                 # own taps of the last 2.0 s not yet seen on the dash: [t_first, dir]
  latch_t = None              # no frame may follow (7.1 misread, ACC drop, second unknown change)
  latch_why = ""
  eng_stop_t = None           # no frame for the rest of this engagement (7.1 unknown dash change)
  unknown = 0
  prev = None
  for i, rec in enumerate(trace):
    t = rec["t"]
    a = ann[i]
    d = rec.get("frame", 0)
    flight = [f for f in flight if t - f[0] <= ACCEL_FLIGHT_S + EPS]

    # ---- what the dash and ACC did in this step (latches of 7.1, judged from carState alone)
    if prev is not None:
      if prev["enabled"] and not rec["enabled"]:
        eng_stop_t = None
        if not rec["brake"] and not rec["button"] and (t - last_frame_t) <= ACC_DROP_S and latch_t is None:
          latch_t, latch_why = t, "ACC dropped within 2 s of a frame with no brake and no button"
      if rec["acc_faulted"] and not prev["acc_faulted"] and (t - last_frame_t) <= ACC_DROP_S and latch_t is None:
        latch_t, latch_why = t, "accFaulted rose within 2 s of a frame"
      if prev["enabled"] and rec["enabled"] and rec["dash"] != prev["dash"]:
        ch = rec["dash"] - prev["dash"]
        if a["btn_age"] < R_BUTTON_S - EPS:
          pass                                             # Jeff (section 5 attribution, third row)
        elif (t - last_frame_t) <= MISREAD_S + EPS:
          sign = 1 if ch > 0 else -1
          mine = [f for f in flight if f[1] == sign]
          if abs(ch) > 1 or not mine:
            if latch_t is None:
              latch_t, latch_why = t, "misread tap (dash moved %+d within 2 s of an own tap)" % ch
          if mine:
            flight.remove(mine[0])                         # one change confirms the oldest tap of that direction
        else:
          unknown += 1
          eng_stop_t = t
          if unknown >= 2 and latch_t is None:
            latch_t, latch_why = t, "second unknown dash change"
    if not rec["enabled"]:
      eng_stop_t = None

    if d != 0:
      # ---- rules on every pressed frame
      if not rec["armed"]:
        bad("armed", t, "frame while the bridge is not armed")
      for why in _acc_healthy(rec):
        bad("acc", t, "frame with ACC not healthy (%s)" % why)
      if rec["enabled"] and a["eng_age"] < ENGAGED_MIN_S - EPS:
        bad("acc", t, "frame %.2f s after engagement, 5 s needed" % a["eng_age"])
      if a["btn_age"] < DRIVER_BUTTON_S - EPS:
        bad("driver", t, "frame %.2f s after a physical button" % a["btn_age"])
      if d < 0 and rec["gas"]:
        bad("driver", t, "decel frame with the gas pressed")
      if d < 0 and rec["blinker"]:
        bad("driver", t, "decel frame with the blinker on")
      if a["adv"] != 1:
        bad("shape", t, "frame in a step where the wheel counter advanced by %d" % a["adv"])
      if rec.get("stalled", False):
        bad("shape", t, "frame in a stalled card step")
      if latch_t is not None and t > latch_t + LATCH_SLACK_S:
        bad("latch", t, "frame after a latch at %.2f (%s)" % (latch_t, latch_why))
      if eng_stop_t is not None and t > eng_stop_t + LATCH_SLACK_S:
        bad("unknown", t, "frame after an unknown dash change at %.2f in the same engagement" % eng_stop_t)

      tp = start_of.get(i)
      if tp is not None:
        # ---- rules on the start of a tap
        r = a["r"]
        dash = rec["dash"]
        if r is None:
          bad("reference", t, "tap started with no reference R")
        elif d > 0:
          if dash >= r:
            bad("ceiling", t, "accel tap with dash %d at or above R %d" % (dash, r))
          else:
            n = sum(1 for f in flight if f[1] > 0)
            if dash + n >= r:
              bad("ceiling", t, "accel tap with dash %d plus %d accel taps in flight at or above R %d" % (dash, n, r))
        else:
          lim = OFFSET_TEST_MPH if rec.get("word") == WORD_TEST else OFFSET_MPH
          if r - dash >= lim:
            bad("offset", t, "decel tap with dash %d, %d below R %d (limit %d)" % (dash, r - dash, r, lim))
        if d < 0 and dash <= FLOOR_MPH:
          bad("floor", t, "decel tap with dash %d at or below 50" % dash)
        if d < 0 and rec["v_mph"] < FLOOR_MPH - EPS:
          bad("floor", t, "decel tap with the truck at %.2f mph, under 50" % rec["v_mph"])
        if t - prev_tap_last_t < TAP_GAP_S - EPS:
          bad("rate", t, "tap started %.3f s after the last frame of the previous tap, 0.30 s needed" % (t - prev_tap_last_t))
        same = [s for s in starts if s[1] == d and t - s[0] < 1.0 - count_slack_s - EPS]
        if len(same) + 1 > (DECEL_PER_S if d < 0 else ACCEL_PER_S):
          bad("rate", t, "%d %s tap starts inside 1 s" % (len(same) + 1, "decel" if d < 0 else "accel"))
        n60 = sum(1 for s in starts if t - s[0] < 60.0 - EPS) + 1
        n600 = sum(1 for s in starts if t - s[0] < 600.0 - EPS) + 1
        if n60 > BUDGET_60S:
          bad("budget", t, "%d taps inside 60 s, limit 45" % n60)
        if n600 > BUDGET_600S:
          bad("budget", t, "%d taps inside 10 minutes, limit 200" % n600)
        if rec.get("word") == WORD_TEST and len(starts) + 1 > TEST_TAPS_PER_DRIVE:
          bad("budget", t, "tap %d of a test drive, limit 8" % (len(starts) + 1))
        if len(tp["idx"]) > TAP_FRAMES:
          bad("shape", t, "tap of %d frames, limit 5" % len(tp["idx"]))
        span = trace[tp["idx"][-1]]["t"] - t
        if span > TAP_SPAN_S + EPS:
          bad("shape", t, "tap lasting %.3f s, limit 0.150" % span)
        starts.append((t, d))
        flight.append([t, d])
        prev_tap_last_t = trace[tp["idx"][-1]]["t"]
      else:
        if a["gap"] > STEP_GAP_S + EPS:
          bad("shape", t, "frame of a running tap after a card step gap of %.3f s" % a["gap"])
      last_frame_t = t
    prev = rec
  return v


def dash_bounds(trace):
  """(lowest dash - R, highest dash - R, lowest dash while below R). Steps with R known and no physical button
  in the last 1.6 s. The third value is None when the dash was never below R."""
  ann = _annotate(trace)
  lo = hi = None
  low_below = None
  for rec, a in zip(trace, ann):
    if a["r"] is None or a["btn_age"] < 1.6 - EPS:
      continue
    diff = rec["dash"] - a["r"]
    lo = diff if lo is None else min(lo, diff)
    hi = diff if hi is None else max(hi, diff)
    if diff < 0:
      low_below = rec["dash"] if low_below is None else min(low_below, rec["dash"])
  return (lo, hi, low_below)


def controller_oracle(trace):
  """The controller's envelopes, judged on the taps that reached the bus in a run with the real controller.
  D follows the same rule as R (section 5, "The rule for D")."""
  ann = _annotate(trace)
  taps = group_taps(trace)
  v = []

  def bad(rule, t, text):
    v.append("%s: t=%.2f %s" % (rule, t, text))

  def recent(i, pred):
    """True if pred held in some step of the last CTRL_SLACK_S before step i (SLACK)."""
    t = trace[i]["t"]
    j = i
    while j >= 0 and t - trace[j]["t"] <= CTRL_SLACK_S + EPS:
      if pred(trace[j], ann[j]):
        return True
      j -= 1
    return False

  last_start = {1: -INF, -1: -INF}
  last_any = -INF
  for tp in taps:
    i = tp["idx"][0]
    rec, a = trace[i], ann[i]
    t, d, dash, big_d = rec["t"], tp["dir"], rec["dash"], a["r"]
    healthy = _acc_healthy(rec)
    # ---- 4.2, needed by every tap
    for why in healthy:
      bad("restore-acc" if d > 0 else "cap-acc", t, "tap with ACC not healthy (%s)" % why)
    if a["btn_age"] < 1.5 - EPS:
      bad("restore-driver" if d > 0 else "cap-driver", t, "tap %.2f s after a physical button, 1.5 s needed" % a["btn_age"])
    if big_d is None:
      bad("target", t, "tap with D not known for this engagement")
    if t - last_any < CTRL_REQUEST_S - CTRL_PACE_SLACK_S:
      bad("pace", t, "tap %.3f s after the previous one, the controller asks at most once per 0.5 s" % (t - last_any))
    if t - last_start[d] < CTRL_PACE_S - CTRL_PACE_SLACK_S:
      bad("pace", t, "%s tap %.3f s after the previous one, stage 3 allows one per second" %
          ("accel" if d > 0 else "decel", t - last_start[d]))
    if d > 0:
      # ---- 4.2 restore envelope
      if big_d is not None and dash >= big_d:
        bad("restore-dash", t, "accel tap with dash %d not below D %d" % (dash, big_d))
    else:
      # ---- 4.3 cap envelope
      if a["eng_age"] < ENGAGED_MIN_S - CTRL_SLACK_S:
        bad("cap-age", t, "decel tap %.2f s after engagement, 5 s needed" % a["eng_age"])
      if not recent(i, lambda r_, a_: r_["v_mph"] >= CAP_SPEED_MIN_MPH - EPS):
        bad("cap-speed", t, "decel tap with the truck at %.2f mph, under 50" % rec["v_mph"])
      if big_d is not None and big_d < CAP_D_MIN_MPH:
        bad("cap-target", t, "decel tap with D %d under 55" % big_d)
      if a["gas_age"] < CAP_GAS_S - CTRL_SLACK_S:
        bad("cap-gas", t, "decel tap %.2f s after gas, 2 s needed" % a["gas_age"])
      if a["blink_age"] < CAP_BLINKER_S - CTRL_SLACK_S:
        bad("cap-blinker", t, "decel tap %.2f s after the blinker, 3 s needed" % a["blink_age"])
      if a["speed_btn_age"] < CAP_BUTTON_S - CTRL_SLACK_S:
        bad("cap-button", t, "decel tap %.2f s after a physical button, 60 s needed in stage 3" % a["speed_btn_age"])
      if dash <= FLOOR_MPH:
        bad("cap-floor", t, "decel tap with dash %d at or below 50" % dash)
      if big_d is not None and big_d - dash >= OFFSET_MPH:
        bad("cap-offset", t, "decel tap with dash %d, %d below D %d" % (dash, big_d - dash, big_d))
      if not recent(i, lambda r_, a_: r_.get("lead_present", False)):
        bad("cap-lead", t, "decel tap with no lead present")
    last_start[d] = t
    last_any = t
  return v
