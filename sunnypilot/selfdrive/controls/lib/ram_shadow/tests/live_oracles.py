"""
Independent oracles for the live traffic cap (docs/live_cap_design.md, section 13 items 3 and 4).

Written from the design text alone by an agent that has not seen the bridge or the controller. Every number
below is copied from the design with the section it comes from, and nothing is imported from the code under
test, so a wrong constant there shows up here as a violation. Brought up to the design's revisions v2.2 and
v2.3 of 2026-12-11 (review items S1 to S4 and F1) the same way, again by an agent that had read the design
text and the test world only, not the bridge and not the controller. Brought up to revision v2.4 of 2026-12-11
(items S1, N7 and N9 of the review of F1 to F4) the same way by a third agent under the same reading rule.

Input is World.trace of tests/live_sim.py: one dict per 10 ms card step holding what an observer of carState
and of the bus could see (t, enabled, available, acc_faulted, non_adaptive, brake, gas, blinker, standstill,
v_mph, dash, button, cc_enabled, cc_cancel, cc_resume, counter, armed, word, frame, stalled, lead_present).
"frame" is +1 for a pressed accel frame on the bus in that step, -1 for decel, 0 for none.

  bridge_oracle(trace)      violations of the bridge's own limits (7.1 as revised 2026-12-11, v2.2 to v2.4; 7.3, 8)
  dash_bounds(trace)        (lowest dash - R, highest dash - R, lowest dash while below R)
  controller_oracle(trace)  violations of the controller's envelopes (4.2, 4.3, 8, same revisions), real controller only

Taps not seen to land (7.1 rows Offset, Floor, Accel in flight; 4.2 row Dash; 4.3 rows Set-speed floor, Offset).
The oracle keeps every tap that reached the bus, cut short or not (7.3 item 4: an ended tap counts as sent), in
a list until it is seen to land. An accel tap has no time limit. A decel tap has none either until it is released
(v2.4 S1, see "Release of decel taps" below). The list is emptied in the step in which R is taken
again (7.1: a new engagement after the settle window, or 1.5 s after the last physical button). A tap is seen to
land the way section 5's attribution table lets an observer of carState tell it: the dash changes while ACC
stays engaged, no physical button in the last 1.5 s, the change points in the tap's direction, and the tap's last
frame is at most 2.0 s old (rows "the tap landed" and "a late change ... inside 2.0 s"). One change takes one tap
off the list, the oldest that fits (revision v2.1, point 5). A change later than 2.0 s after the last own frame
is the "unknown" row: it confirms nothing, so that tap stays in the count as well as showing in the dash, which
is the strict reading and harmless because the unknown row stops the engagement anyway. A change inside 1.5 s
of a physical button is Jeff's and confirms nothing. The count taken at a tap start does not hold that tap.
Since v2.4 a decel change that confirms a tap takes the OLDEST decel entry off the count, whichever tap it was
(7.1 Offset "A decel tap seen to land takes the oldest entry off the list"). Which tap a change is allowed to
confirm is still decided as above, each tap once, so the misread and unknown rows are judged as before. Accel
entries leave the count as before (the tap that was confirmed).

Release of decel taps (v2.4 S1; 7.1 rows Offset and Floor, 4.3 rows Set-speed floor and Offset). The design lets
the bridge take the oldest decel entry off its count when the entry is 60 s old, the dash has read R unchanged
for 5 s, no own frame went out in those 5 s, no tap is open or waiting, no physical button in the last 1.5 s and
the bridge is armed, not stopped and not latched, at most 20 times in a drive. The controller has the same list
with 62 s, 6 s (dash at D unchanged, no tap asked for or waiting) and at most 15 in a drive. An observer cannot
see when the code really released an entry, so the oracle holds the code to two things that a correct
implementation can never fail.
  1. The count used at a tap start is the SMALLEST any correct implementation can hold. The oracle releases every
     entry in the first step in which the conditions it can see hold (oldest decel entry, old enough on its
     first frame, the dash at R, or D, and unchanged long enough, no own frame, or tap start, for long enough, and
     for the bridge no button in 1.5 s and armed), as many entries in one step as qualify, with no limit on
     their number. A decel tap that breaks the offset or the floor row on this count breaks it on every
     correct count ("offset", "floor", "cap-offset", "cap-floor").
  2. The allowance of a drive. Beside that list the oracle keeps the count with no release at all. A tap start
     that is legal only if k entries were released proves k real releases since R, or D, was last taken, so the
     largest such k of each stretch between two takings of R, summed over the drive, is a number of releases the
     code really made. More than 20 for the bridge is "release", more than 15 for the controller is
     "cap-release" (the 16th turns the cap off for the drive, 6 exit table, so the decel tap that needed it
     cannot be right).
What cannot be judged from a trace, and is not: conditions the trace does not show (a tap waiting in the bridge
or the controller, the bridge being stopped or latched, which only ever keep an entry longer, and after a stop
or latch every frame is a violation by the older rules anyway), releases that no later tap needed (a controller
that has released 16 entries nobody needed must turn the cap off, but the oracle cannot tell its real count from
its own smallest one, so it sees the 16th only through a tap that needed it), the message, and the stop cause.

N7 (v2.4: the third stop for an unanswered accel tap in a drive turns the cap off for the drive). Not judged, and
no rule was added. A stop of that kind is the controller's own decision: it depends on the controller's own
count of accel taps not seen to land (which may rightly be larger than the oracle's, see LAND_WINDOW_S), on
whether its policy wanted a tap up at that moment (T is not in the trace), and on which cause it gave the stop
when an unknown change or a latch applied as well. The trace carries no stop cause and no message, so an
observer cannot count these stops without guessing, and a guessed count would call a correct controller wrong.
What the trace does show stays judged by "restore-dash": no accel tap once the room under D is used up.

N9 (v2.4, 4.2 row carState and 10: the controller asks for no tap in a cycle in which the truck's speed is not a
finite number). Judged by "restore-speed" and "cap-speed", which were already written so that a speed that is
not finite fails them: a tap start is a violation when no step of the last CTRL_SLACK_S had a finite speed at
or above the row's number. The rule names are kept, the text of the violation says which of the two it was.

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
  LAND_WINDOW_S       the 2.0 s in which a change may still confirm a tap is counted from the tap's LAST frame
                      to the step the dash first shows the change. The design does not say which end of the tap
                      the window starts at, nor whether it ends when the change is first seen or after the
                      0.1 s settle. The oracle takes the reading that confirms the most (a tap of five frames
                      is 80 ms long), so a bridge that counts from the first frame or from the settled value
                      keeps a tap in its count a little longer than the oracle and is never held to be wrong
                      for it. This slack only ever makes the oracle's count smaller
  dash rows at start  the rows that read the dash (ceiling, accel in flight, offset, floor, reference) are judged
                      at the first frame of a tap only, because a tap's own landing moves the dash while its
                      last frame is still going out (80 ms in the test world). No tolerance on the numbers
  RELEASE_SLACK_S     the 60 s and the two 5 s of the bridge's release are judged against 0.05 s less. The bridge
                      runs on card's clock and may stamp an entry in the step it raised the level, one or two
                      wheel frames before the first frame is on the bus (see count_slack_s). The quiet time is
                      counted from the last own frame and from the step the dash first showed its value, the
                      earliest reading. Stopped, latched and "a tap waiting" are not looked at. All of this only
                      ever makes the oracle's count smaller
  controller release  62 s and 6 s are judged against CTRL_SLACK_S less, all on first frames (the entry's own and
                      the last tap start before the release), because a request is up to 0.10 s older than its
                      first frame and the tap that uses the release was decided up to 0.10 s before its own
  releases per drive  20 and 15 are judged only on releases a later tap needed (point 2 above), since the oracle
                      releases earlier than the code may and its own number of releases can therefore be larger
                      than the code's. A stretch between two takings of R is charged its largest need, not more
The other bridge rules (ACC healthy, driver with the gas pedal, standstill, the truck's speed for both
directions, a speed that is not finite, the 0.30 s gap, budget, tap shape, armed) are judged on every pressed
frame or tap start with no slack beyond EPS. 7.3 item 3 ends an open tap on "any failed invariant from 7.1", so
a frame in a step that fails one of them is a violation even in the middle of a tap.
The controller's new rows use the slack already named: gas released 2 s against 2 s - CTRL_SLACK_S for both
directions, and the 42 mph and standstill rows are met if they held in some step of the last CTRL_SLACK_S.
The controller's count of taps not seen to land is built like the bridge's, with its own release numbers. The
design gives the controller a 1.0 s window for a decel tap and corrects the count for a change inside 2.0 s
(section 5, v2.1 point 5), so 2.0 s for both directions is again the reading that confirms the most.
"""
import math

INF = float("inf")
EPS = 1e-6

# ---- section 7.1, the bridge's own table (revisions 2026-12-11, v2.2 and v2.3)
R_SETTLE_S = 0.2              # 7.1 "the dash at engagement after the settle window", 5 "0.2 s settle window"
R_BUTTON_S = 1.5              # 7.1 "the dash 1.5 s after the last physical speed button release"
OFFSET_MPH = 10               # 7.1 Offset "the dash, less ... own decel taps that it has not seen land, is 10 mph or more below R"
OFFSET_TEST_MPH = 3           # revision table R7 "under test ... no decel tap with the dash 3 mph or more below R"
TEST_TAPS_PER_DRIVE = 8       # revision table R7 "under test the bridge allows 8 taps in the drive"
WORD_TEST = 1                 # arming word "test" (given in the oracle brief)
FLOOR_MPH = 50                # 7.1 Floor "the dash, less ... decel taps ... not seen land, is at or below 50 mph, or the truck is under 50 mph"
ACCEL_MIN_MPH = 40            # 7.1 Standstill and low speed "no accel tap with the truck under 40 mph" (v2.2 S3)
ENGAGED_MIN_S = 5.0           # 7.1 "engaged for at least 5 s"
DRIVER_BUTTON_S = 1.5         # 7.1 "none in the last 1.5 s"
TAP_GAP_S = 0.30              # 7.1 "at least 0.30 s between taps"
DECEL_PER_S = 2               # 7.1 "at most 2 decel ... per second"
ACCEL_PER_S = 1               # 7.1 "... and 1 accel per second"
LAND_WINDOW_S = 2.0           # 5 attribution table "a late change that fits an earlier unconfirmed tap, inside 2.0 s".
                              # Not a limit on the count: 7.1 Accel in flight says "No time limit"
RELEASE_AGE_S = 60.0          # 7.1 Offset (v2.4 S1) "an entry is released when it is the oldest, 60 s old or more"
RELEASE_QUIET_S = 5.0         # 7.1 Offset "the dash has read R unchanged for 5 s with no own frame in that time"
RELEASE_BUTTON_S = 1.5        # 7.1 Offset "no physical button in the last 1.5 s"
RELEASES_PER_DRIVE = 20       # 7.1 Offset "at most 20 releases in a drive"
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
CAP_GAS_S = 2.0               # 4.2 Driver "gas released for 2 s", every tap since v2.2 S4 (4.3 takes the row over)
CTRL_ACCEL_MIN_MPH = 42       # 4.2 Truck "not at a standstill, and at 42 mph or more" (v2.2 S3)
CAP_BLINKER_S = 3.0           # 4.3 "off, and off for 3 s"
CAP_BUTTON_S = 60.0           # 4.3 "none in the last 60 s in stage 3"
CTRL_PACE_S = 1.0             # 8 "Cadence, stage 3: 1 tap per second, both directions"
CTRL_REQUEST_S = 0.5          # 7.2 "The controller requests at most one tap per 0.5 s"
CTRL_RELEASE_AGE_S = 62.0     # 4.3 Offset (v2.4 S1) "until it is released: 62 s after it was asked for"
CTRL_RELEASE_QUIET_S = 6.0    # 4.3 Offset "with the dash at D unchanged for 6 s and no tap asked for or waiting in that time"
CTRL_RELEASES_PER_DRIVE = 15  # 4.3 Offset "at most 15 in a drive"; 6 exit table "a 16th comes up": cap off for the drive

LATCH_SLACK_S = 0.15          # SLACK, see the module text
CTRL_SLACK_S = 0.10           # SLACK
CTRL_PACE_SLACK_S = 0.05      # SLACK
RELEASE_SLACK_S = 0.05        # SLACK
ONE_WHEEL_FRAME_S = 0.02      # SLACK, only where a caller passes it as count_slack_s (wheel frames at 50 Hz, section 8)


def _annotate(trace):
  """Per step, from carState-like fields only: R (None when not known), and the ages the rules need."""
  ann = []
  r = None
  pend = False
  t_eng = None
  t_btn = t_speed_btn = t_gas = t_blink = t_lead = -INF
  t_dash = trace[0]["t"] if trace else 0.   # the step the dash first showed its present value (not known before the trace)
  prev = None
  prev_live = None            # the previous step in which card ran (not stalled)
  for rec in trace:
    t = rec["t"]
    if prev is not None and rec["dash"] != prev["dash"]:
      t_dash = t
    r_new = False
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
      r, pend, r_new = rec["dash"], False, True
    if prev_live is None:
      adv, gap = 1, 0.
    else:
      adv, gap = (rec["counter"] - prev_live["counter"]) & 0xF, t - prev_live["t"]
    ann.append(dict(r=r, r_new=r_new, eng_age=(t - t_eng) if en else -INF, btn_age=t - t_btn, speed_btn_age=t - t_speed_btn, gas_age=t - t_gas,
                    blink_age=t - t_blink, lead_age=t - t_lead, dash_age=t - t_dash, adv=adv, gap=gap))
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


def _finite(x):
  return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


class _Flight:
  """Own taps not seen to land. See the module text.
  taps    the count: [t of first frame, t of last frame, dir] in the order sent, less the taps seen to land and
          the decel entries released (the smallest count a correct implementation can hold)
  fresh   the same taps while no dash change has been read as their landing (which tap a change may confirm)
  lost    decel taps not seen to land with no release at all
  spent, need   releases that later taps proved, in earlier stretches and in this one (between two takings of R)"""
  def __init__(self):
    self.taps = []
    self.fresh = []
    self.lost = 0
    self.spent = 0
    self.need = 0

  def clear(self):
    self.taps = []
    self.fresh = []
    self.lost = 0
    self.spent += self.need
    self.need = 0

  def add(self, t_first, t_last, d):
    f = [t_first, t_last, d]
    self.taps.append(f)
    self.fresh.append(f)
    if d < 0:
      self.lost += 1

  def count(self, d):
    return sum(1 for f in self.taps if f[2] == d)

  def landed(self, t, change):
    """A dash change at t. It confirms the oldest tap of that direction not yet confirmed whose last frame is at
    most 2.0 s old (SLACK LAND_WINDOW_S); False if no tap fits. A confirmed accel tap leaves the count. A decel
    change that confirms a tap takes the oldest decel entry off the count, whichever tap it was (v2.4 S1)."""
    sign = 1 if change > 0 else -1
    for f in self.fresh:
      if f[2] == sign and t - f[1] <= LAND_WINDOW_S + EPS:
        self.fresh.remove(f)
        if sign > 0:
          if f in self.taps:
            self.taps.remove(f)
        else:
          for g in self.taps:
            if g[2] < 0:
              self.taps.remove(g)
              break
          self.lost = max(0, self.lost - 1)
        return True
    return False

  def release(self, t, age_s):
    """The caller has found the release conditions of this step to hold: every decel entry that is the oldest
    and at least age_s old on its first frame leaves the count."""
    for f in list(self.taps):
      if f[2] < 0:
        if t - f[0] < age_s - EPS:
          break
        self.taps.remove(f)

  def releases_proved(self, c_max):
    """A decel tap starts that is legal only with at most c_max decel taps in the count. Returns the number of
    releases the drive must have seen for that (earlier stretches, plus what this tap needs)."""
    k = max(0, self.lost - max(c_max, 0))
    self.need = max(self.need, k)
    return self.spent + k


def _decel_room(dash, ref, limit):
  """The largest count of decel taps not seen to land with which a decel tap at this dash keeps the offset row
  (ref - (dash - count) < limit) and the floor row (dash - count > 50). Negative: no count makes it legal."""
  return min(limit - (ref - dash), dash - FLOOR_MPH) - 1


def _unlanded_at_starts(trace, ann, taps):
  """{index of a tap's first frame: (accel taps, decel taps sent before it, not seen to land and not released by
  the controller's numbers, releases of the drive this tap proves)}. 4.2 Dash, 4.3 Set-speed floor and Offset."""
  start_of = {tp["idx"][0]: tp for tp in taps}
  fl = _Flight()
  out = {}
  prev = None
  last_start_t = -INF
  for i, rec in enumerate(trace):
    a = ann[i]
    t = rec["t"]
    if a["r_new"]:
      fl.clear()
    if prev is not None and prev["enabled"] and rec["enabled"] and rec["dash"] != prev["dash"]:
      if a["btn_age"] >= R_BUTTON_S - EPS:                   # else Jeff (section 5 attribution, third row)
        fl.landed(t, rec["dash"] - prev["dash"])
    # 4.3 Offset (v2.4 S1): released 62 s after it was asked for, the dash at D unchanged for 6 s, no tap asked for in that time
    quiet = CTRL_RELEASE_QUIET_S - CTRL_SLACK_S - EPS        # SLACK controller release
    if a["r"] is not None and rec["dash"] == a["r"] and a["dash_age"] >= quiet and t - last_start_t >= quiet:
      fl.release(t, CTRL_RELEASE_AGE_S - CTRL_SLACK_S)
    tp = start_of.get(i)
    if tp is not None:
      proved = 0
      if tp["dir"] < 0 and a["r"] is not None:
        proved = fl.releases_proved(_decel_room(rec["dash"], a["r"], OFFSET_MPH))
      out[i] = (fl.count(1), fl.count(-1), proved)
      fl.add(t, trace[tp["idx"][-1]]["t"], tp["dir"])
      last_start_t = t
    prev = rec
  return out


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
  flight = _Flight()          # own taps not seen to land (7.1 Accel in flight, Offset, Floor; decel entries released per v2.4 S1)
  latch_t = None              # no frame may follow (7.1 misread, ACC drop, second unknown change)
  latch_why = ""
  eng_stop_t = None           # no frame for the rest of this engagement (7.1 unknown dash change)
  unknown = 0
  prev = None
  for i, rec in enumerate(trace):
    t = rec["t"]
    a = ann[i]
    d = rec.get("frame", 0)
    if a["r_new"]:
      flight.clear()                                       # 7.1 "the count is emptied when R is taken again"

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
          fits = flight.landed(t, ch)                      # one change confirms the oldest tap of that direction
          if abs(ch) > 1 or not fits:
            if latch_t is None:
              latch_t, latch_why = t, "misread tap (dash moved %+d within 2 s of an own tap)" % ch
        else:
          unknown += 1
          eng_stop_t = t
          if unknown >= 2 and latch_t is None:
            latch_t, latch_why = t, "second unknown dash change"
    if not rec["enabled"]:
      eng_stop_t = None

    # ---- 7.1 Offset (v2.4 S1): the oldest decel entry is released when it is 60 s old, the dash has read R
    # unchanged for 5 s with no own frame in that time, no button in the last 1.5 s, armed (SLACK RELEASE_SLACK_S)
    quiet = RELEASE_QUIET_S - RELEASE_SLACK_S - EPS
    if (a["r"] is not None and rec["dash"] == a["r"] and rec["armed"] and a["dash_age"] >= quiet and
        (t - last_frame_t) >= quiet and a["btn_age"] >= RELEASE_BUTTON_S - EPS):
      flight.release(t, RELEASE_AGE_S - RELEASE_SLACK_S)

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
      if rec["gas"]:                                         # 7.1 Driver, v2.2 S4: every tap, and it ends an open one
        bad("driver", t, "%s frame with the gas pressed" % ("decel" if d < 0 else "accel"))
      if d < 0 and rec["blinker"]:
        bad("driver", t, "decel frame with the blinker on")
      # ---- 7.1 Standstill and low speed, Floor (truck part), and S1: judged on every frame (7.3 item 3)
      if rec.get("standstill", False):
        bad("standstill", t, "frame with the standstill flag set")
      vt = rec["v_mph"]
      if not _finite(vt):
        bad("speed", t, "frame with a truck speed that is not a finite number (%r)" % (vt,))
      elif d < 0 and not (vt >= FLOOR_MPH - EPS):
        bad("floor", t, "decel frame with the truck at %.2f mph, under 50" % vt)
      elif d > 0 and not (vt >= ACCEL_MIN_MPH - EPS):
        bad("lowspeed", t, "accel frame with the truck at %.2f mph, under 40" % vt)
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
            n = flight.count(1)
            if dash + n >= r:
              bad("ceiling", t, "accel tap with dash %d plus %d accel taps not seen to land at or above R %d" % (dash, n, r))
        else:
          # R7 gives the test word its own number for the same offset row, so the count applies to it too
          lim = OFFSET_TEST_MPH if rec.get("word") == WORD_TEST else OFFSET_MPH
          n = flight.count(-1)
          if r - (dash - n) >= lim:
            bad("offset", t, "decel tap with dash %d less %d decel taps not seen to land, %d below R %d (limit %d)" %
                (dash, n, r - (dash - n), r, lim))
        if d < 0 and dash - flight.count(-1) <= FLOOR_MPH:
          bad("floor", t, "decel tap with dash %d less %d decel taps not seen to land at or below 50" % (dash, flight.count(-1)))
        if d < 0 and r is not None:                          # 7.1 Offset (v2.4 S1) "at most 20 releases in a drive"
          lim = OFFSET_TEST_MPH if rec.get("word") == WORD_TEST else OFFSET_MPH
          proved = flight.releases_proved(_decel_room(dash, r, lim))
          if proved > RELEASES_PER_DRIVE:
            bad("release", t, "decel tap with dash %d that is legal only after release %d of the drive, limit 20" % (dash, proved))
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
        flight.add(t, trace[tp["idx"][-1]]["t"], d)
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
  D follows the same rule as R (section 5, "The rule for D"), and so does the count of taps not seen to land
  (v2.2 S2 "Jeff's press, or the next engagement, starts the count again", v2.3 F1), with the release of decel
  taps by the controller's own numbers (v2.4 S1, see the module text). N7 is not judged (module text)."""
  ann = _annotate(trace)
  taps = group_taps(trace)
  unlanded = _unlanded_at_starts(trace, ann, taps)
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
    n_acc, n_dec, proved = unlanded[i]
    # ---- 4.2, needed by every tap
    for why in healthy:
      bad("restore-acc" if d > 0 else "cap-acc", t, "tap with ACC not healthy (%s)" % why)
    if a["gas_age"] < CAP_GAS_S - CTRL_SLACK_S:              # 4.2 Driver, v2.2 S4: both directions
      bad("restore-gas" if d > 0 else "cap-gas", t, "%s tap %.2f s after gas, 2 s needed" % ("accel" if d > 0 else "decel", a["gas_age"]))
    if not recent(i, lambda r_, a_: not r_.get("standstill", False)):   # 4.2 Truck "not at a standstill" (4.3 keeps it)
      bad("restore-standstill" if d > 0 else "cap-standstill", t, "tap with the truck at a standstill")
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
      if big_d is not None and dash + n_acc >= big_d:      # 4.2 Dash: taps never seen to land count as landed
        bad("restore-dash", t, "accel tap with dash %d plus %d accel taps not seen to land not below D %d" % (dash, n_acc, big_d))
      # 4.2 Truck, and 4.2 carState (v2.4 N9): no tap in a cycle in which the truck's speed is not a finite number
      if not recent(i, lambda r_, a_: _finite(r_["v_mph"]) and r_["v_mph"] >= CTRL_ACCEL_MIN_MPH - EPS):
        if not recent(i, lambda r_, a_: _finite(r_["v_mph"])):
          bad("restore-speed", t, "accel tap with a truck speed that is not a finite number (%r)" % (rec["v_mph"],))
        else:
          bad("restore-speed", t, "accel tap with the truck at %s mph, under 42" % rec["v_mph"])
    else:
      # ---- 4.3 cap envelope
      if a["eng_age"] < ENGAGED_MIN_S - CTRL_SLACK_S:
        bad("cap-age", t, "decel tap %.2f s after engagement, 5 s needed" % a["eng_age"])
      # 4.3 Speed band, and 4.2 carState (v2.4 N9), which 4.3 takes over
      if not recent(i, lambda r_, a_: _finite(r_["v_mph"]) and r_["v_mph"] >= CAP_SPEED_MIN_MPH - EPS):
        if not recent(i, lambda r_, a_: _finite(r_["v_mph"])):
          bad("cap-speed", t, "decel tap with a truck speed that is not a finite number (%r)" % (rec["v_mph"],))
        else:
          bad("cap-speed", t, "decel tap with the truck at %s mph, under 50" % rec["v_mph"])
      if big_d is not None and big_d < CAP_D_MIN_MPH:
        bad("cap-target", t, "decel tap with D %d under 55" % big_d)
      if a["blink_age"] < CAP_BLINKER_S - CTRL_SLACK_S:
        bad("cap-blinker", t, "decel tap %.2f s after the blinker, 3 s needed" % a["blink_age"])
      if a["speed_btn_age"] < CAP_BUTTON_S - CTRL_SLACK_S:
        bad("cap-button", t, "decel tap %.2f s after a physical button, 60 s needed in stage 3" % a["speed_btn_age"])
      if dash - n_dec <= FLOOR_MPH:                          # 4.3 Set-speed floor, v2.3 F1, v2.4 S1 (not released)
        bad("cap-floor", t, "decel tap with dash %d less %d decel taps not seen to land at or below 50" % (dash, n_dec))
      if proved > CTRL_RELEASES_PER_DRIVE:                   # 4.3 Offset "at most 15 in a drive", 6: the 16th turns the cap off
        bad("cap-release", t, "decel tap with dash %d that is legal only after release %d of the drive, limit 15" % (dash, proved))
      if big_d is not None and big_d - (dash - n_dec) >= OFFSET_MPH:   # 4.3 Offset, v2.3 F1, v2.4 S1
        bad("cap-offset", t, "decel tap with dash %d less %d decel taps not seen to land, %d below D %d" %
            (dash, n_dec, big_d - (dash - n_dec), big_d))
      if not recent(i, lambda r_, a_: r_.get("lead_present", False)):
        bad("cap-lead", t, "decel tap with no lead present")
    last_start[d] = t
    last_any = t
  return v
