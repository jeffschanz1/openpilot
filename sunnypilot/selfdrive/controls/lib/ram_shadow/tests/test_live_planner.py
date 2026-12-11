"""
The planner stage, ARMED (docs/live_cap_design.md section 13 items 1 and 6). The real LongitudinalPlanner runs the
synthetic drive of planner_harness with the live traffic cap armed at start. Nothing in the harness answers a tap
request (there is no card and no truck), so the live controller asks, sees its taps not confirmed, hard latches and
raises the screen message: the failure path of section 10, end to end through the real planner.

Armed, the planner's own outputs must still be what the disarmed planner publishes, with one exception: the event
list carries ramLiveCapOff on the cycles the message is raised, and on no other.
"""
import os

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import test_no_actuation_change as T
from cereal import log, custom
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_controller as LC
from openpilot.sunnypilot.selfdrive.selfdrived import events as events_sp

N = 1400     # 70 s
SHIFT = 1500 # the drive starts 75 s into the harness scenario: a steady lead at 60 mph, 45 m ahead, the truck following at
             # 60 with the set speed at 70 and no button press left in the script. That is inside the live envelope, so
             # the live cap asks for taps from about 6 s on. Phases 4 and 5 of the scenario (blinker, lane change, the
             # three brake presses with their re-engagements) follow from 25 s.


def run(word, n=N, mutate=None, at=None, do=None, pcm_cruise_speed=True):
  C.KILL_FILE = T.KILL_FILE
  L.ARM_FILE = T.ARM_FILE
  if word is not None:
    with open(T.ARM_FILE, "wb") as f:
      f.write(word)

  def factory():
    planner = LongitudinalPlanner(H.make_cp(), H.make_cp_sp(pcm_cruise_speed=pcm_cruise_speed))
    if mutate is not None:
      mutate(planner)
    return planner

  class scenario(H.Scenario):
    def step(self, i):
      if at is not None and i == at:
        do()
      return super().step(i + SHIFT)

  try:
    planner, out = H.run_planner(factory, scenario, n)
  finally:
    for p in (T.ARM_FILE, T.KILL_FILE):
      if os.path.exists(p):
        os.remove(p)
  rows = []
  for lp, lpsp in out:
    with log.Event.from_bytes(lpsp) as ev:
      sp = ev.longitudinalPlanSP
      rows.append((T._plan_dict(lp), sp.to_dict(), [str(e.name) for e in sp.events]))
  return planner, rows


@pytest.fixture(scope="module")
def disarmed():
  return run(None)


@pytest.fixture(scope="module")
def once():
  return run(b"once")


def outside(sp_dict):
  d = dict(sp_dict)
  d.pop("ramShadow")
  d.pop("events")
  return d


def test_armed_planner_outputs_are_the_disarmed_ones_except_the_message(disarmed, once):
  planner, rows = once
  assert planner.ram_shadow.live is not None and planner.ram_shadow.error_count == 0 and planner.ram_shadow.live.error_count == 0
  n_msg = 0
  for i, ((lp_a, sp_a, ev_a), (lp_b, sp_b, ev_b)) in enumerate(zip(disarmed[1], rows, strict=True)):
    assert lp_a == lp_b, i                                   # longitudinalPlan, wall-clock fields aside
    assert outside(sp_a) == outside(sp_b), i                 # vTarget, source and every other planner output
    live = sp_b["ramShadow"]
    extra = [e for e in ev_b if e not in ev_a or ev_b.count(e) != ev_a.count(e)]
    assert extra == (["ramLiveCapOff"] if live["liveMessage"] else []), (i, extra)
    assert [e for e in ev_b if e != "ramLiveCapOff"] == ev_a, i
    n_msg += bool(live["liveMessage"])
  # raised at the latch for half a second, and once more at the next engagement (after the first brake press of the
  # scenario's phase 5), the showing the design calls the guaranteed one
  assert n_msg == 2 * int(round(L.LIVE_MESSAGE_S / H.DT))


def test_armed_shadow_instance_logs_what_the_disarmed_shadow_logs(disarmed, once):
  """With D equal to the dash (nothing moved it) the shadow instance is fed what it is fed disarmed, so every
  shadow field of every row is the same: the live code changed nothing the shadow computes. (Around a physical
  press of the driver the armed shadow sees the new number two cycles later, when the controller has classified
  the change; this stretch of the scenario has no press.)"""
  wall = {"monoTime", "computeTimeUs"}
  for i, ((_, sp_a, _), (_, sp_b, _)) in enumerate(zip(disarmed[1], once[1], strict=True)):
    a = {k: v for k, v in sp_a["ramShadow"].items() if not k.startswith("live") and k not in wall}
    b = {k: v for k, v in sp_b["ramShadow"].items() if not k.startswith("live") and k not in wall}
    assert a == b, i
    assert not any(v for k, v in sp_a["ramShadow"].items() if k.startswith("live")), i


def test_armed_request_fields_and_the_latch_when_nobody_answers(once):
  _, rows = once
  live = [r[1]["ramShadow"] for r in rows]
  assert all(x["liveArmed"] and x["liveArmWord"] == L.ARM_ONCE and x["liveLogicVersion"] == L.LIVE_LOGIC_VERSION for x in live)
  session = live[0]["liveSessionId"]
  assert session != 0 and all(x["liveSessionId"] == session for x in live)
  seqs = [x["liveTapSeq"] for x in live]
  steps = [b - a for a, b in zip(seqs, seqs[1:], strict=False)]
  assert set(steps) <= {0, 1} and sum(steps) == 2             # two requests, one at a time, then the latch
  i1 = steps.index(1) + 1
  assert live[i1]["liveTapDir"] == -1 and live[i1]["liveTapPurpose"] == LC.TP_CAP and live[i1]["liveTapDashMph"] == 70
  assert i1 * H.DT >= L.LIVE_ENGAGE_AGE_S and live[i1]["liveState"] == LC.LS_CAPPING and live[i1]["liveDMph"] == 70
  last = live[-1]
  assert last["liveState"] == LC.LS_HARD_LATCHED and last["liveStopCause"] == LC.SC_TWO_MISSED
  assert last["liveTapsRequested"] == 2 and last["liveTapsMissed"] == 2 and last["liveTapsConfirmed"] == 0
  assert last["liveErrorCount"] == 0 and seqs[-1] == seqs[-600]                 # nothing asked for after the latch


def test_the_message_is_a_permanent_alert_with_both_numbers():
  assert custom.OnroadEventSP.EventName.ramLiveCapOff == 24
  entry = events_sp.EVENTS_SP[custom.OnroadEventSP.EventName.ramLiveCapOff]
  assert list(entry) == [events_sp.ET.PERMANENT]              # presented whatever state sunnypilot is in
  ev = events_sp.EventsSP()
  ev.add(custom.OnroadEventSP.EventName.ramLiveCapOff)
  msg = ev.to_msg()
  assert len(msg) == 1 and msg[0].permanent and not msg[0].warning

  def alert(dash, chosen):
    e = log.Event.new_message()
    e.init("longitudinalPlanSP")
    e.longitudinalPlanSP.ramShadow.liveDashMph = dash
    e.longitudinalPlanSP.ramShadow.liveChosenMph = chosen
    sm = {"longitudinalPlanSP": e.as_reader().longitudinalPlanSP}
    return entry[events_sp.ET.PERMANENT](None, None, sm, False, 0, None)

  a = alert(62, 70)
  assert a.alert_text_1 == "Traffic cap off" and a.alert_text_2 == "Set speed 62, yours was 70." and a.duration == int(6. / 0.01)
  assert alert(70, 70).alert_text_2 == "Set speed is yours." and alert(0, 0).alert_text_2 == "Set speed is yours."
  assert entry[events_sp.ET.PERMANENT](None, None, {}, False, 0, None).alert_text_2 == "Set speed is yours."   # never raises
  alerts = ev.create_alerts([events_sp.ET.PERMANENT], [None, None, sm_for(62, 70), False, 0, None])
  assert len(alerts) == 1 and alerts[0].alert_text_2 == "Set speed 62, yours was 70."


def sm_for(dash, chosen):
  e = log.Event.new_message()
  e.init("longitudinalPlanSP")
  e.longitudinalPlanSP.ramShadow.liveDashMph = dash
  e.longitudinalPlanSP.ramShadow.liveChosenMph = chosen
  return {"longitudinalPlanSP": e.as_reader().longitudinalPlanSP}


def test_an_exception_in_the_live_controller_is_a_hard_latch_with_the_message(disarmed):
  def mutate(planner):
    core = planner.ram_shadow.live.core
    real = core.update
    state = {"n": 0}

    def update(li):
      state["n"] += 1
      if state["n"] >= 60:
        raise RuntimeError("injected live controller fault")
      return real(li)

    core.update = update

  planner, rows = run(b"once", n=400, mutate=mutate)
  live = [r[1]["ramShadow"] for r in rows]
  assert planner.ram_shadow.live.error_count == 400 - 59 and planner.ram_shadow.error_count == 0
  assert live[-1]["liveErrorCount"] == 341 and live[-1]["liveState"] == LC.LS_HARD_LATCHED
  assert live[-1]["liveStopCause"] == LC.SC_EXCEPTION and live[-1]["liveArmed"]
  assert {x["liveTapSeq"] for x in live} == {0} and len({x["liveSessionId"] for x in live}) == 1   # no request, no sequence fault
  msg_rows = [i for i, r in enumerate(rows) if "ramLiveCapOff" in r[2]]
  assert msg_rows == list(range(59, 59 + int(round(L.LIVE_MESSAGE_S / H.DT))))    # raised by the short path of its own
  for (lp_a, sp_a, _), (lp_b, sp_b, _) in zip(disarmed[1], rows, strict=False):
    assert lp_a == lp_b and outside(sp_a) == outside(sp_b)     # plannerd kept running and published what it always does
  shadow_cols = [k for k in rows[0][1]["ramShadow"] if not k.startswith("live") and k not in ("monoTime", "computeTimeUs")]
  for (_, sp_a, _), (_, sp_b, _) in zip(disarmed[1], rows, strict=False):
    assert all(sp_a["ramShadow"][k] == sp_b["ramShadow"][k] for k in shadow_cols)   # and the shadow instance with it


def test_keep_arming_removed_mid_run_disarms_within_three_seconds():
  at = 60
  planner, rows = run(b"keep", n=300, at=at, do=lambda: os.remove(T.ARM_FILE))
  live = [r[1]["ramShadow"] for r in rows]
  assert all(x["liveArmed"] and x["liveArmWord"] == L.ARM_KEEP for x in live[:at])
  i_off = next(i for i, x in enumerate(live) if not x["liveArmed"])
  assert at <= i_off <= at + int(L.ARM_KEEP_POLL_S / H.DT)
  assert all(x["liveState"] == LC.LS_DISARMED and x["liveStopKind"] == LC.SK_DISARMED for x in live[i_off + 1:])
  assert len({x["liveTapSeq"] for x in live[i_off:]}) == 1


def test_test_word_never_runs_the_cap_and_once_never_runs_the_script(once):
  _, rows = run(b"test")
  live = [r[1]["ramShadow"] for r in rows]
  assert all(x["liveArmWord"] == L.ARM_TEST and x["liveTapSeq"] == 0 and x["liveTMph"] == 0 for x in live)   # a lead is in view: no script
  assert {x["liveState"] for x in live} <= {LC.LS_WAITING, LC.LS_TEST}
  assert all(x["liveTapPurpose"] != LC.TP_TEST and x["liveTestStep"] == 0 for x in [r[1]["ramShadow"] for r in once[1]])


def test_kill_file_with_an_arming_file_is_everything_off():
  with open(T.KILL_FILE, "wb") as f:
    f.write(b"")
  planner, rows = run(b"keep", n=200)
  assert planner.ram_shadow.live is None
  assert all(r[1]["ramShadow"]["state"] == "disabled" and not r[1]["ramShadow"]["liveArmed"] for r in rows)


def test_kill_file_mid_run_stops_the_requests_and_says_nothing():
  def touch():
    with open(T.KILL_FILE, "wb") as f:
      f.write(b"")

  _, rows = run(b"once", n=400, at=110, do=touch)
  live = [r[1]["ramShadow"] for r in rows]
  i_off = next(i for i, x in enumerate(live) if not x["enabled"])
  assert 110 <= i_off <= 110 + int(C.PARAMS_UPDATE_PERIOD_S / H.DT)
  assert all(not x["liveArmed"] and x["liveTapSeq"] == 0 for x in live[i_off:])   # the hook is off: default zeros
  assert not any("ramLiveCapOff" in r[2] for r in rows)


def test_icbm_on_is_a_hard_latch_with_the_message_and_no_request():
  _, rows = run(b"once", n=200, pcm_cruise_speed=False)
  live = [r[1]["ramShadow"] for r in rows]
  assert all(x["liveTapSeq"] == 0 for x in live) and live[-1]["liveStopCause"] == LC.SC_ICBM_ON
  assert "ramLiveCapOff" in rows[0][2] and live[-1]["liveState"] == LC.LS_HARD_LATCHED
