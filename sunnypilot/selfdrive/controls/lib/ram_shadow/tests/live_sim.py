"""
A small closed-loop world for the live traffic cap tests: the real controller core (plannerd side, 20 Hz), the
real bridge core and frame gate (card side, 100 Hz), a stand-in for the stock Ram sender, and a model of the
camera module's set speed. Test code only; nothing here runs on the truck.

  wheel     sends its button frame at 50 Hz: the counter advances on every second card step
  sender    like opendbc's Ram ICBM sender: one pressed frame per wheel-counter change while the level is up
  module    one tap of at least `min_frames` pressed frames moves the dash 1 mph, `latency` after its first frame.
            `misread` may replace that (see World.misread). Taps do nothing while ACC is off
  truck     follows the lower of the dash and the lead's speed with bounded acceleration

Every card step is recorded in World.trace as a dict of what an observer of carState and the bus could see, so
oracles can judge the frame stream without looking inside the code under test.
"""
from dataclasses import dataclass

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_bridge import BridgeCore, BridgeStep
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_controller import LiveCore, LiveInputs, LiveOutput
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import ShadowInputs

MPH = C.MPH_TO_MS
DT_CARD = 0.01
PLAN_EVERY = 5


@dataclass
class Lead:
  d_rel: float = 40.
  v_mph: float = 60.
  a: float = 0.
  prob: float = 0.9


class World:
  def __init__(self, word=L.ARM_ONCE, v_mph=65., dash=70, lead=None, controller=None, latency=0.08, min_frames=3):
    self.word = word
    self.core = LiveCore(session_id=0x1234, word=word)
    self.bridge = BridgeCore(word)
    self.controller = controller          # None: the real core. Else a callable(world, LiveOutput) -> LiveOutput (hostile)
    self.t = 100.0
    self.i = 0
    self.v = v_mph * MPH
    self.dash = int(dash)
    self.lead = lead
    self.enabled = True
    self.available = True
    self.acc_faulted = False
    self.non_adaptive = False
    self.gas = False
    self.brake = False
    self.blinker = False
    self.standstill = False               # cruiseState.standstill as card sees it (the truck model never sets it)
    self.button = None                    # None, "accel", "decel", "cancel", "resume": a physical button held now
    self.cc_enabled = True
    self.cc_cancel = False
    self.cc_resume = False
    self.icbm_on = False
    self.armed = True                     # the arming object's answer, both processes
    self.rs_ok = True
    self.md_ok = True
    self.cs_ok = True
    self.freeze_v = False                 # hold the truck's speed (tests that script the speed themselves)
    self.plan_stall = False               # plannerd publishes nothing
    self.plan_burst = 0                   # plannerd runs this many extra cycles, one per card step (bunched after a late one)
    self.card_stall_steps = 0             # card skips this many steps (the clock runs on)
    self.counter_skip = 0                 # the wheel counter jumps by this much extra on the next step
    self.wheel_stop = False               # the wheel's button frame stops coming: the counter stands still
    self.tx_blocked = 0
    self.latency = latency
    self.min_frames = min_frames
    self.misread = None                   # callable(dash, direction) -> new dash, used in place of dash + direction
    self.drop_taps = 0                    # the module ignores this many of the next taps
    self.counter = 0
    self._sender_last = -1                # the stock sender's last_button_frame
    self._plan = None                     # (mono_s, LiveOutput) the latest longitudinalPlanSP
    self._plan_seen = None
    self._btn_prev = None
    self._btn_release = False
    self._tap = None                      # the module's view of a run of pressed frames: [dir, t_first, n, t_last]
    self._landing = []                    # (t, dir)
    self.out = LiveOutput()
    self.trace = []
    self.frames = []                      # (t, dir) of pressed frames that reached the bus
    self.outs = []                        # LiveOutput per planner cycle

  # ------------------------------------------------------------------------------------------ plannerd, 20 Hz
  def _plan_cycle(self):
    ld = self.lead
    b = ShadowInputs(t=self.t, dt=C.DT_PLANNER)
    b.v_ego, b.a_ego = self.v, 0.
    b.gas_pressed, b.brake_pressed, b.cruise_enabled = self.gas, self.brake, self.enabled
    b.v_cluster = b.v_driver = self.dash * MPH
    b.blinker_on = self.blinker
    b.standstill = self.standstill
    speed_btn = self.button in ("accel", "decel", "resume") or self._btn_release
    b.cruise_button_held = self.button in ("accel", "decel", "resume")
    b.cruise_button_released = self._btn_release
    b.cancel_pressed = self.button == "cancel"
    self._btn_release = False
    if ld is not None:
      b.lead_present, b.lead_d_rel, b.lead_v_lead, b.lead_a = True, ld.d_rel, ld.v_mph * MPH, ld.a
      b.lead_v_rel = ld.v_mph * MPH - self.v
      b.lead_prob = b.model_lead_prob = ld.prob
      b.model_lead_v0 = b.model_lead_v2 = ld.v_mph * MPH
    li = LiveInputs(t=self.t, base=b, dash=self.dash, armed=self.armed, word=self.word, cruise_available=self.available,
                    acc_faulted=self.acc_faulted, non_adaptive=self.non_adaptive, sp_enabled=self.cc_enabled,
                    cc_cancel=self.cc_cancel, cc_resume=self.cc_resume, speed_button=speed_btn,
                    cancel_button=self.button == "cancel", cs_ok=self.cs_ok, rs_ok=self.rs_ok, md_ok=self.md_ok,
                    icbm_on=self.icbm_on, dash_t=self.t)
    out = self.core.update(li)
    if self.controller is not None:
      out = self.controller(self, out)
    self.out = out
    self.outs.append(out)
    self._plan = (self.t, out)

  # ------------------------------------------------------------------------------------------ card, 100 Hz
  def step(self):
    self.i += 1
    self.t = round(self.t + DT_CARD, 6)
    t = self.t
    if self.i % 2 == 0 and not self.wheel_stop:
      self.counter = (self.counter + 1 + self.counter_skip) & 0xF
      self.counter_skip = 0
    # the module: taps that land now
    for (tl, dr) in [x for x in self._landing if x[0] <= t]:
      self._landing.remove((tl, dr))
      if self.enabled and not self.brake:
        self.dash = max(20, self.misread(self.dash, dr) if self.misread else self.dash + dr)
    if self.button != self._btn_prev:
      if self._btn_prev in ("accel", "decel", "resume"):
        self._btn_release = True
      if self.button == "accel" and self.enabled:
        self.dash += 1
      elif self.button == "decel" and self.enabled:
        self.dash -= 1
      elif self.button == "cancel":
        self.enabled = False
    if self.brake:
      self.enabled = False
    if not self.freeze_v:
      tgt = self.dash * MPH if (self.enabled and not self.gas) else self.v + (1.0 if self.gas else -0.3)
      if self.enabled and self.lead is not None and not self.gas:
        tgt = min(tgt, self.lead.v_mph * MPH)
      self.v += max(-1.5 * DT_CARD, min(0.8 * DT_CARD, tgt - self.v))
    if self.lead is not None:
      self.lead.d_rel = max(5., self.lead.d_rel + (self.lead.v_mph * MPH - self.v) * DT_CARD * 0.0)   # range held
    if (self.i % PLAN_EVERY == 0 or self.plan_burst > 0) and not self.plan_stall:
      if self.i % PLAN_EVERY != 0:
        self.plan_burst -= 1
      self._plan_cycle()
    edge = self.button != self._btn_prev
    self._btn_prev = self.button
    rec = dict(t=t, enabled=self.enabled, available=self.available, acc_faulted=self.acc_faulted,
               non_adaptive=self.non_adaptive, brake=self.brake, gas=self.gas, blinker=self.blinker, v_mph=self.v / MPH,
               dash=self.dash, button=self.button is not None or edge, cc_enabled=self.cc_enabled, cc_cancel=self.cc_cancel,
               cc_resume=self.cc_resume, counter=self.counter, armed=self.armed, frame=0, removed=0, stalled=False,
               lead_present=self.lead is not None, lead_v_mph=(self.lead.v_mph if self.lead is not None else 0.),
               lead_d_rel=(self.lead.d_rel if self.lead is not None else 0.), word=self.word, standstill=self.standstill,
               rs_ok=self.rs_ok, md_ok=self.md_ok, cs_ok=self.cs_ok, icbm_on=self.icbm_on)
    if self.card_stall_steps > 0:
      self.card_stall_steps -= 1
      rec["stalled"] = True
      self.trace.append(rec)
      return rec
    plan_t, o = self._plan if self._plan is not None else (0., LiveOutput())
    new = self._plan is not None and self._plan is not self._plan_seen
    self._plan_seen = self._plan
    s = BridgeStep(now=t, counter=self.counter, enabled=self.enabled, available=self.available, acc_faulted=self.acc_faulted,
                   non_adaptive=self.non_adaptive, brake=self.brake, gas=self.gas, blinker=self.blinker, v_ego_mph=self.v / MPH,
                   standstill=self.standstill, dash=self.dash, button=self.button is not None or edge, cancel_button=self.button == "cancel",
                   cc_enabled=self.cc_enabled, cc_cancel=self.cc_cancel, cc_resume=self.cc_resume, tx_blocked=self.tx_blocked,
                   req_new=new, req_age=t - plan_t, req_armed=o.armed, req_session=o.session_id, req_seq=o.tap_seq,
                   req_dir=o.tap_dir, req_dash=o.tap_dash)
    self.bridge.armed = self.armed
    level = self.bridge.step(s)
    sends = [(0x1A6, b"\x00" * 8, 0)]                      # a steering-like frame that must always pass
    if self.cc_cancel:
      sends.append((0xB1, bytes([0x01, ((self.counter + 1) & 0xF) << 4, 0]), 2))
    if level != 0 and self.counter != self._sender_last:
      self._sender_last = self.counter
      sends.append((0xB1, bytes([0x04 if level > 0 else 0x08, self.counter << 4, 0]), 2))
    n_in = sum(1 for f in sends if f[0] == 0xB1 and f[2] == 2 and f[1][0] in (0x04, 0x08))
    out = self.bridge.gate.check(sends, t)
    for f in out:
      if f[0] == 0xB1 and f[2] == 2 and f[1][0] in (0x04, 0x08):
        dr = 1 if f[1][0] == 0x04 else -1
        rec["frame"] = dr
        self.frames.append((t, dr))
        self._module_frame(t, dr)
    rec["removed"] = n_in - sum(1 for f in out if f[0] == 0xB1 and f[2] == 2 and f[1][0] in (0x04, 0x08))
    assert out[0] == (0x1A6, b"\x00" * 8, 0)
    self.trace.append(rec)
    return rec

  def _module_frame(self, t, dr):
    tap = self._tap
    if tap is not None and tap[0] == dr and (t - tap[3]) <= 0.045:
      tap[2] += 1
      tap[3] = t
    else:
      self._tap = tap = [dr, t, 1, t]
    if tap[2] == self.min_frames:
      if self.drop_taps > 0:
        self.drop_taps -= 1
      else:
        self._landing.append((max(t, tap[1] + self.latency), dr))

  def run(self, seconds, **set_first):
    for k, v in set_first.items():
      assert hasattr(self, k), k
      setattr(self, k, v)
    for _ in range(int(round(seconds / DT_CARD))):
      self.step()
    return self

  def press(self, button, hold_s=0.1):
    """A physical button press by the driver."""
    self.run(hold_s, button=button)
    self.run(DT_CARD, button=None)

  # ------------------------------------------------------------------------------------------ views
  def taps(self):
    """Runs of pressed frames on the bus: list of (t_first, dir, n_frames, t_last)."""
    runs = []
    for t, dr in self.frames:
      if runs and runs[-1][1] == dr and (t - runs[-1][3]) <= 0.045:
        runs[-1] = (runs[-1][0], dr, runs[-1][2] + 1, t)
      else:
        runs.append((t, dr, 1, t))
    return runs
