"""
The card stage (docs/live_cap_design.md section 13, items 1, 2, 6, 8 and 9): card.Car.step itself, with the real
Chrysler CarController, the real packer and the real DBC building the frames, a synthetic carState, and fake
sockets. The hook in selfdrive/car/card.py is exercised as it will run, not through a copy.

  - Disarmed (no arming file when card starts): every message card publishes is byte-identical to a Car whose
    control step is the one that ships in ram-shadow-v0.5, whatever plannerd asks for.
  - Armed: the only frames that differ are accel and decel CRUISE_BUTTONS frames on bus 2, built exactly as the
    stock sender builds them, five per tap, never in a step with a cancel or resume frame.
  - An exception in either half of the bridge switches the hook off for the drive and card keeps stepping.
  - Every injected frame passes the panda's Chrysler transmit rule only while controls are allowed.
"""
import hashlib
import os
import re
import sys
import types

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H   # installs the stubs
from openpilot.common.basedir import BASEDIR

if "openpilot.system.sentry" not in sys.modules:
  try:
    import openpilot.system.sentry  # noqa: F401
  except Exception:
    # test machine only: sentry pulls in the UI tree, which the sparse laptop checkout does not hold
    _m = types.ModuleType("openpilot.system.sentry")
    _m.__getattr__ = lambda name: (lambda *a, **k: None)
    sys.modules["openpilot.system.sentry"] = _m

from cereal import car, log, custom
from opendbc.car import structs
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.helpers import convert_carControlSP
from openpilot.selfdrive.pandad import can_list_to_can_capnp
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_bridge as B
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_controller import LiveCore, LiveInputs, LiveOutput
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_hook import LiveCapController
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import ShadowInputs

MPH = C.MPH_TO_MS
DT = 0.01


class FakeSM:
  def __init__(self):
    self.data, self.logMonoTime, self.seen = {}, {}, {}
    self.frame = 1
    for s in ('pandaStates', 'carControl', 'onroadEvents', 'carControlSP', 'longitudinalPlanSP'):
      self.put(s, self._event(s), 0)
    self.seen['onroadEvents'] = True

  @staticmethod
  def _event(s):
    e = log.Event.new_message()
    e.init(s, 1) if s in ('pandaStates', 'onroadEvents') else e.init(s)
    return e

  def put(self, s, e, mono):
    self.data[s] = getattr(e.as_reader(), s)
    self.logMonoTime[s] = mono
    self.seen[s] = True

  def __getitem__(self, s):
    return self.data[s]

  def update(self, timeout=0):
    self.frame += 1

  def all_alive(self, services=None):
    return True

  def all_checks(self, services=None):
    return True


class FakePM:
  def __init__(self):
    self.sock = {'sendcan': None}
    self.sent = []

  def send(self, name, dat):
    self.sent.append((name, dat if isinstance(dat, bytes) else dat.to_bytes()))


def v05_controls_update(self, CS, CC, CC_SP):
  """The control step of ram-shadow-v0.5 (selfdrive/car/card.py at c0105441a), the reference for the disarmed run."""
  if not self.initialized_prev:
    self.CI.init(self.CP, self.CP_SP, *self.can_callbacks)
    self.params.put_bool("ControlsReady", True)
  if self.sm.all_alive(['carControl']):
    now_nanos = self.can_log_mono_time if card.REPLAY else int(card.time.monotonic() * 1e9)
    self.last_actuators_output, can_sends = self.CI.apply(CC, convert_carControlSP(CC_SP), now_nanos)
    self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))
    self.CC_prev = CC


class CardWorld:
  """The truck, plannerd's live controller and the real card loop. kind: "hook" (the code as built), "v05" (the
  shipped control step). The arming file is whatever is on disk at L.ARM_FILE when this object is built."""

  def __init__(self, monkeypatch, kind="hook", dash=70, v_mph=62., lead_mph=60., controller=None, word=L.ARM_ONCE):
    monkeypatch.setattr(card, "REPLAY", True)
    monkeypatch.setattr(card.messaging, "drain_sock_raw", lambda sock, wait_for_one=False: [b"can"])
    monkeypatch.setattr(card, "can_capnp_to_list", lambda strs: [])
    monkeypatch.setattr(card.messaging, "log_from_bytes", lambda dat: types.SimpleNamespace(logMonoTime=self.mono))
    Params().put_bool("OpenpilotEnabledToggle", True)
    CP = CarInterface.get_non_essential_params(CAR.RAM_1500_5TH_GEN)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.RAM_1500_5TH_GEN)
    self.CI = CarInterface(CP, CP_SP)
    self.CI.update = self._ci_update
    self.CI.init = lambda *a, **k: None
    self.car = card.Car(CI=self.CI, RI=types.SimpleNamespace(update=lambda can_list: None))
    assert not self.car.CP.passive
    if kind == "v05":
      self.car.controls_update = types.MethodType(v05_controls_update, self.car)
      self.car.ram_tap_bridge = None
    self.car.sm = self.sm = FakeSM()
    self.car.pm = self.pm = FakePM()
    self.core = LiveCore(session_id=0x77, word=word)
    self.controller = controller
    self.t, self.i, self.mono = 50.0, 0, int(50.0 * 1e9)
    self.dash, self.v, self.lead_mph = int(dash), v_mph * MPH, lead_mph
    self.enabled, self.brake, self.gas, self.blinker = True, False, False, False
    self.button = None
    self.cc_cancel = False
    self.counter = 0
    self.plan_armed = True
    self._landing, self._run = [], None
    self.steps = []                 # per step: list of (addr, bytes, bus) card asked to send
    self.tap_frames = []            # (step index, dir, counter)

  # carState for this step, and the car interface's own state the controller and the bridge read
  def _ci_update(self, can_list):
    cs = car.CarState.new_message()
    cs.vEgo = self.v
    cs.canValid = True
    cs.gasPressed, cs.brakePressed = self.gas, self.brake
    cs.leftBlinker = self.blinker
    cs.cruiseState.enabled, cs.cruiseState.available = self.enabled, True
    cs.cruiseState.speed = cs.cruiseState.speedCluster = self.dash * MPH
    cs.steeringTorqueEps = 12.
    self.CI.CS.button_counter = self.counter
    self.CI.CS.button_states = {3: self.button == "accel", 4: self.button == "decel", 5: self.button == "cancel", 10: False}
    self.CI.CS.out = cs.as_reader()
    return cs, structs.CarStateSP()

  def _plan(self):
    b = ShadowInputs(t=self.t, dt=C.DT_PLANNER)
    b.v_ego, b.cruise_enabled, b.gas_pressed, b.brake_pressed, b.blinker_on = self.v, self.enabled, self.gas, self.brake, self.blinker
    b.v_cluster = b.v_driver = self.dash * MPH
    b.cruise_button_held = self.button in ("accel", "decel")
    b.cancel_pressed = self.button == "cancel"
    if self.lead_mph is not None:
      b.lead_present, b.lead_d_rel, b.lead_v_lead, b.lead_prob, b.model_lead_prob = True, 40., self.lead_mph * MPH, 0.9, 0.9
      b.lead_v_rel = self.lead_mph * MPH - self.v
      b.model_lead_v0 = b.model_lead_v2 = self.lead_mph * MPH
    out = self.core.update(LiveInputs(t=self.t, base=b, dash=self.dash, armed=self.plan_armed, word=self.core.word,
                                      speed_button=b.cruise_button_held, cancel_button=b.cancel_pressed))
    if self.controller is not None:
      out = self.controller(self, out)
    e = log.Event.new_message()
    e.init('longitudinalPlanSP')
    LiveCapController._write(None, out, e.longitudinalPlanSP.ramShadow)
    self.sm.put('longitudinalPlanSP', e, self.mono)

  def step(self):
    self.i += 1
    self.t = round(self.t + DT, 6)
    self.mono = int(round(self.t * 1e9))
    if self.i % 2 == 0:
      self.counter = (self.counter + 1) & 0xF
    for x in [x for x in self._landing if x[0] <= self.t]:
      self._landing.remove(x)
      if self.enabled:
        self.dash += x[1]
    if self.brake or self.button == "cancel":
      self.enabled = False
    tgt = min(self.dash * MPH, self.lead_mph * MPH) if (self.enabled and self.lead_mph is not None) else self.dash * MPH
    self.v += max(-1.5 * DT, min(0.8 * DT, tgt - self.v))
    if self.i % 5 == 0:
      self._plan()
    cc = log.Event.new_message()
    cc.init('carControl')
    cc.carControl.enabled, cc.carControl.latActive = True, True
    cc.carControl.actuators.torque = 0.1
    cc.carControl.cruiseControl.cancel = self.cc_cancel
    self.sm.put('carControl', cc, self.mono)
    n0 = len(self.pm.sent)
    self.car.step()
    frames = []
    for name, dat in self.pm.sent[n0:]:
      if name == 'sendcan':
        with log.Event.from_bytes(dat) as ev:
          frames = [(m.address, bytes(m.dat), m.src) for m in ev.sendcan]
    self.steps.append(frames)
    for (addr, dat, bus) in frames:
      if addr == 0xB1 and bus == 2 and dat[0] in (0x04, 0x08):
        dr = 1 if dat[0] == 0x04 else -1
        self.tap_frames.append((len(self.steps) - 1, dr, dat[1] >> 4))
        run = self._run
        if run is not None and run[0] == dr and self.t - run[2] <= 0.045:
          run[1], run[2] = run[1] + 1, self.t
        else:
          self._run = run = [dr, 1, self.t]
        if run[1] == 3:
          self._landing.append((self.t + 0.04, dr))
    return frames

  def run(self, seconds, **kw):
    for k, v in kw.items():
      assert hasattr(self, k), k
      setattr(self, k, v)
    for _ in range(int(round(seconds / DT))):
      self.step()
    return self

  def published(self, name):
    return [dat for n, dat in self.pm.sent if n == name]

  def taps(self):
    runs = []
    for i, dr, _ in self.tap_frames:
      if runs and runs[-1][1] == dr and i - runs[-1][3] <= 4:
        runs[-1] = (runs[-1][0], dr, runs[-1][2] + 1, i)
      else:
        runs.append((i, dr, 1, i))
    return runs


def _content(name, dat):
  """A published message without the two wall-clock values (the event's logMonoTime, carState.cumLagMs). Frames in
  sendcan are compared as bytes through CardWorld.steps."""
  with log.Event.from_bytes(dat) as ev:
    d = ev.to_dict()
  d.pop('logMonoTime', None)
  d.get('carState', {}).pop('cumLagMs', None)
  return d


@pytest.fixture
def files(tmp_path, monkeypatch):
  arm, kill = str(tmp_path / "ram_live_cap_armed"), str(tmp_path / "ram_shadow_disabled")
  monkeypatch.setattr(L, "ARM_FILE", arm)
  monkeypatch.setattr(C, "KILL_FILE", kill)
  return arm, kill


def arm_with(path, word):
  with open(path, "wb") as f:
    f.write(word)


SCENARIO_S = 45.


def drive(w, events=True):
  """Follow a slower lead, then the road clears; a cancel request from sunnypilot and a driver press on the way."""
  w.run(20.)
  if events:
    w.run(0.3, cc_cancel=True)
    w.run(2., cc_cancel=False)
  w.run(SCENARIO_S - 22.3 - 12., lead_mph=None)
  if events:
    w.run(0.1, button="accel")
    w.button = None
  w.run(12.)
  return w


# ------------------------------------------------------------------------------------------ disarmed identity
def test_disarmed_card_is_byte_identical_to_v05_whatever_plannerd_asks(files, monkeypatch):
  """No arming file when card starts: no bridge object, and sendcan (frame bytes), carState, carStateSP, carOutput and
  carParams are what the ram-shadow-v0.5 control step publishes, field for field. plannerd is armed and asking for taps in both
  runs (the request alone moves nothing: the bridge must have read the file itself), and an arming file that
  appears mid-run changes nothing."""
  arm, _ = files
  a = CardWorld(monkeypatch, "hook")
  assert a.car.ram_tap_bridge is None
  b = CardWorld(monkeypatch, "v05")
  flood = lambda w, out: __import__("dataclasses").replace(out, armed=True, tap_seq=w.i // 5, tap_dir=-1, tap_dash=w.dash)   # noqa: E731
  a.controller = b.controller = flood
  a.run(10.)
  b.run(10.)
  arm_with(arm, b"keep")                      # appears mid-run: ignored until the next start
  drive(a)
  drive(b)
  assert a.car.ram_tap_bridge is None and not a.tap_frames and not b.tap_frames
  assert len(a.pm.sent) == len(b.pm.sent) > 20000
  for k, ((na, da), (nb, db)) in enumerate(zip(a.pm.sent, b.pm.sent, strict=True)):
    assert na == nb and _content(na, da) == _content(nb, db), (k, na)
  assert a.steps == b.steps                   # the frames themselves, byte for byte
  assert {n for n, _ in a.pm.sent} >= {"sendcan", "carState", "carStateSP", "carOutput"}
  assert any(f[0] != 0xB1 for frames in a.steps for f in frames)        # steering frames were really being built
  assert any(f[0] == 0xB1 and f[1][0] == 0x01 for frames in a.steps for f in frames)   # and the cancel frame


def test_card_started_after_the_file_appeared_is_armed_and_the_next_start_without_it_is_not(files, monkeypatch):
  arm, _ = files
  arm_with(arm, b"once")
  assert isinstance(CardWorld(monkeypatch).car.ram_tap_bridge, B.TapBridge)
  os.remove(arm)
  assert CardWorld(monkeypatch).car.ram_tap_bridge is None


@pytest.mark.parametrize("why", ["kill_file", "icbm_on", "not_a_ram", "junk_word"])
def test_no_bridge_object_unless_everything_says_armed(files, monkeypatch, why):
  arm, kill = files
  arm_with(arm, b"armed" if why == "junk_word" else b"once")
  if why == "kill_file":
    arm_with(kill, b"")
  CP = CarInterface.get_non_essential_params(CAR.RAM_1500_5TH_GEN)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.RAM_1500_5TH_GEN)
  if why == "icbm_on":
    CP_SP.pcmCruiseSpeed = False
  if why == "not_a_ram":
    CP.carFingerprint = "CHRYSLER_PACIFICA_2018"
  assert B.make_tap_bridge(CP, CP_SP) is None
  assert B.make_tap_bridge(None, None) is None           # and it never raises


# ------------------------------------------------------------------------------------------ armed: the allowlist
def test_armed_only_accel_and_decel_button_frames_differ_and_they_are_the_stock_senders(files, monkeypatch):
  arm, _ = files
  ref = drive(CardWorld(monkeypatch, "v05"))
  arm_with(arm, b"once")
  w = drive(CardWorld(monkeypatch, "hook"))
  assert isinstance(w.car.ram_tap_bridge, B.TapBridge) and w.car.ram_tap_bridge.alive
  core = w.car.ram_tap_bridge.core
  packer = w.CI.CC.packer
  n_tap = 0
  for i, (fa, fb) in enumerate(zip(w.steps, ref.steps, strict=True)):
    taps = [f for f in fa if f[0] == 0xB1 and f[2] == 2 and f[1][0] in (0x04, 0x08)]
    rest = [f for f in fa if f not in taps]
    assert rest == fb, i                                  # steering, HUD and cancel frames byte-identical, in order
    assert len(taps) <= 1
    for (addr, dat, bus) in taps:
      n_tap += 1
      assert len(dat) == 3 and dat[1] & 0x0F == 0         # no distance bit (ACC_Distance_Inc is bit 0 of byte 1)
      counter = dat[1] >> 4
      want = chryslercan.create_cruise_buttons(packer, counter, 2, accel=dat[0] == 0x04, decel=dat[0] == 0x08)
      assert (addr, dat, bus) == (want[0], bytes(want[1]), want[2])     # the stock builder: checksum and counter
      assert not any(f[0] == 0xB1 and f[1][0] in (0x01, 0x10) for f in fa), i   # never with a cancel or resume frame
  assert n_tap == len(w.tap_frames) > 0
  # the taps did what the cap is for: down behind the lead, back to the driver's number on the open road, then his press
  runs = w.taps()
  assert all(n == 5 and (i1 - i0) == 8 for i0, _, n, i1 in runs), runs      # five frames, one per wheel frame, 80 ms
  downs, ups = [r for r in runs if r[1] < 0], [r for r in runs if r[1] > 0]
  assert len(downs) == 7 and len(ups) == 7 and w.dash == 70                # 70 to 63 and back to 70
  assert core.refusals == 0 and core.latch == B.BL_NONE and core.timing_ended == 0 and core.seq_faults == 0
  assert core.gate.removed_frames == 0 and core.gate.frames_total == n_tap
  assert w.core.n_miss == 0 and w.core.hard_latch == 0 and core.R == 70
  # the injected frame's counter is the wheel's counter of that step
  for i, _, counter in w.tap_frames:
    assert counter == ((i + 1) // 2) & 0xF
  # the bridge's state is in carStateSP, armed only, one step late
  with log.Event.from_bytes(w.published("carStateSP")[-1]) as ev:
    m = ev.carStateSP.ramLiveCapBridge
    assert m.armed and m.alive and m.armWord == L.ARM_ONCE and m.rMph == 70 and m.dashMph == 70
    assert m.tapId == 14 and m.framesTotal == 70 and m.refusals == 0 and m.latchCause == 0 and m.sessionId == 0x77
  with log.Event.from_bytes(ref.published("carStateSP")[-1]) as ev:
    assert ev.carStateSP.to_dict() == custom.CarStateSP.new_message().to_dict()


def test_armed_card_with_a_disarmed_plannerd_sends_nothing(files, monkeypatch):
  arm, _ = files
  ref = drive(CardWorld(monkeypatch, "v05"))
  arm_with(arm, b"once")
  w = CardWorld(monkeypatch, "hook")
  w.plan_armed = False
  drive(w)
  assert w.car.ram_tap_bridge is not None and w.steps == ref.steps


# ------------------------------------------------------------------------------------------ failing closed (7.4)
@pytest.mark.parametrize("half", ["before", "after"])
def test_an_exception_in_either_half_switches_the_hook_off_for_the_drive(files, monkeypatch, half):
  arm, _ = files
  ref = CardWorld(monkeypatch, "v05").run(30.)
  arm_with(arm, b"once")
  w = CardWorld(monkeypatch, "hook")
  while len(w.tap_frames) < 2:               # the second frame of the first tap has just gone out
    w.step()
    assert w.t < 80.
  bridge = w.car.ram_tap_bridge
  calls = []

  real_after = bridge.after_apply

  def boom(*a, **k):
    calls.append(1)
    raise RuntimeError("injected bridge fault")

  def boom_on_a_frame(can_sends):
    # the second half fails in a step whose list holds a pressed frame, the case section 7.4 describes
    if any(f[0] == 0xB1 and f[1][0] in (0x04, 0x08) for f in can_sends):
      return boom()
    return real_after(can_sends)

  if half == "before":
    bridge.before_apply = boom
  else:
    bridge.after_apply = boom_on_a_frame
  n0 = len(w.steps)
  w.run(30. - (w.t - 50.))                   # card keeps stepping
  assert len(calls) == 1 and not bridge.alive
  # before: the level was never set in that step, nothing more goes out. after: the frame of that one step had been
  # built and goes out, and no further frame follows
  assert len(w.tap_frames) == (2 if half == "before" else 3)
  i_last = max(i for i, _, _ in w.tap_frames)
  assert i_last <= n0 + 2                    # at the latest the next wheel frame after the fault was armed
  for i in range(i_last + 1, len(w.steps)):
    assert w.steps[i] == ref.steps[i], i     # from then on card is the shipped card
  with log.Event.from_bytes(w.published("carStateSP")[-1]) as ev:
    assert not ev.carStateSP.ramLiveCapBridge.alive
  # plannerd sees taps that are not confirmed and hard latches with the message
  assert w.core.hard_latch != 0


def test_a_bridge_whose_log_or_housekeeping_fails_does_not_touch_card(files, monkeypatch):
  arm, _ = files
  arm_with(arm, b"once")
  w = CardWorld(monkeypatch, "hook")
  bridge = w.car.ram_tap_bridge
  bridge.arming.poll = lambda: (_ for _ in ()).throw(RuntimeError("x"))
  bridge.params_tick()                       # never raises
  bridge.fill_log(None)                      # never raises
  w.run(1.)


# ------------------------------------------------------------------------------------------ the panda's rule
CHRYSLER_H = os.path.join(BASEDIR, "opendbc_repo", "opendbc", "safety", "modes", "chrysler.h")
CRUISE_BUTTONS_BLOCK_SHA256 = "bd08d63cd0aa00466efb1124353686cfa8b6753cda4f8191b4041a0f33dccfac"


def _cruise_buttons_block():
  src = open(CHRYSLER_H, encoding="utf-8").read().replace("\r\n", "\n")
  m = re.search(r"  // FORCE CANCEL: only the cancel button press is allowed\n.*?\n  }\n", src, re.S)
  assert m, "the CRUISE_BUTTONS block of chrysler_tx_hook was not found"
  return m.group(0)


def panda_allows(dat: bytes, controls_allowed: bool) -> bool:
  """Line for line the CRUISE_BUTTONS block of chrysler_tx_hook (opendbc/safety/modes/chrysler.h)."""
  is_cancel = dat[0] == 1
  is_accel = dat[0] == 0x04
  is_decel = dat[0] == 0x08
  is_resume = dat[0] == 0x10
  allowed = is_cancel or ((is_resume or is_accel or is_decel) and controls_allowed)
  return allowed


def test_the_python_copy_of_the_panda_rule_is_still_the_header():
  block = _cruise_buttons_block()
  assert hashlib.sha256(block.encode()).hexdigest() == CRUISE_BUTTONS_BLOCK_SHA256, block
  for line in ("const bool is_cancel = msg->data[0] == 1U;", "const bool is_accel = msg->data[0] == 0x04U;",
               "const bool is_decel = msg->data[0] == 0x08U;", "const bool is_resume = msg->data[0] == 0x10U;",
               "const bool allowed = is_cancel || ((is_resume || is_accel || is_decel) && controls_allowed);"):
    assert line in block


def test_every_injected_frame_passes_the_panda_only_while_controls_are_allowed(files, monkeypatch):
  arm, _ = files
  arm_with(arm, b"once")
  w = CardWorld(monkeypatch, "hook").run(20.)
  seen = set()
  for frames in w.steps:
    for (addr, dat, bus) in frames:
      if addr == 0xB1 and bus == 2 and dat[0] in (0x04, 0x08):
        seen.add(dat[0])
        assert panda_allows(dat, True) and not panda_allows(dat, False)
  assert seen == {0x08}
  assert not panda_allows(bytes([0x0C, 0, 0]), True) and not panda_allows(bytes([0x06, 0, 0]), True)   # two bits: blocked
