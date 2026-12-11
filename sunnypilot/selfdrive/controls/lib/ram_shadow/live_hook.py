"""
Live traffic cap, the plannerd side of the hook: builds LiveCore's inputs from the SubMaster, runs it, writes the
request and the log fields into longitudinalPlanSP.ramShadow, and tells shadow.py whether the screen event is
wanted. Created by RamShadowController only when the arming file armed it at plannerd start; otherwise the
controller's live attribute is None and none of this code runs.

Like the rest of the package it holds no handle to anything that can reach CAN. step() never raises: an exception
in the live controller is a hard latch (no more requests for the drive), is counted in liveErrorCount, and still
raises the screen message through the short path at the end of step().
"""
import copy
import os

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_arming import Arming
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_controller import (LiveCore, LiveInputs, LS_HARD_LATCHED,
                                                                                     SK_HARD_LATCH, SC_EXCEPTION)
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import ShadowInputs, to_units

LIVE_SERVICES = ('carState', 'radarState', 'modelV2')


def _u(v, bits: int) -> int:
  return max(0, min((1 << bits) - 1, int(v)))


def _i16(v) -> int:
  return max(-32768, min(32767, int(v)))


class LiveCapController:
  @staticmethod
  def create(CP_SP, platform_ok: bool, kill_file: str, arm_file: str | None = None):
    """The controller, or None. None is the normal answer (no arming file at plannerd start, not a Ram, any error)."""
    try:
      if not platform_ok:
        return None
      arming = Arming(arm_file, kill_file)
      return LiveCapController(CP_SP, arming) if arming.armed else None
    except Exception:
      return None

  def __init__(self, CP_SP, arming: Arming):
    self.CP_SP = CP_SP
    self.arming = arming
    self.core = LiveCore(session_id=int.from_bytes(os.urandom(4), "little") | 1, word=arming.word)
    self.error_count = 0
    self.frame = 0
    self.out = None
    self._exc_msg_until = None

  def _inputs(self, sm, inp: ShadowInputs, msg) -> LiveInputs:
    CS = sm['carState']
    CC = sm['carControl']
    icbm = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    mono = sm.logMonoTime
    ref = max(int(mono.get(s, 0)) for s in LIVE_SERVICES)
    alive, valid = getattr(sm, 'alive', {}), getattr(sm, 'valid', {})
    cs_mono = int(mono.get('carState', 0))

    def ok(s: str) -> bool:
      return bool(alive.get(s, False) and valid.get(s, False) and (ref - int(mono.get(s, 0))) <= L.LIVE_INPUT_MAX_AGE_S * 1e9)

    return LiveInputs(
      t=inp.t, base=inp, dash=to_units(inp.v_cluster, False), armed=bool(self.arming.armed), word=self.arming.word,
      cruise_available=bool(CS.cruiseState.available), acc_faulted=bool(CS.accFaulted),
      non_adaptive=bool(CS.cruiseState.nonAdaptive), sp_enabled=bool(CC.enabled), cc_cancel=bool(CC.cruiseControl.cancel),
      cc_resume=bool(CC.cruiseControl.resume), speed_button=bool(inp.cruise_button_held or inp.cruise_button_released),
      cancel_button=bool(inp.cancel_pressed), cs_ok=ok('carState'), rs_ok=ok('radarState'), md_ok=ok('modelV2'),
      inputs_clamped=int(msg.inputsClamped), dash_t=(cs_mono * 1e-9 if cs_mono > 0 else None),
      icbm_on=(not bool(self.CP_SP.pcmCruiseSpeed)) or int(icbm.sendButton.raw) != 0)

  def _write(self, o, msg) -> None:
    msg.liveLogicVersion = L.LIVE_LOGIC_VERSION
    msg.liveArmed = bool(o.armed)
    msg.liveArmWord = _u(o.word, 8)
    msg.liveSessionId = _u(o.session_id, 32)
    msg.liveTapSeq = _u(o.tap_seq, 32)
    msg.liveTapDir = max(-1, min(1, int(o.tap_dir)))
    msg.liveTapPurpose = _u(o.tap_purpose, 8)
    msg.liveTapDashMph = _i16(o.tap_dash)
    msg.liveState = _u(o.state, 8)
    msg.liveStopKind = _u(o.stop_kind, 8)
    msg.liveStopCause = _u(o.stop_cause, 8)
    msg.liveCapEnvMask = _u(o.cap_env_mask, 16)
    msg.liveRestoreEnvMask = _u(o.restore_env_mask, 16)
    msg.liveDashMph = _i16(o.dash)
    msg.liveDMph = _i16(o.d)
    msg.liveChosenMph = _i16(o.chosen)
    msg.liveTMph = _i16(o.t_live)
    msg.livePolicyState = _u(o.policy_state, 8)
    msg.livePolicyTargetMph = _i16(o.policy_target)
    msg.liveTapsRequested = o.taps_requested & 0xFFFF
    msg.liveTapsConfirmed = o.taps_confirmed & 0xFFFF
    msg.liveTapsLate = o.taps_late & 0xFFFF
    msg.liveTapsMissed = o.taps_missed & 0xFFFF
    msg.liveLastLatencyMs = _u(o.last_latency_ms, 16)
    msg.liveUnknownChanges = o.unknown_changes & 0xFFFF
    msg.liveBudgetUsed = _u(o.budget_used, 8)
    msg.liveReversals = _u(o.reversals, 8)
    msg.liveBudgetStops = _u(o.budget_stops, 8)
    msg.liveLockoutLeftS = float(max(0., min(1e6, o.lockout_left_s)))
    msg.liveLowNoCapS = float(max(0., min(1e9, o.low_no_cap_s)))
    msg.liveWatchdogNear = o.wd_near & 0xFFFF
    msg.liveWatchdogLead = o.wd_lead & 0xFFFF
    msg.liveWatchdogCap = o.wd_cap & 0xFFFF
    msg.liveMessage = bool(o.message)
    msg.liveTestStep = _u(o.test_step, 8)

  def step(self, sm, inp: ShadowInputs, msg):
    """One planner cycle. Returns (inputs for the shadow instance, screen event wanted). Never raises."""
    self.frame += 1
    event = False
    inp_shadow = inp
    try:
      if self.frame % int(L.ARM_KEEP_POLL_S / C.DT_PLANNER) == 0:
        self.arming.poll()
      out = self.core.update(self._inputs(sm, inp, msg))
      self.out = out
      self._write(out, msg)
      event = bool(out.message)
      if out.d > 0:
        # armed, the shadow instance is fed D as its dash so its coast episodes keep their meaning (section 2)
        inp_shadow = copy.copy(inp)
        inp_shadow.v_cluster = inp_shadow.v_driver = out.d * C.MPH_TO_MS
    except Exception:
      # hard latch: no request can follow (the sequence number below is the last one published), the fault is
      # counted, and the message is raised by this path, which uses nothing the failed code computed
      self.error_count += 1
      inp_shadow = inp
      if self.error_count <= C.MAX_ERRORS_LOGGED:
        try:
          cloudlog.exception("ram_shadow: exception in the live cap controller (count=%d)", self.error_count)
        except Exception:
          pass
      try:
        t = float(inp.t)
        self.core.latch_exception(t)
        if self._exc_msg_until is None:
          self._exc_msg_until = t + L.LIVE_MESSAGE_S
        event = t < self._exc_msg_until
        msg.liveLogicVersion = L.LIVE_LOGIC_VERSION
        msg.liveArmed = bool(self.arming.armed)
        msg.liveArmWord = _u(self.arming.word, 8)
        msg.liveSessionId = _u(self.core.session_id, 32)
        msg.liveTapSeq = _u(self.core.seq, 32)
        msg.liveState = LS_HARD_LATCHED
        msg.liveStopKind = SK_HARD_LATCH
        msg.liveStopCause = SC_EXCEPTION
        msg.liveMessage = bool(event)
        msg.liveDashMph = _i16(to_units(inp.v_cluster, False))   # the two numbers of the message
        msg.liveChosenMph = _i16(self.core.chosen)
      except Exception:
        event = False
    try:
      msg.liveErrorCount = self.error_count & 0xFFFF
    except Exception:
      pass
    return inp_shadow, event
