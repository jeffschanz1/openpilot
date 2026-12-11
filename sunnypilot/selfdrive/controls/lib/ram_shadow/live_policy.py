"""
The live instance of the policy (docs/live_cap_design.md section 2 and the revision of 2026-12-10): the shadow policy
of ram-shadow-v0.5, subclassed and not edited, with

  - coast entry off (the early coast stays shadow only),
  - cap entry and stay gated by the live cap envelope, which the controller sets each cycle before update(),
  - the cap entry wait counted on engaged, settled cycles only (pre-work item 11),
  - a cap move that reaches the driver's set speed exempt from the hysteresis (section 9.2 item 1).

It is the pre-work prototype's LivePolicy (tools/analysis/lc_closed_loop.py) plus the 9.2 exemption. Like target.py
it imports nothing from the openpilot runtime and returns nothing anybody but the live controller reads.
"""
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import ShadowPolicy, State, Reason


class LivePolicy(ShadowPolicy):
  def __init__(self) -> None:
    super().__init__()
    # Set by the controller before every update(). All False means the policy can never enter or stay in a cap.
    self.env_enter = False     # the cap envelope's entry rows hold (section 4.3)
    self.env_stay = False      # the rows a running cap needs hold
    self.count_ok = False      # engaged and past the settle window: the entry wait may count

  def _coast_trigger(self, inp, d):
    raw, _gated = super()._coast_trigger(inp, d)
    return raw, Reason.none    # the raw conditions stay in the log; no coast is ever entered

  def _update_cap_wanted(self, inp, d) -> None:
    if not self.count_ok:
      self._cap_wanted_s = 0.
      d.cap_entry_held_s = 0.
      return
    super()._update_cap_wanted(inp, d)

  def _cap_enter(self, inp, d) -> bool:
    return bool(self.env_enter) and super()._cap_enter(inp, d)

  def _cap_stay(self, inp, d) -> bool:
    return bool(self.env_stay) and super()._cap_stay(inp, d)

  def _lead_slower_than_driver(self, inp, d, gap_mph: float) -> bool:
    # cap out: with the envelope gone the exit test reads "cleared", so a running cap ends on this cycle and not
    # after LEAD_LOST_HOLD_S
    if not self.env_stay and self.state == State.trafficCap and gap_mph == C.CAP_EXIT_GAP_MPH:
      return False
    return super()._lead_slower_than_driver(inp, d, gap_mph)

  def _apply_target(self, inp, d, v_new, allow_up: bool = True, hyst_mph=None) -> None:
    # Section 9.2 item 1: inside trafficCap a move that reaches the driver's set speed is not held by the
    # hysteresis, as it already is not in restore. Both dwells still apply.
    if self.state == State.trafficCap and self.v_target > 0. and v_new >= inp.v_driver - 1e-6 and v_new > self.v_target:
      hyst_mph = 0.
    super()._apply_target(inp, d, v_new, allow_up=allow_up, hyst_mph=hyst_mph)
