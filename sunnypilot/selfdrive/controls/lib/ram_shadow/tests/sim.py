"""
Tiny closed-loop harness for the pure policy + scheduler. No openpilot runtime imports.

Ego follows a simple ACC-like law toward min(driver set speed, lead speed) so scenarios can
run for tens of seconds and the policy sees plausible v_ego and gap evolution. The DASM is
not modelled (the set speed the shadow computes is never fed back into ego), which matches
v0: the shadow only observes.
"""
from dataclasses import dataclass, field

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.target import ShadowPolicy, ShadowInputs, to_units, floor_ms
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.virtual_press import VirtualTapScheduler

MPH = C.MPH_TO_MS
DT = C.DT_PLANNER


@dataclass
class World:
  t: float = 0.
  v_ego: float = 65 * MPH
  a_ego: float = 0.
  v_set: float = 70 * MPH          # real dash set speed, also the driver target in v0
  lead: bool = False
  d_rel: float = 60.
  v_lead: float = 65 * MPH
  a_lead: float = 0.
  prob: float = 0.95
  model_prob: float = 0.95
  model_v2: float | None = None   # leadsV3 v at t=2 s; None -> v_lead + 2*a_lead
  gas: bool = False
  brake: bool = False
  cruise: bool = True
  standstill: bool = False
  button_held: bool = False
  button_released: bool = False
  cancel: bool = False
  lp_source_is_cruise: bool = True
  lp_v_target: float = C.V_CRUISE_UNSET * C.KPH_TO_MS
  sla_engaged: bool = False
  scc_active: bool = False
  platform_ok: bool = True
  param_on: bool = True
  is_metric: bool = False


@dataclass
class Trace:
  rows: list = field(default_factory=list)

  def states(self):
    return [r["state"] for r in self.rows]

  def last(self):
    return self.rows[-1]

  def count_presses(self):
    return sum(1 for r in self.rows if r["press_started"])

  def target_changes(self):
    n, prev = 0, None
    for r in self.rows:
      cur = r["target_units"] if r["allow"] else None
      if cur is not None and prev is not None and cur != prev:
        n += 1
      prev = cur
    return n


class Sim:
  def __init__(self, world: World | None = None):
    self.w = world or World()
    self.policy = ShadowPolicy()
    self.sched = VirtualTapScheduler()
    self.trace = Trace()

  def _ego_law(self):
    w = self.w
    target = w.v_set
    if w.lead:
      # constant-time-gap follower, 1.8 s, soft
      gap_target = 1.8 * w.v_ego + 5.
      err = w.d_rel - gap_target
      v_follow = w.v_lead + 0.15 * err
      target = min(target, v_follow)
    a = max(-2.5, min(1.0, 0.4 * (target - w.v_ego)))
    if w.gas:
      a = 1.0
    if w.brake:
      a = -3.0
    w.a_ego = a
    w.v_ego = max(0., w.v_ego + a * DT)

  def step(self, n: int = 1, **overrides):
    for k, v in overrides.items():
      setattr(self.w, k, v)
    for _ in range(n):
      w = self.w
      self._ego_law()
      if w.lead:
        w.v_lead = max(0., w.v_lead + w.a_lead * DT)
        w.d_rel += (w.v_lead - w.v_ego) * DT
      inp = ShadowInputs(
        t=w.t, dt=DT, platform_ok=w.platform_ok, param_on=w.param_on, is_metric=w.is_metric,
        v_ego=w.v_ego, a_ego=w.a_ego, standstill=w.standstill, gas_pressed=w.gas, brake_pressed=w.brake,
        cruise_enabled=w.cruise, v_cluster=w.v_set, v_driver=w.v_set,
        cruise_button_held=w.button_held, cruise_button_released=w.button_released, cancel_pressed=w.cancel,
        lead_present=w.lead, lead_d_rel=w.d_rel, lead_v_rel=(w.v_lead - w.v_ego) if w.lead else 0.,
        lead_v_lead=w.v_lead if w.lead else 0., lead_a=w.a_lead if w.lead else 0., lead_prob=w.prob if w.lead else 0.,
        model_lead_prob=w.model_prob if w.lead else 0.,
        model_lead_v0=w.v_lead if w.lead else 0.,
        model_lead_v2=(w.model_v2 if w.model_v2 is not None else max(0., w.v_lead + 2. * w.a_lead)) if w.lead else 0.,
        lp_source_is_cruise=w.lp_source_is_cruise, lp_v_target=w.lp_v_target,
        sla_engaged=w.sla_engaged, scc_active=w.scc_active,
        virtual_offset_units=self.sched.offset_units_pending,
      )
      d = self.policy.update(inp)
      tap = self.sched.update(
        t=w.t, target_units=to_units(d.v_shadow_target, w.is_metric), cluster_units=to_units(w.v_set, w.is_metric),
        floor_units=to_units(floor_ms(w.is_metric), w.is_metric), allow=d.allow_taps, reset=d.reset_offset,
        allow_up=d.allow_accel_taps)
      self.trace.rows.append({
        "t": w.t, "v_ego": w.v_ego, "v_lead": w.v_lead if w.lead else None, "d_rel": w.d_rel if w.lead else None,
        "state": d.state, "reason": d.reason, "target": d.v_shadow_target, "target_units": to_units(d.v_shadow_target, w.is_metric),
        "allow": d.allow_taps, "reset": d.reset_offset, "offset": tap.offset_units,
        "virtual": to_units(w.v_set, w.is_metric) + tap.offset_units, "press": tap.press, "press_started": tap.press_started,
        "planned": tap.planned_taps, "floor_blocked": d.floor_blocked or tap.floor_blocked,
        "hyst": d.hysteresis_suppressed, "rate": d.rate_limited or tap.rate_limited,
        "yield": d.yield_to_lower_source, "override": d.driver_override_active, "lead_valid": d.lead_valid,
        "raw_trigger": d.raw_trigger, "trigger_held_s": d.trigger_held_s,
      })
      w.button_released = False  # one-cycle event
      w.t += DT
    return self.trace.last()

  def run_seconds(self, s: float, **overrides):
    return self.step(int(round(s / DT)), **overrides)
