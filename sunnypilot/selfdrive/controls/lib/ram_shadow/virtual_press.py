"""
Virtual cruise-button tap scheduler for the Ram shadow.

Simulates what a pulsed-tap sender would have done so the logged "intended command" stream is
coherent over time even though nothing is transmitted:

  virtual dash set speed = real cluster set speed + offset (whole units)

where offset is advanced one unit per simulated accepted tap. A tap is a press of TAP_PRESS_S
followed by a release gap of at least TAP_GAP_S; the dash change lands TAP_LATENCY_S after the
press starts. A press never lasts TAP_PRESS_MAX_S (the Ram snaps 5 mph on a ~0.78 s hold).
Decel taps are refused at or below the 20 mph floor. Cadence is capped at TAPS_PER_SECOND_MAX for
decel and TAPS_PER_SECOND_MAX_ACCEL for accel (raising the set speed is never urgent).

Pure Python, no openpilot runtime imports. Output goes to the log only.
"""
from collections import deque
from dataclasses import dataclass
from enum import IntEnum

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C


class Press(IntEnum):  # matches custom.capnp RamShadowLog.Press
  none = 0
  accel = 1
  decel = 2


@dataclass
class TapOutput:
  press: Press = Press.none          # press state during this cycle
  press_started: bool = False        # a new tap began this cycle
  press_active: bool = False
  offset_units: int = 0              # virtual = cluster + offset
  planned_taps: int = 0              # target - virtual (incl. in-flight), signed
  taps_in_flight: int = 0
  time_since_last_press: float = 0.
  time_since_last_release: float = 0.
  taps_last_second: int = 0
  floor_blocked: bool = False
  rate_limited: bool = False
  time_gap_forced_release: bool = False   # a press was ended early because the planner clock jumped


class VirtualTapScheduler:
  def __init__(self) -> None:
    self.offset_units = 0
    self._press_dir = 0                 # +1 accel, -1 decel, 0 released
    self._press_start_t = -1e9
    self._release_t = -1e9
    self._inflight: deque[tuple[float, int]] = deque()   # (apply_t, direction)
    self._tap_times: deque[float] = deque()
    self._initialized = False
    self.forced_release_count = 0

  def reset(self) -> None:
    self.offset_units = 0
    self._press_dir = 0
    self._inflight.clear()
    self._tap_times.clear()

  @property
  def offset_units_pending(self) -> int:
    """Offset including taps already pressed whose dash latency has not elapsed: what the virtual dash will read in
    TAP_LATENCY_S. The policy plans against this so a state change right after a press does not hold a target one
    unit above where the dash lands and then press once more to get back there (v0.2)."""
    return self.offset_units + sum(d for _, d in self._inflight)

  @staticmethod
  def _press_enum(direction: int) -> Press:
    return Press.accel if direction > 0 else Press.decel if direction < 0 else Press.none

  def update(self, t: float, target_units: int, cluster_units: int, floor_units: int,
             allow: bool, reset: bool, allow_up: bool = True) -> TapOutput:
    """
    t: monotonic seconds. target_units / cluster_units / floor_units: whole dash units.
    allow: policy permits pressing toward the target. reset: forget the offset (disengage, cancel, restore done).
    allow_up: accel taps permitted (false inside a coast: the dash may need to catch up, but never upward).
    """
    out = TapOutput()
    if not self._initialized:
      self._release_t = t - C.TAP_GAP_S
      self._initialized = True

    if reset:
      self.reset()
      self._release_t = t

    # 1. land taps whose dash latency has elapsed
    while self._inflight and self._inflight[0][0] <= t:
      _, direction = self._inflight.popleft()
      self.offset_units += direction

    # 1b. a clock that jumped backwards by more than a second invalidates the cadence timers (not the offset)
    if t < self._release_t - 1.0:
      self._tap_times.clear()
      self._release_t = t - C.TAP_GAP_S
      if self._press_dir != 0:
        self._press_dir = 0
        self.forced_release_count += 1
        out.time_gap_forced_release = True

    # 2. finish an active press after TAP_PRESS_S. A real sender would have released on time; if the planner
    #    clock jumped (stall, late modelV2) past TAP_PRESS_MAX_S we record a forced release instead of failing.
    if self._press_dir != 0:
      held = t - self._press_start_t
      if held > C.TAP_PRESS_MAX_S or held < 0.:
        self._press_dir = 0
        self._release_t = t
        self.forced_release_count += 1
        out.time_gap_forced_release = True
      elif held >= C.TAP_PRESS_S - 1e-6:
        self._press_dir = 0
        self._release_t = t
    # a reset/disallow mid-press releases immediately; so does an accel press once accel is no longer allowed (a tap
    # already past its latency still lands, so a coast entered mid-press can see the dash one unit higher)
    if (reset or not allow or (self._press_dir > 0 and not allow_up)) and self._press_dir != 0:
      self._press_dir = 0
      self._release_t = t

    # 3. bookkeeping for the trailing-second cadence cap
    while self._tap_times and (t - self._tap_times[0]) >= 1.0:
      self._tap_times.popleft()

    virtual_units = cluster_units + self.offset_units
    inflight_delta = sum(d for _, d in self._inflight)
    planned = target_units - (virtual_units + inflight_delta)
    out.planned_taps = planned

    # 4. start a new tap if allowed and the cadence rules permit
    if self._press_dir == 0 and allow and planned != 0 and not reset:
      direction = 1 if planned > 0 else -1
      if direction > 0 and not allow_up:
        out.rate_limited = True
      elif direction < 0 and (virtual_units + inflight_delta) <= floor_units:
        out.floor_blocked = True
      elif (t - self._release_t) < C.TAP_GAP_S - 1e-6:
        out.rate_limited = True
      elif len(self._tap_times) >= (C.TAPS_PER_SECOND_MAX if direction < 0 else C.TAPS_PER_SECOND_MAX_ACCEL):
        out.rate_limited = True
      else:
        self._press_dir = direction
        self._press_start_t = t
        self._tap_times.append(t)
        self._inflight.append((t + C.TAP_LATENCY_S, direction))
        out.press_started = True

    out.press = self._press_enum(self._press_dir)
    out.press_active = self._press_dir != 0
    out.offset_units = self.offset_units
    out.taps_in_flight = len(self._inflight)
    out.time_since_last_press = max(0., min(t - self._press_start_t, 1e4)) if self._press_start_t > -1e8 else 1e4
    out.time_since_last_release = max(0., min(t - self._release_t, 1e4))
    out.taps_last_second = len(self._tap_times)
    return out
