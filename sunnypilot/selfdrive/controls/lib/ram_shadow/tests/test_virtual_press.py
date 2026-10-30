"""Tests for the virtual tap scheduler (virtual_press.py)."""

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.virtual_press import VirtualTapScheduler, Press

DT = C.DT_PLANNER
FLOOR = 20


def run(sched, n, target, cluster=70, allow=True, reset=False, t0=0.):
  outs = []
  for i in range(n):
    outs.append(sched.update(t0 + i * DT, target, cluster, FLOOR, allow, reset))
  return outs


def test_single_tap_timing_and_latency():
  s = VirtualTapScheduler()
  outs = run(s, 10, target=69)
  # press starts on the first cycle, lasts TAP_PRESS_S (2 cycles), then releases
  assert outs[0].press_started and outs[0].press == Press.decel
  assert outs[1].press == Press.decel and outs[1].press_active
  assert outs[2].press == Press.none and not outs[2].press_active
  # the dash change lands TAP_LATENCY_S (80 ms) after the press start: visible from the 0.10 s cycle
  assert outs[1].offset_units == 0
  assert outs[2].offset_units == -1
  assert outs[2].planned_taps == 0
  # nothing more happens once the virtual dash equals the target
  assert sum(o.press_started for o in outs) == 1


def test_cadence_two_on_three_off_four_per_second():
  s = VirtualTapScheduler()
  outs = run(s, 40, target=50)   # 20 taps needed, 2 s window
  starts = [i for i, o in enumerate(outs) if o.press_started]
  assert starts[:5] == [0, 5, 10, 15, 20]
  assert all(b - a == 5 for a, b in zip(starts, starts[1:], strict=False))
  # at most TAPS_PER_SECOND_MAX taps started in any trailing second
  assert max(o.taps_last_second for o in outs) <= C.TAPS_PER_SECOND_MAX
  # 2 s at 4 taps/s -> 8 taps landed (minus latency on the last)
  assert outs[-1].offset_units in (-7, -8)


def test_press_never_exceeds_max_and_gap_respected():
  s = VirtualTapScheduler()
  outs = run(s, 100, target=40)
  active_runs, run_len = [], 0
  for o in outs:
    if o.press_active:
      run_len += 1
    elif run_len:
      active_runs.append(run_len)
      run_len = 0
  assert active_runs and max(active_runs) * DT <= C.TAP_PRESS_MAX_S
  # gaps between presses are at least TAP_GAP_S
  starts = [i for i, o in enumerate(outs) if o.press_started]
  ends = [i for i in range(1, len(outs)) if outs[i - 1].press_active and not outs[i].press_active]
  for e, nxt in zip(ends, [st for st in starts if st > ends[0]], strict=False):
    assert (nxt - e) * DT >= C.TAP_GAP_S - 1e-9


def test_floor_blocks_decel_but_not_accel():
  s = VirtualTapScheduler()
  outs = run(s, 20, target=15, cluster=21)
  assert outs[-1].offset_units == -1          # 21 -> 20, then blocked
  assert any(o.floor_blocked for o in outs)
  assert outs[-1].planned_taps == -5            # still wants 5 more but cannot
  outs = run(s, 40, target=25, cluster=21, t0=20 * DT)   # accel runs at TAPS_PER_SECOND_MAX_ACCEL, so give it 2 s
  assert outs[-1].offset_units >= 2 and not outs[-1].floor_blocked


def test_accel_cadence_is_slower_than_decel():
  s = VirtualTapScheduler()
  outs = run(s, 60, target=60)                            # 3 s of decel taps toward 60 from the default cluster
  decel_starts = sum(1 for o in outs if o.press_started and o.press == Press.decel)
  s = VirtualTapScheduler()
  outs = run(s, 60, target=80)                            # 3 s of accel taps
  accel_starts = sum(1 for o in outs if o.press_started and o.press == Press.accel)
  assert decel_starts >= 3 * C.TAPS_PER_SECOND_MAX - 3        # cadence 4/s less start-up and trailing-window effects
  assert accel_starts <= 3 * C.TAPS_PER_SECOND_MAX_ACCEL
  assert accel_starts < decel_starts
  assert all(o.taps_last_second <= C.TAPS_PER_SECOND_MAX_ACCEL for o in outs)


def test_direction_reversal_waits_for_gap():
  s = VirtualTapScheduler()
  run(s, 1, target=68)                      # decel press starts at t=0
  outs = run(s, 10, target=72, t0=DT)       # target flips upward mid-press
  # the active decel press finishes normally (TAP_PRESS_S), then the accel press waits TAP_GAP_S
  first_accel = next(i for i, o in enumerate(outs) if o.press_started and o.press == Press.accel)
  assert (first_accel + 1) * DT >= C.TAP_PRESS_S + C.TAP_GAP_S - 1e-9


def test_disallow_releases_and_holds_offset():
  s = VirtualTapScheduler()
  run(s, 12, target=60)                     # a few taps land
  off = s.offset_units + sum(d for _, d in s._inflight)   # a tap already pressed still lands
  assert off < 0
  outs = run(s, 20, target=60, allow=False, t0=12 * DT)
  assert all(not o.press_active and not o.press_started for o in outs)
  assert outs[-1].offset_units == off       # paused: offset kept (driver pressed gas / a button)


def test_reset_clears_offset_and_inflight():
  s = VirtualTapScheduler()
  run(s, 6, target=60)
  assert s.offset_units < 0
  outs = run(s, 3, target=60, reset=True, t0=6 * DT)
  assert outs[0].offset_units == 0 and outs[-1].offset_units == 0
  assert all(not o.press_active for o in outs)
  assert outs[-1].taps_in_flight == 0


def test_virtual_follows_driver_cluster_change():
  """virtual = cluster + offset: a physical press that moves the cluster moves the virtual by the same delta."""
  s = VirtualTapScheduler()
  run(s, 30, target=64)                     # offset -> -6
  assert s.offset_units == -6
  out = s.update(30 * DT, 64, 72, FLOOR, False, False)   # driver tapped +2, shadow paused
  assert out.offset_units == -6
  assert 72 + out.offset_units == 66
  # planned taps are measured against the new virtual
  assert out.planned_taps == 64 - 66


def test_no_taps_when_target_equals_virtual():
  s = VirtualTapScheduler()
  outs = run(s, 20, target=70, cluster=70)
  assert sum(o.press_started for o in outs) == 0
  assert all(o.planned_taps == 0 for o in outs)


def test_time_gap_forces_release_and_recovers():
  """
  Regression (review finding 3): a 350 ms gap between planner cycles while a virtual press is active must
  end the press with a logged flag, not raise. Every later cycle keeps working and tapping resumes.
  """
  s = VirtualTapScheduler()
  o0 = s.update(0., 60, 70, FLOOR, True, False)
  assert o0.press_started
  o1 = s.update(0.35, 60, 70, FLOOR, True, False)   # planner stalled 350 ms mid-press
  assert o1.time_gap_forced_release and not o1.press_active
  assert s.forced_release_count == 1
  outs = []
  t = 0.35
  for k in range(357):
    t += DT
    outs.append(s.update(t, 60, 70, FLOOR, allow=(k % 2 == 0), reset=False))
  assert all(not o.time_gap_forced_release for o in outs)
  assert sum(o.press_started for o in outs) > 0           # tapping resumed after the gap
  assert outs[-1].offset_units < 0
  assert all(o.time_since_last_press >= 0 and o.time_since_last_release >= 0 for o in outs)


def test_clock_jump_backwards_is_tolerated():
  s = VirtualTapScheduler()
  run(s, 6, target=60)
  off = s.offset_units + sum(d for _, d in s._inflight)
  out = s.update(-100., 60, 70, FLOOR, True, False)     # clock reset
  assert out.offset_units in (off, s.offset_units)       # offset is never invented or lost by a clock jump
  outs = run(s, 20, target=60, t0=-100. + DT)
  assert sum(o.press_started for o in outs) > 0
  assert all(o.time_since_last_press >= 0 for o in outs)
