"""Tests for the tap frame gate (live_frame_gate.py)."""
import random
from typing import NamedTuple

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_frame_gate as G
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_frame_gate import FrameGate

DT = 0.01
ACCEL, DECEL = +1, -1
BYTE = {ACCEL: G.BYTE_ACCEL, DECEL: G.BYTE_DECEL}


class Can(NamedTuple):  # same shape as opendbc CanData
  address: int
  dat: bytes
  src: int


def btn(b0, b1=0x00, b2=0x5A, bus=G.BUS_BUTTONS):
  return Can(G.ADDR_BUTTONS, bytes([b0, b1, b2]), bus)


def tap(direction, counter=0):
  return btn(BYTE[direction], (counter & 0xF) << 4)


STEER = Can(0xA6, bytes(8), 0)
CANCEL = btn(G.BYTE_CANCEL)
RESUME = btn(G.BYTE_RESUME)


def is_tap(f):
  return f[0] == 0xB1 and f[2] == 2 and len(f[1]) > 0 and f[1][0] in (0x04, 0x08)


def is_cancel_resume(f):
  return f[0] == 0xB1 and f[2] == 2 and len(f[1]) > 0 and f[1][0] in (0x01, 0x10)


def step(g, t, tap_id=None, direction=None, frames=None):
  """One step: optional announce, then check. Returns (input list, output list)."""
  if tap_id is not None:
    g.announce(tap_id, direction)
  lst = [STEER] if frames is None else frames
  return lst, g.check(lst, t)


def send_tap(g, t0, tap_id, direction, n=5, gap_steps=1):
  """n pressed frames, gap_steps - 1 empty steps between them. Returns time of the last frame."""
  t = t0
  for i in range(n):
    t = t0 + i * gap_steps * DT
    lst = [STEER, tap(direction, i)]
    g.announce(tap_id, direction)
    out = g.check(lst, t)
    assert out is lst, (i, g.latch_cause)
    for k in range(1, gap_steps):
      idle = [STEER]
      assert g.check(idle, t + k * DT) is idle
  return t


def assert_removed(g, lst, out, cause, n_removed=1):
  assert out is not lst
  assert out == [f for f in lst if not is_tap(f)]
  assert all(a is b for a, b in zip(out, [f for f in lst if not is_tap(f)], strict=True))
  assert g.latched and g.latch_cause == cause
  assert g.removed_frames == n_removed


def latched_gate():
  g = FrameGate()
  g.check([tap(ACCEL)], 0.0)
  assert g.latched and g.latch_cause == G.GATE_FRAME_OUTSIDE_TAP
  return g


def test_constants():
  assert (G.ADDR_BUTTONS, G.BUS_BUTTONS) == (0xB1, 2)
  assert (G.BYTE_ACCEL, G.BYTE_DECEL, G.BYTE_CANCEL, G.BYTE_RESUME) == (0x04, 0x08, 0x01, 0x10)
  assert [G.GATE_OK, G.GATE_FRAME_OUTSIDE_TAP, G.GATE_TOO_MANY_FRAMES, G.GATE_TOO_LONG,
          G.GATE_WITH_CANCEL_OR_RESUME, G.GATE_MALFORMED, G.GATE_TAP_REUSED] == list(range(7))


def test_initial_state():
  g = FrameGate()
  assert not g.latched and g.latch_cause == G.GATE_OK
  assert (g.removed_frames, g.frames_total, g.tap_id, g.frames_in_tap) == (0, 0, 0, 0)
  assert g.tap_complete is False


@pytest.mark.parametrize("direction", [ACCEL, DECEL])
def test_clean_five_frame_tap(direction):
  g = FrameGate()
  # frames every second step: 0, 20, 40, 60, 80 ms, empty steps between
  send_tap(g, 1.0, 1, direction, n=5, gap_steps=2)
  assert not g.latched and g.latch_cause == G.GATE_OK
  assert g.frames_total == 5 and g.frames_in_tap == 5 and g.tap_id == 1
  assert g.tap_complete and g.removed_frames == 0


def test_frames_counted_and_complete_only_at_five():
  g = FrameGate()
  for i in range(5):
    assert g.tap_complete is False
    lst, out = step(g, i * DT, 7, DECEL, [tap(DECEL, i)])
    assert out is lst
    assert g.frames_in_tap == i + 1 and g.tap_id == 7
  assert g.tap_complete is True


def test_announced_step_without_frame_is_fine_and_not_counted():
  g = FrameGate()
  lst, out = step(g, 0.0, 1, ACCEL, [STEER])
  assert out is lst and not g.latched
  assert g.frames_total == 0 and g.tap_id == 0
  # a full tap still fits afterwards, with skipped steps inside it
  for i, k in enumerate([1, 2, 5, 9, 15]):
    lst, out = step(g, k * DT, 1, ACCEL, [tap(ACCEL, i), STEER])
    assert out is lst
    step(g, k * DT + 0.005, 1, ACCEL, [STEER])
  assert g.frames_total == 5 and not g.latched


def test_sixth_frame_removed_and_latched():
  g = FrameGate()
  send_tap(g, 0.0, 1, ACCEL, n=5)
  lst, out = step(g, 5 * DT, 1, ACCEL, [STEER, tap(ACCEL, 5)])
  assert_removed(g, lst, out, G.GATE_TOO_MANY_FRAMES)
  assert g.frames_total == 5 and g.frames_in_tap == 5


def test_frame_at_150_ms_passes_and_after_it_latches():
  g = FrameGate()
  lst, out = step(g, 10.0, 1, DECEL, [tap(DECEL)])
  assert out is lst
  lst, out = step(g, 10.0 + 0.150, 1, DECEL, [tap(DECEL)])
  assert out is lst and not g.latched
  lst, out = step(g, 10.0 + 0.160, 1, DECEL, [STEER, tap(DECEL)])
  assert_removed(g, lst, out, G.GATE_TOO_LONG)
  assert g.frames_total == 2


def test_frame_without_announcement():
  g = FrameGate()
  lst, out = step(g, 0.0, frames=[STEER, tap(ACCEL), CANCEL][:2])
  assert_removed(g, lst, out, G.GATE_FRAME_OUTSIDE_TAP)
  assert g.frames_total == 0 and g.tap_id == 0


def test_announcement_is_valid_for_one_check_only():
  g = FrameGate()
  g.announce(1, ACCEL)
  idle = [STEER]
  assert g.check(idle, 0.0) is idle      # uses the announcement up
  lst = [tap(ACCEL)]
  out = g.check(lst, 0.01)
  assert_removed(g, lst, out, G.GATE_FRAME_OUTSIDE_TAP)


def test_announcement_used_up_by_empty_list():
  g = FrameGate()
  g.announce(1, ACCEL)
  empty = []
  assert g.check(empty, 0.0) is empty
  lst = [tap(ACCEL)]
  assert_removed(g, lst, g.check(lst, 0.01), G.GATE_FRAME_OUTSIDE_TAP)


def test_second_frame_of_tap_needs_its_own_announcement():
  g = FrameGate()
  lst, out = step(g, 0.0, 1, ACCEL, [tap(ACCEL)])
  assert out is lst
  lst, out = step(g, 0.01, frames=[tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_FRAME_OUTSIDE_TAP)


@pytest.mark.parametrize("other", [CANCEL, RESUME])
@pytest.mark.parametrize("first", [True, False])
def test_frame_with_cancel_or_resume(other, first):
  g = FrameGate()
  lst = [other, STEER, tap(DECEL)] if first else [tap(DECEL), STEER, other]
  _, out = step(g, 0.0, 1, DECEL, lst)
  assert_removed(g, lst, out, G.GATE_WITH_CANCEL_OR_RESUME)
  assert other in out and STEER in out


def test_cancel_on_another_bus_does_not_block_a_tap():
  g = FrameGate()
  lst, out = step(g, 0.0, 1, DECEL, [btn(G.BYTE_CANCEL, bus=0), tap(DECEL)])
  assert out is lst and not g.latched and g.frames_total == 1


@pytest.mark.parametrize("direction", [ACCEL, DECEL])
def test_wrong_direction(direction):
  g = FrameGate()
  lst, out = step(g, 0.0, 1, direction, [STEER, tap(-direction)])
  assert_removed(g, lst, out, G.GATE_MALFORMED)


def test_direction_change_inside_one_tap():
  g = FrameGate()
  lst, out = step(g, 0.0, 1, ACCEL, [tap(ACCEL)])
  assert out is lst
  lst, out = step(g, 0.01, 1, DECEL, [tap(DECEL)])
  assert_removed(g, lst, out, G.GATE_MALFORMED)


@pytest.mark.parametrize("second", [ACCEL, DECEL])
def test_two_tap_frames_in_one_list(second):
  g = FrameGate()
  lst, out = step(g, 0.0, 1, ACCEL, [tap(ACCEL, 0), STEER, tap(second, 1)])
  assert_removed(g, lst, out, G.GATE_MALFORMED, n_removed=2)
  assert out == [STEER] and g.frames_total == 0


@pytest.mark.parametrize("b1", [0x01, 0x02, 0x04, 0x08, 0x0F, 0xF1])
def test_low_bit_in_byte_one(b1):
  g = FrameGate()
  lst, out = step(g, 0.0, 1, ACCEL, [btn(G.BYTE_ACCEL, b1)])
  assert_removed(g, lst, out, G.GATE_MALFORMED)


def test_high_bits_in_byte_one_are_fine():
  g = FrameGate()
  for i in range(5):
    lst, out = step(g, i * DT, 1, ACCEL, [btn(G.BYTE_ACCEL, 0xF0 - (i << 4), i)])
    assert out is lst
  assert not g.latched


@pytest.mark.parametrize("dat", [b"\x04", b"\x04\x00", b"\x04\x00\x00\x00", bytes([4] + [0] * 7)])
def test_length_other_than_three(dat):
  g = FrameGate()
  lst, out = step(g, 0.0, 1, ACCEL, [STEER, (0xB1, dat, 2)])
  assert_removed(g, lst, out, G.GATE_MALFORMED)


def test_second_tap_after_release_accepted():
  g = FrameGate()
  t_last = send_tap(g, 0.0, 1, ACCEL)
  send_tap(g, t_last + 0.30, 2, DECEL)
  assert not g.latched and g.tap_id == 2 and g.frames_total == 10 and g.frames_in_tap == 5
  # ids may grow by more than one
  send_tap(g, 5.0, 9, ACCEL, n=2)
  assert not g.latched and g.tap_id == 9 and g.frames_in_tap == 2 and not g.tap_complete


def test_second_tap_too_soon_refused():
  g = FrameGate()
  t_last = send_tap(g, 0.0, 1, ACCEL)
  lst, out = step(g, t_last + 0.20, 2, ACCEL, [STEER, tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_TAP_REUSED)
  assert g.tap_id == 1 and g.frames_total == 5


def test_release_is_measured_from_the_last_frame_not_the_first():
  g = FrameGate()
  t_last = send_tap(g, 0.0, 1, ACCEL, n=5, gap_steps=3)   # last frame at 0.12
  assert t_last == pytest.approx(0.12)
  lst, out = step(g, 0.31, 2, ACCEL, [tap(ACCEL)])        # 0.31 after the first, 0.19 after the last
  assert_removed(g, lst, out, G.GATE_TAP_REUSED)


def test_first_tap_needs_no_release_time():
  g = FrameGate()
  lst, out = step(g, 0.0, 3, ACCEL, [tap(ACCEL)])
  assert out is lst and g.tap_id == 3


def test_reused_tap_id_smaller():
  g = FrameGate()
  send_tap(g, 0.0, 5, ACCEL, n=2)
  lst, out = step(g, 1.0, 4, ACCEL, [tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_TAP_REUSED)


def test_reused_tap_id_same_after_complete_or_late():
  g = FrameGate()
  send_tap(g, 0.0, 1, ACCEL, n=5)
  lst, out = step(g, 1.0, 1, ACCEL, [tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_TOO_MANY_FRAMES)
  g = FrameGate()
  send_tap(g, 0.0, 1, ACCEL, n=2)
  lst, out = step(g, 1.0, 1, ACCEL, [tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_TOO_LONG)


def test_clock_backwards_with_tap_frame_latches():
  g = FrameGate()
  lst, out = step(g, 5.0, 1, ACCEL, [tap(ACCEL)])
  assert out is lst
  lst, out = step(g, 4.99, 1, ACCEL, [tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_TOO_LONG)


def test_clock_backwards_with_new_tap_latches_too_long():
  g = FrameGate()
  send_tap(g, 5.0, 1, ACCEL)
  lst, out = step(g, 1.0, 2, ACCEL, [tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_TOO_LONG)


def test_clock_backwards_without_tap_frame_is_ignored():
  g = FrameGate()
  lst, out = step(g, 5.0, 1, ACCEL, [tap(ACCEL)])
  assert out is lst
  idle = [STEER, CANCEL]
  assert g.check(idle, 1.0) is idle
  lst, out = step(g, 5.01, 1, ACCEL, [tap(ACCEL)])
  assert out is lst and not g.latched and g.frames_total == 2


def test_after_latch_everything_else_passes_and_taps_are_removed():
  g = latched_gate()
  other_bus_tap = btn(G.BYTE_ACCEL, bus=0)
  other_bus_tap1 = btn(G.BYTE_DECEL, bus=1)
  for i in range(50):
    t = 1.0 + i * DT
    passing = [STEER, other_bus_tap, CANCEL, Can(0x23, b"\x04\x00\x00", 2), other_bus_tap1, RESUME]
    # without a tap frame: same object
    lst = list(passing)
    g.announce(i + 1, ACCEL)
    assert g.check(lst, t) is lst and lst == passing
    # with a perfectly formed, announced tap frame: removed, the rest in order and untouched
    lst = passing[:2] + [tap(ACCEL, i)] + passing[2:]
    if i % 5 == 0:
      lst = passing[:2] + [tap(DECEL, i)] + passing[2:4] + [STEER] + passing[4:]
      lst = [f for f in lst if not is_cancel_resume(f)]
    g.announce(i + 1, ACCEL if i % 5 else DECEL)
    out = g.check(lst, t)
    expect = [f for f in lst if not is_tap(f)]
    assert out is not lst and len(out) == len(lst) - 1
    assert all(a is b for a, b in zip(out, expect, strict=True))
  assert g.latched and g.latch_cause == G.GATE_FRAME_OUTSIDE_TAP   # the first cause stays
  assert g.removed_frames == 51 and g.frames_total == 0


def test_latch_cause_is_the_first_one():
  g = FrameGate()
  send_tap(g, 0.0, 1, ACCEL)
  step(g, 0.05, 1, ACCEL, [tap(ACCEL)])
  assert g.latch_cause == G.GATE_TOO_MANY_FRAMES
  step(g, 9.0, 2, ACCEL, [tap(ACCEL), CANCEL])
  step(g, 9.5, frames=[tap(DECEL), tap(DECEL)])
  assert g.latch_cause == G.GATE_TOO_MANY_FRAMES and g.removed_frames == 4
  assert g.tap_id == 1 and g.frames_total == 5


def test_no_reset_and_state_is_read_only():
  g = latched_gate()
  assert not any(hasattr(g, n) for n in ("reset", "unlatch", "clear", "send"))
  for name in ("latched", "latch_cause", "removed_frames", "frames_total", "tap_id", "frames_in_tap",
               "tap_complete"):
    with pytest.raises(AttributeError):
      setattr(g, name, 0)
  assert g.latched


@pytest.mark.parametrize("tap_id,direction", [
  (1, 0), (1, 2), (1, -2), (1, None), (1, "1"), (1, 1.0), (1, True),
  (0, 1), (-3, 1), (None, 1), (1.0, 1), ("1", -1), (True, 1), ([], []),
])
def test_bad_announcement_is_no_announcement(tap_id, direction):
  g = FrameGate()
  g.announce(tap_id, direction)
  lst = [tap(ACCEL)]
  assert_removed(g, lst, g.check(lst, 0.0), G.GATE_FRAME_OUTSIDE_TAP)


def test_bad_announcement_withdraws_an_earlier_one():
  g = FrameGate()
  g.announce(1, ACCEL)
  g.announce(1, 0)
  lst = [tap(ACCEL)]
  assert_removed(g, lst, g.check(lst, 0.0), G.GATE_FRAME_OUTSIDE_TAP)


def test_dat_types_bytes_bytearray_list_and_plain_tuples():
  for dat in (b"\x04\x10\x77", bytearray(b"\x04\x10\x77"), [0x04, 0x10, 0x77]):
    g = FrameGate()
    lst = [(0xA6, b"\x00" * 8, 0), (0xB1, dat, 2)]
    g.announce(1, ACCEL)
    assert g.check(lst, 0.0) is lst and g.frames_total == 1
    # and the same frame is recognised and removed when it was not announced
    lst2 = [(0xB1, dat, 2), (0xA6, b"\x00" * 8, 0)]
    out = g.check(lst2, 0.01)
    assert out == [lst2[1]] and out[0] is lst2[1] and g.latched


MALFORMED_ENTRIES = [
  None, 5, 1.5, "abc", b"", (), (0xB1,), (0xB1, b"\x04\x00\x00"), (0xB1, None, 2), (0xB1, b"", 2),
  (0xB1, [], 2), (0xB1, 4, 2), (0xB1, "\x04\x00\x00", 2), (0xB1, [None, 0, 0], 2), (None, None, None),
  ("0xB1", b"\x04\x00\x00", "2"), (0xB1, [[4], 0, 0], 2), {}, {0: 0xB1}, [], [0xB1, b"\x04", 2][:1],
  object(), (0xB1, object(), 2), (object(), b"\x04\x00\x00", 2),
]


def test_malformed_input_does_not_raise_and_stays_in_place():
  for latch in (False, True):
    g = latched_gate() if latch else FrameGate()
    lst = list(MALFORMED_ENTRIES)
    g.announce(1, ACCEL)
    assert g.check(lst, 0.0) is lst
    assert all(a is b for a, b in zip(lst, MALFORMED_ENTRIES, strict=True))
    assert g.latched == latch
    # next to a tap frame: only the tap frame goes
    lst = MALFORMED_ENTRIES[:7] + [tap(ACCEL)] + MALFORMED_ENTRIES[7:]
    out = g.check(lst, 0.01)
    assert len(out) == len(MALFORMED_ENTRIES)
    assert all(a is b for a, b in zip(out, MALFORMED_ENTRIES, strict=True))
    assert g.latched


@pytest.mark.parametrize("dat", [
  [0x04, None, 0], [0x04, "0", 0], [0x04, 0.0, 0], [0x04, [0], 0], (0x04, object(), 0), [0x04, True, 0],
  [4.0, 0, 0],
])
def test_tap_frame_with_unreadable_bytes_is_removed_not_raised(dat):
  g = FrameGate()
  lst, out = step(g, 0.0, 1, ACCEL, [STEER, (0xB1, dat, 2)])
  assert out == [STEER] and g.latched and g.latch_cause == G.GATE_MALFORMED


@pytest.mark.parametrize("now", [None, "1.0", float("nan"), float("inf"), float("-inf"), [], True])
def test_bad_clock_does_not_raise_and_removes_the_tap_frame(now):
  g = FrameGate()
  idle = [STEER]
  assert g.check(idle, now) is idle and not g.latched
  g.announce(1, ACCEL)
  lst = [STEER, tap(ACCEL)]
  out = g.check(lst, now)
  assert out == [STEER] and g.latched and g.latch_cause == G.GATE_TOO_LONG and g.frames_total == 0


def test_not_a_list_does_not_raise():
  g = FrameGate()
  for bad in (None, 5, object()):
    g.announce(1, ACCEL)
    assert g.check(bad, 0.0) is bad
  tup = (STEER, CANCEL)
  assert g.check(tup, 0.0) is tup
  assert not g.latched


def test_integer_clock_values():
  g = FrameGate()
  lst, out = step(g, 3, 1, ACCEL, [tap(ACCEL)])
  assert out is lst
  lst, out = step(g, 4, 2, DECEL, [tap(DECEL)])
  assert out is lst and g.tap_id == 2 and not g.latched


def test_time_tolerance_on_float_steps():
  # 15 steps of 0.01 added up are a hair over 0.15 in floating point; still inside the tap
  g = FrameGate()
  t = 100.0
  lst, out = step(g, t, 1, ACCEL, [tap(ACCEL)])
  assert out is lst
  for _ in range(15):
    t += 0.01
    idle = [STEER]
    g.check(idle, t)
  lst, out = step(g, t, 1, ACCEL, [tap(ACCEL)])
  assert out is lst and not g.latched
  # and 30 more steps are a release
  for _ in range(30):
    t += 0.01
  lst, out = step(g, t, 2, ACCEL, [tap(ACCEL)])
  assert out is lst and not g.latched


def test_custom_limits():
  g = FrameGate(max_frames=2, max_tap_s=0.05, min_release_s=0.1)
  send_tap(g, 0.0, 1, ACCEL, n=2)
  assert g.tap_complete
  send_tap(g, 0.01 + 0.1, 2, ACCEL, n=1)
  lst, out = step(g, 0.11 + 0.06, 2, ACCEL, [tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_TOO_LONG)
  g = FrameGate(max_frames=2)
  send_tap(g, 0.0, 1, ACCEL, n=2)
  lst, out = step(g, 0.02, 1, ACCEL, [tap(ACCEL)])
  assert_removed(g, lst, out, G.GATE_TOO_MANY_FRAMES)


def test_module_is_standard_library_only_and_has_no_forbidden_names():
  import ast
  import sys
  with open(G.__file__, "rb") as fh:
    raw = fh.read()
  assert all(b < 128 for b in raw)
  tree = ast.parse(raw.decode("ascii"))
  forbidden = {"send", "pub_sock", "PubMaster", "create_cruise_buttons", "make_can_msg"}
  for node in ast.walk(tree):
    if isinstance(node, ast.Import):
      for a in node.names:
        assert a.name.split(".")[0] in sys.stdlib_module_names
        assert (a.asname or a.name) not in forbidden
    elif isinstance(node, ast.ImportFrom):
      assert node.level == 0 and node.module.split(".")[0] in sys.stdlib_module_names
      for a in node.names:
        assert (a.asname or a.name) not in forbidden
    elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
      assert node.name not in forbidden


# ---- identity on lists without a tap frame ----

def random_non_tap_frame(rng):
  kind = rng.randrange(8)
  n = rng.choice([0, 1, 2, 3, 3, 4, 8])
  dat = bytes(rng.randrange(256) for _ in range(n))
  if kind == 0:
    return btn(G.BYTE_CANCEL, rng.randrange(256), rng.randrange(256))
  if kind == 1:
    return btn(G.BYTE_RESUME, rng.randrange(256), rng.randrange(256))
  if kind == 2:   # tap byte, wrong bus
    return btn(rng.choice([0x04, 0x08]), rng.randrange(16) << 4, rng.randrange(256), bus=rng.choice([0, 1, 3]))
  if kind == 3:   # tap byte, wrong address
    return Can(rng.choice([0xB0, 0xB2, 0x1B1, 0x23, 0]), bytes([rng.choice([0x04, 0x08]), 0, 0]), 2)
  if kind == 4:   # button frame on bus 2 with some other byte 0. Since the fix-up of 2026-12-11 (review nit N3) a byte 0
    # with the accel or decel bit among other bits is removed too, so "non tap" here means neither bit set
    b0 = rng.choice([b for b in range(256) if not b & 0x0C])
    return btn(b0, rng.randrange(256), rng.randrange(256))
  if kind == 5:   # empty button frame
    return Can(0xB1, b"", 2)
  f = Can(rng.randrange(0x800), dat, rng.randrange(4))
  return Can(f.address, f.dat, 0) if (f.address == 0xB1 and f.src == 2 and len(f.dat) > 0 and f.dat[0] & 0x0C) else f


def test_identity_on_2000_random_lists_without_tap_frame():
  rng = random.Random(20261210)
  fresh, latched = FrameGate(), latched_gate()
  removed0 = latched.removed_frames
  t = 1.0
  for _ in range(2000):
    lst = [random_non_tap_frame(rng) for _ in range(rng.randrange(0, 9))]
    assert not any(is_tap(f) for f in lst)
    members = list(lst)
    for g in (fresh, latched):
      if rng.random() < 0.5:
        g.announce(rng.randrange(1, 1000), rng.choice([ACCEL, DECEL]))
      t += rng.choice([-0.5, 0.0, 0.01, 0.01, 0.3])
      out = g.check(lst, t)
      assert out is lst
      assert len(lst) == len(members) and all(a is b for a, b in zip(lst, members, strict=True))
  assert not fresh.latched and fresh.latch_cause == G.GATE_OK
  assert fresh.removed_frames == 0 and fresh.frames_total == 0 and fresh.tap_id == 0
  assert latched.latch_cause == G.GATE_FRAME_OUTSIDE_TAP and latched.removed_frames == removed0


# ---- property test on the output stream ----

class OutputChecker:
  """Judges the frames that came out of the gate, knowing nothing but the output lists and times."""
  TOL = 1e-9

  def __init__(self):
    self.seen_latch = False
    self.taps = 0
    self.frames = 0
    self.t_first = None
    self.t_last = None
    self.n = 0
    self.byte0 = None

  def step(self, out, t, latched_after):
    taps = [f for f in out if is_tap(f)]
    if latched_after:
      self.seen_latch = True
    if not taps:
      return
    assert not self.seen_latch, "tap frame at or after the latch"
    assert len(taps) == 1, "two tap frames in one step"
    assert not any(is_cancel_resume(f) for f in out), "tap frame next to cancel or resume"
    f = taps[0]
    assert len(f[1]) == 3 and f[1][1] & 0x0F == 0, "malformed tap frame"
    self.frames += 1
    if self.t_last is not None:
      assert t >= self.t_last, "frame let through on a clock that ran backwards"
    # frames closer together than the release time must belong to one tap
    if self.t_last is None or t - self.t_last >= 0.30 - self.TOL:
      self.taps += 1
      self.t_first, self.n, self.byte0 = t, 1, f[1][0]
    else:
      self.n += 1
      assert self.n <= 5, "more than five frames in a tap"
      assert f[1][0] == self.byte0, "two directions in a tap"
      assert t - self.t_first <= 0.150 + self.TOL, "tap longer than 150 ms"
    self.t_last = t


def noise(rng):
  out = [STEER] if rng.random() < 0.9 else []
  if rng.random() < 0.2:
    out.append(btn(rng.choice([0x04, 0x08]), 0, 0, bus=0))
  if rng.random() < 0.1:
    out.append(Can(rng.randrange(0x800) | 0x100, bytes(rng.randrange(256) for _ in range(rng.randrange(9))), 0))
  return out


def run_episode(rng, n_steps, fault_rate, wild):
  """A sender that mostly behaves, with random faults (or, if wild, random everything)."""
  g, chk = FrameGate(), OutputChecker()
  t = rng.uniform(0.0, 1000.0)
  tap_id, direction, left, idle_steps = 0, ACCEL, 0, rng.randrange(0, 40)
  passed_before_latch = 0
  for _ in range(n_steps):
    t += DT if rng.random() > fault_rate * 0.3 else rng.choice([-0.05, 0.0, 0.2, 0.5])
    lst = noise(rng)
    if wild:
      if rng.random() < 0.7:
        g.announce(rng.choice([tap_id, tap_id, tap_id + 1, tap_id - 1, 0]), rng.choice([1, 1, -1, -1, 0]))
        if rng.random() < 0.3:
          tap_id += 1
      for _k in range(rng.choice([0, 1, 1, 1, 2])):
        lst.insert(rng.randrange(len(lst) + 1),
                   btn(rng.choice([0x04, 0x08]), rng.choice([0, 0x10, 0xF0, 0x01]), rng.randrange(256)))
      if rng.random() < 0.1:
        lst.append(rng.choice([CANCEL, RESUME]))
      if rng.random() < 0.05:
        lst.append((0xB1, bytes([0x04] * rng.choice([1, 2, 4])), 2))
    else:
      if left == 0 and idle_steps <= 0:
        tap_id += rng.choice([1, 1, 1, 3])
        direction = rng.choice([ACCEL, DECEL])
        left = rng.choice([1, 2, 5, 5, 5, 5])
      pressed = left > 0 and rng.random() < 0.8     # the sender skips some steps
      fault = rng.random() < fault_rate
      kind = rng.randrange(10) if fault else -1
      if pressed:
        if kind != 0:
          g.announce(tap_id if kind != 1 else max(tap_id - 1, 0), direction if kind != 2 else 0)
        f = tap(direction if kind != 3 else -direction, 5 - left)
        if kind == 4:
          f = btn(BYTE[direction], 0x01)
        if kind == 5:
          f = (0xB1, bytes([BYTE[direction], 0, 0, 0]), 2)
        lst.insert(rng.randrange(len(lst) + 1), f)
        if kind == 6:
          lst.append(tap(direction))
        if kind == 7:
          lst.insert(0, rng.choice([CANCEL, RESUME]))
        if kind == 8:
          left += 2             # a tap that runs to six or seven frames
        left -= 1
        if left == 0:
          idle_steps = rng.choice([31, 35, 60]) if kind != 9 else rng.choice([5, 20, 28])
      else:
        idle_steps -= 1
        if kind == 0:
          lst.append(tap(rng.choice([ACCEL, DECEL])))   # a stray frame with no announcement
        elif kind == 7:
          lst.append(rng.choice([CANCEL, RESUME]))      # cancel alone is fine
        elif kind == 1:
          g.announce(tap_id + 1, ACCEL)                 # announcement with no frame is fine

    snapshot = list(lst)
    was_latched = g.latched
    out = g.check(lst, t)

    # the input list is never changed; everything that is not a tap frame comes out, in order
    assert len(lst) == len(snapshot) and all(a is b for a, b in zip(lst, snapshot, strict=True))
    n_in = sum(is_tap(f) for f in lst)
    n_out = sum(is_tap(f) for f in out)
    assert n_out in (0, n_in)
    if n_out == n_in:
      assert out is lst
    else:
      keep = [f for f in lst if not is_tap(f)]
      assert out is not lst and len(out) == len(keep) and all(a is b for a, b in zip(out, keep, strict=True))
      assert g.latched
    if was_latched:
      assert g.latched and n_out == 0
    if not g.latched:
      assert g.latch_cause == G.GATE_OK and g.removed_frames == 0
      passed_before_latch += n_out
    chk.step(out, t, g.latched)
    assert chk.frames == g.frames_total
    assert g.frames_in_tap <= 5 and g.tap_complete == (g.frames_in_tap == 5)
  return g, chk


def test_property_20000_random_steps():
  rng = random.Random(1500)
  causes, frames, taps, steps = set(), 0, 0, 0
  clean_runs = 0
  episodes = [(200, 0.0, False)] * 10 + [(200, 0.01, False)] * 40 + [(200, 0.05, False)] * 30 + [(100, 0.5, True)] * 40
  for n_steps, fault_rate, wild in episodes:
    g, chk = run_episode(rng, n_steps, fault_rate, wild)
    steps += n_steps
    frames += chk.frames
    taps += chk.taps
    causes.add(g.latch_cause)
    clean_runs += not g.latched
  assert steps == 20000
  # the run must exercise the gate, not just latch at once every time
  assert frames > 500 and taps > 150, (frames, taps)
  assert clean_runs >= 10
  assert causes == set(range(7)), causes


# ---- fix-up of 2026-12-11, review nit N3: the accel or decel bit together with another bit
BAD_BYTES = [0x0C, 0x05, 0x09, 0x14, 0x18, 0x0D, 0x1C, 0x84, 0xFF]


@pytest.mark.parametrize("b0", BAD_BYTES)
@pytest.mark.parametrize("announced", [None, ACCEL, DECEL])
def test_a_frame_with_the_accel_or_decel_bit_and_another_bit_is_removed_and_latches(b0, announced):
  g = FrameGate()
  bad = btn(b0)
  lst = [STEER, bad, CANCEL]
  if announced is not None:
    g.announce(1, announced)
  out = g.check(lst, 10.0)
  assert out == [STEER, CANCEL] and out is not lst and lst == [STEER, bad, CANCEL]
  assert g.latched and g.latch_cause == G.GATE_MALFORMED and g.removed_frames == 1 and g.frames_total == 0
  # latched for good: a well formed, announced tap is removed afterwards
  lst2, out2 = step(g, 11.0, 2, ACCEL, [STEER, tap(ACCEL)])
  assert out2 == [STEER] and g.removed_frames == 2


def test_a_bad_frame_takes_the_good_tap_frame_of_its_step_with_it():
  g = FrameGate()
  g.announce(1, DECEL)
  lst = [tap(DECEL), STEER, btn(0x0C)]
  assert g.check(lst, 5.0) == [STEER] and g.latched and g.removed_frames == 2 and g.frames_total == 0


@pytest.mark.parametrize("frame", [
  Can(0xB1, bytes([0x0C, 0, 0]), 0),        # the wheel's own bus
  Can(0xB1, bytes([0x0C, 0, 0]), 1),
  Can(0xB2, bytes([0x0C, 0, 0]), 2),        # another address
  btn(0x00), btn(0x01), btn(0x10), btn(0x11), btn(0x02), btn(0x20), btn(0x80), btn(0x03),   # no accel or decel bit
  Can(0xB1, b"", 2),
  (0xB1, [0x0C + 0.0, 0, 0], 2),            # byte 0 is not an int: cannot be read as a button frame, left alone
])
def test_the_gate_is_still_the_identity_on_everything_without_those_bits_on_bus_2(frame):
  g = FrameGate()
  lst = [STEER, frame]
  assert g.check(lst, 1.0) is lst and not g.latched and g.removed_frames == 0


def test_bad_frames_in_the_random_run_never_get_out():
  rng = random.Random(77)
  for _ in range(200):
    g = FrameGate()
    t = 100.0
    for k in range(60):
      t += DT
      lst = noise(rng)
      if rng.random() < 0.5:
        g.announce(k // 7 + 1, rng.choice([ACCEL, DECEL]))
      if rng.random() < 0.3:
        lst.insert(rng.randrange(len(lst) + 1), tap(rng.choice([ACCEL, DECEL]), k))
      if rng.random() < 0.05:
        lst.insert(rng.randrange(len(lst) + 1), btn(rng.choice(BAD_BYTES), rng.randrange(256)))
      had_bad = any(f[0] == 0xB1 and f[2] == 2 and f[1][0] in BAD_BYTES for f in lst)
      out = g.check(lst, t)
      assert not any(f[0] == 0xB1 and f[2] == 2 and f[1][0] in BAD_BYTES for f in out)
      if had_bad:
        assert g.latched and not any(is_tap(f) for f in out)
      assert [f for f in out if not is_tap(f)] == [f for f in lst if not is_tap(f) and not (f[0] == 0xB1 and f[2] == 2 and f[1][0] in BAD_BYTES)]
