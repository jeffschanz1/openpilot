"""
The DASM tap (docs/dasm_logging_design.md, option C, sections 4.1, 4.4 and 4.5): a read-only listener on `can` whose
values are logged and decide nothing. This file covers the tap on its own and the guarded call in shadow.py. That the
planner's outputs and the shadow's decisions are what they are without it is proved in test_no_actuation_change.py.
"""
import ast
import os
import random
import tempfile
import time

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H  # installs stubs if needed
from cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import dasm_tap as D
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import shadow as shadow_mod

BUS = 2
KILL_FILE = os.path.join(tempfile.mkdtemp(prefix="ram_shadow_dasm_"), "ram_shadow_disabled")   # absent unless a test makes it


@pytest.fixture(autouse=True)
def _first_ask_of_the_process(monkeypatch):
  monkeypatch.setattr(D, "_real_asked", False)     # every test starts as a fresh process: the one real ask is still open


def d4(rng, b30=1, b42=1, dist=0, noise=0x05):
  return bytes([0x11, 0x22, 0x33, (b30 << 6) | noise, 0x55, (b42 << 2) | dist | 0x10, 0x77, rng])


def d5(kph):
  return bytes([1, 2, 3, kph, 5, 6, 7, 8])


def filler(n, seed=0):
  return [(0x200 + (seed + j) % 100, bytes([(seed + j * 3 + b) & 0xFF for b in range(8)]), 0) for j in range(n)]


def tap_with(clock=None):
  sock = H.FakeCanSock()
  tap = D.DasmTap(sock=sock, clock=(lambda: sock.mono) if clock is None else clock, perf=lambda: 0)
  assert tap.sample.state == D.TS_RUNNING
  return tap, sock


def brute(messages):
  """The newest DAS_4 and DAS_5 bytes on bus 2 by decoding every message in full: what the tap must agree with."""
  last4 = last5 = None
  for raw in messages:
    with log.Event.from_bytes(raw) as ev:
      for f in ev.can:
        if f.src == BUS and f.address == C.DASM_DAS4_ADDR and len(f.dat) >= 8:
          last4 = bytes(f.dat)
        if f.src == BUS and f.address == C.DASM_DAS5_ADDR and len(f.dat) >= 4:
          last5 = bytes(f.dat)
  return last4, last5


# ------------------------------------------------------------------------------------------ decoding
def test_the_tap_reads_the_four_values_and_the_ages():
  tap, sock = tap_with()
  s = tap.poll()
  assert (s.state, s.events, s.flags, s.range_age_ms, s.speed_age_ms) == (D.TS_RUNNING, 0, 0, D.AGE_NONE_MS, D.AGE_NONE_MS)
  sock.q += [H.can_message(1_000_000_000, filler(50) + [(C.DASM_DAS4_ADDR, d4(37, 1, 1, 1), BUS)]),
             H.can_message(1_010_000_000, filler(50, 9) + [(C.DASM_DAS5_ADDR, d5(88), BUS)])]
  sock.mono = 1_025_000_000
  s = tap.poll()
  assert s is tap.sample                                   # one object, reused
  assert (s.range_m, s.target_kph) == (37, 88)
  assert s.flags == D.FL_BIT30 | D.FL_BIT42 | D.FL_DISTANCE | D.FL_TARGET | D.FL_DAS4_NEW | D.FL_DAS5_NEW
  assert (s.range_age_ms, s.speed_age_ms, s.events, s.dropped) == (25, 15, 2, 0)
  sock.mono = 1_075_000_000                                # a cycle with nothing new: the values stand, the ages grow
  s = tap.poll()
  assert (s.range_m, s.target_kph, s.events) == (37, 88, 0)
  assert s.flags == D.FL_BIT30 | D.FL_BIT42 | D.FL_DISTANCE | D.FL_TARGET
  assert (s.range_age_ms, s.speed_age_ms) == (75, 65)


@pytest.mark.parametrize("rng,b30,b42,dist,flags", [
  (254, 0, 0, 0, 0), (255, 0, 0, 1, D.FL_DISTANCE), (253, 1, 0, 0, D.FL_BIT30 | D.FL_TARGET),
  (0, 1, 1, 0, D.FL_BIT30 | D.FL_BIT42 | D.FL_TARGET), (120, 0, 1, 1, D.FL_BIT42 | D.FL_DISTANCE | D.FL_TARGET)])
def test_each_bit_is_its_own_bit(rng, b30, b42, dist, flags):
  tap, sock = tap_with()
  sock.q.append(H.can_message(5, [(C.DASM_DAS4_ADDR, d4(rng, b30, b42, dist, noise=0xBF), BUS)]))
  s = tap.poll()
  assert s.range_m == rng and s.flags == flags | D.FL_DAS4_NEW


def test_an_all_zero_frame_is_no_target():
  tap, sock = tap_with()
  sock.q.append(H.can_message(5, [(C.DASM_DAS4_ADDR, bytes(8), BUS)]))
  s = tap.poll()
  assert s.range_m == 0 and s.flags == D.FL_DAS4_NEW       # the tools' rule (dasm_fields.das4_fields)


def test_other_buses_other_addresses_and_short_frames_are_not_taken():
  tap, sock = tap_with()
  sock.q.append(H.can_message(7, [(C.DASM_DAS4_ADDR, d4(11), 0), (C.DASM_DAS4_ADDR, d4(12), 1), (C.DASM_DAS4_ADDR, d4(13), 130),
                                  (C.DASM_DAS5_ADDR, d5(44), 0), (C.DASM_DAS4_ADDR + 1, d4(14), BUS),
                                  (C.DASM_DAS4_ADDR, d4(15)[:7], BUS), (C.DASM_DAS5_ADDR, d5(45)[:3], BUS),
                                  (C.DASM_DAS4_ADDR | 0x10000, d4(16), BUS)]))
  s = tap.poll()
  assert (s.range_m, s.target_kph, s.flags, s.events) == (0, 0, 0, 1)
  assert (s.range_age_ms, s.speed_age_ms) == (D.AGE_NONE_MS, D.AGE_NONE_MS) and tap.errors == 0


def test_the_newest_frame_wins_within_a_message_and_across_messages():
  tap, sock = tap_with()
  sock.q += [H.can_message(10, [(C.DASM_DAS4_ADDR, d4(50), BUS), (C.DASM_DAS5_ADDR, d5(70), BUS)]),
             H.can_message(20, filler(5)),
             H.can_message(30, [(C.DASM_DAS5_ADDR, d5(71), BUS), (C.DASM_DAS5_ADDR, d5(72), BUS)]),
             H.can_message(40, [(C.DASM_DAS4_ADDR, d4(48), BUS), (C.DASM_DAS4_ADDR, d4(47), BUS)]),
             H.can_message(50, filler(5, 3))]
  s = tap.poll()
  assert (s.range_m, s.target_kph) == (47, 72)
  assert s.events == 2                                     # newest first, and it stops when it has both


def test_the_address_check_never_skips_a_message_that_holds_a_frame():
  """The tap decodes a message only if its bytes hold one of the two addresses as a 32-bit word. Against a decode of
  every message in full, over random message sets, frames in any position, and filler that holds the same words by
  chance (which only costs a decode)."""
  rnd = random.Random(20261211)
  for trial in range(300):
    tap, sock = tap_with()
    msgs = []
    for k in range(rnd.randint(1, 10)):
      frames = [(rnd.choice([0x0E8, 0x0A3, 0x1E8, 0xE800, rnd.randint(0, 0x7FF)]), rnd.randbytes(rnd.choice([0, 3, 4, 7, 8])),
                 rnd.choice([0, 1, 2, 2, 2, 128])) for _ in range(rnd.randint(0, 40))]
      if rnd.random() < 0.3:
        frames.append((0x300, H._frame_word(rnd.choice([0x0E8, 0x0A3])), 0))      # a frame header, as another frame's data
      msgs.append(H.can_message(100 + k, frames))
    sock.q += msgs
    s = tap.poll()
    want4, want5 = brute(msgs)
    assert tap.errors == 0
    assert (s.range_m if want4 else None) == (want4[7] if want4 else None), trial
    assert (s.target_kph if want5 else None) == (want5[3] if want5 else None), trial
    assert bool(s.flags & D.FL_DAS4_NEW) == (want4 is not None) and bool(s.flags & D.FL_DAS5_NEW) == (want5 is not None)


def test_the_header_check_reads_the_schema_as_it_is():
  """The check before a decode looks for the address at a multiple of 8 with the bus six bytes on. Pinned against the
  schema and against real bytes, so a change of CanData's layout fails here and not on the road."""
  fields = {f.name: (str(f.slot.type.which()), int(f.slot.offset)) for f in log.CanData.schema.node.struct.fields if f.which() == "slot"}
  assert fields["address"] == ("uint32", 0) and fields["src"] == ("uint8", 6) and D._SRC_OFFSET == 6
  raw = H.can_message(1, filler(7) + [(C.DASM_DAS4_ADDR, d4(1), BUS)] + filler(5, 50))
  i = raw.find(D._PAT4)
  assert i % 8 == 0 and raw[i + 6] == BUS and D._may_hold(raw, D._PAT4, BUS) and not D._may_hold(raw, D._PAT5, BUS)
  assert not D._may_hold(H.can_message(1, [(C.DASM_DAS4_ADDR, d4(1), 0)]), D._PAT4, BUS)
  # a message of exactly 58 frames holds 0xE8 as its list tag (58 times 4): not a frame header, not decoded
  tap, sock = tap_with()
  raw = H.can_message(1, filler(58))
  assert D._PAT4 in raw
  sock.q.append(raw)
  assert tap.poll().events == 0
  # many near misses in one message: it is decoded, never skipped
  near = H.can_message(1, [(C.DASM_DAS4_ADDR, d4(1), 0)] * 40 + [(C.DASM_DAS4_ADDR, d4(66), BUS)])
  sock.q.append(near)
  assert tap.poll().range_m == 66


def test_bytes_that_are_not_a_capnp_message_are_set_aside_without_a_decode():
  """pycapnp raises on bytes that are not a message, and that raise took 57 ms on the laptop: more than a planner
  cycle. The tap asks first whether the bytes are framed as a message, so junk costs one counted fault and no decode."""
  good = H.can_message(4, [(C.DASM_DAS4_ADDR, d4(31), BUS)])
  assert D._framed(good) and D._framed(H._event('carState', 5).to_bytes())
  junk = [b"", b"\x00" * 7, bytes([0xFF]) * 64 + H._frame_word(C.DASM_DAS4_ADDR), good[:-8], good + bytes(8), good[8:],
          (0).to_bytes(4, "little") + (10 ** 6).to_bytes(4, "little") + H._frame_word(C.DASM_DAS4_ADDR),
          (99).to_bytes(4, "little") + bytes(4) + H._frame_word(C.DASM_DAS4_ADDR)]
  assert not any(D._framed(j) for j in junk)
  tap, sock = tap_with()
  n = []
  real = tap._Event

  class Counting:
    @staticmethod
    def from_bytes(dat):
      n.append(1)
      return real.from_bytes(dat)

  tap._Event = Counting
  sock.q += [good, bytes([0xFF]) * 64 + H._frame_word(C.DASM_DAS4_ADDR) + bytes(24)]
  s = tap.poll()
  assert tap.errors == 1 and len(n) == 1 == s.events and s.range_m == 31 and s.state == D.TS_RUNNING
  assert s.flags & D.FL_FAULT and not tap.poll().flags & D.FL_FAULT   # review N5: the call that counted the fault says so, the next not
  # bytes that are framed and still not a message the decode accepts: caught, counted, never raised
  sock.q.append((0).to_bytes(4, "little") + (2).to_bytes(4, "little") + H._frame_word(C.DASM_DAS4_ADDR) + bytes([0xFF]) * 8)
  s = tap.poll()
  assert tap.errors == 2 and s.state == D.TS_RUNNING and s.range_m == 31 and s.flags & D.FL_FAULT


def test_a_message_of_another_kind_is_one_fault_and_costs_no_exception():
  tap, sock = tap_with()
  for k in range(1, C.DASM_ERROR_LIMIT + 1):
    cs = H._event('carState', 5)
    cs.carState.canMonoTimesDEPRECATED = [int.from_bytes(H._frame_word(C.DASM_DAS4_ADDR), "little")]
    sock.q += [H.can_message(4, [(C.DASM_DAS4_ADDR, d4(30 + k), BUS)]), cs.to_bytes()]
    s = tap.poll()
    assert tap.errors == k
    if k < C.DASM_ERROR_LIMIT:
      assert s.flags & D.FL_FAULT
      assert s.state == D.TS_RUNNING and s.range_m == 30 + k and s.events == 2   # the older message of the cycle is still read
  assert s.state == D.TS_ERRORS and s.range_m == 0 and tap._sock is None


def test_ages_are_clamped():
  now = [0]
  tap, sock = tap_with(clock=lambda: now[0])
  sock.q.append(H.can_message(1_000_000_000, [(C.DASM_DAS4_ADDR, d4(9), BUS), (C.DASM_DAS5_ADDR, d5(9), BUS)]))
  now[0] = 900_000_000                                     # the message is stamped after the clock reading
  s = tap.poll()
  assert (s.range_age_ms, s.speed_age_ms) == (0, 0)
  now[0] = 10 ** 15
  s = tap.poll()
  assert (s.range_age_ms, s.speed_age_ms) == (D.AGE_NONE_MS - 1, D.AGE_NONE_MS - 1)   # 65535 is "never seen"


# ------------------------------------------------------------------------------------------ bounds
def test_a_backlog_is_cut_to_the_newest_ten_and_counted():
  tap, sock = tap_with()
  sock.q += [H.can_message(1000 + k, [(C.DASM_DAS4_ADDR, d4(k % 200), BUS), (C.DASM_DAS5_ADDR, d5(k % 200), BUS)])
             for k in range(1000)]
  s = tap.poll()
  assert not sock.q and s.dropped == 990 and s.events == 1 and tap.capped == 0
  assert (s.range_m, s.target_kph) == (999 % 200, 999 % 200) and len(tap._kept) <= C.DASM_MAX_EVENTS == 10


def test_at_most_ten_messages_are_ever_decoded_in_a_cycle():
  """Ten kept messages that each hold both frame headers and no usable frame (cut short): all ten are decoded and
  no more."""
  tap, sock = tap_with()
  n = []
  real = tap._Event

  class Counting:
    @staticmethod
    def from_bytes(dat):
      n.append(1)
      return real.from_bytes(dat)

  tap._Event = Counting
  sock.q += [H.can_message(k, [(C.DASM_DAS4_ADDR, d4(1)[:3], BUS), (C.DASM_DAS5_ADDR, d5(1)[:1], BUS)]) for k in range(500)]
  s = tap.poll()
  assert len(n) == C.DASM_MAX_EVENTS == s.events and s.dropped == 490


def test_the_drain_itself_is_bounded():
  tap, sock = tap_with()
  one = H.can_message(1, filler(3))
  sock.q += [one] * (C.DASM_MAX_DRAIN * 2 + 7)
  tap.poll()
  assert len(sock.q) == C.DASM_MAX_DRAIN + 7 and tap.capped == 1
  tap.poll()
  tap.poll()
  assert not sock.q and tap.capped == 2 and tap.sample.dropped == (C.DASM_MAX_DRAIN * 2 + 7 - 27) & 0xFFFF


def test_a_message_with_too_many_frames_is_only_looked_at_up_to_the_bound():
  tap, sock = tap_with()
  sock.q.append(H.can_message(1, filler(C.DASM_MAX_FRAMES) + [(C.DASM_DAS4_ADDR, d4(77), BUS)]))
  s = tap.poll()
  assert s.events == 1 and s.range_m == 0 and not (s.flags & D.FL_DAS4_NEW)


def test_receive_is_only_ever_called_non_blocking():
  calls = []

  class Sock:
    def receive(self, non_blocking=False):
      calls.append(non_blocking)
      return None

  tap = D.DasmTap(sock=Sock())
  for _ in range(5):
    tap.poll()
  assert calls == [True] * 5


def test_poll_on_ten_full_size_messages_is_fast_here_too():
  """Design 4.5 item 5, on the test machine: ten messages of sixty frames, each with both frame headers and no usable
  frame, so every kept message is decoded: the worst cycle stays far under the planner's 50 ms."""
  sock = H.FakeCanSock()
  tap = D.DasmTap(sock=sock, clock=lambda: 0)
  msgs = [H.can_message(k, filler(58, k) + [(C.DASM_DAS4_ADDR, d4(1)[:3], BUS), (C.DASM_DAS5_ADDR, d5(1)[:1], BUS)])
          for k in range(10)]
  worst = 0
  for _ in range(30):
    sock.q += msgs
    t0 = time.perf_counter()
    s = tap.poll()
    worst = max(worst, time.perf_counter() - t0)
    assert s.events == 10
  assert worst < 0.030, worst
  assert tap.sample.state == D.TS_RUNNING


# ------------------------------------------------------------------------------------------ switching itself off
def test_no_socket_leaves_it_off_and_poll_does_nothing():
  for bad in (object(), 5, "can"):
    tap = D.DasmTap(sock=bad)
    assert tap.sample.state == D.TS_NO_SOCKET and tap.poll().state == D.TS_NO_SOCKET and tap._sock is None
  if "msgq" in H.STUBS_INSTALLED:
    tap = D.DasmTap()                                      # on a machine without msgq the real open gives no socket
    assert tap.sample.state == D.TS_NO_SOCKET and tap.poll().events == 0


def test_garbage_from_the_socket_switches_it_off_after_three_faults():
  rnd = random.Random(7)
  tap, sock = tap_with()
  sock.q.append(H.can_message(1, [(C.DASM_DAS4_ADDR, d4(40), BUS), (C.DASM_DAS5_ADDR, d5(60), BUS)]))
  assert tap.poll().range_m == 40
  for k in range(1, C.DASM_ERROR_LIMIT + 1):
    sock.q.append(rnd.randbytes(200) + H._frame_word(0x0E8) + rnd.randbytes(100))
    s = tap.poll()                                         # never raises
    assert tap.errors == k
    if k < C.DASM_ERROR_LIMIT:
      assert s.state == D.TS_RUNNING and s.range_m == 40 and not (s.flags & (D.FL_DAS4_NEW | D.FL_DAS5_NEW))
  assert s.state == D.TS_ERRORS and tap._sock is None
  assert (s.range_m, s.target_kph, s.flags, s.range_age_ms, s.speed_age_ms) == (0, 0, 0, D.AGE_NONE_MS, D.AGE_NONE_MS)
  sock.q.append(H.can_message(2, [(C.DASM_DAS4_ADDR, d4(41), BUS)]))
  assert tap.poll().state == D.TS_ERRORS and len(sock.q) == 1    # off for the drive: the socket is not even read


@pytest.mark.parametrize("what", [b"", b"\x00", bytes(64), bytes([0xFF]) * 64, None, 17, "text", [1, 2]])
def test_anything_a_socket_could_hand_over_never_raises(what):
  class Sock:
    def __init__(self):
      self.n = 0

    def receive(self, non_blocking=False):
      self.n += 1
      return what if self.n % 3 else None

  tap = D.DasmTap(sock=Sock())
  for _ in range(50):
    assert tap.poll().state in (D.TS_RUNNING, D.TS_ERRORS)


def test_a_socket_that_raises_and_a_clock_that_raises_switch_it_off():
  class Sock:
    def receive(self, non_blocking=False):
      raise OSError("gone")

  tap = D.DasmTap(sock=Sock())
  for _ in range(C.DASM_ERROR_LIMIT):
    tap.poll()
  assert tap.sample.state == D.TS_ERRORS and tap.errors == C.DASM_ERROR_LIMIT

  def bad_clock():
    raise RuntimeError("clock")

  sock = H.FakeCanSock()
  tap = D.DasmTap(sock=sock, clock=bad_clock)
  for _ in range(C.DASM_ERROR_LIMIT):
    tap.poll()
  assert tap.sample.state == D.TS_ERRORS
  tap = D.DasmTap(sock=sock, perf=bad_clock)               # its own stopwatch failing: off at once, no exception
  assert tap.poll().state == D.TS_ERRORS


def test_over_its_time_budget_the_tap_switches_itself_off():
  """The median of its own cost over DASM_BUDGET_WINDOW calls above DASM_BUDGET_MEDIAN_US: off for the drive."""
  for cost_us, off in ((C.DASM_BUDGET_MEDIAN_US + 1, True), (C.DASM_BUDGET_MEDIAN_US, False)):
    ticks = iter(range(10 ** 9))

    def perf(cost_us=cost_us, ticks=ticks):
      k = next(ticks)
      return (k // 2) * 10_000_000 + (k % 2) * cost_us * 1000              # two readings per call: start, start + cost

    sock = H.FakeCanSock()
    tap = D.DasmTap(sock=sock, perf=perf)
    for k in range(C.DASM_BUDGET_WINDOW - 1):
      assert tap.poll().state == D.TS_RUNNING and tap.sample.poll_us == cost_us
    s = tap.poll()
    assert tap.median_us == cost_us
    assert s.state == (D.TS_OVER_BUDGET if off else D.TS_RUNNING) and (tap._sock is None) == off


def test_three_very_slow_calls_switch_it_off_without_waiting_for_the_window():
  ticks = iter(range(10 ** 9))
  slow = {3, 40, 41}

  def perf():
    k = next(ticks)
    return (k // 2) * 100_000_000 + (k % 2) * ((C.DASM_SLOW_POLL_US + 1) * 1000 if (k // 2) in slow else 50_000)

  tap = D.DasmTap(sock=H.FakeCanSock(), perf=perf)
  states = [tap.poll().state for _ in range(45)]
  assert states[:41] == [D.TS_RUNNING] * 41 and states[41:] == [D.TS_OVER_BUDGET] * 4 and tap.slow == C.DASM_SLOW_LIMIT


# ------------------------------------------------------------------------------------------ needed decel
def test_needed_decel_is_the_replay_tools_arithmetic():
  """tools/analysis/dasm_fields.needed_decel, written out again here: v squared over twice the free distance to a
  point one second plus 4 m behind the target."""
  def tools(v_ego, rng_m, tgt_kph):
    if rng_m is None or not tgt_kph:
      return 0.
    v_t = tgt_kph / 3.6
    dv = v_ego - v_t
    if dv <= 0.:
      return 0.
    return dv * dv / (2. * max(rng_m - (1.0 * v_t + 4.0), 1.0))

  on = D.TS_RUNNING
  for v in (0., 10., 20.5, 31.3):
    for rng in (0, 5, 30, 80, 150, 253):
      for kph in (0, 1, 40, 72, 113, 255):
        assert D.needed_decel(v, on, D.FL_TARGET, rng, kph, 0, 0) == pytest.approx(tools(v, rng, kph), abs=1e-12)
  args = (30., on, D.FL_TARGET, 40, 72, 0, 0)
  assert D.needed_decel(*args) > 1.0
  assert D.needed_decel(30., on, 0, 40, 72, 0, 0) == 0.                    # no target
  assert D.needed_decel(30., on, D.FL_TARGET, 40, 72, C.DASM_STALE_MS + 1, 0) == 0.
  assert D.needed_decel(30., on, D.FL_TARGET, 40, 72, 0, C.DASM_STALE_MS + 1) == 0.
  assert D.needed_decel(30., on, D.FL_TARGET, 40, 72, C.DASM_STALE_MS, C.DASM_STALE_MS) > 1.0
  for state in (D.TS_OFF, D.TS_NO_SOCKET, D.TS_ERRORS, D.TS_OVER_BUDGET):
    assert D.needed_decel(30., state, D.FL_TARGET, 40, 72, 0, 0) == 0.
  assert D.needed_decel(float("nan"), on, D.FL_TARGET, 40, 72, 0, 0) == 0.


# ------------------------------------------------------------------------------------------ staying read-only
def test_the_tap_module_can_only_listen():
  """Design 4.4. No publisher, nothing that names a send path, and no import beyond cereal and this package's
  constants (AST for the imports and calls, plain text for the names)."""
  path = D.__file__
  src = open(path, encoding="utf-8").read()
  for word in ("pub_sock", "PubMaster", "sendcan", "can_send"):
    assert word not in src, word
  imports = set()
  for node in ast.walk(ast.parse(src)):
    if isinstance(node, ast.Import):
      imports |= {a.name for a in node.names}
    elif isinstance(node, ast.ImportFrom):
      imports.add(node.module)
    elif isinstance(node, ast.Call):
      f = node.func
      name = f.attr if isinstance(f, ast.Attribute) else (f.id if isinstance(f, ast.Name) else None)
      assert name not in ("send", "send_multipart", "pub_sock", "PubMaster", "write", "open", "system", "exec", "eval"), name
  assert imports == {"time", "collections", "cereal", "openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow"}, imports
  shadow_src = open(shadow_mod.__file__, encoding="utf-8").read()
  for word in ("pub_sock", "PubMaster", "sendcan", "can_send"):
    assert word not in shadow_src, word


def test_the_real_open_asks_for_a_plain_non_blocking_subscriber(monkeypatch):
  from cereal import messaging
  seen = []

  def sub_sock(endpoint, **kw):
    seen.append((endpoint, kw))
    return H.FakeCanSock()

  monkeypatch.setattr(messaging, "sub_sock", sub_sock)
  tap = D.DasmTap()
  assert tap.sample.state == D.TS_RUNNING and seen == [("can", {"conflate": False, "timeout": 0})]


def count_opens(monkeypatch):
  """Stand in for cereal.messaging.sub_sock and count the calls: each one is a reader slot of the `can` queue."""
  from cereal import messaging
  seen = []

  def sub_sock(endpoint, **kw):
    seen.append((endpoint, kw))
    return H.FakeCanSock()

  monkeypatch.setattr(messaging, "sub_sock", sub_sock)
  return seen


def test_a_process_asks_for_the_real_subscriber_once_and_never_again(monkeypatch):
  """Review N2. msgq has 15 reader slots per queue and gives none back, so the second ask of a process gets no
  socket, whatever became of the first tap: still running, switched off, closed, or failed to open."""
  seen = count_opens(monkeypatch)
  first = D.DasmTap()
  assert first.sample.state == D.TS_RUNNING and len(seen) == 1
  assert D.DasmTap().sample.state == D.TS_NO_SOCKET and len(seen) == 1
  first.close()
  assert first.sample.state == D.TS_OFF and first._sock is None and first.poll().state == D.TS_OFF
  assert D.DasmTap().sample.state == D.TS_NO_SOCKET and len(seen) == 1
  assert D.DasmTap(sock=H.FakeCanSock()).sample.state == D.TS_RUNNING      # a socket handed in is not an ask
  # an ask that fails is not repeated either
  from cereal import messaging
  calls = []

  def boom(endpoint, **kw):
    calls.append(endpoint)
    raise OSError("no queue")

  monkeypatch.setattr(messaging, "sub_sock", boom)
  monkeypatch.setattr(D, "_real_asked", False)
  assert D.DasmTap().sample.state == D.TS_NO_SOCKET and D.DasmTap().sample.state == D.TS_NO_SOCKET and calls == ["can"]


# ------------------------------------------------------------------------------------------ the guarded call in shadow.py
@pytest.fixture(autouse=True)
def _own_kill_file(monkeypatch):
  monkeypatch.setattr(C, "KILL_FILE", KILL_FILE)   # read when a controller is built; keeps these tests off /data


def drive(n, mutate=None, dasm="feed", scenario=H.Scenario):
  assert not os.path.exists(KILL_FILE)
  sm = H.FakeSubMaster()
  planner = LongitudinalPlanner(H.make_cp(), H.make_cp_sp())
  sock = H.attach_dasm(planner, dasm)
  if mutate is not None:
    mutate(planner)
  scen = scenario()
  rows = []
  for i in range(n):
    mono, msgs = scen.step(i)
    H.feed_dasm(sock, scen, i, mono)
    sm.frame = i
    for s, e in msgs.items():
      sm.set(s, e, mono)
    pm = H.FakePubMaster()
    planner.update(sm)
    planner.publish(sm, pm)
    with log.Event.from_bytes(dict(pm.sent)['longitudinalPlanSP']) as ev:
      rows.append(ev.longitudinalPlanSP.ramShadow.to_dict())
  return planner, rows


DASM_FIELDS = ("dasmRangeM", "dasmTargetKph", "dasmFlags", "dasmRangeAgeMs", "dasmSpeedAgeMs", "dasmTapState",
               "dasmTapEvents", "dasmTapDropped", "dasmTapUs", "dasmNeededDecel")


def kill_toggle(planner, off_cycles=3, start=100):
  """The kill file appears, the shadow runs off_cycles cycles switched off, the file goes. Returns the off rows."""
  rs = planner.ram_shadow
  try:
    with open(KILL_FILE, "wb") as f:
      f.write(b"")
    rs._read_params(force=True)
    off_rows = drive_more(planner, off_cycles, start=start)
  finally:
    os.remove(KILL_FILE)
  rs._read_params(force=True)
  return off_rows


def test_the_kill_file_stops_the_tap_and_another_car_never_has_one():
  planner, rows = drive(60)
  rs = planner.ram_shadow
  tap = rs._dasm
  assert tap is not None and rows[-1]["dasmTapState"] == D.TS_RUNNING
  calls = []
  receive = tap._sock.receive
  tap._sock.receive = lambda **kw: (calls.append(1), receive(**kw))[1]
  off_rows = kill_toggle(planner)
  # switched off: not one receive, every field 0. The tap itself is kept (review N3)
  assert calls == [] and rs._dasm is tap
  assert all(not r["enabled"] and not any(r[f] for f in DASM_FIELDS) for r in off_rows)
  on_rows = drive_more(planner, 5, start=103)
  assert calls and rs._dasm is tap and all(r["enabled"] and r["dasmTapState"] == D.TS_RUNNING for r in on_rows)
  # another car: the controller never gets as far as the tap
  planner = LongitudinalPlanner(H.make_cp("TOYOTA_COROLLA_TSS2"), H.make_cp_sp())
  assert planner.ram_shadow is not None and not planner.ram_shadow.platform_ok
  rows = drive_more(planner, 5)
  assert planner.ram_shadow._dasm is None and all(not any(r[f] for f in DASM_FIELDS) for r in rows)


def test_the_subscriber_is_opened_when_the_controller_is_built_and_never_in_a_cycle(monkeypatch):
  """Review N2: one ask per process, at construction. Cycles, a kill-file toggle and a second controller add none."""
  seen = count_opens(monkeypatch)
  planner = LongitudinalPlanner(H.make_cp(), H.make_cp_sp())
  rs = planner.ram_shadow
  assert len(seen) == 1 and rs._dasm is not None and rs._dasm.sample.state == D.TS_RUNNING and rs.frame == 0
  rows = drive_more(planner, 20)
  assert len(seen) == 1 and all(r["dasmTapState"] == D.TS_RUNNING for r in rows)
  try:
    with open(KILL_FILE, "wb") as f:
      f.write(b"")
    rs._read_params(force=True)
    drive_more(planner, 3, start=120)
  finally:
    os.remove(KILL_FILE)
  rs._read_params(force=True)
  rows = drive_more(planner, 20, start=123)
  assert len(seen) == 1 and all(r["enabled"] and r["dasmTapState"] == D.TS_RUNNING for r in rows)
  second = LongitudinalPlanner(H.make_cp(), H.make_cp_sp())
  drive_more(second, 5)
  assert len(seen) == 1 and second.ram_shadow._dasm.sample.state == D.TS_NO_SOCKET


def test_started_with_the_kill_file_present_there_is_no_tap_for_the_life_of_the_process(monkeypatch):
  seen = count_opens(monkeypatch)
  try:
    with open(KILL_FILE, "wb") as f:
      f.write(b"")
    planner = LongitudinalPlanner(H.make_cp(), H.make_cp_sp())
    rs = planner.ram_shadow
    assert not rs.param_on and rs._dasm is None and seen == []
    drive_more(planner, 3)
  finally:
    os.remove(KILL_FILE)
  rs._read_params(force=True)
  rows = drive_more(planner, 20, start=103)
  assert seen == [] and rs._dasm is None and rs.error_count == 0
  assert all(r["enabled"] and not any(r[f] for f in DASM_FIELDS) for r in rows)


def test_another_car_and_a_replay_never_ask(monkeypatch):
  seen = count_opens(monkeypatch)
  planner = LongitudinalPlanner(H.make_cp("TOYOTA_COROLLA_TSS2"), H.make_cp_sp())
  drive_more(planner, 5)
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.shadow import RamShadowController
  RamShadowController(H.make_cp(), H.make_cp_sp(), dasm=False)
  assert seen == [] and planner.ram_shadow._dasm is None


def test_the_predrive_check_takes_the_controllers_one_subscriber_and_lets_it_go(monkeypatch):
  """Review N2: the check opens no subscriber of its own. It reads the answer of the one the controller opened and
  closes it before the synthetic drive, and with the device onroad the controller is kept from asking at all."""
  from openpilot.tools.ram_shadow import predrive_check as P
  seen = count_opens(monkeypatch)
  planner = LongitudinalPlanner(H.make_cp(), H.make_cp_sp())
  tap = planner.ram_shadow._dasm
  assert P.real_can_subscriber(planner) == "opened" and len(seen) == 1
  assert planner.ram_shadow._dasm is None and tap._sock is None and tap.sample.state == D.TS_OFF
  assert P.real_can_subscriber(planner) == "not asked" and len(seen) == 1
  src = open(P.__file__, encoding="utf-8").read()
  assert "DasmTap()" not in src and "sub_sock" not in src
  # onroad: the flag the check sets keeps the controller from asking
  monkeypatch.setattr(D, "_real_asked", True)
  planner = LongitudinalPlanner(H.make_cp(), H.make_cp_sp())
  assert P.real_can_subscriber(planner) == "no socket" and len(seen) == 1


def drive_more(planner, n, start=100):
  sm = H.FakeSubMaster()
  scen = H.Scenario()
  rows = []
  for i in range(start, start + n):
    mono, msgs = scen.step(i)
    sm.frame = i
    for s, e in msgs.items():
      sm.set(s, e, mono)
    pm = H.FakePubMaster()
    planner.update(sm)
    planner.publish(sm, pm)
    with log.Event.from_bytes(dict(pm.sent)['longitudinalPlanSP']) as ev:
      rows.append(ev.longitudinalPlanSP.ramShadow.to_dict())
  return rows


@pytest.mark.parametrize("how", ["errors", "budget", "slow", "no socket", "given up by the guard"])
def test_a_tap_that_is_off_stays_off_across_a_kill_file_toggle(how, monkeypatch):
  """Review N3: off for the life of the process. The toggle built a new tap before, with a new socket."""
  seen = count_opens(monkeypatch)
  planner, rows = drive(30)
  rs = planner.ram_shadow
  tap = rs._dasm
  if how == "errors":
    tap.errors = C.DASM_ERROR_LIMIT - 1
    def bad_receive(**kw):
      raise OSError("injected socket fault")
    tap._sock.receive = bad_receive
    want = D.TS_ERRORS
  elif how == "budget":
    tap._disable(D.TS_OVER_BUDGET)
    want = D.TS_OVER_BUDGET
  elif how == "slow":
    tap.slow = C.DASM_SLOW_LIMIT - 1
    ticks = iter([0, (C.DASM_SLOW_POLL_US + 1) * 1000])
    tap._perf = lambda: next(ticks, 0)
    want = D.TS_OVER_BUDGET
  elif how == "no socket":
    tap._disable(D.TS_NO_SOCKET)
    want = D.TS_NO_SOCKET
  else:
    def boom():
      raise RuntimeError("injected tap fault")
    tap.poll = boom
    want = D.TS_ERRORS
  rows = drive_more(planner, 5, start=30)
  assert rows[-1]["dasmTapState"] == want, rows[-1]["dasmTapState"]
  for k in range(3):                                # three toggles: never a new tap, never a new socket, never running
    kill_toggle(planner, start=40 + 10 * k)
    rows = drive_more(planner, 5, start=45 + 10 * k)
    assert all(r["enabled"] and r["dasmTapState"] == want for r in rows), [r["dasmTapState"] for r in rows]
    assert not any(r[f] for r in rows for f in ("dasmRangeM", "dasmTargetKph", "dasmFlags", "dasmTapEvents", "dasmNeededDecel"))
  assert len(seen) == 1                             # the one ask when the controller was built
  if how == "given up by the guard":
    assert rs._dasm is None and rs._dasm_dead
  else:
    assert rs._dasm is tap and tap._sock is None


def test_a_single_fault_of_the_tap_shows_on_its_row_and_the_tap_runs_on():
  """Review N5. One bad message left no trace: the state stays 1 and the tap's own count is logged nowhere. The row
  of a fault now carries dasmFlags bit 6, with good values, and the next row does not. The third fault switches the
  tap off: every later row says state 3 with the values and the flags at 0."""
  at = (10, 20, 30)

  def mutate(planner):
    tap = planner.ram_shadow._dasm
    inner, n = tap._poll, [0]

    def _poll(s):
      n[0] += 1
      if n[0] in at:
        raise OSError("injected fault inside the tap")
      return inner(s)
    tap._poll = _poll

  planner, rows = drive(40, mutate=mutate)
  rs = planner.ram_shadow
  assert rs._dasm.errors == 3 and rs.error_count == 0 and not rs._dasm_dead    # the tap's own faults, not the guard's
  assert [r["dasmTapState"] for r in rows] == [D.TS_RUNNING] * 29 + [D.TS_ERRORS] * 11
  assert [i + 1 for i, r in enumerate(rows) if r["dasmFlags"] & D.FL_FAULT] == [10, 20]
  for i in (9, 19):
    r, before = rows[i], rows[i - 1]
    assert before["dasmRangeM"] > 0
    assert (r["dasmRangeM"], r["dasmTargetKph"]) == (before["dasmRangeM"], before["dasmTargetKph"])
    assert r["dasmTapEvents"] == 0 and not r["dasmFlags"] & (D.FL_DAS4_NEW | D.FL_DAS5_NEW)
    assert r["dasmFlags"] & 0x33 == before["dasmFlags"] & 0x33 and r["dasmRangeAgeMs"] < 65535 and r["errorCount"] == 0
  for r in rows[29:]:
    assert not any(r[f] for f in ("dasmRangeM", "dasmTargetKph", "dasmFlags", "dasmTapEvents", "dasmNeededDecel"))
    assert r["dasmRangeAgeMs"] == r["dasmSpeedAgeMs"] == 65535
  # the scenario's own two bad messages (45 and 46 s) are the only fault rows of a clean drive, and no row before them
  _, rows = drive(int(round(47.0 / H.DT)))
  assert [i for i, r in enumerate(rows) if r["dasmFlags"] & D.FL_FAULT] == [int(round(45.0 / H.DT)), int(round(46.0 / H.DT))]
  assert {r["dasmTapState"] for r in rows} == {D.TS_RUNNING}
  from openpilot.tools.ram_shadow.shadow_csv import MASK_BITS, decode_masks
  assert MASK_BITS["dasmFlags"][6] == "fault" and decode_masks({"dasmFlags": D.FL_FAULT | D.FL_TARGET})["dasmFlags_fault"] == 1


def test_no_tap_at_all_leaves_every_field_at_zero():
  planner, rows = drive(40, dasm="off")
  assert planner.ram_shadow._dasm is None and planner.ram_shadow.error_count == 0
  assert all(not any(r[f] for f in DASM_FIELDS) for r in rows)
  from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.shadow import RamShadowController
  rs = RamShadowController(H.make_cp(), H.make_cp_sp(), dasm=False)
  assert rs._dasm is None and rs._dasm_wanted is False


def test_a_tap_that_raises_is_counted_three_times_and_then_dropped_for_the_drive():
  def mutate(planner):
    def boom():
      raise RuntimeError("injected tap fault")
    planner.ram_shadow._dasm.poll = boom

  planner, rows = drive(40, mutate=mutate)
  rs = planner.ram_shadow
  assert rs.error_count == C.DASM_ERROR_LIMIT == 3 and rs._dasm is None and rs._dasm_dead
  assert rs.last_error.startswith("dasm: RuntimeError: injected tap fault")
  assert [r["errorCount"] for r in rows[:4]] == [1, 2, 3, 3] and rows[-1]["errorCount"] == 3
  for r in rows:
    assert r["dasmTapState"] == D.TS_ERRORS and r["dasmRangeAgeMs"] == r["dasmSpeedAgeMs"] == 65535
    assert not any(r[f] for f in ("dasmRangeM", "dasmTargetKph", "dasmFlags", "dasmTapEvents", "dasmNeededDecel"))
    assert r["state"] != "disabled" or r["reason"] != "error"      # the row's decision data is not the error row


def test_whatever_a_tap_hands_over_is_clamped_into_the_log():
  rnd = random.Random(3)
  junk = [10 ** 30, -10 ** 30, float("nan"), float("inf"), float("-inf"), "x", None, 3.7, -1, 256, 70000, b"\x01", [1], True]

  class Junk:
    pass

  def mutate(planner):
    def poll():
      s = Junk()
      for name in D.DasmSample.__slots__:
        setattr(s, name, rnd.choice(junk))
      return s
    planner.ram_shadow._dasm.poll = poll

  planner, rows = drive(300, mutate=mutate)
  assert planner.ram_shadow.error_count == 0 and planner.ram_shadow._dasm is not None
  for r in rows:
    assert 0 <= r["dasmRangeM"] <= 255 and 0 <= r["dasmTargetKph"] <= 255 and 0 <= r["dasmFlags"] <= 255
    assert 0 <= r["dasmRangeAgeMs"] <= 65535 and 0 <= r["dasmTapDropped"] <= 65535 and 0 <= r["dasmTapUs"] <= 65535
    assert 0. <= r["dasmNeededDecel"] <= 1e3
  assert len({r["dasmRangeM"] for r in rows}) > 3


def test_the_logged_fields_are_the_scenarios_bytes():
  """The feed of planner_harness: what the log holds is what the module put on the bus, row for row."""
  n = 1700
  planner, rows = drive(n)
  rs = planner.ram_shadow
  assert rs.error_count == 0 and rs._dasm.errors == 2 and rs._dasm.sample.state == D.TS_RUNNING
  seen = set()
  for i, r in enumerate(rows):
    t = i * H.DT
    rng, kph, b30, b42, dist = H.dasm_truth(i)
    assert r["dasmTapState"] == D.TS_RUNNING and r["dasmTapUs"] == 0
    stale4 = 40.0 <= t < 40.55 or 70.0 <= t < 72.05
    stale5 = 80.0 <= t < 81.05
    if i >= 2 and not stale4 and r["dasmFlags"] & D.FL_DAS4_NEW:
      target = D.FL_TARGET if rng < 254 else 0
      assert r["dasmRangeM"] == rng and r["dasmFlags"] & 0x33 == b30 | (b42 << 1) | (dist << 4) | target, i
      assert r["dasmRangeAgeMs"] <= 40
      seen.add(("target" if target else "none", b42, dist))
    if i >= 2 and not stale5:
      assert r["dasmTargetKph"] == kph and r["dasmSpeedAgeMs"] <= 10 and r["dasmFlags"] & D.FL_DAS5_NEW, i
  assert {("target", 1, 0), ("target", 1, 1), ("none", 0, 0), ("none", 0, 1)} <= seen
  assert {r["dasmRangeM"] for r in rows} >= {254, 255, 18, 45}
  # the malformed frames (40.0 to 40.5 s) and the missing ones (70 to 72 s): the range stands and its age grows
  i0 = int(round(40.5 / H.DT)) - 1
  assert rows[i0]["dasmRangeAgeMs"] >= 450 and rows[i0]["dasmRangeM"] == rows[int(round(40.0 / H.DT)) - 1]["dasmRangeM"]
  i1 = int(round(72.0 / H.DT)) - 1
  assert rows[i1]["dasmRangeAgeMs"] >= 1900 and rows[i1]["dasmNeededDecel"] == 0.
  i2 = int(round(81.0 / H.DT)) - 1
  assert rows[i2]["dasmSpeedAgeMs"] >= 900 and rows[i2]["dasmNeededDecel"] == 0.
  # the two messages that are no `can` event: one counted fault each, inside the tap, nothing in errorCount
  r = rows[int(round(45.0 / H.DT))]                        # junk bytes: set aside undecoded, the cycle is read
  assert r["dasmTapEvents"] >= 1 and r["dasmFlags"] & D.FL_DAS5_NEW and r["errorCount"] == 0
  r = rows[int(round(46.0 / H.DT))]                        # an event of another kind: set aside, the cycle is read
  assert r["dasmTapEvents"] >= 2 and r["dasmFlags"] & D.FL_DAS5_NEW and r["errorCount"] == 0
  # the backlog at 50.0 s: 35 of 45 dropped undecoded, and the old values in it were not taken
  i3 = int(round(50.0 / H.DT))
  assert rows[i3 - 1]["dasmTapDropped"] == 0 and rows[i3]["dasmTapDropped"] == 35 == rows[-1]["dasmTapDropped"]
  assert rows[i3]["dasmTargetKph"] == H.dasm_truth(i3)[1] != 33
  # a normal cycle decodes one or two of its five messages (a third when one holds the addresses on another bus)
  ev = [r["dasmTapEvents"] for r in rows[10:700]]
  assert max(ev) <= 3 and 1.0 <= sum(ev) / len(ev) < 2.0, (max(ev), sum(ev) / len(ev))
  # the closing parts: a needed decel above zero while the lead slows (6 to 12 s), and a large one at the cut-in of
  # 52 s (18 m behind a car 9 mph slower). It is the arithmetic on the logged values, on every row
  assert sum(1 for r in rows[int(6 / H.DT):int(12 / H.DT)] if r["dasmNeededDecel"] > 0.) >= 40
  cut_in = max(r["dasmNeededDecel"] for r in rows[int(52 / H.DT):int(56 / H.DT)])
  assert cut_in > 0.8, cut_in
  for r in rows:
    want = D.needed_decel(r["vEgo"], r["dasmTapState"], r["dasmFlags"], r["dasmRangeM"], r["dasmTargetKph"],
                          r["dasmRangeAgeMs"], r["dasmSpeedAgeMs"])
    assert r["dasmNeededDecel"] == pytest.approx(want, rel=1e-6, abs=1e-9)


def test_constants_of_the_tap_are_the_designs():
  assert (C.DASM_BUS, C.DASM_DAS4_ADDR, C.DASM_DAS5_ADDR) == (2, 0x0E8, 0x0A3)
  assert C.DASM_MAX_EVENTS == 10 and C.DASM_ERROR_LIMIT == 3 and C.DASM_BUDGET_MEDIAN_US == 2000
  assert C.DASM_MAX_DRAIN >= 100 * C.DASM_MAX_EVENTS and C.DASM_MAX_FRAMES >= 4 * 60
  assert os.path.basename(D.__file__) == "dasm_tap.py"
