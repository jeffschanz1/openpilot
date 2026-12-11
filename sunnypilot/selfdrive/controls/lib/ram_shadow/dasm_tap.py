"""
DASM tap: a READ-ONLY listener on the `can` service inside plannerd, for the log (docs/dasm_logging_design.md,
option C, stage 1). It keeps the newest DAS_4 (0x0E8) and DAS_5 (0x0A3) frame seen on bus 2, the camera and radar
module's own display bytes (results/signal_inventory/dasm_rerun_2026-12-10.md, tools/analysis/dasm_fields.py):

  DAS_4 byte 7            range to the module's own target, metres. 254 or 255 = no target
  DAS_4 byte 3 mask 0x40  DBC bit 30, "the module has a target"
  DAS_4 byte 5 mask 0x04  DBC bit 42, "the target is inside about 80 m"
  DAS_4 byte 5 mask 0x01  the distance setting (follows the distance button)
  DAS_5 byte 3            speed of that target, kph (the set speed when there is no target)

Nothing decides on these values. RamShadowController writes them into appended fields of
longitudinalPlanSP.ramShadow after the decision of the cycle is final, and no code reads them back.

What this module can and cannot do:
  - It opens ONE subscriber, and this process opens the real one at most once (see _real_asked below). It holds no
    publisher and nothing that can reach CAN, and it imports cereal only (no car, panda or opendbc code, no DBC, no
    parser).
  - poll() never raises and never blocks: every receive is non-blocking, at most DASM_MAX_DRAIN messages are taken
    off the queue in one call, only the newest DASM_MAX_EVENTS of them are kept, and at most DASM_MAX_FRAMES frames
    of one message are looked at. Nothing it holds grows.
  - It switches itself off for the drive after DASM_ERROR_LIMIT faults, when the median of its own cost over
    DASM_BUDGET_WINDOW calls is above DASM_BUDGET_MEDIAN_US, or after DASM_SLOW_LIMIT calls slower than
    DASM_SLOW_POLL_US. The state says which, and once off it does no work at all and nothing switches it on again:
    the controller keeps this one object for the life of the process, across a kill-file toggle too (review N3).

Cost. A `can` message on this truck is about 60 frames and 1.5 kB, and five arrive per planner cycle. A message is
decoded only if its raw bytes hold one of the two frames' headers: the address as a little-endian 32-bit word at
an offset that is a multiple of 8, with the bus number six bytes on. That is how an unpacked capnp message stores a
CanData struct (address in bytes 0 to 3 of its data word, src in byte 6; tests/test_dasm_tap.py pins the two
offsets against the schema), so the check can skip a message that has neither frame but can never skip one that
has. A chance match in other bytes only costs a decode. Messages are looked at newest first and the loop ends when
both frames are found, so a normal cycle decodes one or two messages, not five.
"""
import time
from collections import deque

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C

# dasmTapState
TS_OFF, TS_RUNNING, TS_NO_SOCKET, TS_ERRORS, TS_OVER_BUDGET = 0, 1, 2, 3, 4
# dasmFlags
FL_BIT30, FL_BIT42, FL_DAS4_NEW, FL_DAS5_NEW, FL_DISTANCE, FL_TARGET = 1, 2, 4, 8, 16, 32
FL_FAULT = 64                   # this call counted a fault and the tap runs on (review N5). Without it one bad message
                                # left no trace in the log: the state stays 1 until DASM_ERROR_LIMIT of them, and the
                                # tap's own count is logged nowhere. The values of such a row are good ones (the last, or
                                # this cycle's from the messages that could be read); the bit only marks the row

AGE_NONE_MS = 65535
_PAT4 = int(C.DASM_DAS4_ADDR).to_bytes(4, "little")
_PAT5 = int(C.DASM_DAS5_ADDR).to_bytes(4, "little")
_SRC_OFFSET = 6                 # CanData.src within the struct's data word (address is bytes 0 to 3)
_MAX_MATCHES = 32               # after this many near misses in one message it is simply decoded
_MAX_SEGMENTS = 16              # a `can` message is one capnp segment; more than this is not a message

# Reader slots (review N2, 2026-12-11). msgq gives every queue 15 reader slots (NUM_READERS in msgq/msgq.h). A
# subscriber takes one when it is opened and msgq has no call that gives it back: closing only unmaps the queue. The
# 16th subscriber of a queue evicts all the others, and each of them, card's CAN socket included, then registers
# again at the newest message and loses what it had not read. So the real `can` subscriber is asked for at most ONCE
# in the life of a process, whatever becomes of the tap that asked: a second DasmTap() gets no socket (TS_NO_SOCKET).
# RamShadowController asks when it is built, before the first planner cycle, so the slot is taken at process start
# with those of the other processes and never from inside a cycle.
_real_asked = False


def _framed(dat) -> bool:
  """The bytes are laid out as an unpacked capnp message: a segment table whose sizes add up to the length. Asked
  before a decode because pycapnp raises on bytes that are not, and that raise is slow (57 ms on the laptop, more
  than a planner cycle). Bytes that pass can still fail inside the decode; that is caught and counted like any fault."""
  if len(dat) < 8:
    return False
  n = int.from_bytes(dat[0:4], "little") + 1
  if n > _MAX_SEGMENTS:
    return False
  head = 4 + 4 * n
  head += -head % 8
  if len(dat) < head:
    return False
  words = 0
  for i in range(n):
    words += int.from_bytes(dat[4 + 4 * i:8 + 4 * i], "little")
  return len(dat) == head + 8 * words


def _may_hold(dat, pat, bus) -> bool:
  """True unless the raw message certainly holds no frame with this address on this bus. Never a false no."""
  i = dat.find(pat)
  n = 0
  while i >= 0:
    if not (i & 7) and i + _SRC_OFFSET < len(dat) and dat[i + _SRC_OFFSET] == bus:
      return True
    n += 1
    if n >= _MAX_MATCHES:
      return True
    i = dat.find(pat, i + 1)
  return False


class DasmSample:
  """What one poll() leaves for the log. One object, reused: nothing is allocated per cycle."""
  __slots__ = ("state", "range_m", "target_kph", "flags", "range_age_ms", "speed_age_ms", "events", "dropped", "poll_us")

  def __init__(self):
    self.state = TS_OFF
    self.range_m = 0
    self.target_kph = 0
    self.flags = 0
    self.range_age_ms = AGE_NONE_MS
    self.speed_age_ms = AGE_NONE_MS
    self.events = 0          # can messages decoded in this call
    self.dropped = 0         # cumulative messages left undecoded by the DASM_MAX_EVENTS bound, modulo 65536
    self.poll_us = 0


def needed_decel(v_ego: float, state: int, flags: int, range_m: int, target_kph: int, range_age_ms: int,
                 speed_age_ms: int) -> float:
  """m/s2 it takes to match the module's target speed DASM_GAP_S behind it (tools/analysis/dasm_fields.needed_decel,
  the same arithmetic). 0 when the tap is not running, either frame is older than DASM_STALE_MS, there is no target,
  the target speed byte is 0, or the target is not slower. Plain numbers in, one float out. Log only."""
  if state != TS_RUNNING or not (flags & FL_TARGET) or not target_kph:
    return 0.
  if range_age_ms > C.DASM_STALE_MS or speed_age_ms > C.DASM_STALE_MS:
    return 0.
  v_t = target_kph / 3.6
  dv = v_ego - v_t
  if not dv > 0.:
    return 0.
  free = max(range_m - (C.DASM_GAP_S * v_t + C.DASM_GAP_PAD_M), 1.0)
  return dv * dv / (2. * free)


class DasmTap:
  def __init__(self, sock=None, clock=time.monotonic_ns, event_struct=None, perf=time.perf_counter_ns):
    """sock: an object with receive(non_blocking=True) -> bytes or None (tests and the pre-drive check). None: the
    real `can` subscriber. clock: nanoseconds on the clock the `can` messages are stamped with. perf: the clock the
    tap times itself with (the test harness passes a constant so its rows do not depend on the machine). Never
    raises: any failure leaves the tap in TS_NO_SOCKET, where poll() does nothing."""
    self.sample = DasmSample()
    self.errors = 0
    self.slow = 0
    self.capped = 0                               # calls that hit DASM_MAX_DRAIN (a backlog after a planner stall)
    self._clock = clock
    self._perf = perf
    self._sock = None
    self._Event = event_struct
    self._kept = deque(maxlen=int(C.DASM_MAX_EVENTS))
    self._mono4 = 0
    self._mono5 = 0
    self._us = [0] * int(C.DASM_BUDGET_WINDOW)    # this tap's own cost, the last DASM_BUDGET_WINDOW calls
    self._us_i = 0
    self.median_us = 0                            # median of the last full window, for the pre-drive check
    try:
      if self._Event is None:
        from cereal import log
        self._Event = log.Event
      if sock is None:
        global _real_asked
        if _real_asked:
          raise RuntimeError("this process has asked for its one can subscriber already")
        _real_asked = True                        # before the call: a call that fails half way is not tried again
        from cereal import messaging
        sock = messaging.sub_sock('can', conflate=False, timeout=0)
      if sock is None or not callable(getattr(sock, "receive", None)):
        raise RuntimeError("no can socket")
      self._sock = sock
      self.sample.state = TS_RUNNING
    except Exception:
      self._sock = None
      self.sample.state = TS_NO_SOCKET

  # ------------------------------------------------------------------------------------------
  def _disable(self, state: int) -> None:
    """Off for the drive. The socket is let go and the values are cleared: an old target must not look current."""
    s = self.sample
    self._sock = None
    self._kept.clear()
    s.state = state
    s.range_m = s.target_kph = s.flags = s.events = 0
    s.range_age_ms = s.speed_age_ms = AGE_NONE_MS

  def close(self) -> None:
    """Let the socket go and do no more work (the pre-drive check, when it has seen what it wanted). The reader slot
    itself is not given back by msgq, see _real_asked. Never raises."""
    try:
      self._disable(TS_OFF)
    except Exception:
      self._sock = None

  def poll(self) -> DasmSample:
    """Once per planner cycle. Never raises, never blocks. Returns the one DasmSample of this tap."""
    s = self.sample
    try:
      if s.state != TS_RUNNING:
        s.events = 0
        s.poll_us = 0
        return s
      t0 = self._perf()
      s.flags &= ~FL_FAULT
      try:
        self._poll(s)
      except Exception:
        self.errors += 1
        s.events = 0
        s.flags = (s.flags & ~(FL_DAS4_NEW | FL_DAS5_NEW)) | FL_FAULT
        if self.errors >= C.DASM_ERROR_LIMIT:
          self._disable(TS_ERRORS)
      us = (self._perf() - t0) // 1000
      s.poll_us = 0 if us < 0 else (us if us < 65535 else 65535)
      if s.state == TS_RUNNING:
        if us > C.DASM_SLOW_POLL_US:
          self.slow += 1
          if self.slow >= C.DASM_SLOW_LIMIT:
            self._disable(TS_OVER_BUDGET)
        self._us[self._us_i] = us
        self._us_i += 1
        if self._us_i >= len(self._us):
          self._us_i = 0
          self.median_us = sorted(self._us)[len(self._us) // 2]
          if self.median_us > C.DASM_BUDGET_MEDIAN_US and s.state == TS_RUNNING:
            self._disable(TS_OVER_BUDGET)
    except Exception:
      try:
        self._disable(TS_ERRORS)
      except Exception:
        pass
    return s

  def _poll(self, s: DasmSample) -> None:
    receive = self._sock.receive
    kept = self._kept
    kept.clear()
    n = 0
    limit = int(C.DASM_MAX_DRAIN)
    while n < limit:
      dat = receive(non_blocking=True)
      if dat is None:
        break
      n += 1
      kept.append(dat)                            # a deque of DASM_MAX_EVENTS: the older ones fall out undecoded
    if n >= limit:
      self.capped += 1
    s.dropped = (s.dropped + n - len(kept)) & 0xFFFF

    need4 = need5 = True
    new4 = new5 = False
    decoded = bad = 0
    bus, a4, a5, max_frames = C.DASM_BUS, C.DASM_DAS4_ADDR, C.DASM_DAS5_ADDR, int(C.DASM_MAX_FRAMES)
    for dat in reversed(kept):                    # newest first
      if not ((need4 and _may_hold(dat, _PAT4, bus)) or (need5 and _may_hold(dat, _PAT5, bus))):
        continue
      if not _framed(dat):
        bad += 1
        continue
      decoded += 1
      d4 = d5 = None
      with self._Event.from_bytes(dat) as ev:
        if ev.which() != 'can':                   # asked first: reading the wrong member raises, and that raise is slow
          bad += 1
          continue
        mono = int(ev.logMonoTime)
        k = 0
        for f in ev.can:
          k += 1
          if k > max_frames:
            break
          a = f.address
          if a == a4:
            if need4 and f.src == bus:
              d = f.dat
              if len(d) >= 8:
                d4 = bytes(d[:8])                 # the last one in the message is the newest
          elif a == a5:
            if need5 and f.src == bus:
              d = f.dat
              if len(d) >= 4:
                d5 = bytes(d[:8])
      if d4 is not None:
        need4, new4 = False, True
        self._mono4 = mono
        s.range_m = d4[7]
        target = d4[7] < 254 and any(d4)          # the tools' rule: an all-zero frame is no target either
        s.flags = (((d4[3] >> 6) & 1) * FL_BIT30) | (((d4[5] >> 2) & 1) * FL_BIT42) | ((d4[5] & 1) * FL_DISTANCE) \
                  | (FL_TARGET if target else 0)
      if d5 is not None:
        need5, new5 = False, True
        self._mono5 = mono
        s.target_kph = d5[3]
      if not (need4 or need5):
        break
    s.events = decoded
    if bad:
      self.errors += 1                            # something on the `can` socket that is not a `can` event: one fault
      s.flags |= FL_FAULT
      if self.errors >= C.DASM_ERROR_LIMIT:
        self._disable(TS_ERRORS)
        return
    s.flags = (s.flags & ~(FL_DAS4_NEW | FL_DAS5_NEW)) | (FL_DAS4_NEW if new4 else 0) | (FL_DAS5_NEW if new5 else 0)
    now = int(self._clock())
    s.range_age_ms = _age_ms(now, self._mono4)
    s.speed_age_ms = _age_ms(now, self._mono5)


def _age_ms(now_ns: int, mono_ns: int) -> int:
  if mono_ns <= 0:
    return AGE_NONE_MS
  age = (now_ns - mono_ns) // 1_000_000
  return 0 if age < 0 else (AGE_NONE_MS - 1 if age >= AGE_NONE_MS else age)
