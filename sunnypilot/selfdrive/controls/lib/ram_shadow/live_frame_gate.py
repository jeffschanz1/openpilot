"""
Frame gate for cruise-button tap frames.

Called once per step on the list of CAN frames the car controller built, just before the list
goes out. It is the identity on every frame that is not a tap frame (address 0xB1 on bus 2 with
byte 0 of 0x04 or 0x08). A tap frame is let through only when the step was announced with
announce() and the frame fits inside one short tap: at most max_frames frames, one direction,
max_tap_s from first to last, min_release_s between taps, never next to a cancel or resume frame.
Anything else removes the tap frame and latches the gate for the life of the object; a latched
gate removes every tap frame.

Written from the specification alone. Standard library only, no openpilot imports.

Added in the fix-up of 2026-12-11 (review nit N3, by the fix-up agent, who had seen the first half): a
frame on 0xB1 bus 2 whose byte 0 has the accel or the decel bit set and is not exactly 0x04 or 0x08 (both
bits, or one of them together with cancel or resume) is not a frame the stock builder can make from one
button. It is removed and latches the gate, announced or not. Before, it was "not a tap frame" and passed.
"""
import math

ADDR_BUTTONS = 0xB1
BUS_BUTTONS = 2
BYTE_ACCEL, BYTE_DECEL, BYTE_CANCEL, BYTE_RESUME = 0x04, 0x08, 0x01, 0x10

# latch causes
GATE_OK = 0
GATE_FRAME_OUTSIDE_TAP = 1
GATE_TOO_MANY_FRAMES = 2
GATE_TOO_LONG = 3
GATE_WITH_CANCEL_OR_RESUME = 4
GATE_MALFORMED = 5
GATE_TAP_REUSED = 6

TIME_TOL_S = 1e-9

_OTHER, _TAP, _CANCEL_RESUME, _BAD_TAP = 0, 1, 2, 3


def _classify(frame) -> int:
  """_TAP, _CANCEL_RESUME, _BAD_TAP or _OTHER. An entry that cannot be read as a frame is _OTHER."""
  try:
    if frame[0] == ADDR_BUTTONS and frame[2] == BUS_BUTTONS:
      b0 = frame[1][0]
      if b0 == BYTE_ACCEL or b0 == BYTE_DECEL:
        return _TAP
      if b0 == BYTE_CANCEL or b0 == BYTE_RESUME:
        return _CANCEL_RESUME
      if _plain_int(b0) and b0 & (BYTE_ACCEL | BYTE_DECEL):
        return _BAD_TAP           # the accel or decel bit together with another bit: never built from one button
  except Exception:
    pass
  return _OTHER


def _plain_int(x) -> bool:
  return type(x) is int


class FrameGate:
  def __init__(self, max_frames: int = 5, max_tap_s: float = 0.150, min_release_s: float = 0.30):
    self._max_frames = max_frames
    self._max_tap_s = max_tap_s
    self._min_release_s = min_release_s

    self._announced = None      # (tap_id, direction) valid for the next check() only

    self._latched = False
    self._latch_cause = GATE_OK
    self._removed_frames = 0
    self._frames_total = 0
    self._tap_id = 0
    self._tap_dir = 0
    self._frames_in_tap = 0
    self._tap_complete = False
    self._t_first = 0.0         # time of the current tap's first let-through frame
    self._t_last = 0.0          # time of the last let-through frame of any tap

  # read-only state for logging
  @property
  def latched(self) -> bool:
    return self._latched

  @property
  def latch_cause(self) -> int:
    return self._latch_cause

  @property
  def removed_frames(self) -> int:
    return self._removed_frames

  @property
  def frames_total(self) -> int:
    return self._frames_total

  @property
  def tap_id(self) -> int:
    return self._tap_id

  @property
  def frames_in_tap(self) -> int:
    return self._frames_in_tap

  @property
  def tap_complete(self) -> bool:
    return self._tap_complete

  def announce(self, tap_id: int, direction: int) -> None:
    """Announce a pressed frame for the next check() only. direction +1 accel, -1 decel.
    Anything else than a positive int id and a direction of +1 or -1 is no announcement."""
    if _plain_int(tap_id) and tap_id > 0 and _plain_int(direction) and direction in (1, -1):
      self._announced = (tap_id, direction)
    else:
      self._announced = None

  def check(self, can_sends: list, now_s: float) -> list:
    """Return the list to send: the same object when nothing is removed, else a new list without
    the tap frames. Never raises."""
    announced = self._announced
    self._announced = None

    tap_idx = []
    has_cancel_resume = False
    has_bad = False
    try:
      for i, frame in enumerate(can_sends):
        kind = _classify(frame)
        if kind == _TAP:
          tap_idx.append(i)
        elif kind == _BAD_TAP:
          tap_idx.append(i)       # removed with the tap frames, whatever else is true of this step
          has_bad = True
        elif kind == _CANCEL_RESUME:
          has_cancel_resume = True
    except Exception:
      # not something that can be walked as a list of frames: nothing here can be filtered
      return can_sends

    if not tap_idx:
      return can_sends

    if has_bad:
      cause = self._latch_cause if self._latched else GATE_MALFORMED
    else:
      cause = self._judge(can_sends[tap_idx[0]], len(tap_idx), has_cancel_resume, announced, now_s)
    if cause == GATE_OK:
      return can_sends

    self._removed_frames += len(tap_idx)
    if not self._latched:
      self._latched = True
      self._latch_cause = cause
    drop = set(tap_idx)
    return [frame for i, frame in enumerate(can_sends) if i not in drop]

  def _judge(self, frame, n_tap, has_cancel_resume, announced, now_s) -> int:
    """GATE_OK (and the frame is counted) or the cause for removing the tap frame(s)."""
    if self._latched:
      return self._latch_cause
    if announced is None:
      return GATE_FRAME_OUTSIDE_TAP
    if has_cancel_resume:
      return GATE_WITH_CANCEL_OR_RESUME
    if n_tap != 1:
      return GATE_MALFORMED

    tap_id, direction = announced
    want = BYTE_ACCEL if direction > 0 else BYTE_DECEL
    try:
      dat = frame[1]
      b0, b1 = dat[0], dat[1]
      well_formed = (len(dat) == 3 and _plain_int(b0) and _plain_int(b1) and
                     b0 == want and (b1 & 0x0F) == 0)
    except Exception:
      well_formed = False
    if not well_formed:
      return GATE_MALFORMED

    if tap_id < self._tap_id:
      return GATE_TAP_REUSED

    # a clock that is not a finite number is handled like one that ran backwards
    if isinstance(now_s, bool) or not isinstance(now_s, (int, float)):
      return GATE_TOO_LONG
    now = float(now_s)
    if not math.isfinite(now):
      return GATE_TOO_LONG
    had_frame = self._frames_total > 0
    if had_frame and now < self._t_last:
      return GATE_TOO_LONG

    new_tap = tap_id > self._tap_id
    if new_tap:
      if had_frame and (now - self._t_last) < self._min_release_s - TIME_TOL_S:
        return GATE_TAP_REUSED
      if self._max_frames < 1:
        return GATE_TOO_MANY_FRAMES
    else:
      if direction != self._tap_dir:
        return GATE_MALFORMED
      if self._frames_in_tap >= self._max_frames:
        return GATE_TOO_MANY_FRAMES
      if (now - self._t_first) > self._max_tap_s + TIME_TOL_S:
        return GATE_TOO_LONG

    if new_tap:
      self._tap_id = tap_id
      self._tap_dir = direction
      self._frames_in_tap = 0
      self._t_first = now
    self._frames_in_tap += 1
    self._frames_total += 1
    self._t_last = now
    self._tap_complete = self._frames_in_tap >= self._max_frames
    return GATE_OK
