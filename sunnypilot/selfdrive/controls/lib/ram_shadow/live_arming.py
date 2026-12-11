"""
Arming of the live traffic cap (docs/live_cap_design.md section 4.4).

The arming file holds one word. Each process (plannerd for the controller, card for the bridge) builds its own
Arming object when it starts, which reads the file once and latches the word for the life of the process. The two
never share the result. A file that appears later is ignored until the next start. A fresh install has no file and
is disarmed: with no file, an empty file, an unknown word or any read error, armed is False and stays False.

  test   the scripted tap test only. card removes the file 60 s after it started; both processes stay armed
  once   the cap, this drive. Removed and kept armed the same way
  keep   the cap until the file is removed. Removing it disarms within a few seconds, for the rest of the drive

The kill file of the shadow (constants.KILL_FILE) disarms any word for the rest of the drive once it is seen.
This code never creates either file. Standard library only, and no function here raises.
"""
import os
import time

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L


def read_arm_word(path: str) -> int:
  """The arming word in the file, as one of L.ARM_*. ARM_NONE for anything that is not exactly one known word."""
  try:
    if not os.path.isfile(path) or os.path.getsize(path) > L.ARM_FILE_MAX_BYTES:
      return L.ARM_NONE
    with open(path, "rb") as f:
      raw = f.read(L.ARM_FILE_MAX_BYTES + 1)
    return L.ARM_WORDS.get(raw.decode("ascii").strip().lower(), L.ARM_NONE)
  except Exception:
    return L.ARM_NONE


class Arming:
  def __init__(self, arm_file: str | None = None, kill_file: str | None = None, clock=time.monotonic):
    self.arm_file = arm_file if arm_file is not None else L.ARM_FILE
    self.kill_file = kill_file if kill_file is not None else C.KILL_FILE
    self._clock = clock
    self.word = L.ARM_NONE          # latched at start, never changed
    self.armed = False              # can only go from True to False
    self.disarm_seen = False        # armed at start and disarmed since (a keep file removed, or the kill file)
    self.consumed = False           # card removed a test or once file
    self._consume_tries = 0
    try:
      self._t0 = clock()
      killed = os.path.exists(self.kill_file)
      self.word = L.ARM_NONE if killed else read_arm_word(self.arm_file)
      self.armed = self.word != L.ARM_NONE
    except Exception:
      self._t0 = 0.
      self.word = L.ARM_NONE
      self.armed = False

  def poll(self) -> bool:
    """Mid-drive disarm. Returns armed. A keep arming ends when its file is gone, any arming ends when the kill
    file is there. A test or once arming does not look at its file again (card removing it is the expected use)."""
    if not self.armed:
      return False
    try:
      gone = self.word == L.ARM_KEEP and not os.path.isfile(self.arm_file)
      if gone or os.path.exists(self.kill_file):
        self.armed = False
        self.disarm_seen = True
    except Exception:
      self.armed = False
      self.disarm_seen = True
    return self.armed

  def consume(self) -> bool:
    """card only: 60 s after start, remove a test or once file so the next drive is disarmed unless armed again.
    Returns True on the call that removed it. The latched word and armed are not touched."""
    if self.consumed or self.word not in (L.ARM_TEST, L.ARM_ONCE):
      return False
    try:
      if (self._clock() - self._t0) < L.ARM_CONSUME_AFTER_S:
        return False
      self._consume_tries += 1
      if os.path.isfile(self.arm_file):
        os.remove(self.arm_file)
      self.consumed = True
      return True
    except Exception:
      # a failed removal is tried again on later calls (a file left behind would arm the next drive), 50 times at most
      self.consumed = self._consume_tries >= 50
      return False
