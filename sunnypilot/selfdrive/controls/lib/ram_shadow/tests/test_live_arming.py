"""Arming of the live traffic cap (docs/live_cap_design.md section 4.4, re-review finding R1)."""
import os

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import live_constants as L
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.live_arming import Arming, read_arm_word


class Clock:
  def __init__(self):
    self.t = 1000.

  def __call__(self):
    return self.t


@pytest.fixture
def files(tmp_path):
  return str(tmp_path / "ram_live_cap_armed"), str(tmp_path / "ram_shadow_disabled")


def _write(path, text):
  with open(path, "wb") as f:
    f.write(text)


def test_default_is_disarmed(files):
  arm, kill = files
  a = Arming(arm, kill)
  assert not a.armed and a.word == L.ARM_NONE and not a.poll() and not a.consume()
  assert not os.path.exists(arm)            # the code never creates the file


@pytest.mark.parametrize("text,word", [(b"test", L.ARM_TEST), (b"once\n", L.ARM_ONCE), (b" KEEP \r\n", L.ARM_KEEP)])
def test_the_three_words(files, text, word):
  arm, kill = files
  _write(arm, text)
  a = Arming(arm, kill)
  assert a.armed and a.word == word and read_arm_word(arm) == word


@pytest.mark.parametrize("text", [b"", b"1", b"true", b"armed", b"once keep", b"once\x00", b"\xff\xfe", b"keep" + b" " * 40, b"onc"])
def test_anything_else_is_disarmed(files, text):
  arm, kill = files
  _write(arm, text)
  assert not Arming(arm, kill).armed


def test_a_directory_or_an_unreadable_path_is_disarmed(tmp_path):
  d = tmp_path / "ram_live_cap_armed"
  d.mkdir()
  assert not Arming(str(d), str(tmp_path / "k")).armed
  assert not Arming(str(tmp_path / "no" / "such" / "file"), str(tmp_path / "k")).armed
  assert not Arming("\x00bad", "\x00bad").armed


def test_kill_file_at_start_disarms_every_word(files):
  arm, kill = files
  _write(arm, b"keep")
  _write(kill, b"")
  a = Arming(arm, kill)
  assert not a.armed and a.word == L.ARM_NONE


def test_a_file_that_appears_later_is_ignored_until_the_next_start(files):
  arm, kill = files
  a = Arming(arm, kill)
  _write(arm, b"keep")
  assert not a.poll() and not a.armed       # this process stays disarmed
  assert Arming(arm, kill).armed            # the next start is armed


@pytest.mark.parametrize("text", [b"once", b"test"])
def test_once_and_test_stay_armed_when_card_removes_the_file(files, text):
  """R1, scenario A: card removes the file 60 s after it started. Both processes latched the word at start and
  stay armed to the end of the drive; the next start is disarmed. A test file is used up exactly like a once file."""
  arm, kill = files
  _write(arm, text)
  clock = Clock()
  card, planner = Arming(arm, kill, clock), Arming(arm, kill, clock)
  clock.t += L.ARM_CONSUME_AFTER_S - 0.5
  assert not card.consume() and os.path.exists(arm)
  clock.t += 1.0
  assert card.consume() and not os.path.exists(arm)
  assert not card.consume()                 # once only
  clock.t += 3.0                            # 63 s: the re-review's scenario
  assert card.poll() and planner.poll() and card.armed and planner.armed
  clock.t += 3600.
  assert card.poll() and planner.poll()
  assert not Arming(arm, kill, clock).armed  # a restart after that is disarmed


def test_a_planner_that_starts_after_the_file_was_consumed_is_disarmed(files):
  arm, kill = files
  _write(arm, b"once")
  clock = Clock()
  card = Arming(arm, kill, clock)
  clock.t += 61.
  card.consume()
  assert not Arming(arm, kill, clock).armed and card.armed


def test_keep_is_not_consumed_and_disarms_when_its_file_goes(files):
  arm, kill = files
  _write(arm, b"keep")
  clock = Clock()
  a = Arming(arm, kill, clock)
  clock.t += 600.
  assert not a.consume() and os.path.exists(arm) and a.poll()
  os.remove(arm)
  assert not a.poll() and not a.armed and a.disarm_seen
  _write(arm, b"keep")                      # created again: ignored until a restart
  assert not a.poll() and not a.armed
  assert Arming(arm, kill, clock).armed


@pytest.mark.parametrize("text", [b"once", b"test", b"keep"])
def test_the_kill_file_disarms_any_word_mid_drive_for_the_rest_of_it(files, text):
  arm, kill = files
  _write(arm, text)
  a = Arming(arm, kill)
  assert a.poll()
  _write(kill, b"")
  assert not a.poll() and a.disarm_seen
  os.remove(kill)
  assert not a.poll() and not a.armed


def test_a_removal_that_fails_is_tried_again(files, monkeypatch):
  arm, kill = files
  _write(arm, b"once")
  clock = Clock()
  a = Arming(arm, kill, clock)
  clock.t += 61.
  real_remove = os.remove
  calls = []

  def failing(path):
    calls.append(path)
    raise PermissionError("busy")

  monkeypatch.setattr(os, "remove", failing)
  assert not a.consume() and not a.consumed and a.armed
  monkeypatch.setattr(os, "remove", real_remove)
  assert a.consume() and not os.path.exists(arm) and len(calls) == 1
