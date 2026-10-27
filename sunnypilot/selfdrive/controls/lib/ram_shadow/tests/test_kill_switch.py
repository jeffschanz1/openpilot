"""
Regression (review finding 2): the off switch must survive manager's Params.clearAll(), which deletes every
file under /data/params/d whose key is not compiled in. The switch is therefore a kill file outside that
directory, polled at the existing low rate, and when it is present the controller returns before gathering.
"""
import os

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H  # installs stubs
from cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import shadow as shadow_mod
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.shadow import RamShadowController, read_enabled
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

POLL_CYCLES = int(C.PARAMS_UPDATE_PERIOD_S / C.DT_PLANNER)


def test_kill_file_lives_outside_params_dir():
  assert not C.KILL_FILE.startswith("/data/params/")
  assert C.KILL_FILE.startswith("/data/")


def test_params_clear_all_would_delete_a_param_dir_file(tmp_path):
  """Documents why: emulate clearAll on a params dir containing an unknown key file."""
  d = tmp_path / "d"
  d.mkdir()
  (d / C.PARAM_KEY).write_bytes(b"0")
  (d / "IsMetric").write_bytes(b"0")
  known = {"IsMetric"}
  for fn in os.listdir(d):           # params.cc clearAll: unlink files not defined in keys
    if fn not in known:
      os.remove(d / fn)
  assert not (d / C.PARAM_KEY).exists() and (d / "IsMetric").exists()


def test_read_enabled_default_on_and_kill_file_off(tmp_path):
  kf = str(tmp_path / "ram_shadow_disabled")
  params = shadow_mod.Params()
  assert read_enabled(params, kf) is True            # no file, key unknown -> on
  assert read_enabled(None, kf) is True
  open(kf, "w").close()
  assert read_enabled(params, kf) is False           # file present -> off, regardless of Params
  assert read_enabled(None, kf) is False
  os.remove(kf)
  assert read_enabled(params, kf) is True


def _run_cycles(planner, sm, scen, start, n, calls):
  states = []
  for i in range(start, start + n):
    mono, msgs = scen.step(i)
    sm.frame = i
    for s, e in msgs.items():
      sm.set(s, e, mono)
    pm = H.FakePubMaster()
    planner.update(sm)
    planner.publish(sm, pm)
    from cereal import log
    with log.Event.from_bytes(dict(pm.sent)['longitudinalPlanSP']) as ev:
      sh = ev.longitudinalPlanSP.ramShadow
      states.append((bool(sh.enabled), str(sh.state), str(sh.reason), calls['gather'], calls['policy']))
  return states


def test_kill_file_toggles_at_low_rate_and_stops_computation(tmp_path):
  kf = str(tmp_path / "ram_shadow_disabled")
  CP, CP_SP = H.make_cp(), H.make_cp_sp()
  planner = LongitudinalPlanner(CP, CP_SP)
  planner.ram_shadow.kill_file = kf
  calls = {'gather': 0, 'policy': 0}
  g, u = planner.ram_shadow._gather, planner.ram_shadow.policy.update

  def gather(*a, **k):
    calls['gather'] += 1
    return g(*a, **k)

  def upd(*a, **k):
    calls['policy'] += 1
    return u(*a, **k)
  planner.ram_shadow._gather = gather
  planner.ram_shadow.policy.update = upd

  scen = H.Scenario()
  sm = H.FakeSubMaster()
  on = _run_cycles(planner, sm, scen, 0, 2 * POLL_CYCLES, calls)
  assert all(e for e, *_ in on)
  assert calls['gather'] == 2 * POLL_CYCLES and calls['policy'] == 2 * POLL_CYCLES

  open(kf, "w").close()                                   # driver switches it off
  off = _run_cycles(planner, sm, scen, 2 * POLL_CYCLES, 2 * POLL_CYCLES, calls)
  flipped = next(i for i, (e, *_) in enumerate(off) if not e)
  assert flipped <= POLL_CYCLES                           # picked up within one poll period (3 s)
  tail = off[flipped:]
  assert all((not e) and st == 'disabled' and r == 'paramOff' for e, st, r, *_ in tail)
  gather_at_flip, policy_at_flip = tail[0][3], tail[0][4]
  assert tail[-1][3] == gather_at_flip and tail[-1][4] == policy_at_flip   # nothing computed while off
  # policy.update was replaced by _reset_runtime_state(); re-wrap to keep counting after re-enable
  u2 = planner.ram_shadow.policy.update

  def upd2(*a, **k):
    calls['policy'] += 1
    return u2(*a, **k)
  planner.ram_shadow.policy.update = upd2

  os.remove(kf)                                           # and back on
  back = _run_cycles(planner, sm, scen, 4 * POLL_CYCLES, 2 * POLL_CYCLES, calls)
  assert any(e for e, *_ in back)
  assert back[-1][0] and back[-1][3] > gather_at_flip and back[-1][4] > policy_at_flip


def test_controller_constructor_honours_kill_file(tmp_path):
  kf = str(tmp_path / "ram_shadow_disabled")
  open(kf, "w").close()
  c = RamShadowController(H.make_cp(), H.make_cp_sp(), kill_file=kf)
  assert c.platform_ok and not c.param_on
  msg = custom.LongitudinalPlanSP.new_message().ramShadow
  c.update_and_fill(None, None, msg)                      # sm/planner never touched when off
  assert not msg.enabled and str(msg.state) == 'disabled' and str(msg.reason) == 'paramOff'
  assert c.error_count == 0
