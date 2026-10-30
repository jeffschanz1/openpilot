"""
Regression (review finding 1): nothing about the shadow may take plannerd down. The planner must keep
publishing a correct longitudinalPlan / longitudinalPlanSP when
  (a) the shadow package fails to import,
  (b) the controller constructor raises,
  (c) the running cereal schema has no ramShadow field (new Python against the release schema, i.e. a partially
      updated checkout), which is exercised in a subprocess against the actual release-mici custom.capnp.
"""
import json
import os
import shutil
import subprocess
import sys

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H  # installs stubs
from cereal import log
import openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner as lp_sp
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

N = 120


def _plan_bytes_without_clock(lp_bytes):
  with log.Event.from_bytes(lp_bytes) as ev:
    d = ev.longitudinalPlan.to_dict()
  d.pop('processingDelay', None)
  d.pop('solverExecutionTime', None)
  return d


def _sp_without_shadow(lpsp_bytes):
  with log.Event.from_bytes(lpsp_bytes) as ev:
    d = ev.longitudinalPlanSP.to_dict()
  d.pop('ramShadow', None)
  return d


def _reference():
  CP, CP_SP = H.make_cp(), H.make_cp_sp()
  _, out = H.run_planner(lambda: LongitudinalPlanner(CP, CP_SP), H.Scenario, N)
  return out


def test_import_failure_leaves_planner_working(monkeypatch):
  ref = _reference()
  monkeypatch.setattr(lp_sp, "RamShadowController", None)
  CP, CP_SP = H.make_cp(), H.make_cp_sp()
  planner, out = H.run_planner(lambda: LongitudinalPlanner(CP, CP_SP), H.Scenario, N)
  assert planner.ram_shadow is None
  for (lp_a, sp_a), (lp_b, sp_b) in zip(ref, out, strict=True):
    assert _plan_bytes_without_clock(lp_a) == _plan_bytes_without_clock(lp_b)
    assert _sp_without_shadow(sp_a) == _sp_without_shadow(sp_b)


def test_constructor_failure_leaves_planner_working(monkeypatch):
  ref = _reference()

  class Boom:
    def __init__(self, *a, **k):
      raise RuntimeError("injected constructor failure")
  monkeypatch.setattr(lp_sp, "RamShadowController", Boom)
  CP, CP_SP = H.make_cp(), H.make_cp_sp()
  planner, out = H.run_planner(lambda: LongitudinalPlanner(CP, CP_SP), H.Scenario, N)
  assert planner.ram_shadow is None
  for (lp_a, sp_a), (lp_b, sp_b) in zip(ref, out, strict=True):
    assert _plan_bytes_without_clock(lp_a) == _plan_bytes_without_clock(lp_b)
    assert _sp_without_shadow(sp_a) == _sp_without_shadow(sp_b)


def test_publish_hook_failure_is_counted_not_raised():
  """The field access and the call are inside one try: a hook that raises leaves publish() intact."""
  CP, CP_SP = H.make_cp(), H.make_cp_sp()

  def factory():
    pl = LongitudinalPlanner(CP, CP_SP)

    def boom(sm, p, msg):
      raise AttributeError("no such member ramShadow")
    pl.ram_shadow.update_and_fill = boom
    return pl
  planner, out = H.run_planner(factory, H.Scenario, N)
  assert planner.ram_shadow_publish_errors == N
  assert len(out) == N


SUBPROCESS_SCRIPT = r'''
import json, sys
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H
import cereal
from cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
has_field = "ramShadow" in [f for f in log.Event.new_message().init("longitudinalPlanSP").schema.fields.keys()]
CP, CP_SP = H.make_cp(), H.make_cp_sp()
planner, out = H.run_planner(lambda: LongitudinalPlanner(CP, CP_SP), H.Scenario, %d)
ok = 0
for lp, sp in out:
  with log.Event.from_bytes(sp) as ev:
    ok += str(ev.longitudinalPlanSP.longitudinalPlanSource) == "cruise" and ev.longitudinalPlanSP.vTarget > 1.0
print(json.dumps({"cereal": cereal.__file__, "has_ramShadow": has_field, "cycles": len(out), "ok": ok,
                  "shadow_constructed": planner.ram_shadow is not None,
                  "publish_errors": planner.ram_shadow_publish_errors}))
'''.replace("%d", str(N))


@pytest.mark.skipif(shutil.which("git") is None, reason="needs git to fetch the release schema")
def test_release_schema_without_ramshadow_subprocess(tmp_path):
  """New Python, old (release-mici) custom.capnp: publish must succeed every cycle and count the hook failures."""
  repo = H.REPO_ROOT
  old_schema = subprocess.run(["git", "-C", repo, "show", "6a17f75:cereal/custom.capnp"], capture_output=True, text=True)
  if old_schema.returncode != 0:
    pytest.skip("release-mici base commit not in this clone")
  cereal_copy = tmp_path / "cereal"
  shutil.copytree(os.path.join(repo, "cereal"), cereal_copy, symlinks=False,
                  ignore=shutil.ignore_patterns("gen", "__pycache__"))
  (cereal_copy / "custom.capnp").write_text(old_schema.stdout)
  env = dict(os.environ)
  # tmp_path first so `cereal` resolves to the copy; keep the parent's entries after it (a Windows checkout without
  # the openpilot/ symlink shim needs the repo's parent directory on the path for `openpilot` to resolve)
  inherited = [d for d in os.environ.get("PYTHONPATH", "").split(os.pathsep) if d]
  env["PYTHONPATH"] = os.pathsep.join([str(tmp_path), repo] + inherited)
  # cwd=tmp_path so that sys.path[0] ('' for -c) also resolves `cereal` to the copy, not to the repo root
  r = subprocess.run([sys.executable, "-c", SUBPROCESS_SCRIPT], capture_output=True, text=True, env=env, timeout=300,
                     cwd=str(tmp_path))
  assert r.returncode == 0, r.stderr[-3000:]
  res = json.loads(r.stdout.strip().splitlines()[-1])
  assert str(tmp_path) in res["cereal"], res            # the old schema really was loaded
  assert res["has_ramShadow"] is False, res
  assert res["cycles"] == N and res["ok"] == N, res      # plannerd kept publishing valid longitudinalPlanSP
  assert res["shadow_constructed"] is True, res          # construction is schema-independent
  assert res["publish_errors"] == N, res                 # every hook failure was caught and counted
