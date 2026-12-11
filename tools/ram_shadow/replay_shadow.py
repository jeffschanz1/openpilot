#!/usr/bin/env python3
"""
Offline replay of the Ram shadow over an rlog/qlog: runs the production RamShadowController on the
logged carState / radarState / modelV2 / selfdriveStateSP / longitudinalPlan(SP) stream and writes a
CSV of inputs and intended commands (one row per modelV2).

  python3 tools/ram_shadow/replay_shadow.py --force-platform -o out.csv ROUTE/0/rlog.bz2 ROUTE/1/rlog.bz2 ...

--force-platform runs the shadow on logs from any car (the gate normally requires RAM_1500_5TH_GEN).
On an x86 box with a prebuilt aarch64 tree the import stubs from the test package are used for Params.
Nothing here can send anything: it reads a file and writes a CSV.
"""
import argparse
import collections
import csv
import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO_ROOT)

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import stubs
STUBS = stubs.install_if_needed(REPO_ROOT)

from cereal import log, custom
from openpilot.tools.ram_shadow.shadow_csv import iter_events, flatten, COLUMNS, _enum
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.shadow import RamShadowController
from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow import constants as C

AssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
VisionState = custom.LongitudinalPlanSP.SmartCruiseControl.VisionState
MapState = custom.LongitudinalPlanSP.SmartCruiseControl.MapState
Source = custom.LongitudinalPlanSP.LongitudinalPlanSource


class _Obj:
  def __init__(self, **kw):
    self.__dict__.update(kw)


class PlannerView:
  """Read-only stand-in for the LongitudinalPlanner object, rebuilt from logged messages."""

  def __init__(self):
    self.source = Source.cruise
    self.output_v_target = C.V_CRUISE_UNSET * C.KPH_TO_MS
    self.output_a_target = 0.
    self.v_desired_trajectory = None
    self.mpc = _Obj(source=0)
    self.sla = _Obj(state=AssistState.disabled, is_enabled=False, output_v_target=C.V_CRUISE_UNSET * C.KPH_TO_MS)
    self.scc = _Obj(vision=_Obj(state=VisionState.disabled, output_v_target=C.V_CRUISE_UNSET * C.KPH_TO_MS,
                                current_lat_acc=0., max_pred_lat_acc=0.),
                    map=_Obj(state=MapState.disabled, output_v_target=C.V_CRUISE_UNSET * C.KPH_TO_MS))

  def from_plan(self, lp):
    self.v_desired_trajectory = list(lp.speeds)
    self.output_a_target = float(lp.aTarget)
    self.mpc.source = int(lp.longitudinalPlanSource.raw)

  def from_plan_sp(self, sp):
    self.source = sp.longitudinalPlanSource
    self.output_v_target = float(sp.vTarget)
    self.sla.state = sp.speedLimit.assist.state
    self.sla.is_enabled = bool(sp.speedLimit.assist.enabled)
    self.sla.output_v_target = float(sp.speedLimit.assist.vTarget)
    self.scc.vision.state = sp.smartCruiseControl.vision.state
    self.scc.vision.output_v_target = float(sp.smartCruiseControl.vision.vTarget)
    self.scc.vision.current_lat_acc = float(sp.smartCruiseControl.vision.currentLateralAccel)
    self.scc.vision.max_pred_lat_acc = float(sp.smartCruiseControl.vision.maxPredictedLateralAccel)
    self.scc.map.state = sp.smartCruiseControl.map.state
    self.scc.map.output_v_target = float(sp.smartCruiseControl.map.vTarget)


class ReplaySubMaster:
  SERVICES = ('carState', 'carControl', 'radarState', 'modelV2', 'selfdriveStateSP')

  def __init__(self):
    self.msgs = {}
    self.logMonoTime = {}
    for s in self.SERVICES:
      e = log.Event.new_message()
      e.init(s)
      self.msgs[s] = getattr(e.as_reader(), s)
      self.logMonoTime[s] = 0

  def __getitem__(self, s):
    return self.msgs[s]


def make_controller(force_platform: bool, fingerprint_override: str | None = None, cls=RamShadowController):
  """The controller the replay drives. kill_file='' ignores the device kill switch: replay is offline and should
  always compute. cls lets an offline tool (the constants sweep) substitute a recording subclass."""
  from cereal import car
  cp = car.CarParams.new_message()
  cp.carFingerprint = fingerprint_override or "UNKNOWN"
  cp_sp = custom.CarParamsSP.new_message()
  cp_sp.pcmCruiseSpeed = True
  # dasm=False: no DASM tap offline. The tap listens to the live `can` service, which a replay must never open; the
  # dasm* columns of a replay are therefore 0 (the device's own log has them)
  return cls(cp.as_reader(), cp_sp.as_reader(), force_platform=force_platform, kill_file="", dasm=False)


class _NoWriter:
  """Stands in for the CSV writer when the caller wants the controller run but no file (out_csv falsy)."""

  def writeheader(self):
    pass

  def writerow(self, row):
    pass


def replay(paths, force_platform: bool, out_csv: str, fingerprint_override: str | None = None, ctrl=None):
  ctrl = ctrl if ctrl is not None else make_controller(force_platform, fingerprint_override)
  sm = ReplaySubMaster()
  view = PlannerView()
  stats = collections.Counter()
  t0 = None
  n_rows = 0
  with (open(out_csv, "w", newline="") if out_csv else open(os.devnull, "w")) as f:
    w = csv.DictWriter(f, fieldnames=COLUMNS) if out_csv else _NoWriter()
    w.writeheader()
    for path in paths:
      for ev in iter_events(path, stats):
        which = ev.which()
        if which == "carParams":
          fp = ev.carParams.carFingerprint
          stats["fingerprint:" + fp] += 1
          if not force_platform and not fingerprint_override:
            ctrl.set_platform_ok(fp in C.RAM_PLATFORMS)
        elif which in sm.msgs:
          sm.msgs[which] = getattr(ev, which)
          sm.logMonoTime[which] = ev.logMonoTime
          if which == "modelV2":
            if t0 is None:
              t0 = ev.logMonoTime
            holder = custom.LongitudinalPlanSP.new_message()
            ctrl.update_and_fill(sm, view, holder.ramShadow)
            rs = holder.as_reader().ramShadow
            if out_csv:
              w.writerow(flatten(rs, ev.logMonoTime, t0))
            n_rows += 1
            stats["state:" + _enum(rs.state)] += 1
            if rs.intendedPress != "none":
              stats["press:" + _enum(rs.intendedPress)] += 1
            if rs.errorCount and stats["errors"] != rs.errorCount:
              stats["errors"] = rs.errorCount
        elif which == "longitudinalPlan":
          view.from_plan(ev.longitudinalPlan)
        elif which == "longitudinalPlanSP":
          view.from_plan_sp(ev.longitudinalPlanSP)
  stats["rows"] = n_rows
  stats["last_error"] = ctrl.last_error
  stats["stubs"] = ",".join(STUBS)
  return stats


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("logs", nargs="+", help="rlog/qlog files (.bz2, .zst or raw), in route order")
  ap.add_argument("-o", "--out", default="shadow_replay.csv")
  ap.add_argument("--force-platform", action="store_true", help="run even if the log is not from a Ram 1500")
  ap.add_argument("--fingerprint", default=None, help="pretend this carFingerprint (e.g. RAM_1500_5TH_GEN)")
  args = ap.parse_args()
  stats = replay(args.logs, args.force_platform, args.out, args.fingerprint)
  for k in sorted(stats):
    print(f"{k}: {stats[k]}")
  print(f"wrote {args.out}")


if __name__ == "__main__":
  main()
