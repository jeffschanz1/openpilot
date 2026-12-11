"""
Regression (review finding 4): hostile inputs (NaN, inf, 1e30, negative, empty lists, odd list lengths,
random button masks, clocks that stall, repeat or run backwards) must never produce an exception inside the
shadow, let alone escape it, and the filled message must always serialize. Adapted from the reviewer's fuzz.
"""
import random

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.ram_shadow.tests import planner_harness as H  # installs stubs
from cereal import log, car
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

BAD = [float('nan'), float('inf'), float('-inf'), 1e30, -1e30, 3.5e38, -1.0, 0.0, 1e-30]
BTN_TYPES = list(car.CarState.ButtonEvent.Type.schema.enumerants.values())


def _rv(rnd, normal):
  if rnd.random() < 0.15:
    return rnd.choice(BAD)
  return normal * rnd.uniform(0.0, 2.0)


def _fuzz(seed: int, n: int):
  rnd = random.Random(seed)
  CP, CP_SP = H.make_cp(), H.make_cp_sp(pcm_cruise_speed=rnd.random() < 0.5)
  planner = LongitudinalPlanner(CP, CP_SP)
  planner.ram_shadow.kill_file = ""          # ignore any device kill file
  scen = H.Scenario()
  sm = H.FakeSubMaster()
  mono, msgs = scen.step(100)
  for s, e in msgs.items():
    sm.set(s, e, mono)
  planner.update(sm)

  escaped = 0
  mono = 10**12
  for _ in range(n):
    r = rnd.random()
    mono += int(0.05e9) if r < 0.8 else rnd.choice([0, -int(0.2e9), int(0.4e9), int(5e9), int(1e3)])
    mono = max(mono, 0)
    cs = H._event('carState', mono)
    CS = cs.carState
    CS.vEgo = _rv(rnd, 25.)
    CS.aEgo = _rv(rnd, 1.)
    CS.vCruise = rnd.choice([_rv(rnd, 110.), 255., 0.])
    CS.vCruiseCluster = _rv(rnd, 110.)
    CS.standstill = rnd.random() < 0.05
    CS.gasPressed = rnd.random() < 0.05
    CS.brakePressed = rnd.random() < 0.02
    CS.leftBlinker = rnd.random() < 0.1
    CS.rightBlinker = rnd.random() < 0.1
    CS.cruiseState.enabled = rnd.random() < 0.95
    CS.cruiseState.available = True
    CS.cruiseState.speed = _rv(rnd, 30.)
    CS.cruiseState.speedCluster = rnd.choice([_rv(rnd, 30.), 0.])
    CS.gearShifter = rnd.choice(['drive', 'park', 'reverse', 'unknown'])
    be = CS.init('buttonEvents', rnd.choice([0, 0, 0, 1, 2, 5]))
    for b in be:
      b.type = rnd.choice(BTN_TYPES)
      b.pressed = rnd.random() < 0.5
    rs = H._event('radarState', mono)
    for L in (rs.radarState.leadOne, rs.radarState.leadTwo):
      L.status = rnd.random() < 0.8
      L.dRel = _rv(rnd, 40.)
      L.vRel = _rv(rnd, 3.) - 3
      L.vLead = _rv(rnd, 25.)
      L.aLeadK = _rv(rnd, 1.) - 1
      L.aLeadTau = _rv(rnd, 1.)
      L.modelProb = _rv(rnd, 0.6)
    md = H._event('modelV2', mono)
    M = md.modelV2
    M.velocity.x = [_rv(rnd, 25.) for _ in range(rnd.choice([0, 33, 33, 33, 5]))]
    leads = M.init('leadsV3', rnd.choice([0, 1, 3]))
    for L in leads:
      L.prob = _rv(rnd, 0.6)
      k = rnd.choice([0, 1, 2, 3, 6])
      L.x = [_rv(rnd, 40.) for _ in range(k)]
      L.v = [_rv(rnd, 25.) for _ in range(rnd.choice([k, 0, 6]))]
      L.a = [_rv(rnd, 1.) for _ in range(rnd.choice([k, 0, 6]))]
      L.xStd = [_rv(rnd, 1.) for _ in range(rnd.choice([0, 6]))]
      L.vStd = [_rv(rnd, 1.) for _ in range(rnd.choice([0, 6]))]
    sssp = H._event('selfdriveStateSP', mono)
    sssp.selfdriveStateSP.buttonsPressed = rnd.choice([0, 0, 0, 1 << 3, 1 << 4, 1 << 5, rnd.getrandbits(16)])
    sssp.selfdriveStateSP.buttonsReleaseToggle = rnd.getrandbits(16) if rnd.random() < 0.1 else 0
    for s, e in (('carState', cs), ('radarState', rs), ('modelV2', md), ('selfdriveStateSP', sssp)):
      sm.set(s, e, mono)
    planner.output_v_target = _rv(rnd, 30.)
    planner.output_a_target = _rv(rnd, 1.)
    ev = log.Event.new_message()
    ev.init('longitudinalPlanSP')
    msg = ev.longitudinalPlanSP.ramShadow
    try:
      planner.ram_shadow.update_and_fill(sm, planner, msg)
    except BaseException:
      escaped += 1
    ev.to_bytes()   # the filled message must always serialize
  return escaped, planner.ram_shadow.error_count, planner.ram_shadow.last_error


@pytest.mark.parametrize("seed", [0, 7, 1234])
def test_hostile_inputs_never_raise(seed):
  escaped, errors, last = _fuzz(seed, 3000)
  assert escaped == 0
  assert errors == 0, last
