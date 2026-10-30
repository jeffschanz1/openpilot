"""
Pure-Python stand-ins for native modules, installed ONLY when the real import fails.

On a comma device (or any tree with a native build) every real module imports and nothing here
is used. On an x86 box holding the prebuilt aarch64 release tree, msgq, params_pyx, opendbc.can and
the acados MPC cannot load; these stubs let the planner's Python code path run for the
shadow-on/off equivalence test. The stubs do not reproduce IPC or the MPC; they return constants.
"""
import enum
import json
import os
import re
import sys
import tempfile
import types


def _try(modname: str) -> bool:
  try:
    __import__(modname)
    return True
  except Exception:
    return False


# ------------------------------------------------------------------------------------------ msgq
def _install_msgq():
  class _Dummy:
    def __init__(self, *a, **k):
      pass

    def __getattr__(self, name):
      return lambda *a, **k: None

  m = types.ModuleType("msgq")
  for name in ("Context", "Poller", "SubSocket", "PubSocket", "SocketEventHandle"):
    setattr(m, name, type(name, (_Dummy,), {}))

  class MultiplePublishersError(Exception):
    pass

  class IpcError(Exception):
    pass

  m.MultiplePublishersError = MultiplePublishersError
  m.IpcError = IpcError
  for fn in ("toggle_fake_events", "set_fake_prefix", "get_fake_prefix", "delete_fake_prefix", "wait_for_one_event",
             "fake_event_handle", "drain_sock_raw", "pub_sock", "sub_sock"):
    setattr(m, fn, lambda *a, **k: None)
  m.NO_TRAVERSAL_LIMIT = 2**64 - 1
  m.context = None
  sys.modules["msgq"] = m
  ipc = types.ModuleType("msgq.ipc_pyx")
  for k, v in vars(m).items():
    if not k.startswith("__"):
      setattr(ipc, k, v)
  sys.modules["msgq.ipc_pyx"] = ipc


# ------------------------------------------------------------------------------------------ params
def _install_params(repo_root: str):
  class ParamKeyFlag(enum.IntFlag):
    PERSISTENT = 0x02
    CLEAR_ON_MANAGER_START = 0x04
    CLEAR_ON_ONROAD_TRANSITION = 0x08
    CLEAR_ON_OFFROAD_TRANSITION = 0x10
    DONT_LOG = 0x20
    DEVELOPMENT_ONLY = 0x40
    CLEAR_ON_IGNITION_ON = 0x80
    BACKUP = 0x100
    ALL = 0xFFFFFFFF

  class ParamKeyType(enum.IntEnum):
    STRING = 0
    BOOL = 1
    INT = 2
    FLOAT = 3
    TIME = 4
    JSON = 5
    BYTES = 6

  class UnknownKeyName(Exception):
    pass

  # Parse the real key table so unknown keys behave exactly like on device.
  keys: dict[str, tuple[int, str | None]] = {}
  src = open(os.path.join(repo_root, "common", "params_keys.h")).read()
  for m in re.finditer(r'\{"(\w+)",\s*\{([^{}]*)\}\}', src):
    name, body = m.group(1), m.group(2)
    parts = [p.strip() for p in body.split(",")]
    typ = ParamKeyType.STRING
    default = None
    for p in parts:
      if p in ParamKeyType.__members__:
        typ = ParamKeyType[p]
      elif p.startswith('"'):
        default = p.strip('"')
    keys[name] = (int(typ), default)

  root = tempfile.mkdtemp(prefix="ram_shadow_params_")
  os.makedirs(os.path.join(root, "d"), exist_ok=True)

  def _cast(t, raw: bytes):
    if raw is None:
      return None
    return {
      ParamKeyType.STRING: lambda v: v.decode(),
      ParamKeyType.BOOL: lambda v: v == b"1",
      ParamKeyType.INT: int,
      ParamKeyType.FLOAT: float,
      ParamKeyType.TIME: lambda v: v.decode(),
      ParamKeyType.JSON: lambda v: json.loads(v),
      ParamKeyType.BYTES: lambda v: v,
    }[ParamKeyType(t)](raw)

  class Params:
    def __init__(self, d: str = ""):
      self.d = d or root

    def check_key(self, key):
      if key not in keys:
        raise UnknownKeyName(key)
      return key

    def get_param_path(self, key: str = ""):
      return os.path.join(self.d, "d", key) if key else os.path.join(self.d, "d")

    def _read(self, key):
      p = self.get_param_path(key)
      if not os.path.exists(p):
        return None
      with open(p, "rb") as f:
        return f.read()

    def get(self, key, block=False, return_default=False):
      self.check_key(key)
      t, default = keys[key]
      raw = self._read(key)
      if raw is None or raw == b"":
        return _cast(t, default.encode()) if (return_default and default is not None) else None
      try:
        return _cast(t, raw)
      except Exception:
        return _cast(t, default.encode()) if default is not None else None

    def get_bool(self, key, block=False):
      self.check_key(key)
      return self._read(key) == b"1"

    def put(self, key, dat, block=False):
      self.check_key(key)
      if isinstance(dat, bool):
        dat = b"1" if dat else b"0"
      elif isinstance(dat, (int, float)):
        dat = str(dat).encode()
      elif isinstance(dat, str):
        dat = dat.encode()
      elif isinstance(dat, (dict, list)):
        dat = json.dumps(dat).encode()
      with open(self.get_param_path(key), "wb") as f:
        f.write(dat)

    def put_bool(self, key, val, block=False):
      self.put(key, bool(val))

    def remove(self, key):
      self.check_key(key)
      try:
        os.remove(self.get_param_path(key))
      except FileNotFoundError:
        pass

    def all_keys(self):
      return list(keys)

    def get_default_value(self, key):
      return keys[key][1]

    def clear_all(self, flag=None):
      pass

  m = types.ModuleType("openpilot.common.params_pyx")
  m.Params, m.ParamKeyFlag, m.ParamKeyType, m.UnknownKeyName = Params, ParamKeyFlag, ParamKeyType, UnknownKeyName
  sys.modules["openpilot.common.params_pyx"] = m


# ------------------------------------------------------------------------------------------ opendbc.can
def _install_opendbc_can():
  class _Dummy:
    def __init__(self, *a, **k):
      self.vl = {}
      self.vl_all = {}

    def __getattr__(self, name):
      return lambda *a, **k: None

  for name in ("opendbc.can", "opendbc.can.parser", "opendbc.can.packer"):
    m = types.ModuleType(name)
    m.CANParser = type("CANParser", (_Dummy,), {})
    m.CANDefine = type("CANDefine", (_Dummy,), {})
    m.CANPacker = type("CANPacker", (_Dummy,), {})
    sys.modules[name] = m


# ------------------------------------------------------------------------------------------ acados MPC
def _install_long_mpc():
  import numpy as np
  from cereal import log
  from openpilot.selfdrive.modeld.constants import index_function

  N = 12
  MAX_T = 10.0
  T_IDXS = np.array([index_function(idx, max_val=MAX_T, max_idx=N) for idx in range(N + 1)])

  class LongitudinalMpc:
    def __init__(self, mode='acc', dt=0.05):
      self.mode = mode
      self.dt = dt
      self.v_solution = np.zeros(N + 1)
      self.a_solution = np.zeros(N + 1)
      self.j_solution = np.zeros(N)
      self.solve_time = 0.
      self.crash_cnt = 0
      self.source = log.LongitudinalPlan.LongitudinalPlanSource.cruise
      self.x0 = np.zeros(3)

    def set_weights(self, prev_accel_constraint=True, personality=0):
      pass

    def set_cur_state(self, v, a):
      self.x0 = np.array([0., v, a])

    def update(self, radarstate, v_cruise, x=None, v=None, a=None, j=None, personality=0):
      v0 = float(self.x0[1])
      # deterministic, input-dependent fake: coast toward min(v_cruise, lead) at 0.3 m/s2
      target = min(v_cruise, radarstate.leadOne.vLead if radarstate.leadOne.status else v_cruise)
      for i, t in enumerate(T_IDXS):
        vt = v0 + np.clip(target - v0, -0.3 * t, 0.3 * t)
        self.v_solution[i] = max(0., vt)
        self.a_solution[i] = np.clip(target - v0, -0.3, 0.3)
      self.source = log.LongitudinalPlan.LongitudinalPlanSource.lead0 if radarstate.leadOne.status else \
        log.LongitudinalPlan.LongitudinalPlanSource.cruise

  m = types.ModuleType("openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc")
  m.LongitudinalMpc = LongitudinalMpc
  m.T_IDXS = T_IDXS
  m.LongitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource
  m.N = N
  sys.modules["openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc"] = m


# ------------------------------------------------------------------------------- POSIX-only stdlib
def _install_posix_stdlib(installed: list[str]):
  """fcntl and termios exist on every Linux Python (device, CI) but not on Windows. The hardware layer imports
  them at module level, and the planner imports the hardware layer, so a Windows checkout needs placeholders
  to import the planner at all. Constants exist; any call raises, so nothing can silently pretend to work."""
  def _raise(*a, **k):
    raise OSError("POSIX-only module stubbed for a non-POSIX dev box; this call is not available here")

  if not _try("fcntl"):
    m = types.ModuleType("fcntl")
    for k, v in dict(LOCK_SH=1, LOCK_EX=2, LOCK_NB=4, LOCK_UN=8, F_GETFL=3, F_SETFL=4, F_GETFD=1, F_SETFD=2).items():
      setattr(m, k, v)
    for fn in ("fcntl", "ioctl", "flock", "lockf"):
      setattr(m, fn, _raise)
    sys.modules["fcntl"] = m
    installed.append("fcntl")
  if not _try("termios"):
    m = types.ModuleType("termios")
    for k, v in dict(TCSANOW=0, TCSADRAIN=1, TCSAFLUSH=2, TCIFLUSH=0, TCOFLUSH=1, TCIOFLUSH=2).items():
      setattr(m, k, v)
    for fn in ("tcgetattr", "tcsetattr", "tcflush", "tcdrain", "tcsendbreak"):
      setattr(m, fn, _raise)
    m.error = OSError
    sys.modules["termios"] = m
    installed.append("termios")


def _detach_swaglog_ipc_handler(installed: list[str]):
  """cloudlog ships records to logmessaged over a zmq ipc:// socket. On Windows the bundled libzmq has no ipc
  transport, so the first cloudlog call raises ZMQError out of the planner's own error path and the open socket
  can hang the interpreter at exit. On a non-POSIX box drop that handler; the stderr handler stays."""
  if os.name != "nt":
    return
  from openpilot.common import swaglog
  for h in list(swaglog.cloudlog.handlers):
    if isinstance(h, swaglog.UnixDomainSocketHandler):
      swaglog.cloudlog.removeHandler(h)
      installed.append("swaglog.UnixDomainSocketHandler(removed)")


def install_if_needed(repo_root: str) -> list[str]:
  """Install stubs for whatever fails to import. Returns the names installed (empty on device)."""
  installed: list[str] = []
  _install_posix_stdlib(installed)
  _detach_swaglog_ipc_handler(installed)
  if not _try("msgq"):
    _install_msgq()
    installed.append("msgq")
  if not _try("openpilot.common.params_pyx"):
    _install_params(repo_root)
    installed.append("openpilot.common.params_pyx")
  if not _try("opendbc.can"):
    _install_opendbc_can()
    installed.append("opendbc.can")
  if not _try("openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc"):
    _install_long_mpc()
    installed.append("long_mpc")
  return installed
