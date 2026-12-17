"""StarPinguPilot: Volkswagen PQ HCA mode/rate and camera-light (lightd) preferences.

The HCA rates and the camera-light TX permission are latched into the panda safety param at car start, before the
car interface is built, so the panda enforces exactly what was selected. Lower HCA rates and the HCA mode can still be
changed live; they apply on the next engagement (see opendbc/car/volkswagen/carcontroller.py).
"""
from dataclasses import dataclass

from opendbc.car.volkswagen import fla, hca_tuning, pq_modes
from opendbc.car.volkswagen.values import VolkswagenFlags
from openpilot.starpilot.saved_source import read_saved

HCA_KEYS = ("VolkswagenHCAMode", "VolkswagenHCADeltaRateUp", "VolkswagenHCADeltaRateDown", "VolkswagenHCAZeroTorque")
LIGHTD_KEY = "VolkswagenLightdMode"
LONG_KEY = pq_modes.LONG_KEY
DEFAULTS = {LONG_KEY: pq_modes.DEFAULT_LONG_MODE, "VolkswagenHCAMode": hca_tuning.DEFAULT_HCA_MODE, "VolkswagenHCADeltaRateUp": 0,
            "VolkswagenHCADeltaRateDown": 0, "VolkswagenHCAZeroTorque": hca_tuning.DEFAULT_HCA_ZERO_TORQUE,
            LIGHTD_KEY: fla.LIGHTD_OFF}
READ_PERIOD_FRAMES = 100  # 1 s at the 100 Hz controller rate


def _read_int(params, key: str) -> int:
  try:
    raw, readable = read_saved(params, key, 8)
    return int(raw) if readable and raw not in (None, b"") else DEFAULTS[key]
  except (OSError, TypeError, ValueError):
    return DEFAULTS[key]


def _safe_mode(params) -> bool:
  try:
    raw, readable = read_saved(params, "SafeMode", 8)
    return not readable or raw not in (None, b"0")
  except (OSError, TypeError, ValueError):
    return True


def pq(cp) -> bool:
  return cp.brand == "volkswagen" and bool(cp.flags & VolkswagenFlags.PQ)


def lightd_mode(params) -> int:
  """Selected lightd mode, off in Safe Mode."""
  return fla.LIGHTD_OFF if _safe_mode(params) else _read_int(params, LIGHTD_KEY)


@dataclass(frozen=True)
class PqStartup:
  rate_up: int = 0    # HCA_DELTA_RATES index
  rate_down: int = 0
  lightd_mode: int = fla.LIGHTD_OFF
  steer_mode: int = hca_tuning.DEFAULT_HCA_MODE  # VolkswagenHCAMode, index 2 = PLA (TT)
  long_mode: int = pq_modes.DEFAULT_LONG_MODE

  @classmethod
  def read(cls, params):
    # The cruise mode must match the ECU flash (coded ACC has no cruise of its own), so Safe Mode keeps it.
    long_mode = pq_modes.clip_long_mode(_read_int(params, LONG_KEY))
    if _safe_mode(params):
      return cls(long_mode=long_mode)
    return cls(_read_int(params, "VolkswagenHCADeltaRateUp"), _read_int(params, "VolkswagenHCADeltaRateDown"),
               _read_int(params, LIGHTD_KEY), _read_int(params, "VolkswagenHCAMode"), long_mode)

  def prepare(self, cp) -> None:
    """Latch the selected HCA rates (and mFLA_1 TX on the TT bus) into the PQ panda safety param."""
    if not pq(cp) or not cp.safetyConfigs:
      return
    pq_modes.configure(cp, self.steer_mode, self.long_mode)  # TT steering (HCA/PLA) and cruise modes
    bits = hca_tuning.encode_pq_safety_param(self.rate_up, self.rate_down)
    if cp.flags & VolkswagenFlags.NO_EXT_CAN and self.lightd_mode >= fla.LIGHTD_LOW_BEAM:
      bits |= fla.PQ_LIGHT_TX
    cp.safetyConfigs[-1].safetyParam |= bits


class HcaPreference:
  """Live HCA mode/rate selection for the PQ carcontroller, re-read once a second."""
  def __init__(self, params):
    self.params = params
    self.frames = 0
    self.value = self._read()

  def _read(self) -> tuple[int, int, int, int]:
    if _safe_mode(self.params):
      return DEFAULTS["VolkswagenHCAMode"], 0, 0, hca_tuning.DEFAULT_HCA_ZERO_TORQUE
    return tuple(_read_int(self.params, key) for key in HCA_KEYS)

  def read(self) -> tuple[int, int, int, int]:
    if self.frames % READ_PERIOD_FRAMES == 0:
      self.value = self._read()
    self.frames += 1
    return self.value
