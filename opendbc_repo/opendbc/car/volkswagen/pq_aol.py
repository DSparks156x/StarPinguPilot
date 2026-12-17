"""PQ always-on lateral capabilities.

Upstream: checked automatic gateway Sharan profile (safety words 8/9); unverified EPS modifications grant no capability.
StarPinguPilot: PQ always-on lateral (e.g. Audi TT Mk2), safety word PQ_AOL 1024 plus PQ option bits
(bus, HCA rates, camera lights), see safety/modes/volkswagen_pq_pingu_aol.h. The Audi TT modes (pq_modes.py) qualify in
every combination: HCA or PLA (angle) steering x Stock CC, ECU ACC or Full ACC. Lateral (main switch) and openpilot
longitudinal (ECU ACC, Set/Resume) are separate axes.
"""

from opendbc.car import structs
from opendbc.car.volkswagen.values import CAR, VolkswagenFlags, VolkswagenSafetyFlags
from opendbc.car.volkswagen.stock_aol import safety_config

WORDS = frozenset((8, 9))

# StarPinguPilot
AOL_WORD = int(VolkswagenSafetyFlags.PQ_AOL)
PQ_CARS = frozenset(car for car in CAR if car.config.flags & VolkswagenFlags.PQ)
KNOWN_FLAGS = int(VolkswagenFlags.PQ | VolkswagenFlags.PQ_CC_ONLY | VolkswagenFlags.NO_EXT_CAN | VolkswagenFlags.HAS_BSM |
                  VolkswagenFlags.PQ_ECU_ACC | VolkswagenFlags.PQ_FULL_ACC | VolkswagenFlags.PQ_PLA)
TT_MODE_FLAGS = int(VolkswagenFlags.PQ_ECU_ACC | VolkswagenFlags.PQ_FULL_ACC | VolkswagenFlags.PQ_PLA)


def _long_bits_consistent(param):
  # openpilot long only as the TT ECU ACC (LONG_CONTROL | PQ_ECU_ACC), Full ACC only on top of it. Mirrors
  # vw_pq_aol_config_invalid / vw_pq_ecu_acc_config_invalid and volkswagen_pq_aol_param (pandad).
  long_control = bool(param & VolkswagenSafetyFlags.LONG_CONTROL)
  ecu_acc = bool(param & VolkswagenSafetyFlags.PQ_ECU_ACC)
  return long_control == ecu_acc and (ecu_acc or not param & VolkswagenSafetyFlags.PQ_FULL_ACC)


def pingu_word_supported(param):
  return bool(param & AOL_WORD) and _long_bits_consistent(param)


def word_supported(param):
  return param in WORDS or pingu_word_supported(param)


def _tt_modes_consistent(cp, param):
  """The Audi TT steering/cruise modes (pq_modes.configure): CarParams flags, safety bits and CP fields agree."""
  flags = int(cp.flags)
  pla = bool(flags & VolkswagenFlags.PQ_PLA)
  ecu_acc = bool(flags & VolkswagenFlags.PQ_ECU_ACC)
  full_acc = bool(flags & VolkswagenFlags.PQ_FULL_ACC)
  if flags & TT_MODE_FLAGS and cp.carFingerprint != CAR.AUDI_TT_MK2:
    return False
  steer = structs.CarParams.SteerControlType.angle if pla else structs.CarParams.SteerControlType.torque
  return (cp.steerControlType == steer and
          pla == bool(param & VolkswagenSafetyFlags.PQ_PLA) and
          ecu_acc == bool(param & VolkswagenSafetyFlags.PQ_ECU_ACC) and
          full_acc == bool(param & VolkswagenSafetyFlags.PQ_FULL_ACC) and
          (not full_acc or ecu_acc) and
          # Stock CC: stock cruise, no openpilot long. ECU ACC / Full ACC: openpilot long, the ECU has no cruise of its own
          bool(cp.openpilotLongitudinalControl) == ecu_acc and bool(cp.pcmCruise) != ecu_acc and
          bool(param & VolkswagenSafetyFlags.LONG_CONTROL) == ecu_acc)


def _pingu_qualified(cp, *, marked_only=False):
  if (cp is None or cp.brand != "volkswagen" or cp.carFingerprint not in PQ_CARS or
      cp.carFingerprint == CAR.VOLKSWAGEN_SHARAN_MK2 or
      cp.passive or cp.notCar or cp.dashcamOnly or cp.flags & ~KNOWN_FLAGS):
    return False
  safety = safety_config(cp)
  return (safety is not None and safety.safetyModel == structs.CarParams.SafetyModel.volkswagenPq and
          _tt_modes_consistent(cp, safety.safetyParam) and
          (cp.alternativeExperience == 32 and pingu_word_supported(safety.safetyParam) or
           not marked_only and cp.alternativeExperience == 0 and not safety.safetyParam & AOL_WORD))


def _sharan_qualified(cp, *, marked_only=False):
  safety = safety_config(cp)
  base = int(cp.openpilotLongitudinalControl)
  return bool(
    cp.brand == 'volkswagen'
    and cp.carFingerprint == CAR.VOLKSWAGEN_SHARAN_MK2
    and cp.flags & int(VolkswagenFlags.PQ)
    and not cp.flags & ~int(VolkswagenFlags.PQ | VolkswagenFlags.HAS_BSM)
    and not cp.passive
    and not cp.notCar
    and not cp.dashcamOnly
    and cp.minSteerSpeed >= 50 / 3.6
    and cp.steerControlType == structs.CarParams.SteerControlType.torque
    and cp.transmissionType == structs.CarParams.TransmissionType.automatic
    and cp.networkLocation == structs.CarParams.NetworkLocation.gateway
    and bool(cp.pcmCruise) != bool(cp.openpilotLongitudinalControl)
    and cp.alphaLongitudinalAvailable
    and safety is not None
    and safety.safetyModel == structs.CarParams.SafetyModel.volkswagenPq
    and (
      cp.alternativeExperience == 32 and safety.safetyParam == (8 | base) or not marked_only and cp.alternativeExperience == 0 and safety.safetyParam == base
    )
  )


def pingu_qualified(cp, *, marked_only=False):
  """StarPinguPilot: the stock-cruise PQ profile (StarPilot 6 main-switch conditions)."""
  try:
    return bool(_pingu_qualified(cp, marked_only=marked_only))
  except (AttributeError, TypeError, ValueError, OverflowError, IndexError):
    return False


def qualified(cp, *, marked_only=False):
  try:
    return bool(_sharan_qualified(cp, marked_only=marked_only) or _pingu_qualified(cp, marked_only=marked_only))
  except (AttributeError, TypeError, ValueError, OverflowError, IndexError):
    return False
