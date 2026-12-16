"""PQ always-on lateral capabilities.

Upstream: checked automatic gateway Sharan profile (safety words 8/9); unverified EPS modifications grant no capability.
StarPinguPilot: PQ stock-cruise always-on lateral (e.g. Audi TT Mk2), safety word PQ_AOL 1024 plus PQ option bits
(bus, HCA rates, camera lights), see safety/modes/volkswagen_pq_pingu_aol.h.
"""

from opendbc.car import structs
from opendbc.car.volkswagen.values import CAR, VolkswagenFlags, VolkswagenSafetyFlags
from opendbc.car.volkswagen.stock_aol import safety_config

WORDS = frozenset((8, 9))

# StarPinguPilot
AOL_WORD = int(VolkswagenSafetyFlags.PQ_AOL)
PQ_CARS = frozenset(car for car in CAR if car.config.flags & VolkswagenFlags.PQ)
KNOWN_FLAGS = int(VolkswagenFlags.PQ | VolkswagenFlags.PQ_CC_ONLY | VolkswagenFlags.NO_EXT_CAN | VolkswagenFlags.HAS_BSM)


def pingu_word_supported(param):
  return bool(param & AOL_WORD) and not param & VolkswagenSafetyFlags.LONG_CONTROL


def word_supported(param):
  return param in WORDS or pingu_word_supported(param)


def _pingu_qualified(cp, *, marked_only=False):
  if (cp is None or cp.brand != "volkswagen" or cp.carFingerprint not in PQ_CARS or
      cp.carFingerprint == CAR.VOLKSWAGEN_SHARAN_MK2 or
      cp.passive or cp.notCar or cp.dashcamOnly or cp.flags & ~KNOWN_FLAGS or
      cp.steerControlType != structs.CarParams.SteerControlType.torque or
      cp.openpilotLongitudinalControl or not cp.pcmCruise):
    return False
  safety = safety_config(cp)
  return (safety is not None and safety.safetyModel == structs.CarParams.SafetyModel.volkswagenPq and
          not safety.safetyParam & VolkswagenSafetyFlags.LONG_CONTROL and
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
