"""StarPinguPilot: Audi TT Mk2 steering (HCA / PLA) and cruise (Stock CC / ECU ACC / Full ACC) modes.

Both are latched at car start (openpilot/starpilot/car/volkswagen/pq_preferences.py calls configure before the car
interface is built), so the panda safety param, CarParams and the carcontroller always agree.
Design: openpilot/starpilot/car/volkswagen/TT_PLA_ACC_DESIGN.md
"""
from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen import hca_tuning
from opendbc.car.volkswagen.values import CAR, VolkswagenFlags, VolkswagenSafetyFlags

LONG_KEY = "VolkswagenPqLongMode"
LONG_STOCK_CC, LONG_ECU_ACC, LONG_FULL_ACC = 0, 1, 2
LONG_MODE_LABELS = ("Stock CC", "ECU ACC", "Full ACC")
DEFAULT_LONG_MODE = LONG_STOCK_CC

# PLA vehicle model for the TT (see memory/tt-angle-map): the panda's VM constants in
# safety/modes/volkswagen_pq_pla.h are computed from exactly these values, keep them in sync.
PLA_STEER_RATIO = 17.2
PLA_TIRE_STIFFNESS_SCALE = 0.73
PLA_STEER_ACTUATOR_DELAY = 0.1

# ECU ACC without ABS braking cannot hold a stop: hand back to the driver above walking pace
ECU_ACC_MIN_ENABLE_SPEED = 20 * CV.KPH_TO_MS
ECU_ACC_ENTRY_MARGIN = 0.5  # m/s, Volkswagen belowEngageSpeed in car_events.py


def ecu_acc_enabled(cp) -> bool:
  return (cp.brand == "volkswagen" and cp.carFingerprint == CAR.AUDI_TT_MK2 and
          bool(cp.flags & VolkswagenFlags.PQ_ECU_ACC) and cp.openpilotLongitudinalControl and not cp.pcmCruise)


def eligible(cp) -> bool:
  return (cp.brand == "volkswagen" and cp.carFingerprint == CAR.AUDI_TT_MK2 and bool(cp.flags & VolkswagenFlags.PQ) and
          bool(cp.flags & VolkswagenFlags.NO_EXT_CAN) and bool(cp.safetyConfigs) and
          cp.safetyConfigs[-1].safetyModel == structs.CarParams.SafetyModel.volkswagenPq)


def clip_long_mode(value) -> int:
  try:
    value = int(value)
  except (TypeError, ValueError):
    return DEFAULT_LONG_MODE
  return value if 0 <= value < len(LONG_MODE_LABELS) else DEFAULT_LONG_MODE


def pla_selected(steer_mode) -> bool:
  try:
    return int(steer_mode) == hca_tuning.STEER_MODE_PLA
  except (TypeError, ValueError):
    return False


def configure(cp, steer_mode, long_mode) -> None:
  """Apply the latched TT steering/cruise modes to CarParams and the PQ safety param. No-op for other cars."""
  if not eligible(cp):
    return
  safety = cp.safetyConfigs[-1]

  if pla_selected(steer_mode):
    cp.flags |= VolkswagenFlags.PQ_PLA.value
    safety.safetyParam |= VolkswagenSafetyFlags.PQ_PLA.value
    cp.steerControlType = structs.CarParams.SteerControlType.angle
    cp.steerRatio = PLA_STEER_RATIO
    cp.tireStiffnessFront *= PLA_TIRE_STIFFNESS_SCALE
    cp.tireStiffnessRear *= PLA_TIRE_STIFFNESS_SCALE
    cp.steerActuatorDelay = PLA_STEER_ACTUATOR_DELAY
    cp.steerAtStandstill = True

  long_mode = clip_long_mode(long_mode)
  if long_mode in (LONG_ECU_ACC, LONG_FULL_ACC):
    cp.flags |= VolkswagenFlags.PQ_ECU_ACC.value
    safety.safetyParam |= (VolkswagenSafetyFlags.LONG_CONTROL | VolkswagenSafetyFlags.PQ_ECU_ACC).value
    cp.openpilotLongitudinalControl = True
    cp.pcmCruise = False
    if long_mode == LONG_FULL_ACC:
      cp.flags |= VolkswagenFlags.PQ_FULL_ACC.value
      safety.safetyParam |= VolkswagenSafetyFlags.PQ_FULL_ACC.value
      cp.minEnableSpeed = -1.
      cp.autoResumeSng = True
    else:
      cp.minEnableSpeed = ECU_ACC_MIN_ENABLE_SPEED
      cp.autoResumeSng = False
