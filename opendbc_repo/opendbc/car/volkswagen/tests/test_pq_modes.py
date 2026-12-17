"""StarPinguPilot: Audi TT steering (HCA/PLA) and cruise (Stock CC / ECU ACC / Full ACC) mode latching."""
import pytest

from opendbc.car import structs
from opendbc.car.volkswagen import pq_modes
from opendbc.car.volkswagen.hca_tuning import DEFAULT_HCA_MODE, STEER_MODE_PLA
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, VolkswagenFlags, VolkswagenSafetyFlags

SAFETY_MODE_BITS = int(VolkswagenSafetyFlags.LONG_CONTROL | VolkswagenSafetyFlags.PQ_ECU_ACC |
                       VolkswagenSafetyFlags.PQ_FULL_ACC | VolkswagenSafetyFlags.PQ_PLA)
MODE_FLAGS = int(VolkswagenFlags.PQ_ECU_ACC | VolkswagenFlags.PQ_FULL_ACC | VolkswagenFlags.PQ_PLA)


def configured(candidate, steer_mode, long_mode):
  cp = CarInterface.get_non_essential_params(candidate)
  base = (cp.safetyConfigs[-1].safetyParam, int(cp.flags))
  pq_modes.configure(cp, steer_mode, long_mode)
  return cp, base


class TestPqModes:
  def test_defaults_change_nothing(self):
    cp, (param, flags) = configured(CAR.AUDI_TT_MK2, DEFAULT_HCA_MODE, pq_modes.DEFAULT_LONG_MODE)
    assert cp.safetyConfigs[-1].safetyParam == param
    assert int(cp.flags) == flags
    assert cp.steerControlType == structs.CarParams.SteerControlType.torque
    assert not cp.openpilotLongitudinalControl and cp.pcmCruise

  def test_pla(self):
    ref = CarInterface.get_non_essential_params(CAR.AUDI_TT_MK2)
    cp, _ = configured(CAR.AUDI_TT_MK2, STEER_MODE_PLA, pq_modes.LONG_STOCK_CC)
    assert cp.flags & VolkswagenFlags.PQ_PLA
    assert cp.safetyConfigs[-1].safetyParam & SAFETY_MODE_BITS == VolkswagenSafetyFlags.PQ_PLA
    assert cp.steerControlType == structs.CarParams.SteerControlType.angle
    assert cp.steerRatio == pytest.approx(pq_modes.PLA_STEER_RATIO)
    assert cp.tireStiffnessFront == pytest.approx(ref.tireStiffnessFront * pq_modes.PLA_TIRE_STIFFNESS_SCALE)
    assert cp.tireStiffnessRear == pytest.approx(ref.tireStiffnessRear * pq_modes.PLA_TIRE_STIFFNESS_SCALE)
    assert cp.steerAtStandstill
    assert cp.pcmCruise and not cp.openpilotLongitudinalControl

  @pytest.mark.parametrize("long_mode, full", [(pq_modes.LONG_ECU_ACC, False), (pq_modes.LONG_FULL_ACC, True)])
  def test_acc_modes(self, long_mode, full):
    cp, _ = configured(CAR.AUDI_TT_MK2, DEFAULT_HCA_MODE, long_mode)
    bits = cp.safetyConfigs[-1].safetyParam & SAFETY_MODE_BITS
    assert bits == (VolkswagenSafetyFlags.LONG_CONTROL | VolkswagenSafetyFlags.PQ_ECU_ACC |
                    (VolkswagenSafetyFlags.PQ_FULL_ACC if full else 0))
    assert cp.flags & VolkswagenFlags.PQ_ECU_ACC
    assert bool(cp.flags & VolkswagenFlags.PQ_FULL_ACC) == full
    assert cp.openpilotLongitudinalControl and not cp.pcmCruise
    assert cp.flags & VolkswagenFlags.PQ_CC_ONLY  # still no radar ACC
    if full:
      assert cp.minEnableSpeed == -1 and cp.autoResumeSng
    else:
      assert cp.minEnableSpeed == pytest.approx(pq_modes.ECU_ACC_MIN_ENABLE_SPEED) and not cp.autoResumeSng

  def test_pla_with_full_acc(self):
    cp, _ = configured(CAR.AUDI_TT_MK2, STEER_MODE_PLA, pq_modes.LONG_FULL_ACC)
    assert cp.safetyConfigs[-1].safetyParam & SAFETY_MODE_BITS == SAFETY_MODE_BITS
    assert int(cp.flags) & MODE_FLAGS == MODE_FLAGS

  @pytest.mark.parametrize("candidate", [CAR.VOLKSWAGEN_PASSAT_NMS, CAR.VOLKSWAGEN_GOLF_MK7])
  def test_other_cars_untouched(self, candidate):
    cp, (param, flags) = configured(candidate, STEER_MODE_PLA, pq_modes.LONG_FULL_ACC)
    assert cp.safetyConfigs[-1].safetyParam == param
    assert int(cp.flags) == flags
    assert cp.steerControlType == structs.CarParams.SteerControlType.torque

  @pytest.mark.parametrize("value", [None, "", "x", -1, 3, 99])
  def test_invalid_long_mode_is_stock(self, value):
    assert pq_modes.clip_long_mode(value) == pq_modes.LONG_STOCK_CC
    cp, (param, _) = configured(CAR.AUDI_TT_MK2, DEFAULT_HCA_MODE, value)
    assert cp.safetyConfigs[-1].safetyParam == param

  def test_safety_flags_disjoint(self):
    # the TT mode bits must not overlap the HCA rate fields (bits 3-8), LIGHT_TX or the AOL word
    used = 1 | 4 | (0x3F << 3) | int(VolkswagenSafetyFlags.PQ_LIGHT_TX) | int(VolkswagenSafetyFlags.PQ_AOL)
    tt = int(VolkswagenSafetyFlags.PQ_ECU_ACC | VolkswagenSafetyFlags.PQ_FULL_ACC | VolkswagenSafetyFlags.PQ_PLA)
    assert used & tt == 0
    assert tt < (1 << 16)
