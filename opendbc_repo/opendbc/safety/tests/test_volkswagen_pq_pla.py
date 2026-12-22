#!/usr/bin/env python3
# StarPinguPilot: Audi TT Mk2 PLA angle steering (PLA_1 0x3D4), safety/modes/volkswagen_pq_pla.h
# Design: openpilot/starpilot/car/volkswagen/TT_PLA_ACC_DESIGN.md section 2.2
import math
import re
import unittest
from pathlib import Path

import numpy as np

from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
from opendbc.car.volkswagen import pq_pla
from opendbc.car.volkswagen.values import VolkswagenSafetyFlags
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import MAX_SAMPLE_VALS
from opendbc.safety.tests.test_volkswagen_pq import MSG_HCA_1, MSG_GRA_NEU, MSG_LDW_1

MSG_PLA_1 = 0x3D4
MSG_LW_1 = 0x0C2

DEG_TO_CAN = 1 / 0.04375
SEED_TOL = 34
INACTIVE_TOL = 34
MAX_DELTA = 275
MAX_DDELTA = 28
MAX_ANGLE = 13714
WINDOW_BP = [0., 5., 10., 20., 30.]
WINDOW_DEG = [90., 60., 36., 24., 18.]
FRAME_US = 20000  # PLA_1 at 50 Hz

HEADER = Path(__file__).resolve().parents[1] / "modes" / "volkswagen_pq_pla.h"


def lw1_crc(msg):
  addr, dat, bus = msg
  d = bytearray(dat)
  d[7] = ~(d[0] + d[1] + d[2] + d[3] + d[5]) & 0xFF
  return addr, bytes(d), bus


def window_units(speed):
  return int(np.float32(np.interp(speed, WINDOW_BP, WINDOW_DEG)) * np.float32(DEG_TO_CAN))


class TestVolkswagenPqPlaSafety(common.CarSafetyTest, common.VehicleSpeedSafetyTest):
  BUS = 1
  DBC = "vw_pq"
  SAFETY_MODEL = CarParams.SafetyModel.volkswagenPq
  SAFETY_PARAM = VolkswagenSafetyFlags.PQ_NO_EXT_CAN.value | VolkswagenSafetyFlags.PQ_PLA.value
  TX_MSGS = [[MSG_HCA_1, 1], [MSG_GRA_NEU, 1], [MSG_LDW_1, 1], [MSG_PLA_1, 1]]
  FWD_BLACKLISTED_ADDRS: dict[int, list[int]] = {}
  RELAY_MALFUNCTION_ADDRS = {1: (MSG_HCA_1, MSG_LDW_1, MSG_PLA_1)}

  cruise_engaged = False

  def setUp(self):
    super().setUp()
    self.lw1_counter = 0
    self.timer = 0
    self.safety.set_timer(0)

  # ---- car messages (bus 1, stock cruise) ----
  def _speed_msg(self, speed):
    return self.packer.make_can_msg_safety("Bremse_1", self.BUS, {"BR1_Rad_kmh": speed * 3.6})

  def _user_brake_msg(self, brake):
    return self._motor_2_msg(brake_pressed=brake, cruise_engaged=self.safety.get_controls_allowed())

  def _pcm_status_msg(self, enable):
    self.__class__.cruise_engaged = enable
    return self._motor_2_msg(cruise_engaged=enable)

  def _motor_2_msg(self, brake_pressed=False, cruise_engaged=False):
    return self.packer.make_can_msg_safety("Motor_2", self.BUS, {"MO2_BLS": brake_pressed, "MO2_Sta_GRA": cruise_engaged})

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("Motor_3", self.BUS, {"MO3_Pedalwert": gas})

  def _torque_driver_msg(self, torque):
    return self.packer.make_can_msg_safety("Lenkhilfe_3", self.BUS, {"LH3_LM": abs(torque), "LH3_LMSign": torque < 0})

  def _hca_msg(self, torque, hca_status):
    values = {"LM_Offset": abs(torque), "LM_OffSign": torque < 0, "HCA_Status": hca_status, "Vib_Freq": 16}
    return self.packer.make_can_msg_safety("HCA_1", self.BUS, values)

  # ---- PLA ----
  def _lw1_msg(self, units, status=0, ident=0x80, kl30=0, counter=None, crc=lw1_crc):
    if counter is None:
      counter = self.lw1_counter
      self.lw1_counter = (self.lw1_counter + 1) % 16
    values = {"LW1_LRW": abs(units) / DEG_TO_CAN, "LW1_LRW_Sign": units < 0, "LW1_Status": status, "LW1_ID": ident,
              "LW1_Sta_KL30": kl30, "LW1_Zaehler": counter}
    return self.packer.make_can_msg_safety("Lenkwinkel_1", self.BUS, values, fix_checksum=crc)

  def _angle_meas_msg(self, angle_deg):
    return self._lw1_msg(round(angle_deg * DEG_TO_CAN))

  def _pla_msg(self, cmd, units, **extra):
    values = {"PL1_Status_EPS": cmd, "PL1_ArcAngleReq": abs(units) / DEG_TO_CAN, "PL1_AngleReqSign": units < 0, **extra}
    return self.packer.make_can_msg_safety("PLA_1", self.BUS, values)

  def _set_meas(self, units, **kwargs):
    for _ in range(MAX_SAMPLE_VALS):
      self.assertTrue(self._rx(self._lw1_msg(units, **kwargs)))

  def _set_speed(self, speed):
    for _ in range(MAX_SAMPLE_VALS):
      self._rx(self._speed_msg(speed))

  def _set_driver_torque(self, torque):
    for _ in range(MAX_SAMPLE_VALS):
      self._rx(self._torque_driver_msg(torque))

  def _advance(self, us=FRAME_US):
    self.timer += us
    self.safety.set_timer(self.timer)

  def _frame(self, cmd, units, meas=None, **extra):
    """One 20 ms PLA_1 frame: time passes, two fresh LW_1 frames (meas, default = units), then the PLA_1 tx result."""
    self._advance()
    m = units if meas is None else meas
    self._rx(self._lw1_msg(m))
    self._rx(self._lw1_msg(m))
    return self._tx(self._pla_msg(cmd, units, **extra))

  def _engage(self, units=0):
    """Measured = units, controls allowed, ladder 8 -> 4 -> 6 (seed)."""
    self.safety.set_controls_allowed(True)
    self._set_meas(units)
    self.assertTrue(self._frame(8, units))
    self.assertTrue(self._frame(4, units))
    self.assertTrue(self._frame(6, units))

  # ---- measurements ----
  def test_steering_angle_measurements(self):
    self._common_measurement_test(self._angle_meas_msg, -300, 300, DEG_TO_CAN,
                                  self.safety.get_angle_meas_min, self.safety.get_angle_meas_max)

  def test_angle_sign_and_magnitude(self):
    for units in (0, 1, -1, 32767, -32767, 2286, -2286):
      self._reset_safety_hooks()
      self._set_meas(units)
      self.assertEqual(self.safety.get_angle_meas_min(), units)
      self.assertEqual(self.safety.get_angle_meas_max(), units)
    # sign bit with zero magnitude is zero
    self._reset_safety_hooks()
    self._rx(self.packer.make_can_msg_safety("Lenkwinkel_1", self.BUS, {"LW1_LRW_Sign": 1, "LW1_ID": 0x80}, fix_checksum=lw1_crc))
    self.assertEqual(self.safety.get_angle_meas_min(), 0)

  def test_rx_checks_include_lw1(self):
    # Lenkhilfe_3, Bremse_1, Motor_2, Motor_3, Motor_5, GRA_Neu + Lenkwinkel_1
    self.assertEqual(self.safety.get_rx_checks_len(), 7)

  def test_lw1_counter(self):
    self.safety.set_controls_allowed(True)
    for _ in range(10):
      self._rx(self._lw1_msg(0, counter=3))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.safety_config_valid())

  def test_lw1_crc(self):
    # K-matrix: LW1_CRC = one's complement of the 8 bit sum of bytes 0-3 and 5 (checked against TT logs)
    self.assertEqual(lw1_crc((0xC2, bytes.fromhex("aa80000080a0c800"), 1))[1][7], 0x35)
    self.assertEqual(lw1_crc((0xC2, bytes.fromhex("0080000080605800"), 1))[1][7], 0x1F)
    self.assertTrue(self._rx(self._lw1_msg(100)))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._rx(self._lw1_msg(100, crc=None)))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_lw1_id_calibrated_bit(self):
    self._engage(0)
    self._set_meas(0, ident=0xC3)  # any ID with bit 7 set is calibrated
    self.assertTrue(self._tx(self._pla_msg(6, 0)))

  # ---- mode separation ----
  def test_pla_1_never_without_pla_flag(self):
    for param in (VolkswagenSafetyFlags.PQ_NO_EXT_CAN.value, 0):
      self.safety.set_safety_hooks(CarParams.SafetyModel.volkswagenPq, param)
      self.safety.set_controls_allowed(True)
      for bus in (0, 1, 2):
        for cmd in (9, 8, 4, 6):
          msg = self.packer.make_can_msg_safety("PLA_1", bus, {"PL1_Status_EPS": cmd})
          self.assertFalse(self._tx(msg), (param, bus, cmd))

  def test_hca_idle_only(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._hca_msg(0, 3)))
      for status in range(16):
        self.assertEqual(self._tx(self._hca_msg(0, status)), status not in (5, 7), status)
      for torque in (1, -1, 5, -5, 50):
        self.assertFalse(self._tx(self._hca_msg(torque, 3)))
        self.assertFalse(self._tx(self._hca_msg(torque, 5)))

  # ---- command set ----
  def test_command_set(self):
    for controls_allowed in (False, True):
      for cmd in range(16):
        self._reset_safety_hooks()
        self.safety.set_controls_allowed(controls_allowed)
        self._set_meas(100)
        should_tx = cmd in (8, 9) or (controls_allowed and cmd in (4, 6))
        self.assertEqual(should_tx, self._frame(cmd, 100), (controls_allowed, cmd))

  def test_reserved_fields_zero(self):
    self._engage(0)
    for extra in ({"PL1_Stat_PLA_ESP": 1}, {"PL1_Bremsmoment": 4}, {"PL1_Bremsmoment": 32760}, {"PL1_void": 1}):
      for cmd in (9, 8, 4, 6):
        self.assertFalse(self._frame(cmd, 0, **extra), (cmd, extra))
    self.assertTrue(self._frame(6, 0))

  # ---- inactive frames ----
  def test_inactive_frames_carry_measured(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for meas in (-5000, -20, -1, 0, 1, 20, 5000):
        for cmd in (8, 9):
          for offset in (-INACTIVE_TOL - 1, -INACTIVE_TOL, 0, INACTIVE_TOL, INACTIVE_TOL + 1):
            self._set_meas(meas)
            self.assertEqual(abs(offset) <= INACTIVE_TOL, self._frame(cmd, meas + offset, meas=meas), (cmd, meas, offset))

  def test_inactive_spans_recent_samples(self):
    # a wheel turned fast by the driver: any angle within the last 6 LW_1 samples (+ tolerance) ends the move
    self._engage(0)
    for i in range(MAX_SAMPLE_VALS):
      self._rx(self._lw1_msg(i * 200))
    self.assertTrue(self._tx(self._pla_msg(8, 0)))
    self.assertTrue(self._tx(self._pla_msg(8, 1000)))
    self.assertTrue(self._tx(self._pla_msg(8, 1000 + INACTIVE_TOL)))
    self.assertFalse(self._tx(self._pla_msg(8, 1000 + INACTIVE_TOL + 1)))
    self.assertFalse(self._tx(self._pla_msg(8, -INACTIVE_TOL - 1)))

  def test_end_move_never_blocked(self):
    # CMD 8 at the measured angle passes whatever else is wrong: controls lost, driver torque, stale or invalid angle
    self._engage(0)
    self._set_driver_torque(500)
    self.safety.set_controls_allowed(False)
    self._set_meas(300, status=3)
    self._advance(10 * FRAME_US)
    for cmd in (8, 9):
      self.assertTrue(self._tx(self._pla_msg(cmd, 300)))

  # ---- seeding ----
  def test_seed(self):
    for meas in (-3000, -10, 0, 10, 3000):
      for offset in (-SEED_TOL - 1, -SEED_TOL, 0, SEED_TOL, SEED_TOL + 1):
        ok = abs(offset) <= SEED_TOL
        self._reset_safety_hooks()
        self.safety.set_controls_allowed(True)
        self._set_meas(meas)
        self.assertTrue(self._frame(8, meas))
        self.assertEqual(ok, self._frame(4, meas + offset, meas=meas), ("cmd 4", meas, offset))
        self.assertEqual(ok, self._frame(6, meas + offset, meas=meas), ("first cmd 6", meas, offset))

  def test_seed_after_every_non_6(self):
    self._engage(0)
    self.assertTrue(self._frame(6, 5, meas=0))
    self.assertTrue(self._frame(8, 0))
    # back to 6: a seed again, the move does not continue from the old request
    self.assertFalse(self._frame(6, 2 * SEED_TOL, meas=0))
    self.assertTrue(self._frame(6, SEED_TOL, meas=0))

  def test_preactive_needs_controls(self):
    self._set_meas(0)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._frame(4, 0))
    self.assertFalse(self._frame(6, 0))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._frame(4, 0))
    self.assertTrue(self._frame(6, 0))

  # ---- active limits ----
  def _ramp(self, start, deltas):
    """From a seed at `start` (at rest), apply the per-frame deltas with perfect tracking; returns the last request."""
    self._engage(start)
    req = start
    for d in deltas:
      req += d
      self.assertTrue(self._frame(6, req), (req, d))
    return req

  def test_accel_limit(self):
    for sign in (1, -1):
      # from rest
      self._reset_safety_hooks()
      self._engage(0)
      self.assertFalse(self._frame(6, sign * (MAX_DDELTA + 1), meas=0))
      self.assertTrue(self._frame(6, sign * MAX_DDELTA, meas=0))
      # at speed v the next delta is v +/- MAX_DDELTA
      self._reset_safety_hooks()
      req = self._ramp(0, [sign * MAX_DDELTA * i for i in range(1, 6)])
      v = sign * MAX_DDELTA * 5
      self.assertFalse(self._frame(6, req + v + sign * (MAX_DDELTA + 1)))
      self.assertFalse(self._frame(6, req + v - sign * (MAX_DDELTA + 1)))
      self.assertTrue(self._frame(6, req + v + sign * MAX_DDELTA))

  def test_rate_limit(self):
    for sign in (1, -1):
      self._reset_safety_hooks()
      deltas = [sign * min(MAX_DDELTA * i, MAX_DELTA) for i in range(1, 10)]
      self.assertEqual(abs(deltas[-1]), 252)
      req = self._ramp(0, deltas)
      self.assertTrue(self._frame(6, req + sign * MAX_DELTA))
      req += sign * MAX_DELTA
      self.assertFalse(self._frame(6, req + sign * (MAX_DELTA + 1)))
      self.assertTrue(self._frame(6, req + sign * MAX_DELTA))

  def test_sign_flip_across_zero(self):
    # a continuous request through zero is not a discontinuity
    req = self._ramp(-3 * MAX_DDELTA, [MAX_DDELTA] * 6)
    self.assertEqual(req, 3 * MAX_DDELTA)
    self._reset_safety_hooks()
    half = 5 * MAX_DDELTA // 2
    req = self._ramp(half, [-MAX_DDELTA, -2 * MAX_DDELTA, -2 * MAX_DDELTA])
    self.assertEqual(req, half - 5 * MAX_DDELTA)

  def test_window(self):
    for speed in (0., 2.5, 5., 7.5, 10., 15., 20., 25., 30., 40.):
      w = window_units(speed)
      for offset in (w, w + 1, -w, -w - 1):
        self._reset_safety_hooks()
        self._set_speed(speed)
        self._engage(0)
        self.assertTrue(self._frame(6, 0))  # at rest
        # the wheel is pushed away from a constant request
        self.assertEqual(abs(offset) <= w, self._frame(6, 0, meas=-offset), (speed, offset))

  def test_window_uses_highest_recent_speed(self):
    self._engage(0)
    for s in (0., 0., 0., 0., 0., 30.):
      self._rx(self._speed_msg(s))
    self.assertFalse(self._frame(6, 0, meas=-(window_units(30.) + 1)))

  def test_driver_torque(self):
    for torque in (0, 100, 300, 301, 500, -300, -301):
      self._reset_safety_hooks()
      self._engage(0)
      self._set_driver_torque(torque)
      self.assertEqual(abs(torque) <= 300, self._frame(6, 0), torque)
      self.assertTrue(self._frame(8, 0))  # always able to end the move

  def test_max_angle(self):
    for meas in (MAX_ANGLE, MAX_ANGLE + 1, -MAX_ANGLE, -MAX_ANGLE - 1):
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(True)
      self._set_meas(meas)
      self.assertTrue(self._frame(8, meas))
      self.assertEqual(abs(meas) <= MAX_ANGLE, self._frame(6, meas), meas)

  def test_vm_jerk_limit_at_speed(self):
    # at 35 m/s the TT PLA lateral jerk limit (5.0 + road roll) is tighter than the absolute accel limit
    speed = 35.
    fudged = speed - 1.
    params = {"slip_factor": -0.0009309753713770485, "steer_ratio": 17.2, "wheelbase": 2.468}
    cf = 1. / (1. - params["slip_factor"] * fudged ** 2) / params["wheelbase"]
    rate = (5.0 + 9.81 * 0.06) / fudged ** 2 * params["steer_ratio"] / cf * 180 / math.pi
    max_delta = int(rate / 50 * DEG_TO_CAN + 1)
    self.assertLess(max_delta, MAX_DDELTA)
    self._set_speed(speed)
    self._engage(0)
    self.assertFalse(self._frame(6, max_delta + 1, meas=0))
    self.assertTrue(self._frame(6, max_delta, meas=0))

  def test_vm_lateral_accel_limit_at_speed(self):
    speed = 30.
    fudged = speed - 1.
    cf = 1. / (1. + 0.0009309753713770485 * fudged ** 2) / 2.468
    max_angle = int((4.0 + 9.81 * 0.06) / fudged ** 2 * 17.2 / cf * 180 / math.pi * DEG_TO_CAN + 1)
    for meas, ok in ((max_angle - 2, True), (max_angle + 3, False), (-max_angle + 2, True), (-max_angle - 3, False)):
      self._reset_safety_hooks()
      self._set_speed(speed)
      self.safety.set_controls_allowed(True)
      self._set_meas(meas)
      self.assertTrue(self._frame(8, meas))
      self.assertEqual(ok, self._frame(6, meas), meas)

  def test_rt_limit(self):
    self._engage(0)
    self.safety.set_timer(self.timer)
    allowed = 0
    for _ in range(30):
      self._rx(self._lw1_msg(0))
      allowed += self._tx(self._pla_msg(6, 0))
    self.assertLess(allowed, 30)
    self.assertLessEqual(allowed, int(50 * 0.25 * 1.2 + 1) + 1)

  # ---- angle sensor ----
  def test_invalid_angle_blocks_steering(self):
    for kwargs in ({"status": 1}, {"status": 2}, {"status": 3}, {"ident": 0}, {"ident": 0x7F}, {"kl30": 1}):
      self._reset_safety_hooks()
      self._engage(0)
      self._set_meas(0, **kwargs)
      self.assertFalse(self._tx(self._pla_msg(6, 0)), kwargs)
      self.assertFalse(self._tx(self._pla_msg(4, 0)), kwargs)
      self.assertTrue(self._tx(self._pla_msg(8, 0)), kwargs)
      self._set_meas(0)
      self.assertTrue(self._tx(self._pla_msg(6, 0)), kwargs)

  def test_stale_angle_blocks_steering(self):
    self._engage(0)
    self._advance(50000)
    self.assertTrue(self._tx(self._pla_msg(6, 0)))
    self._advance(1)
    self.assertFalse(self._tx(self._pla_msg(6, 0)))
    self.assertFalse(self._tx(self._pla_msg(4, 0)))
    self.assertTrue(self._tx(self._pla_msg(8, 0)))
    self._rx(self._lw1_msg(0))
    self.assertTrue(self._tx(self._pla_msg(6, SEED_TOL)))

  # ---- what the EPS holds ----
  def test_controls_lost_mid_move(self):
    req = self._ramp(0, [10, 20, 30])
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._frame(6, req + 30))
    self.assertFalse(self._frame(4, req))
    self.assertTrue(self._frame(8, req))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._frame(6, req + SEED_TOL + 1, meas=req))
    self.assertTrue(self._frame(6, req, meas=req))

  def test_blocked_frame_keeps_reference(self):
    # the EPS keeps the last allowed request; later frames are limited against it, not re-seeded to the wheel
    self._engage(0)
    self.assertTrue(self._frame(6, 0, meas=0))
    self.assertFalse(self._frame(6, 300, meas=0))
    self.assertTrue(self._frame(6, MAX_DDELTA, meas=0))
    # the driver moved the wheel 20 deg: jumping the request to the wheel would be a 20 deg step on the EPS
    self.assertFalse(self._frame(6, 457, meas=457))
    self.assertFalse(self._frame(6, 457, meas=457))
    self.assertTrue(self._frame(8, 457, meas=457))
    self.assertTrue(self._frame(6, 457, meas=457))

  def test_desired_angle_last_tracks_allowed(self):
    req = self._ramp(0, [10, 20])
    self.assertEqual(self.safety.get_desired_angle_last(), req)
    self.assertFalse(self._frame(6, req + 500, meas=req))
    self.assertEqual(self.safety.get_desired_angle_last(), req)

  # ---- constants shared with openpilot ----
  def test_vehicle_model_matches_openpilot(self):
    cp = pq_pla.get_pla_safety_cp()
    text = HEADER.read_text()
    slip = float(re.search(r"\.slip_factor = (-?[0-9.e-]+)", text).group(1))
    ratio = float(re.search(r"\.steer_ratio = ([0-9.]+)", text).group(1))
    wheelbase = float(re.search(r"\.wheelbase = ([0-9.]+)", text).group(1))
    self.assertAlmostEqual(slip, calc_slip_factor(VehicleModel(cp)), places=12)
    self.assertAlmostEqual(ratio, cp.steerRatio, places=5)
    self.assertAlmostEqual(wheelbase, cp.wheelbase, places=5)

  def test_constants_match_openpilot(self):
    text = HEADER.read_text()
    for name, value in (("SEED_TOL", SEED_TOL), ("INACTIVE_TOL", INACTIVE_TOL), ("MAX_DELTA", MAX_DELTA),
                        ("MAX_DDELTA", MAX_DDELTA), ("MAX_ANGLE", MAX_ANGLE)):
      self.assertEqual(int(re.search(rf"#define VW_PQ_PLA_{name}\s+(\d+)", text).group(1)), value, name)
    self.assertEqual(pq_pla.PANDA_MAX_DELTA, MAX_DELTA)
    self.assertEqual(pq_pla.PANDA_MAX_DDELTA, MAX_DDELTA)
    self.assertEqual(pq_pla.PANDA_SEED_TOL, SEED_TOL)
    self.assertEqual(list(pq_pla.WINDOW_BP), WINDOW_BP)
    self.assertEqual(list(pq_pla.WINDOW_DEG), WINDOW_DEG)


if __name__ == "__main__":
  unittest.main()
