"""StarPinguPilot: Audi TT Mk2 PLA angle steering (PLA_1 0x3D4 / Lenkhilfe_2 0x3D2).

Design and safety envelope: openpilot/starpilot/car/volkswagen/TT_PLA_ACC_DESIGN.md section 2.
Panda rules: opendbc/safety/modes/volkswagen_pq_pla.h. Every limit here is tighter than the panda's, because a blocked
frame does not stop the EPS (it holds the last frame it got); openpilot ends every move with command 8.

All angle arithmetic is in PLA_1 / Lenkwinkel_1 CAN units (0.04375 deg, + = left), so what is checked here is exactly
what goes on the wire.
"""
from collections import deque
import math

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.lateral import AngleSteeringLimitsVM, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.volkswagen import pqcan

DEG_PER_UNIT = 0.04375
UNITS_PER_DEG = 1. / DEG_PER_UNIT
MAX_UNITS = (1 << 15) - 1

# EPS PLA states (Lenkhilfe_2.LH2_StatEPS_PLA) and ladder commands (PLA_1.PL1_Status_EPS)
EPS_OFF, EPS_INIT, EPS_FAULT, EPS_REJECTED, EPS_PREACTIVE, EPS_ACTIVE, EPS_ARMED, EPS_READY, EPS_ABORTED = 0, 1, 2, 3, 4, 6, 8, 9, 10
CMD_ACTIVE, CMD_PREACTIVE, CMD_ARM, CMD_IDLE = 6, 4, 8, 9
EPS_UNAVAILABLE = (EPS_OFF, EPS_INIT, EPS_FAULT, EPS_REJECTED, EPS_ABORTED)

# Panda limits (volkswagen_pq_pla.h), test_volkswagen_pq_pla.py keeps them in sync
PANDA_SEED_TOL = 34        # 1.5 deg
PANDA_MAX_DELTA = 275      # 600 deg/s at 50 Hz
PANDA_MAX_DDELTA = 28      # 3000 deg/s^2 at 50 Hz
WINDOW_BP = (0., 5., 10., 20., 30.)    # m/s
WINDOW_DEG = (90., 60., 36., 24., 18.)  # max |request - measured|

# openpilot limits, tighter than the panda's
STEER_STEP = 2                                   # 50 Hz
DT = STEER_STEP * DT_CTRL
MAX_RATE = 500. * DT * UNITS_PER_DEG             # 500 deg/s -> 228.6 units/frame
PARKING_SPEED = 5.                               # m/s
MAX_ACCEL = 22                                   # 22 units/frame^2, 2406.25 deg/s^2 (panda 28)
MAX_LATERAL_ACCEL = 4.0                          # m/s^2 (panda 4.0 + road roll ~4.59)
MAX_LATERAL_JERK = 5.0                           # m/s^3, matches controlsd (panda 5.0 + road roll ~5.59)
TARGET_RATE_WINDOW = 3                           # 60 ms at 50 Hz, spans a 20 Hz modelV2 tick
WINDOW_MARGIN = 2. * UNITS_PER_DEG               # window(v) - 2 deg
STEER_ANGLE_MAX = 590.                           # deg, panda 600
SEED_REUSE_TOL = 1. * UNITS_PER_DEG              # first CMD 6 repeats the last request if it is this close to measured

# Ladder timing (controller frames at 50 Hz). Lenkhilfe_2 is 20 Hz and the EPS needs a command for 100 ms.
HOLD_FRAMES = 8                                  # 160 ms before stepping 8 -> 4 -> 6
ENGAGE_TIMEOUT_FRAMES = 75                       # 1.5 s from CMD 4 to EPS 6, else "no lateral" + retry later
ENGAGE_FAULT_CS_FRAMES = 200                     # 2 s steerFaultTemporary (CarState runs at 100 Hz)
LIMIT_RELEASE_FRAMES = 25                        # 0.5 s of CMD 8 when the limits cannot be met

# Driver (Lenkhilfe_3.LH3_LM units, 100 = 1 Nm), evaluated at 100 Hz in CarState
OVERRIDE_TORQUE = 150                            # 1.5 Nm for OVERRIDE_FRAMES releases
OVERRIDE_FRAMES = 3
OVERRIDE_TORQUE_HARD = 250                       # 2.5 Nm releases at once (panda blocks CMD 6 above 3.0 Nm)
HANDS_OFF_TORQUE = 80                            # 0.8 Nm
HANDS_OFF_FRAMES = 50                            # 0.5 s before arming again
NUDGE_START = 80                                 # cNm, independent of override and rearm
NUDGE_FULL = 120
NUDGE_MAX_DEG = 1.5
STEADY_RATE = 5.                                 # deg/s, the wheel must be still to start a move
SETTLE_FRAMES = 5                                # up to 100 ms extra in 4 for low-rate wheel motion


class PlaLimits:
  STEER_STEP = STEER_STEP
  ANGLE_LIMITS = AngleSteeringLimitsVM(
    STEER_ANGLE_MAX=STEER_ANGLE_MAX,
    MAX_LATERAL_ACCEL=MAX_LATERAL_ACCEL,
    MAX_LATERAL_JERK=MAX_LATERAL_JERK,
    MAX_ANGLE_RATE=MAX_RATE * DEG_PER_UNIT,
  )


def get_pla_safety_cp():
  """The CarParams the panda's vehicle model constants are computed from (TT + pq_modes PLA scaling)."""
  from opendbc.car.volkswagen import hca_tuning, pq_modes
  from opendbc.car.volkswagen.interface import CarInterface
  from opendbc.car.volkswagen.values import CAR
  cp = CarInterface.get_non_essential_params(CAR.AUDI_TT_MK2)
  pq_modes.configure(cp, hca_tuning.STEER_MODE_PLA, pq_modes.LONG_STOCK_CC)
  return cp


def window_units(v_ego: float) -> float:
  return float(np.interp(v_ego, WINDOW_BP, WINDOW_DEG)) * UNITS_PER_DEG


def stopping_step(distance: int, a: int = MAX_ACCEL) -> int:
  """Largest integer step that can brake to rest within distance, including this frame."""
  if distance <= 0:
    return 0
  # For n moving frames, braking from step v consumes n*v - a*n*(n-1)/2 units.
  # Use the actual whole CAN units available for braking, not the fractional acceleration.
  n = math.ceil((math.sqrt(1 + 8 * distance / a) - 1) / 2)
  return (distance + a * n * (n - 1) // 2) // n


def yield_to_nudge(target: float, CC, CS) -> float:
  """Ease opposing angle error during a signaled lane change. Angles are in degrees."""
  direction = int(CC.leftBlinker) - int(CC.rightBlinker)
  if not direction or direction != int(CS.leftBlinker) - int(CS.rightBlinker):
    return target
  blindspot = CS.leftBlindspot if direction > 0 else CS.rightBlindspot
  torque = CS.steeringTorque * direction
  opposing = (CS.steeringAngleDeg - target) * direction
  if blindspot or not (NUDGE_START < torque < math.inf and opposing > 0 and math.isfinite(opposing)):
    return target
  # Reduce resistance only. Never lead the driver's wheel or confirm a lane change here.
  weight = min(1., (torque - NUDGE_START) / (NUDGE_FULL - NUDGE_START))
  return target + direction * min(opposing, NUDGE_MAX_DEG) * weight


def create_pla_1(packer, bus: int, cmd: int, units: int):
  units = int(np.clip(units, -MAX_UNITS, MAX_UNITS))
  values = {
    "PL1_Status_EPS": cmd,
    "PL1_ArcAngleReq": abs(units) * DEG_PER_UNIT,
    "PL1_AngleReqSign": 1 if units < 0 else 0,
  }
  # COUNTER and the PQ XOR CHECKSUM are filled in by the packer (opendbc/can/dbc.py: vw_pq -> xor_checksum)
  return packer.make_can_msg("PLA_1", bus, values)


class PlaCarState:
  """CarState side: EPS PLA state from Lenkhilfe_2, the precise LW_1 angle and the driver hands-on state (100 Hz)."""
  def __init__(self, CP):
    self.CP = CP
    self.state = 255
    self.abort = 0
    self.err = 0
    self.active_bits = 0
    self.meas_units = 0
    self.meas_deg = 0.
    self.meas_valid = False
    self.override = False           # latched driver override, cleared after hands-off
    self.hands_off_frames = 0
    self.override_frames = 0
    self.engage_fault_frames = 0    # set by PlaController when the EPS does not reach 6

  def update(self, pt_cp, ret) -> None:
    lh2 = pt_cp.vl["Lenkhilfe_2"]
    self.state = int(lh2["LH2_StatEPS_PLA"])
    self.abort = int(lh2["LH2_PLA_Abbr"])
    self.err = int(lh2["LH2_PLA_Err"])
    self.active_bits = int(lh2["LH2_aktLenkeingriff"])

    lw1 = pt_cp.vl["Lenkwinkel_1"]
    units = int(round(lw1["LW1_LRW"] * UNITS_PER_DEG))
    self.meas_units = -units if int(lw1["LW1_LRW_Sign"]) else units
    self.meas_deg = self.meas_units * DEG_PER_UNIT
    self.meas_valid = int(lw1["LW1_Status"]) == 0 and (int(lw1["LW1_ID"]) & 0x80) != 0 and int(lw1["LW1_Sta_KL30"]) == 0

    torque = abs(ret.steeringTorque)
    self.override_frames = self.override_frames + 1 if torque > OVERRIDE_TORQUE else 0
    if torque > OVERRIDE_TORQUE_HARD or self.override_frames >= OVERRIDE_FRAMES:
      self.override = True
    self.hands_off_frames = self.hands_off_frames + 1 if torque < HANDS_OFF_TORQUE else 0
    if self.hands_off_frames >= HANDS_OFF_FRAMES:
      self.override = False

    if self.engage_fault_frames > 0:
      self.engage_fault_frames -= 1

    # No HCA in PLA mode: the HCA state says nothing about lateral availability (HCA permanent faults are kept).
    # 9/8/4/6 is the ladder walking up or steering and never a fault.
    ret.steerFaultTemporary = (self.state not in (EPS_READY, EPS_ARMED, EPS_PREACTIVE, EPS_ACTIVE) or
                               not self.meas_valid or self.engage_fault_frames > 0)

  @property
  def arm_ok(self) -> bool:
    return not self.override and self.hands_off_frames >= HANDS_OFF_FRAMES


class PlaController:
  """CarController side: command ladder, seeding and slew limits. Returns (can_sends, apply_angle_deg)."""
  def __init__(self, CP, CCP):
    self.CP = CP
    self.CCP = CCP
    self.VM = VehicleModel(get_pla_safety_cp())
    self.cmd = CMD_IDLE
    self.cmd_frames = 0
    self.ladder_frames = 0          # frames since CMD 4 started without the EPS reaching 6
    self.release_frames = 0
    self.req = 0                    # last sent request (units)
    self.req_v = 0.                 # its last per-frame change (units/frame)
    self.target_hist: deque[float] = deque(maxlen=TARGET_RATE_WINDOW + 1)

  @property
  def last_target(self) -> float | None:
    return self.target_hist[-1] if self.target_hist else None

  @last_target.setter
  def last_target(self, value: float | None) -> None:
    self.target_hist.clear()
    if value is not None:
      self.target_hist.append(value)

  def _command(self, eps: int, want: bool, can_start: bool) -> int:
    if eps in (EPS_FAULT, EPS_REJECTED):
      return CMD_IDLE                # recovery: 2/3 -> 9
    if eps == EPS_ABORTED:
      return CMD_ARM                 # recovery: 0xA -> 8
    if eps == EPS_READY:
      return CMD_ARM                 # heartbeat while armed-not-steering; there is no 8 -> 9
    if eps == EPS_ARMED:
      if not want:
        return CMD_ARM
      if self.cmd == CMD_PREACTIVE:
        return CMD_PREACTIVE         # the EPS reports at 20 Hz; keep the step we are on (the timeout handles a refusal)
      if self.cmd == CMD_ACTIVE:
        return CMD_ARM               # the EPS dropped out of 4/6: walk the ladder again
      return CMD_PREACTIVE if can_start and self.cmd_frames >= HOLD_FRAMES else CMD_ARM
    if eps == EPS_PREACTIVE:
      if not want:
        return CMD_ARM
      if self.cmd == CMD_PREACTIVE and self.cmd_frames < HOLD_FRAMES:
        return CMD_PREACTIVE
      return CMD_ACTIVE if self.cmd in (CMD_PREACTIVE, CMD_ACTIVE) else CMD_ARM
    if eps == EPS_ACTIVE:
      # in 6 only 6 or 8 are legal; a move always ends with 8
      return CMD_ACTIVE if want and self.cmd == CMD_ACTIVE else CMD_ARM
    return CMD_IDLE                  # 0 off, 1 init, unknown: idle heartbeat

  def _limit(self, target: float, meas: int, v_ego: float) -> int | None:
    """Next CMD 6 request toward target (units), or None when no request meets every limit (release)."""
    v_ego = max(v_ego, 1.)
    vm_delta = get_max_angle_delta_vm(v_ego, self.VM, PlaLimits) * UNITS_PER_DEG
    vm_angle = min(get_max_angle_vm(v_ego, self.VM, PlaLimits), STEER_ANGLE_MAX) * UNITS_PER_DEG
    window = window_units(v_ego) - WINDOW_MARGIN

    # The vehicle model can require a smaller step at speed, even from rest.
    step_max = math.floor(min(MAX_RATE, vm_delta))
    lo = max(-step_max, self.req_v - MAX_ACCEL)
    hi = min(step_max, self.req_v + MAX_ACCEL)
    if lo > hi:
      return None

    # Plan to stop at the nearest safety boundary (window or VM angle) even if the rack stops moving,
    # while tracking a moving interior target by matching its rate rather than braking to rest at it.
    max_ang = math.floor(vm_angle)
    max_win = math.floor(window)
    goal = int(np.clip(round(target), meas - max_win, meas + max_win))
    goal = int(np.clip(goal, -max_ang, max_ang))
    err = goal - self.req

    self.target_hist.append(target)
    if len(self.target_hist) >= 2:
      v_tgt = (self.target_hist[-1] - self.target_hist[0]) / (len(self.target_hist) - 1)
    else:
      v_tgt = 0.0

    if err == 0:
      step = 0
    else:
      direction = 1 if err > 0 else -1
      room = min(max_ang - direction * self.req, max_win + direction * (meas - self.req))
      bound_step = stopping_step(room, MAX_ACCEL)
      v_end = max(0.0, min(v_tgt * direction, float(step_max)))
      eff_dist = abs(err) + int((v_end * v_end) / (2.0 * MAX_ACCEL))
      step = min(stopping_step(eff_dist, MAX_ACCEL), bound_step) * direction

    out = self.req + int(np.clip(step, lo, hi))
    if abs(out - meas) > window + 0.5 * WINDOW_MARGIN or abs(out) > vm_angle:
      return None
    return out

  def update(self, packer, bus, CC, CS, frame) -> tuple[list, float]:
    pla = CS.pq_pla
    eps = pla.state
    meas = pla.meas_units
    lat = bool(CC.latActive)
    want = lat and pla.meas_valid and not pla.override and self.release_frames == 0
    # start a move only hands-off, with a still wheel inside the lateral accel limit (the seed is the wheel angle)
    vm_angle = get_max_angle_vm(max(CS.out.vEgoRaw, 1.), self.VM, PlaLimits) * UNITS_PER_DEG
    rate = abs(CS.out.steeringRateDeg)
    seed_ok = pla.arm_ok and abs(meas) < min(0.9 * vm_angle, STEER_ANGLE_MAX * UNITS_PER_DEG)
    can_start = seed_ok and rate < STEADY_RATE

    cmd = self._command(eps, want, can_start)

    # the EPS has to reach 6 within the timeout once we ask for 4, else lateral is unavailable for a while
    if cmd in (CMD_PREACTIVE, CMD_ACTIVE) and eps != EPS_ACTIVE:
      self.ladder_frames += 1
      if self.ladder_frames > ENGAGE_TIMEOUT_FRAMES:
        pla.engage_fault_frames = ENGAGE_FAULT_CS_FRAMES
        self.release_frames = ENGAGE_FAULT_CS_FRAMES // STEER_STEP
        cmd = CMD_ARM
    else:
      self.ladder_frames = 0

    req, req_v = meas, 0.
    if cmd == CMD_ACTIVE:
      if self.cmd != CMD_ACTIVE:
        # seed: the EPS snapshots the measured angle on 4 -> 6; repeating the last (measured) request keeps it still
        req = self.req if abs(self.req - meas) <= SEED_REUSE_TOL else meas
        if not can_start:
          # Keep sending measured angle in 4 through a brief rate fluctuation. Never
          # enter 6 until the original still-wheel, hands-off and angle checks pass.
          settling = (seed_ok and eps == EPS_PREACTIVE and CS.out.vEgoRaw <= PARKING_SPEED and rate < 2 * STEADY_RATE and
                      self.cmd_frames < HOLD_FRAMES + SETTLE_FRAMES)
          cmd, req = (CMD_PREACTIVE if settling else CMD_ARM), meas
      else:
        # until the EPS reports 6, keep following the wheel; then slew toward openpilot's target
        target = float(meas)
        if eps == EPS_ACTIVE and math.isfinite(CC.actuators.steeringAngleDeg):
          target = yield_to_nudge(CC.actuators.steeringAngleDeg, CC, CS.out) * UNITS_PER_DEG
        if CS.out.steeringPressed or abs(CS.out.steeringTorque) >= HANDS_OFF_TORQUE:
          self.last_target = None
        limited = self._limit(target, meas, CS.out.vEgoRaw)
        if limited is None:
          cmd = CMD_ARM
          self.release_frames = LIMIT_RELEASE_FRAMES
        else:
          req, req_v = limited, float(limited - self.req)

    if cmd != CMD_ACTIVE or eps != EPS_ACTIVE:
      self.last_target = None
    if self.release_frames > 0:
      self.release_frames -= 1

    self.cmd_frames = self.cmd_frames + 1 if cmd == self.cmd else 0
    self.cmd = cmd
    self.req, self.req_v = int(req), req_v

    can_sends = [
      create_pla_1(packer, bus, cmd, self.req),
      # HCA and PLA torques add in the EPS: HCA_1 keeps streaming idle (status 3, zero torque)
      pqcan.create_steering_control(packer, bus, 0, False),
    ]
    return can_sends, self.req * DEG_PER_UNIT
