"""StarPinguPilot: remote (Wii Remote) steering inside controlsd.

moted publishes the remote on `testJoystick`:
  axes    [0, remote_deg / 90, remote_deg, accel_only_deg, rake_deg]
  buttons [connected, motionplus, gyro_trusted, A, B, home, rake_dynamic]

State machine (all here, so carState button edges are never missed):
  no remote --connect--> READY --double-tap Cancel--> ARMED --double-tap Cancel--> READY
Arming alone doesn't take the wheel: the remote engages on the next fresh lateral engage (openpilot's lateral gate going
off -> on; on the TT: cycle the main switch / AOL), and steers while that gate stays active and the remote is fresh.
Lateral going off disengages it; arming survives that, so the next lateral engage picks the remote up again. A remote
that goes stale or disconnects hands lateral back to the model at once, and takes it again when it returns. Disarming
always works, connected or not.

Steering bypasses the curvature controller (which can't track at standstill) with WheelServo, a wheel angle loop.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from openpilot.starpilot.mote.servo import WheelServo, wheel_target

DOUBLE_TAP_S = 0.7
STALE_S = 0.2
GRAVITY = 9.81
PARAM = 'RemoteSteering'


def remote_steering_enabled(params) -> bool:
  from openpilot.common.params import UnknownKeyName
  try:
    return bool(params.get_bool(PARAM))
  except UnknownKeyName:  # params_keys.h not rebuilt yet
    return False


@dataclass
class RemoteStatus:
  connected: bool = False
  armed: bool = False
  engaged: bool = False  # armed, and lateral engaged since
  steering: bool = False
  fresh: bool = False
  remote_deg: float = 0.
  target_deg: float = 0.
  torque: float = 0.
  motionplus: bool = False
  gyro_trusted: bool = False
  arm_count: int = 0  # bumps on every arm/disarm, for the UI
  rake_deg: float = 0.
  rake_dynamic: bool = False


class DoubleTap:
  def __init__(self, window_s: float = DOUBLE_TAP_S):
    self.window = window_s
    self.last_press: float | None = None

  def press(self, now: float) -> bool:
    if self.last_press is not None and now - self.last_press <= self.window:
      self.last_press = None
      return True
    self.last_press = now
    return False


def cancel_presses(CS) -> int:
  return sum(1 for be in CS.buttonEvents if be.pressed and str(be.type) == 'cancel')


class RemoteSteering:
  def __init__(self):
    self.status = RemoteStatus()
    self.tap = DoubleTap()
    self.servo = WheelServo()
    self.prev_lat_active = False

  def _read_remote(self, sm, now_ns: int) -> None:
    st = self.status
    seen = sm.seen['testJoystick'] if 'testJoystick' in sm.seen else False
    msg = sm['testJoystick'] if seen else None
    age_s = (now_ns - sm.logMonoTime['testJoystick']) * 1e-9 if seen else math.inf
    axes = list(msg.axes) if msg is not None else []
    buttons = list(msg.buttons) if msg is not None else []
    st.connected = bool(seen and age_s < 1.0 and buttons[:1] == [True] and len(axes) >= 3)
    st.fresh = bool(st.connected and age_s < STALE_S and math.isfinite(axes[2]))
    st.remote_deg = float(axes[2]) if st.fresh else 0.
    st.motionplus = bool(len(buttons) > 1 and buttons[1])
    st.gyro_trusted = bool(len(buttons) > 2 and buttons[2])
    st.rake_deg = float(axes[4]) if st.connected and len(axes) > 4 and math.isfinite(axes[4]) else 0.
    st.rake_dynamic = bool(st.connected and len(buttons) > 6 and buttons[6])

  def update(self, sm, CS, VM, lp, lat_active: bool, lat_accel_factor: float, now_ns: int) -> bool:
    """Returns True when the remote owns lateral this frame (then use self.status.torque)."""
    st = self.status
    self._read_remote(sm, now_ns)

    now = now_ns * 1e-9
    for _ in range(cancel_presses(CS)):
      if self.tap.press(now):
        if st.armed:
          st.armed = False
          st.arm_count += 1
        elif st.connected:
          st.armed = True
          st.arm_count += 1

    if not (st.armed and lat_active):
      st.engaged = False
    elif not self.prev_lat_active:
      st.engaged = True  # a fresh lateral engage while armed
    self.prev_lat_active = lat_active

    steering = bool(st.engaged and st.fresh)
    if steering and not st.steering:
      self.servo.reset(CS.steeringAngleDeg)  # pick the wheel up where it is; the target rate limit carries it over
    st.steering = steering
    if not steering:
      st.torque = 0.
      st.target_deg = CS.steeringAngleDeg
      return False

    v = max(CS.vEgo, 0.)
    st.target_deg = wheel_target(st.remote_deg, v) + lp.angleOffsetDeg
    # hold torque at speed, as LatControlTorque's feedforward: lat accel at the target over latAccelFactor, roll
    # compensated, with its output sign (openpilot curvature runs opposite to the wheel angle; actuator torque follows
    # the angle). Road roll pushes the car, not a parked wheel, so it fades in with speed.
    curvature = -VM.calc_curvature(math.radians(self.servo.r - lp.angleOffsetDeg), v, 0.)
    roll_accel = GRAVITY * lp.roll * float(np.interp(v, [0., 10.], [0., 1.]))
    ff = -(curvature * v * v - roll_accel) / max(lat_accel_factor, 0.3)
    st.torque = self.servo.update(st.target_deg, CS.steeringAngleDeg, CS.steeringRateDeg, v, ff=ff,
                                  driver_override=bool(CS.steeringPressed))
    return True

  def write(self, mote) -> None:
    """Fill a StarPilotLateralState.Mote builder."""
    st = self.status
    mote.connected = st.connected
    mote.armed = st.armed
    mote.engaged = st.engaged
    mote.steering = st.steering
    mote.fresh = st.fresh
    mote.remoteDeg = float(st.remote_deg)
    mote.targetDeg = float(st.target_deg)
    mote.torque = float(st.torque)
    mote.motionPlus = st.motionplus
    mote.gyroTrusted = st.gyro_trusted
    mote.armCount = st.arm_count
    mote.rakeDeg = float(st.rake_deg)
    mote.rakeDynamic = st.rake_dynamic
