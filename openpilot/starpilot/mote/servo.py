"""StarPinguPilot: steering wheel angle servo for remote steering on a torque EPS (Audi TT Mk2).

The remote commands a wheel angle; openpilot's lateral controller tracks curvature and gives up at standstill, so
this is its own loop:

  target --rate limit--> r, r'
  u = Kp(v) * (r - x) + Kd(v) * (r' - x') + I + FF(r, v)

Plant (identified from TT drives, ~/tt_ana/sysid3.py): commanded torque passes the rack's slew (rises ~0.15 s to
full, falls at once, snaps to 0 on a sign change), then x'' = g*u - b*x' - k*x. Below ~7 m/s the heavily assisted rack
is a rate actuator, Kv = g/b ~ 170 deg/s per unit torque near standstill, ~36 at 6 m/s. P on angle error with that
plant is a first order follower with bandwidth Kp*Kv, so Kp is scheduled as BANDWIDTH / Kv(v) there. At speed the tyres'
self-aligning torque dominates; the feedforward holds the target (lat accel from the vehicle model over
latAccelFactor, as the torque controller does) and the small integrator trims it.

Anti-windup: the integrator only runs when the command isn't saturated and the rack isn't still slewing up toward it
(modelled with the same asymmetric slew), and never while the driver is pushing the wheel.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

# remote range: full tilt (90 deg) = this much wheel, from the wheel use in 8.6 h of TT logs (~p99.9 per band)
RANGE_BP = [0., 3., 5., 7., 9., 11., 13.5, 16.5, 20., 24., 28., 33.]
RANGE_DEG = [530., 530., 470., 400., 320., 230., 165., 110., 85., 60., 47., 35.]
EXPO = 0.5
DEADBAND_DEG = 1.0  # remote degrees
REMOTE_FULL_DEG = 90.

# how fast the wheel target may move (deg/s); logs: p99 |rate| 470 at 1-2 m/s, ~37 on the highway
RATE_BP = [0., 3., 6., 10., 15., 20., 28.]
RATE_DPS = [500., 450., 350., 250., 150., 90., 60.]

# Kp (torque per deg). Low speed: ~7.5 rad/s / Kv with the identified Kv = g/b (172, 97, 36, 28 deg/s per unit torque at
# 1, 3, 6, 9 m/s). At speed the tyres make the plant a spring (~14 deg per unit torque at 27 m/s), so Kp sets loop
# stiffness instead; 0.3 keeps the loop overdamped with the identified b and ~60 ms delay.
KP_BP = [1., 3., 6., 9., 13.5, 20., 27.]
KP = [0.044, 0.077, 0.083, 0.071, 0.2, 0.3, 0.3]  # low speed = 7.5 rad/s / Kv; 6-9 m/s detuned (sim overshoot)
KD_BP = [0., 5., 15.]
KD = [0.0004, 0.001, 0.002]  # torque per deg/s; small: the 0.15 deg angle steps make rate noisy
KI_BP = [0., 5., 15.]
KI = [0.1, 0.08, 0.1]  # torque per deg*s; low speed needs it (the fit shows centering there)
I_MAX = 0.7  # holding lock at a crawl takes ~0.6 against the centering the fit shows
SLEW_UP = 6.0  # rack torque rise per second (fit 4.6-7.7)
DT = 0.01


def wheel_target(remote_deg: float, v_ego: float) -> float:
  """Remote angle (left positive) -> wheel target (deg, left positive)."""
  x = remote_deg / REMOTE_FULL_DEG
  if abs(remote_deg) < DEADBAND_DEG:
    x = 0.
  else:
    x = np.sign(x) * (abs(x) - DEADBAND_DEG / REMOTE_FULL_DEG) / (1. - DEADBAND_DEG / REMOTE_FULL_DEG)
  x = float(np.clip(x, -1., 1.))
  shaped = EXPO * x ** 3 + (1. - EXPO) * x
  return float(np.interp(v_ego, RANGE_BP, RANGE_DEG)) * shaped


def rack_slew(cmd: float, prev: float, up: float = SLEW_UP, dt: float = DT) -> float:
  if cmd * prev < 0:
    prev = 0.
  if abs(cmd) <= abs(prev):
    return cmd
  return prev + float(np.sign(cmd)) * min(abs(cmd) - abs(prev), up * dt)


@dataclass
class ServoGains:
  kp: float
  kd: float
  ki: float

  @staticmethod
  def at(v_ego: float, kp_scale: float = 1.) -> ServoGains:
    return ServoGains(kp=kp_scale * float(np.interp(v_ego, KP_BP, KP)), kd=float(np.interp(v_ego, KD_BP, KD)),
                      ki=float(np.interp(v_ego, KI_BP, KI)))


class WheelServo:
  def __init__(self, kp_scale: float = 1.):
    self.kp_scale = kp_scale
    self.reset(0.)

  def reset(self, angle: float):
    self.r = angle
    self.r_rate = 0.
    self.i = 0.
    self.u = 0.
    self.rack_est = 0.

  def update(self, target: float, angle: float, rate: float, v_ego: float, ff: float = 0.,
             driver_override: bool = False) -> float:
    """target/angle in deg, rate in deg/s, ff in torque units. Returns torque command in [-1, 1]."""
    max_rate = float(np.interp(v_ego, RATE_BP, RATE_DPS))
    step = float(np.clip(target - self.r, -max_rate * DT, max_rate * DT))
    self.r += step
    self.r_rate = step / DT

    g = ServoGains.at(v_ego, self.kp_scale)
    e = self.r - angle
    u_pd = g.kp * e + g.kd * (self.r_rate - rate) + ff
    u = float(np.clip(u_pd + self.i, -1., 1.))

    self.rack_est = rack_slew(u, self.rack_est)
    saturated = abs(u_pd + self.i) >= 1.
    slewing = abs(u) > abs(self.rack_est) + 0.05
    if driver_override:
      self.i *= 0.98
    elif not saturated and not slewing:
      self.i = float(np.clip(self.i + g.ki * e * DT, -I_MAX, I_MAX))
    self.u = u
    return u
