"""StarPinguPilot: Wii Remote steering angle in a moving car.

Hold: sideways like a wheel, IR end (D-pad end) to the left, buttons up, toward the driver or anywhere between, by
hand or in a wheel holder. The accelerometer's +Y (long axis) reads + when the right end rises (turning left), i.e. it
points right at neutral (sign checked on a real remote, 2026-12-02).

Steering is rotation about the steering axis a, which is raked up toward the driver by rho (a setting, see rake.py:
0 = about the car's forward axis, 45 = a wheel tipped back halfway):
  a = (-cos rho, 0, sin rho),   Y_n = (0, -1, 0) (the remote's long axis at neutral: car right),   u_n = a x Y_n
in the car frame (forward, left, up). The remote's Y stays perpendicular to a, so turned by theta it lies along
Y_n cos(theta) + u_n sin(theta). The accelerometer measures specific force f (gravity + the car's own acceleration);
the comma's accelerometer, rotated into the calibrated car frame, measures the same f. With unit m (remote) and f:
  m . Y = (f . Y_n) cos(theta) + (f . u_n) sin(theta) = L sin(psi + theta)
  L = sqrt(1 - (f . a)^2),   psi = atan2(f . Y_n, f . u_n)
so theta = asin(m . Y / L) - psi. Cornering, braking, road bank and body roll cancel exactly, and only the remote's Y
enters: how its face sits (rolled about Y, in the hand or a holder) never does, nor does its handedness. Past
psi + theta = +-90 deg (asin folds) the branch comes from how far gravity has swung in the remote's face plane since
it was last near level (_accel_angle).

A wrong rake scales the reading by about cos(rho_true) / cos(rho_set): 5 deg off at 45 is ~10 %.

Dynamic rake (rake.py) takes the remote's face as the wheel: its normal Z is a, so f . Z = f . a gives rho from every
sample, turning or not (rotation about Z leaves it alone). Rolled in the hand, Z is off a by the roll, which then reads
as rake: a gain error again, and only while held that way.

There is no zeroing: 0 is the remote's long axis perpendicular to a, which the comma measures. The one constant per
remote is the Y accelerometer's zero error, measured once on a flat table (calibrate.py) and subtracted here.

With a MotionPlus the gyro carries the fast part, fused with the accelerometer angle in a complementary filter. The
steering rate is a fixed mix of the gyro's X and Z rates (depending on how the face sits and the MotionPlus range and
sign); the mix is learned online by regressing the accelerometer angle's rate on them, and only used once the fit is
good.
"""
from __future__ import annotations

import math

import numpy as np


def _unit(v: np.ndarray) -> np.ndarray | None:
  n = float(np.linalg.norm(v))
  return v / n if n > 1e-6 else None


def wrap_deg(a: float) -> float:
  return (a + 180.) % 360. - 180.


class LowPass2:
  """Critically damped 2nd order low-pass, vector valued."""
  def __init__(self, hz: float):
    self.hz = hz
    self.x = None
    self.v = None

  def update(self, u: np.ndarray, dt: float) -> np.ndarray:
    u = np.asarray(u, float)
    if self.x is None or dt <= 0:
      self.x, self.v = u.copy(), np.zeros_like(u)
      return self.x
    w = 2 * math.pi * self.hz
    dt = min(dt, 0.05)
    for _ in range(2):  # two half steps keep it stable at 100 Hz and up to 10 Hz cutoff
      h = dt / 2
      a = w * w * (u - self.x) - 2 * w * self.v
      self.v = self.v + a * h
      self.x = self.x + self.v * h
    return self.x


class GyroScale:
  """Online least squares fit of  d(theta_acc)/dt = k . (gyro_x, gyro_z)  with forgetting."""
  def __init__(self, tau_s: float = 60.):
    self.tau = tau_s
    self.sxx = np.zeros((2, 2))
    self.sxy = np.zeros(2)
    self.syy = 0.
    self.n = 0.

  def update(self, x: np.ndarray, y: float, dt: float):
    if float(np.linalg.norm(x)) < 15. or abs(y) > 720.:  # only clear rotations teach it
      return
    f = math.exp(-dt / self.tau)
    self.sxx = self.sxx * f + np.outer(x, x)
    self.sxy = self.sxy * f + x * y
    self.syy = self.syy * f + y * y
    self.n = self.n * f + 1.

  @property
  def k(self) -> np.ndarray:
    try:
      return np.linalg.solve(self.sxx + 1e-6 * np.eye(2), self.sxy)
    except np.linalg.LinAlgError:
      return np.zeros(2)

  @property
  def r2(self) -> float:
    return float(self.k @ self.sxy) / self.syy if self.syy > 0 else 0.

  @property
  def trusted(self) -> bool:
    return self.n > 30 and self.r2 > 0.72 and 0.5 < float(np.linalg.norm(self.k)) < 2.0


def steering_axes(rake_deg: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """(a, Y_n, u_n) in the car frame (forward, left, up)."""
  r = math.radians(rake_deg)
  return np.array([-math.cos(r), 0., math.sin(r)]), np.array([0., -1., 0.]), np.array([math.sin(r), 0., math.cos(r)])


def rake_from_axis_gravity(k: float, f_car_unit: np.ndarray) -> float:
  """Rake (deg) of an axis a whose specific-force component is k:  k = f . a = f_up sin rho - f_fwd cos rho."""
  fu = f_car_unit
  r = math.hypot(float(fu[0]), float(fu[2]))
  return math.degrees(math.atan2(float(fu[0]), float(fu[2])) + math.asin(float(np.clip(k / max(r, 1e-6), -1., 1.))))


class MoteOrientation:
  DYNAMIC_RAKE_TAU_S = 0.5
  DYNAMIC_RAKE_RANGE = (0., 70.)  # steeper and the accelerometer barely sees the turn (L -> 0)

  def __init__(self, accel_hz: float = 6., fusion_tau_s: float = 0.35, y_bias_g: float = 0., rake_deg: float = 0.,
               dynamic_rake: bool = False):
    self.y_bias = y_bias_g
    self.rake_deg = rake_deg
    self.dynamic_rake = dynamic_rake
    self.dynamic_init = False
    self.lp_mote = LowPass2(accel_hz)
    self.lp_car = LowPass2(accel_hz)
    self.fusion_tau = fusion_tau_s
    self.gyro_scale = GyroScale()
    self.phi = 0.  # psi + theta (rad)
    self.xz_ref: np.ndarray | None = None  # gravity's direction in the remote's XZ plane, last seen near level
    self.prev_acc_angle: float | None = None
    self.fused: float | None = None
    self.acc_angle = 0.
    self.angle = 0.
    self.mote_f = np.array([0., 0., 1.])
    self.car_f = np.array([0., 0., 1.])

  def set_rake(self, rake_deg: float, dynamic: bool = False):
    if rake_deg != self.rake_deg or dynamic != self.dynamic_rake:
      self.rake_deg, self.dynamic_rake, self.dynamic_init = rake_deg, dynamic, False
      self.gyro_scale = GyroScale()  # the angle's scale changed

  def _update_dynamic_rake(self, mu: np.ndarray, fu: np.ndarray, dt: float):
    rake = float(np.clip(rake_from_axis_gravity(float(mu[2]), fu), *self.DYNAMIC_RAKE_RANGE))
    if not self.dynamic_init:
      self.rake_deg, self.dynamic_init = rake, True
    else:
      self.rake_deg += (rake - self.rake_deg) * dt / (self.DYNAMIC_RAKE_TAU_S + dt)

  def _accel_angle(self, mu: np.ndarray, fu: np.ndarray) -> float:
    a, y_n, u_n = steering_axes(self.rake_deg)
    big_l = math.sqrt(max(1. - float(fu @ a) ** 2, 1e-6))
    s = float(np.clip(float(mu[1]) / big_l, -1., 1.))
    psi = math.atan2(float(fu @ y_n), float(fu @ u_n))
    p0 = math.asin(s)
    # The branch: gravity's part in the remote's XZ plane is k a_r + L cos(psi + theta) u_r (a_r, u_r: the steering
    # axis and the in-face "up" in the remote frame, unknown with the roll in the hand). From level it swings away from
    # where it was at level; past 90 deg it has swung further than atan2(L, |k|), the angle to a_r.
    xz = np.array([mu[0], mu[2]])
    nxz = float(np.linalg.norm(xz))
    past = False
    if self.xz_ref is not None and nxz > 1e-3:
      swing = math.acos(float(np.clip(self.xz_ref @ xz / nxz, -1., 1.)))
      past = swing > math.atan2(big_l, abs(float(fu @ a)))
    phi = math.copysign(math.pi, p0) - p0 if past else p0
    if abs(phi) < math.radians(45.) and nxz > 1e-3:
      self.xz_ref = xz / nxz  # follows slow changes of how the remote sits in the hand
    self.phi = phi
    return wrap_deg(math.degrees(phi - psi))

  def update(self, mote_g, car_f, dt: float, gyro=None) -> float:
    """mote_g: remote accel (g, remote frame). car_f: comma specific force (forward, left, up), any unit.
    gyro: MotionPlus (yaw, roll, pitch) deg/s or None. Returns the steering angle in degrees, left positive."""
    m = self.lp_mote.update(np.asarray(mote_g, float) - np.array([0., self.y_bias, 0.]), dt)
    c = self.lp_car.update(np.asarray(car_f, float), dt)
    self.mote_f, self.car_f = m, c
    mu, fu = _unit(m), _unit(c)
    if mu is None or fu is None:
      return self.angle
    if self.dynamic_rake:
      self._update_dynamic_rake(mu, fu, dt)
    acc = self._accel_angle(mu, fu)
    self.acc_angle = acc

    rate = None
    if gyro is not None:
      w_xz = np.array([gyro[2], gyro[0]], float)  # rates about remote X ("pitch") and Z ("yaw")
      rate = float(self.gyro_scale.k @ w_xz)
      if self.prev_acc_angle is not None and dt > 0:
        self.gyro_scale.update(w_xz, wrap_deg(acc - self.prev_acc_angle) / dt, dt)
    self.prev_acc_angle = acc

    if rate is not None and self.gyro_scale.trusted:
      if self.fused is None:
        self.fused = acc
      a = dt / (self.fusion_tau + dt)
      self.fused = wrap_deg(self.fused + rate * dt)
      self.fused = wrap_deg(self.fused + a * wrap_deg(acc - self.fused))
      self.angle = self.fused
    else:
      self.fused = None
      self.angle = acc
    return self.angle


def car_specific_force(accel_device_raw, calib_from_device: np.ndarray) -> np.ndarray:
  """Comma `accelerometer` reading (sensor axes) -> specific force (forward, left, up) in the calibrated car frame.

  locationd maps the sensor reading to the device frame (forward, right, down) as [-v2, -v1, -v0], which then reads
  -g along down at rest, i.e. the specific force points up.
  """
  v = accel_device_raw
  dev = np.array([-v[2], -v[1], -v[0]], float)
  calib = calib_from_device @ dev
  return np.array([calib[0], -calib[1], -calib[2]])
