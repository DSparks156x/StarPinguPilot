import math

import numpy as np
import pytest

from openpilot.starpilot.mote.orientation import MoteOrientation, car_specific_force

G = 9.81


def rot_x(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_axis(axis, a):
  k = np.asarray(axis, float) / np.linalg.norm(axis)
  kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
  return np.eye(3) + math.sin(a) * kx + (1 - math.cos(a)) * kx @ kx


# remote axes (X, Y, Z) as columns in the car frame (forward, left, up) at neutral; accel +Y to the right
# (IR end to the left on the real remote)
FACE_UP = np.column_stack([[-1, 0, 0], [0, -1, 0], [0, 0, 1]]).astype(float)
FACE_DRIVER = np.column_stack([[0, 0, 1], [0, -1, 0], [-1, 0, 0]]).astype(float)  # buttons toward the driver


def reading(steer_left_deg, f_car, rake_deg=0., roll_deg=0., hold=FACE_DRIVER):
  """Accelerometer reading (g, remote frame): the remote rolled roll_deg about its own long axis (how it sits in the
  hand), turned steer_left_deg about the steering axis raked rake_deg up toward the driver."""
  rho = math.radians(rake_deg)
  a_car = [-math.cos(rho), 0., math.sin(rho)]
  r = rot_axis(a_car, math.radians(steer_left_deg)) @ rot_y(math.radians(roll_deg)) @ hold
  return (r.T @ np.asarray(f_car, float)) / G


def settle(o, steer, f_car, n=200, **kw):
  for _ in range(n):
    o.update(reading(steer, f_car, **kw), f_car, 0.01)
  return o.angle


@pytest.mark.parametrize('hold', [FACE_UP, FACE_DRIVER])
@pytest.mark.parametrize('steer', [-80., -30., 0., 12., 45., 85.])
def test_angle_follows_remote(hold, steer):
  o = MoteOrientation()
  assert settle(o, steer, [0, 0, G], hold=hold) == pytest.approx(steer, abs=0.5)


@pytest.mark.parametrize('a_lat', [-4., 3., 6.])
@pytest.mark.parametrize('steer', [-40., 0., 25.])
def test_car_acceleration_cancels(a_lat, steer):
  """Cornering, braking and bank all ride the same specific force on both devices."""
  o = MoteOrientation()
  f = rot_x(math.radians(5.)) @ np.array([-3., a_lat, G])  # braking + cornering on a banked road
  assert settle(o, steer, f, hold=FACE_UP) == pytest.approx(steer, abs=0.5)


def test_uncompensated_error_is_large():
  o = MoteOrientation()
  # feed the car force as if the car were not accelerating while it is: ~17 deg error at 0.3 g
  for _ in range(200):
    o.update(reading(0., [0, 0.3 * G, G], hold=FACE_UP), [0, 0, G], 0.01)
  assert abs(o.angle) == pytest.approx(math.degrees(math.atan(0.3)), abs=1.)


@pytest.mark.parametrize('rake', [0., 20., 45., 65.])
@pytest.mark.parametrize('roll', [-30., 0., 25.])
@pytest.mark.parametrize('steer', [-85., -40., 0., 15., 70.])
def test_any_rake_any_roll(rake, roll, steer):
  """With the rake set, how the remote sits in the hand never matters, and the car's acceleration cancels."""
  o = MoteOrientation(rake_deg=rake)
  f = rot_x(math.radians(4.)) @ np.array([-2., 3., G])
  for s in np.linspace(0., steer, 10):  # turned from level: past 90 deg in the car frame needs continuity
    settle(o, float(s), f, n=10, rake_deg=rake, roll_deg=roll)
  assert settle(o, steer, f, rake_deg=rake, roll_deg=roll) == pytest.approx(steer, abs=0.5)


def test_rolling_in_the_hand_does_not_steer():
  o = MoteOrientation(rake_deg=30.)
  for roll in (-30., 0., 40., 10.):
    assert settle(o, 20., [0, 0, G], n=100, rake_deg=30., roll_deg=roll) == pytest.approx(20., abs=0.5)


def test_wrong_rake_is_a_gain_error():
  o = MoteOrientation(rake_deg=45.)
  got = settle(o, 30., [0, 0, G], rake_deg=50.)
  ratio = math.sin(math.radians(got)) / math.sin(math.radians(30.))
  assert ratio == pytest.approx(math.cos(math.radians(50.)) / math.cos(math.radians(45.)), abs=0.01)


def test_past_90_by_continuity():
  o = MoteOrientation(rake_deg=30.)
  for steer in range(0, 131, 5):
    settle(o, float(steer), [0, 0, G], n=20, rake_deg=30.)
  assert o.angle == pytest.approx(130., abs=1.)
  for steer in range(130, -131, -5):
    settle(o, float(steer), [0, 0, G], n=20, rake_deg=30.)
  assert o.angle == pytest.approx(-130., abs=1.)


def test_y_bias_removed():
  bias = 0.02  # ~1.1 deg
  o = MoteOrientation(y_bias_g=bias)
  for _ in range(200):
    o.update(reading(15., [0, 0, G]) + np.array([0., bias, 0.]), [0, 0, G], 0.01)
  assert o.angle == pytest.approx(15., abs=0.2)
  o = MoteOrientation()
  for _ in range(50):
    o.update(np.array([0., bias, 1.]), [0, 0, G], 0.01)
  assert o.angle == pytest.approx(math.degrees(math.asin(bias)), abs=0.1)


def test_gyro_scale_learned_and_fused():
  o = MoteOrientation(rake_deg=30.)
  t = 0.
  # remote rolled 20 deg in the hand: the steering axis mixes remote X and Z; the MotionPlus reads x1.1, negated
  hold = rot_y(math.radians(20.)) @ FACE_DRIVER
  axis_remote = hold.T @ np.array([-math.cos(math.radians(30.)), 0., math.sin(math.radians(30.))])
  for _ in range(2000):
    t += 0.01
    steer = 60 * math.sin(2 * math.pi * 0.4 * t)
    rate = 60 * 2 * math.pi * 0.4 * math.cos(2 * math.pi * 0.4 * t)
    w = -1.1 * rate * axis_remote  # about remote (X, Y, Z)
    gyro = (w[2], w[1], w[0])  # (yaw, roll, pitch)
    o.update(reading(steer, [0, 0, G], rake_deg=30., roll_deg=20.), [0, 0, G], 0.01, gyro)
  assert o.gyro_scale.trusted
  assert o.fused is not None
  assert o.angle == pytest.approx(60 * math.sin(2 * math.pi * 0.4 * t), abs=4.)


@pytest.mark.parametrize('rake', [0., 25., 50.])
@pytest.mark.parametrize('steer', [-70., 0., 40.])
def test_dynamic_rake_from_the_face(rake, steer):
  """Face toward the driver (a wheel holder): the rake is the face's tilt, also mid-turn and while braking/cornering."""
  o = MoteOrientation(dynamic_rake=True)
  f = rot_x(math.radians(4.)) @ np.array([-3., 2., G])
  for s in np.linspace(0., steer, 10):
    settle(o, float(s), f, n=10, rake_deg=rake, roll_deg=rake)  # the face square to the axis
  assert settle(o, steer, f, rake_deg=rake, roll_deg=rake) == pytest.approx(steer, abs=0.5)
  assert o.rake_deg == pytest.approx(rake, abs=0.5)


def test_dynamic_rake_tipped_face_is_a_gain_error():
  """Face tipped 10 deg off the wheel in the hand reads as 10 deg more rake: centre stays centre, the rest scales."""
  o = MoteOrientation(dynamic_rake=True)
  assert settle(o, 0., [0, 0, G], rake_deg=30., roll_deg=40.) == pytest.approx(0., abs=0.3)
  assert o.rake_deg == pytest.approx(40., abs=0.5)
  got = settle(o, 30., [0, 0, G], n=400, rake_deg=30., roll_deg=40.)
  assert 30. < got < 40.


def test_dynamic_rake_clipped():
  o = MoteOrientation(dynamic_rake=True)
  settle(o, 0., [0, 0, G], hold=FACE_UP)  # face up reads as a 90 deg rake: use preset 0 for that hold
  assert o.rake_deg == pytest.approx(70.)


def test_comma_specific_force_conversion():
  # sensor at rest reads +g on its v[0]; locationd maps it to device (fwd, right, down) = (0, 0, -g)
  f = car_specific_force([G, 0., 0.], np.eye(3))
  assert f == pytest.approx([0, 0, G])
  # sensor v[1] = -2 is device right +2, i.e. car left -2
  f = car_specific_force([G, -2., 0.], np.eye(3))
  assert f[1] == pytest.approx(-2.)
