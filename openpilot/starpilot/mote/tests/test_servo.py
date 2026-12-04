import numpy as np
import pytest

from openpilot.starpilot.mote.servo import DT, RANGE_DEG, WheelServo, rack_slew, wheel_target


def test_wheel_target_shape():
  assert wheel_target(0.5, 0.) == 0.  # deadband
  assert wheel_target(90., 0.) == pytest.approx(RANGE_DEG[0])
  assert wheel_target(-90., 0.) == pytest.approx(-RANGE_DEG[0])
  assert wheel_target(120., 0.) == pytest.approx(RANGE_DEG[0])  # clipped
  xs = np.linspace(-90, 90, 181)
  ys = [wheel_target(x, 10.) for x in xs]
  assert np.all(np.diff(ys) >= 0)
  # expo: half tilt is well under half range; highway full tilt is a small wheel angle
  assert wheel_target(45., 0.) < 0.4 * RANGE_DEG[0]
  assert abs(wheel_target(90., 30.)) < 45.


def test_rack_slew():
  u = 0.
  for _ in range(5):
    u = rack_slew(1., u)
  assert 0 < u < 0.5  # rises slowly
  assert rack_slew(0.2, u) == 0.2  # falls at once
  assert rack_slew(-0.5, 0.2) == pytest.approx(-0.06)  # sign change snaps through zero, then rises


@pytest.mark.parametrize('v,g,b,k,d', [(1., 4975, 28.8, 30.8, 9), (5.8, 266, 7.4, 1.0, 0), (27., 43, 10.7, 3.0, 3)])
def test_closed_loop_settles(v, g, b, k, d):
  """Identified TT plants (sysid3): reaches a reachable target without oscillating."""
  sv = WheelServo()
  x = xd = 0.
  rack = 0.
  buf = [0.] * (d + 1)
  A = min(0.25 * float(np.interp(v, [0, 33], [530, 35])), 0.6 * g / k)
  xs = []
  for _ in range(600):
    ff = sv.r * k / g if v > 10 else 0.  # at speed the feedforward holds (steering.py: lat accel / latAccelFactor)
    u = sv.update(A, x, xd, v, ff=ff)
    rack = rack_slew(u, rack)
    buf.append(rack)
    ua = buf.pop(0)
    xd += (g * ua - b * xd - k * x) * DT
    x += xd * DT
    xs.append(x)
  xs = np.array(xs)
  assert abs(xs[-100:].mean() - A) < 0.05 * A
  assert xs.max() < 1.25 * A
  assert np.ptp(xs[-100:]) < 0.05 * A


def test_driver_override_bleeds_integrator():
  sv = WheelServo()
  for _ in range(300):
    sv.update(3., 0., 0., 10.)
  i0 = sv.i
  assert i0 != 0
  for _ in range(100):
    sv.update(3., 0., 0., 10., driver_override=True)
  assert abs(sv.i) < 0.2 * abs(i0)
