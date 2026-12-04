from types import SimpleNamespace

import pytest

from openpilot.starpilot.mote.steering import RemoteSteering

NS = 1_000_000_000


class FakeSM:
  def __init__(self):
    self.seen = {'testJoystick': False}
    self.logMonoTime = {'testJoystick': 0}
    self.msg = SimpleNamespace(axes=[], buttons=[])

  def remote(self, t_ns, deg=0., connected=True):
    self.seen['testJoystick'] = True
    self.logMonoTime['testJoystick'] = t_ns
    self.msg = SimpleNamespace(axes=[0., deg / 90., deg, deg], buttons=[connected, False, False, False, False, False])

  def __getitem__(self, key):
    return self.msg


class FakeVM:
  def calc_curvature(self, sa, u, roll):
    return -sa / 16.9 / 2.47


def cs(cancel=False, angle=0., v=0.):
  events = [SimpleNamespace(type='cancel', pressed=True)] if cancel else []
  return SimpleNamespace(buttonEvents=events, steeringAngleDeg=angle, steeringRateDeg=0., vEgo=v, steeringPressed=False)


LP = SimpleNamespace(angleOffsetDeg=0., roll=0.)


def run(rs, sm, t, *, cancel=False, lat=True, v=0., angle=0.):
  return rs.update(sm, cs(cancel, angle, v), FakeVM(), LP, lat, 1.55, t)


def test_double_tap_arms_only_with_a_remote():
  rs, sm = RemoteSteering(), FakeSM()
  t = 10 * NS
  run(rs, sm, t, cancel=True)
  run(rs, sm, t + NS // 4, cancel=True)
  assert not rs.status.armed  # nothing connected
  sm.remote(t + NS)
  run(rs, sm, t + NS, cancel=True)
  assert not rs.status.armed
  sm.remote(t + NS + NS // 2)
  assert not run(rs, sm, t + NS + NS // 2, cancel=True)  # second tap 0.5 s later: armed, not steering yet
  assert rs.status.armed and rs.status.arm_count == 1


def test_arming_waits_for_a_fresh_lateral_engage():
  rs, sm = RemoteSteering(), FakeSM()
  t = 10 * NS
  for i in range(3):
    sm.remote(t + i * NS // 10)
    run(rs, sm, t + i * NS // 10, cancel=i > 0)  # lateral already on; two taps arm
  assert rs.status.armed
  sm.remote(t + NS, deg=30.)
  assert not run(rs, sm, t + NS)  # still the model's
  assert not rs.status.engaged
  sm.remote(t + 2 * NS, deg=30.)
  assert not run(rs, sm, t + 2 * NS, lat=False)  # main switch off
  sm.remote(t + 3 * NS, deg=30.)
  assert run(rs, sm, t + 3 * NS)  # and on: the remote steers
  assert rs.status.engaged
  sm.remote(t + 4 * NS, deg=30.)
  assert not run(rs, sm, t + 4 * NS, lat=False)
  sm.remote(t + 5 * NS, deg=30.)
  assert run(rs, sm, t + 5 * NS)  # still armed: the next lateral engage picks it up again


def test_lateral_engage_before_arming_does_not_count():
  rs, sm = RemoteSteering(), FakeSM()
  t = 10 * NS
  sm.remote(t)
  run(rs, sm, t, lat=False)
  sm.remote(t + NS // 10)
  run(rs, sm, t + NS // 10)  # lateral on, not armed
  for i in (2, 3):
    sm.remote(t + i * NS // 10)
    run(rs, sm, t + i * NS // 10, cancel=True)
  assert rs.status.armed and not rs.status.engaged


def test_slow_taps_do_nothing():
  rs, sm = RemoteSteering(), FakeSM()
  for i in range(4):
    t = (10 + i) * NS
    sm.remote(t)
    run(rs, sm, t, cancel=True)
  assert not rs.status.armed


def arm(rs, sm, t):
  sm.remote(t)
  run(rs, sm, t, cancel=True, lat=False)
  sm.remote(t + NS // 10)
  run(rs, sm, t + NS // 10, cancel=True, lat=False)
  assert rs.status.armed


def test_stale_remote_hands_back_and_resumes():
  rs, sm = RemoteSteering(), FakeSM()
  t = 10 * NS
  arm(rs, sm, t)
  t += NS
  sm.remote(t, deg=30.)
  assert run(rs, sm, t)
  assert rs.status.torque > 0  # left tilt -> left torque
  assert not run(rs, sm, t + NS // 2)  # nothing new for 0.5 s: openpilot steers
  assert rs.status.armed and rs.status.torque == 0.
  sm.remote(t + NS, deg=30.)
  assert run(rs, sm, t + NS)


def test_lateral_gate_still_rules():
  rs, sm = RemoteSteering(), FakeSM()
  t = 10 * NS
  arm(rs, sm, t)
  sm.remote(t + NS, deg=30.)
  assert not run(rs, sm, t + NS, lat=False)  # stalk off: nobody steers


def test_disarm_without_remote():
  rs, sm = RemoteSteering(), FakeSM()
  t = 10 * NS
  arm(rs, sm, t)
  run(rs, sm, t + 5 * NS, cancel=True)
  run(rs, sm, t + 5 * NS + NS // 5, cancel=True)
  assert not rs.status.armed and rs.status.arm_count == 2


def test_pickup_starts_from_the_wheel():
  rs, sm = RemoteSteering(), FakeSM()
  t = 10 * NS
  arm(rs, sm, t)
  sm.remote(t + NS, deg=0.)
  run(rs, sm, t + NS, angle=200.)
  assert rs.servo.r == pytest.approx(200. - 5.0, abs=0.1)  # one rate-limited step (500 deg/s) toward 0
  w = SimpleNamespace()
  rs.write(w)
  assert w.steering and w.armed and w.connected and w.armCount == 1
