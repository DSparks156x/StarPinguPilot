import math
import unittest
from types import SimpleNamespace

from opendbc.car.volkswagen.values import VolkswagenFlags
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle


class TestTTStopAngle(unittest.TestCase):
  def setUp(self):
    self.cp = SimpleNamespace(brand='volkswagen', carFingerprint='AUDI_TT_MK2', flags=VolkswagenFlags.PQ_PLA, steerLimitTimer=1.)
    self.cs = SimpleNamespace(vEgo=0.6, steeringAngleDeg=5., brakePressed=True, gasPressed=False, steeringPressed=False)
    self.controller = LatControlAngle(self.cp, None, 0.01)

  def request(self, angle, active=True):
    vm = SimpleNamespace(get_steer_from_curvature=lambda *_: math.radians(angle))
    params = SimpleNamespace(roll=0., angleOffsetDeg=0.)
    _, output, state = self.controller.update(active, self.cs, vm, params, False, 0., False, 0.)
    self.assertAlmostEqual(output, state.steeringAngleDesiredDeg, places=5)
    return output

  def test_small_reversals_and_sustained_motion(self):
    for target in (5., 5.6, 4.4, 5.2):
      self.assertAlmostEqual(self.request(target), 5.)
    self.assertAlmostEqual(self.request(7.), 6.25)
    self.assertAlmostEqual(self.request(7.), 6.25)
    self.assertAlmostEqual(self.request(-20.), -20.)

  def test_bypass(self):
    for key, value in [('brakePressed', False), ('gasPressed', True), ('steeringPressed', True),
                       ('vEgo', 1.5), ('steeringAngleDeg', -15.)]:
      with self.subTest(key=key):
        self.controller.reset()
        self.request(5.)
        old = getattr(self.cs, key)
        setattr(self.cs, key, value)
        self.assertAlmostEqual(self.request(5.5), 5.5)
        setattr(self.cs, key, old)

  def test_reset_and_inactive(self):
    self.request(5.)
    self.controller.reset()
    self.assertAlmostEqual(self.request(5.5), 5.5)
    self.assertAlmostEqual(self.request(8., False), 5.)
    self.assertAlmostEqual(self.request(6.), 6.)

  def test_platform_gate(self):
    for fingerprint, flags in [('AUDI_TT_MK2', 0), ('VOLKSWAGEN_GOLF_MK7', VolkswagenFlags.PQ_PLA)]:
      self.cp.carFingerprint, self.cp.flags = fingerprint, flags
      self.controller = LatControlAngle(self.cp, None, 0.01)
      self.request(5.)
      self.assertAlmostEqual(self.request(5.5), 5.5)
