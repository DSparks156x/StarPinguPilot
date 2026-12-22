"""StarPinguPilot: Audi TT PLA controller (pq_pla.py) against a simulated EPS and the real panda safety (libsafety)."""
import math
import random
import types
import unittest

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.volkswagen import pq_pla
from opendbc.car.volkswagen.values import VolkswagenSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

DEG = pq_pla.UNITS_PER_DEG
BUS = 1


def lw1_crc(dat):
  d = bytearray(dat)
  d[7] = ~(d[0] + d[1] + d[2] + d[3] + d[5]) & 0xFF
  return bytes(d)


class EpsSim:
  """TT 3305 PLA state machine (EPSRe/notes/PLA_tt3305.md), 10 ms task, Lenkhilfe_2 every 50 ms."""
  def __init__(self, state=9, gate_ok=True, max_rate=2000.):
    self.max_rate = max_rate
    self.state = state
    self.reported = state
    self.abort = 0
    self.cmd = 9
    self.req = 0.           # deg, last received (held on a missing/blocked frame)
    self.prev_req = 0.
    self.cmd_cnt = 0
    self.cnt_cmd = None
    self.bad_cnt = 0
    self.angle = 0.         # wheel, deg
    self.rate = 0.
    self.gate_ok = gate_ok
    self.driver_nm = 0.
    self.driver_rate = 0.   # deg/s the driver moves the wheel with
    self.bad_aborts = []
    self.was_6 = False
    self.last_req_6 = 0.
    self.max_step_in_6 = 0.  # largest request step the EPS saw inside one active move (deg per 10 ms)
    self.t = 0

  def receive(self, cmd, req_deg):
    self.cmd, self.req = cmd, req_deg

  def step(self):
    c = self.cmd
    self.cmd_cnt = self.cmd_cnt + 1 if c == self.cnt_cmd else 1
    self.cnt_cmd = c
    held = self.cmd_cnt >= 10
    s = self.state
    hands_off = abs(self.driver_nm) < 7.0
    if s == 9 and c == 8 and held:
      s = 8
    elif s == 8 and c == 4 and held and hands_off and self.gate_ok:
      s = 4
    elif s == 4:
      if c == 6 and held:
        s = 6
        self.prev_req = self.angle
      elif c not in (4, 6) and held:
        s = 8
    elif s == 6:
      self.bad_cnt = self.bad_cnt + 1 if c not in (6, 8) else 0
      if c == 8 and held:
        s = 8
      elif abs(self.driver_nm) >= 7.0:
        s, self.abort = 10, 2
      elif abs(self.req - self.prev_req) > 100:
        s, self.abort = 10, 4
      elif abs(self.req - self.angle) > 250:
        s, self.abort = 10, 3
      elif self.bad_cnt >= 10:
        s, self.abort = 10, 7
      self.prev_req = self.req
    elif s == 10 and c == 8:
      s = 8
    elif s in (2, 3) and c == 9 and held:
      s = 9
    if s == 10 and self.state != 10 and self.abort != 2:
      self.bad_aborts.append(self.abort)  # 3 tracking, 4 discontinuity, 7 bad command: openpilot's fault
    if s != self.state:
      self.cmd_cnt = 0
      self.cnt_cmd = None
    self.state = s

    # wheel: PLA servo while active (outer 35/s, 2000 deg/s, slewed), plus the driver
    if self.state == 6:
      if self.was_6:
        self.max_step_in_6 = max(self.max_step_in_6, abs(self.req - self.last_req_6))
      self.last_req_6 = self.req
      rate_cmd = float(np.clip(35. * (self.req - self.angle), -self.max_rate, self.max_rate))
      self.rate += float(np.clip(rate_cmd - self.rate, -120., 120.)) * 0.25
    else:
      self.rate = 0.
    self.was_6 = self.state == 6
    self.angle = float(np.clip(self.angle + (self.rate + self.driver_rate) * 0.01, -480., 480.))  # TT lock to lock

    self.t += 1
    if self.t % 5 == 0:
      self.reported = self.state


class Harness:
  def __init__(self, eps=None, speed=10., seed=0):
    self.rng = random.Random(seed)
    self.CP = pq_pla.get_pla_safety_cp()
    self.cs = pq_pla.PlaCarState(self.CP)
    self.ctrl = pq_pla.PlaController(self.CP, None)
    self.packer = CANPacker("vw_pq")
    self.eps = eps or EpsSim()
    self.speed = speed
    self.lat_active = True
    self.target = 0.
    self.frame = 0
    self.lw1_cnt = 0
    self.sent = []          # (cmd, req_units, allowed, eps_state)
    self.blocked = []
    self.out = structs.CarState()
    self.ret = structs.CarState()

    self.safety = libsafety_py.libsafety
    self.safety.set_alternative_experience(0)
    param = VolkswagenSafetyFlags.PQ_NO_EXT_CAN.value | VolkswagenSafetyFlags.PQ_PLA.value
    self.safety.set_safety_hooks(structs.CarParams.SafetyModel.volkswagenPq, param)
    self.safety.init_tests()
    self.safety.set_timer(0)
    self.safety.set_controls_allowed(True)

  def _rx(self, name, values, fix=None):
    addr, dat, bus = self.packer.make_can_msg(name, BUS, values)
    if fix is not None:
      dat = fix(dat)
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def tick(self):
    """One 10 ms step: EPS, sensors to the panda and CarState, then (every 2nd step) the controller."""
    self.safety.set_timer(self.frame * 10000)
    self.eps.step()
    angle_units = int(round(self.eps.angle * DEG))
    torque = int(round(self.eps.driver_nm * 100))
    rate = (self.eps.rate + self.eps.driver_rate)

    self._rx("Lenkwinkel_1", {"LW1_LRW": abs(angle_units) / DEG, "LW1_LRW_Sign": angle_units < 0, "LW1_ID": 0x80,
                              "LW1_Zaehler": self.lw1_cnt}, lw1_crc)
    self.lw1_cnt = (self.lw1_cnt + 1) % 16
    self._rx("Lenkhilfe_3", {"LH3_LM": abs(torque), "LH3_LMSign": torque < 0})
    self._rx("Bremse_1", {"BR1_Rad_kmh": self.speed * 3.6})
    self.safety.set_controls_allowed(self.lat_active)

    vl = {
      "Lenkhilfe_2": {"LH2_StatEPS_PLA": self.eps.reported, "LH2_PLA_Abbr": self.eps.abort, "LH2_PLA_Err": 0,
                      "LH2_aktLenkeingriff": 64 if self.eps.reported == 6 else 1},
      "Lenkwinkel_1": {"LW1_LRW": abs(angle_units) / DEG, "LW1_LRW_Sign": int(angle_units < 0), "LW1_Status": 0,
                       "LW1_ID": 0x80, "LW1_Sta_KL30": 0},
    }
    self.ret = structs.CarState()
    self.ret.steeringTorque = torque
    self.cs.update(types.SimpleNamespace(vl=vl), self.ret)
    self.out.vEgoRaw = self.speed
    self.out.steeringRateDeg = rate
    self.out.steeringTorque = torque
    self.out.steeringAngleDeg = self.eps.angle

    if self.frame % pq_pla.STEER_STEP == 0:
      CC = structs.CarControl()
      CC.latActive = self.lat_active
      CC.leftBlinker, CC.rightBlinker = self.out.leftBlinker, self.out.rightBlinker
      CC.actuators.steeringAngleDeg = self.target
      CS = types.SimpleNamespace(pq_pla=self.cs, out=self.out)
      sends, angle = self.ctrl.update(self.packer, BUS, CC, CS, self.frame)
      self.last_sends = sends
      for addr, dat, bus in sends:
        allowed = self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
        if addr == 0x3D4:
          cmd = dat[1] >> 4
          units = dat[2] | ((dat[3] & 0x7F) << 8)
          units = -units if dat[3] & 0x80 else units
          self.sent.append((cmd, units, allowed, self.eps.state, angle_units))
          if allowed:
            self.eps.receive(cmd, units / DEG)
          else:
            self.blocked.append((self.frame, cmd, units, angle_units, self.eps.state))
        elif not allowed:
          self.blocked.append((self.frame, addr))
    self.frame += 1

  def run(self, seconds, fn=None):
    for _ in range(int(seconds * 100)):
      if fn is not None:
        fn(self)
      self.tick()


class TestPqPla(unittest.TestCase):
  def test_nudge_only_relaxes_opposing_error(self):
    for sign in (-1, 1):
      cc = structs.CarControl(leftBlinker=sign > 0, rightBlinker=sign < 0)
      cs = structs.CarState(leftBlinker=sign > 0, rightBlinker=sign < 0, steeringAngleDeg=sign * 2., steeringTorque=sign * 120.)
      self.assertEqual(pq_pla.yield_to_nudge(0., cc, cs), sign * 1.5)
      self.assertEqual(pq_pla.yield_to_nudge(sign * 1., cc, cs), sign * 2.)
      self.assertEqual(pq_pla.yield_to_nudge(sign * 3., cc, cs), sign * 3.)
      self.assertEqual(pq_pla.yield_to_nudge(0., structs.CarControl(), cs), 0.)
      cs.steeringTorque = sign * 100.
      self.assertEqual(pq_pla.yield_to_nudge(sign * 1., cc, cs), sign * 1.5)
      cs.steeringTorque = -sign * 130.
      self.assertEqual(pq_pla.yield_to_nudge(0., cc, cs), 0.)
      cs.steeringTorque = sign * 130.
      cs.leftBlindspot, cs.rightBlindspot = sign > 0, sign < 0
      self.assertEqual(pq_pla.yield_to_nudge(0., cc, cs), 0.)
      cs.leftBlindspot, cs.rightBlindspot = False, False
      cs.leftBlinker, cs.rightBlinker = sign < 0, sign > 0
      self.assertEqual(pq_pla.yield_to_nudge(0., cc, cs), 0.)

  def test_moving_target_tracking_and_boundary_braking(self):
    c = Harness().ctrl
    for sign in (-1, 1):
      c.req, c.req_v = 0, sign * 48
      target = sign * 100
      # Stationary target brakes to rest with MAX_ACCEL
      c.last_target = None
      self.assertEqual(c._limit(target, 0, 3.), sign * pq_pla.stopping_step(100, pq_pla.MAX_ACCEL))
      # Moving target advancing in the same direction keeps rate instead of braking to 0
      c.last_target = sign * 60
      self.assertEqual(c._limit(target, 0, 3.),
                       sign * pq_pla.stopping_step(100 + 40 * 40 // (2 * pq_pla.MAX_ACCEL), pq_pla.MAX_ACCEL))
      # Near the tracking window boundary, boundary stopping still caps the step
      c.last_target = sign * 60
      room = math.floor(pq_pla.window_units(3.) - pq_pla.WINDOW_MARGIN)
      self.assertEqual(c._limit(target, sign * (100 - room), 3.), sign * pq_pla.stopping_step(100, pq_pla.MAX_ACCEL))

  def test_reversal_across_speed_bands(self):
    self.assertEqual(pq_pla.MAX_ACCEL, 22)
    self.assertLess(pq_pla.MAX_ACCEL, pq_pla.PANDA_MAX_DDELTA)
    for sign in (-1, 1):
      for speed in (0., 3., 4., 4.9, 5., 6.):
        with self.subTest(sign=sign, speed=speed):
          h = Harness(speed=speed)
          h.run(1.)
          h.target = sign * 150.
          h.run(0.14)
          req = [sign * x[1] for x in h.sent[-8:]]
          self.assertEqual(req[-1] - req[-2], 7 * pq_pla.MAX_ACCEL)
          h.target = -h.target
          h.run(0.4)
          reverse = [sign * x[1] for x in h.sent[-20:]]
          self.assertEqual(reverse[0] - req[-1], 6 * pq_pla.MAX_ACCEL)
          self.assertLess(reverse[-1], req[-1])
          self.assertTrue(all(cmd == 6 for cmd, *_ in h.sent[-30:]))
          self.assertEqual(h.blocked, [])

  def test_at_speed_vehicle_model_limits(self):
    for speed in (10., 15., 20., 25., 30., 35.):
      with self.subTest(speed=speed):
        h = Harness(speed=speed)
        h.run(1.)
        start = len(h.sent)
        for target in (150., -150., 0.):
          h.target = target
          h.run(0.5)
        active = h.sent[start:]
        self.assertTrue(all(cmd == 6 for cmd, *_ in active))
        self.assertEqual(h.blocked, [])
        max_step = math.floor(pq_pla.get_max_angle_delta_vm(speed, h.ctrl.VM, pq_pla.PlaLimits) * DEG)
        steps = np.diff([0] + [req for _, req, *_ in active])
        self.assertEqual(steps[0], min(pq_pla.MAX_ACCEL, max_step))
        self.assertLessEqual(max(abs(steps)), max_step)
        self.assertLessEqual(max(abs(np.diff(steps))), pq_pla.MAX_ACCEL)

  def test_prearm_rate_settling(self):
    for case in ('settle', 'persistent', 'torque', 'moving', 'disabled'):
      with self.subTest(case=case):
        h = Harness(speed=3.)
        for _ in range(100):
          h.tick()
          if h.ctrl.cmd == 4 and h.ctrl.cmd_frames == pq_pla.HOLD_FRAMES:
            break
        self.assertEqual(h.ctrl.cmd, 4)
        self.assertEqual(h.eps.reported, 4)
        h.eps.driver_rate = 5.95
        h.run(0.02)
        self.assertEqual(h.sent[-1][0], 4)
        self.assertEqual(h.sent[-1][1], h.sent[-1][-1])
        if case == 'settle':
          h.eps.driver_rate = 0.
        elif case == 'persistent':
          h.run((pq_pla.SETTLE_FRAMES - 1) * pq_pla.DT)
        elif case == 'torque':
          h.eps.driver_nm = 1.
        elif case == 'moving':
          h.eps.driver_rate = 30.
        else:
          h.lat_active = False
        h.run(0.02)
        self.assertEqual(h.sent[-1][0], 6 if case == 'settle' else 8)
        self.assertEqual(h.blocked, [])

  def test_sustained_large_target_with_slow_rack(self):
    """A lagging rack must not repeatedly release at the tracking window."""
    for direction in (-1, 1):
      for max_rate in (0., 12., 35.):
        with self.subTest(direction=direction, max_rate=max_rate):
          h = Harness(eps=EpsSim(max_rate=max_rate), speed=0.)
          h.run(1.)
          self.assertEqual(h.eps.state, 6)
          h.target = direction * 1459.
          active_start = len(h.sent)

          h.run(4.)
          active = h.sent[active_start:]
          self.assertTrue(all(cmd == 6 for cmd, *_ in active), [cmd for cmd, *_ in active[-20:]])
          self.assertEqual(h.blocked, [], h.blocked[:5])
          self.assertEqual(h.eps.bad_aborts, [])
          expected_window = math.floor(pq_pla.window_units(1.) - pq_pla.WINDOW_MARGIN)
          self.assertTrue(all(abs(req - meas) <= expected_window for _, req, _, _, meas in active))
          if max_rate:
            self.assertGreater(direction * h.eps.angle, 10.)
          else:
            self.assertEqual(direction * active[-1][1], expected_window)

  def test_release_when_wheel_moves_outside_window(self):
    h = Harness(speed=0.)
    h.run(1.)
    self.assertEqual(h.eps.state, 6)
    h.eps.angle = -((pq_pla.window_units(1.) - 0.5 * pq_pla.WINDOW_MARGIN) * pq_pla.DEG_PER_UNIT + 4.)
    h.run(0.02)
    cmd, req, allowed, _, meas = h.sent[-1]
    self.assertEqual(cmd, pq_pla.CMD_ARM)
    self.assertEqual(req, meas)
    self.assertTrue(allowed)

  def test_ladder_seed_and_tracking(self):
    h = Harness(speed=10.)
    h.eps.angle = -12.3
    h.target = -12.3
    h.run(1.0)
    self.assertEqual(h.eps.state, 6, h.sent[-5:])
    cmds = [c for c, *_ in h.sent]
    # 8 -> 4 -> 6, each held >= 150 ms
    order = [c for i, c in enumerate(cmds) if i == 0 or c != cmds[i - 1]]
    self.assertEqual(order, [8, 4, 6])
    for c in (8, 4):
      self.assertGreaterEqual(cmds.count(c), pq_pla.HOLD_FRAMES)
    first6 = cmds.index(6)
    self.assertLessEqual(abs(h.sent[first6][1] - h.sent[first6][4]), 1)  # seed = measured
    # slew to a new target
    h.target = 20.
    h.run(3.0)
    self.assertAlmostEqual(h.eps.angle, 20., delta=0.5)
    self.assertEqual(h.blocked, [])

  def test_hca_idle_and_framing(self):
    h = Harness()
    h.run(0.2)
    counters = []
    for addr, dat, _ in h.last_sends:
      if addr == 0xD2:
        self.assertEqual(dat[1] >> 4, 3)
        self.assertEqual(dat[2], 0)
        self.assertEqual(dat[3] & 0x7F, 0)
    h2 = Harness()
    for _ in range(40):
      h2.tick()
      if h2.frame % 2 == 1:
        dat = next(d for a, d, _ in h2.last_sends if a == 0x3D4)
        x = 0
        for b in dat[1:]:
          x ^= b
        self.assertEqual(dat[0], x)                   # PQ XOR checksum (K-matrix: bytes 1-3, rest are zero)
        self.assertEqual(bytes(dat[4:]), bytes(4))
        counters.append(dat[1] & 0xF)
    self.assertEqual(counters, [i % 16 for i in range(counters[0], counters[0] + len(counters))])

  def test_signaled_nudge_preserves_override(self):
    h = Harness()
    h.run(1.)
    h.out.leftBlinker = True
    h.eps.driver_nm = 1.2
    h.eps.driver_rate = 10.
    h.run(.08)
    self.assertEqual(h.sent[-1][0], 6)
    self.assertGreater(h.sent[-1][1], 0)
    h.eps.driver_nm = 1.7
    h.run(.04)
    self.assertEqual(h.sent[-1][0], 8)
    self.assertIsNone(h.ctrl.last_target)
    self.assertFalse(h.blocked)

  def test_release_on_driver_override(self):
    h = Harness()
    h.run(1.0)
    self.assertEqual(h.eps.state, 6)
    n = len(h.sent)

    def push(hh):
      hh.eps.driver_nm = 2.0
      hh.eps.driver_rate = 40.
    h.run(0.06, push)
    after = h.sent[n:]
    self.assertEqual(after[-1][0], 8)
    for cmd, units, _allowed, _, meas in after:
      if cmd == 8:
        self.assertLessEqual(abs(units - meas), 1)
    h.run(0.3, push)
    self.assertEqual(h.eps.state, 8)
    self.assertTrue(all(c == 8 for c, *_ in h.sent[-10:]))

    # hands off: re-arm only after 0.5 s
    def release(hh):
      hh.eps.driver_nm = 0.
      hh.eps.driver_rate = 0.
    h.run(0.4, release)
    self.assertTrue(all(c == 8 for c, *_ in h.sent[-15:]))
    h.run(1.2, release)
    self.assertEqual(h.eps.state, 6)
    self.assertEqual(h.blocked, [])

  def test_release_on_lat_inactive(self):
    h = Harness()
    h.target = 5.
    h.run(1.5)
    self.assertEqual(h.eps.state, 6)
    h.lat_active = False
    h.run(0.02)
    cmd, units, allowed, _, meas = h.sent[-1]
    self.assertEqual(cmd, 8)
    self.assertTrue(allowed)
    self.assertLessEqual(abs(units - meas), 1)
    h.run(0.5)
    self.assertEqual(h.eps.state, 8)
    self.assertEqual(h.blocked, [])

  def test_abort_and_fault_recovery(self):
    h = Harness()
    h.run(1.0)
    h.eps.state, h.eps.abort = 10, 2
    faults = []
    h.run(0.1, lambda hh, faults=faults: faults.append(hh.ret.steerFaultTemporary))
    self.assertTrue(any(faults))
    self.assertEqual(h.sent[-1][0], 8)
    h.run(0.2)
    self.assertEqual(h.eps.state, 8)
    for state in (2, 3):
      h.eps.state = state
      faults = []
      h.run(0.1, lambda hh, faults=faults: faults.append(hh.ret.steerFaultTemporary))
      self.assertTrue(any(faults))
      self.assertIn(9, [c for c, *_ in h.sent[-5:]])
      h.run(0.3)
      self.assertIn(h.eps.state, (9, 8))  # 9, then armed again by the heartbeat
    h.run(1.5)
    self.assertEqual(h.eps.state, 6)
    self.assertFalse(h.ret.steerFaultTemporary)
    self.assertEqual(h.blocked, [])

  def test_no_fault_while_ladder_walks(self):
    h = Harness()
    faults = []
    h.run(1.0, lambda hh: faults.append(hh.ret.steerFaultTemporary))
    self.assertFalse(any(faults[1:]))

  def test_engage_timeout(self):
    h = Harness(eps=EpsSim(gate_ok=False))
    h.run(1.9)  # 0.5 s hands-off at start, CMD 8 hold, then 1.5 s of CMD 4 without the EPS moving
    self.assertFalse(h.ret.steerFaultTemporary)
    h.run(0.3)
    self.assertTrue(h.ret.steerFaultTemporary)
    self.assertEqual(h.sent[-1][0], 8)
    h.eps.gate_ok = True
    h.run(1.0)
    self.assertEqual(h.eps.state, 8)    # still backing off
    h.run(2.5)
    self.assertEqual(h.eps.state, 6)
    self.assertEqual(h.blocked, [])

  def test_no_arm_while_wheel_moving(self):
    h = Harness()
    h.eps.driver_rate = 30.
    h.run(1.0)
    self.assertEqual(h.eps.state, 8)
    self.assertTrue(all(c == 8 for c, *_ in h.sent[-10:]))

  def test_never_exceeds_panda_limits(self):
    """Random targets, speeds, driver pushes, lateral on/off and EPS aborts: the panda never blocks a frame and the
    EPS never sees a discontinuity or a tracking abort."""
    active_total = 0
    for seed in range(12):
      rng = random.Random(seed)
      h = Harness(speed=rng.uniform(0, 35), seed=seed)
      h.eps.angle = rng.uniform(-90, 90) if h.speed < 5 else rng.uniform(-5, 5)
      h.target = h.eps.angle

      def chaos(hh, rng=rng):
        r = rng.random()
        if r < 0.01:
          hh.target = rng.uniform(-400, 400) if hh.speed < 5 else rng.uniform(-40, 40)
        elif r < 0.012:
          hh.lat_active = not hh.lat_active
        elif r < 0.014:
          hh.speed = float(np.clip(hh.speed + rng.uniform(-3, 3), 0, 40))
        elif r < 0.016:
          hh.eps.driver_nm = rng.choice([0., 0., 1.0, 2.0, 4.0, -3.0, 8.0])
          hh.eps.driver_rate = hh.eps.driver_nm * rng.uniform(0, 30)
        elif r < 0.0165 and hh.eps.state == 6:
          hh.eps.state, hh.eps.abort = 10, 99  # injected
        if rng.random() < 0.02:
          hh.target += rng.uniform(-30, 30)
      h.run(30, chaos)
      with self.subTest(seed=seed):
        self.assertEqual(h.blocked, [], h.blocked[:5])
        active = sum(1 for c, *_ in h.sent if c == 6)
        active_total += active
        self.assertGreater(active, 0)
        self.assertEqual(h.eps.bad_aborts, [])
        self.assertLess(h.eps.max_step_in_6, pq_pla.MAX_RATE / DEG + 0.1)
    self.assertGreater(active_total, 1500)  # ~10 % of the time steering under this much chaos


if __name__ == "__main__":
  unittest.main()
