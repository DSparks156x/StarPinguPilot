"""StarPinguPilot: Audi TT ECU ACC / Full ACC controller (pq_acc.py), handoff sections 2, 4, 6, 7."""
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen import pq_acc
from opendbc.car.volkswagen.pq_acc import (AccCarState, AccController, SOLLBESCHL_NEUTRAL, SOLLBESCHL_ZERO, EPB_RAW_NONE,
                                           handover_speed, sollbeschl_raw, epb_raw)
from opendbc.car.volkswagen.pq_modes import ECU_ACC_MIN_ENABLE_SPEED
from opendbc.car.volkswagen.values import VolkswagenFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState
ACC_SYSTEM, EPB_1 = 0x368, 0x5C0
BUS = 1


def xor(dat, skip):
  x = 0
  for i, b in enumerate(dat):
    if i != skip:
      x ^= b
  return x


def decode_acc(dat):
  return {
    "counter": dat[1] & 0xF,
    "sta_adr": (dat[1] >> 4) & 0x3,
    "schub": (dat[1] >> 7) & 1,
    "freig": (dat[2] >> 7) & 1,
    "raw": ((dat[4] & 0x7) << 8) | dat[3],
    "anhalten": (dat[4] >> 6) & 1,
    "fehler": (dat[4] >> 7) & 1,
    "checksum_ok": dat[0] == xor(dat, 0),
  }


def decode_epb(dat):
  return {
    "counter": dat[0] & 0xF,
    "freigabe": (dat[4] >> 1) & 1,
    "raw": dat[3],
    "kl15": (dat[4] >> 5) & 1,
    "static_zero": (dat[0] & 0xF0) == 0 and dat[1] == 0 and (dat[4] & 0x5D) == 0 and dat[5] == 0 and dat[6] == 0,
    "checksum_ok": dat[7] == xor(dat[:7], 7),
  }


class Rig:
  """Drives AccController/AccCarState at 100 Hz with a simple point-mass car."""
  def __init__(self, full=True):
    flags = VolkswagenFlags.PQ | VolkswagenFlags.PQ_CC_ONLY | VolkswagenFlags.NO_EXT_CAN | VolkswagenFlags.PQ_ECU_ACC
    if full:
      flags |= VolkswagenFlags.PQ_FULL_ACC
    self.CP = structs.CarParams(flags=int(flags), minEnableSpeed=-1. if full else ECU_ACC_MIN_ENABLE_SPEED)
    self.packer = CANPacker("vw_pq")
    self.ctrl = AccController(self.CP, None)
    self.CS = SimpleNamespace(out=structs.CarState(), pq_acc=AccCarState(self.CP))
    self.CS.out.cruiseState.available = True
    self.frame = 0
    self.v = 0.
    self.log = []

  def step(self, accel, long_active=True, state=LongCtrlState.pid, gas=False, brake=False, cancel=False, v=None):
    if v is not None:
      self.v = v
    out = self.CS.out
    out.vEgo = out.vEgoRaw = self.v
    out.standstill = self.v == 0.
    out.gasPressed, out.brakePressed = gas, brake
    self.CS.pq_acc.stopped = out.standstill
    CC = structs.CarControl(longActive=long_active)
    CC.actuators.accel = accel
    CC.actuators.longControlState = state
    CC.cruiseControl.cancel = cancel
    sends, out_accel = self.ctrl.update(self.packer, BUS, CC, self.CS, self.frame)
    entry = {"frame": self.frame, "v": self.v, "phase": self.ctrl.phase, "state": self.ctrl.state}
    for addr, dat, bus in sends:
      assert bus == BUS
      if addr == ACC_SYSTEM:
        entry["acc"] = decode_acc(dat)
      elif addr == EPB_1:
        entry["epb"] = decode_epb(dat)
    self.log.append(entry)
    self.frame += 1
    return entry

  def drive(self, a_real):
    self.v = max(self.v + a_real * DT_CTRL, 0.)


def last(log, key, upto=None):
  for e in reversed(log[:upto]):
    if key in e:
      return e[key]
  return None


class TestEncoding(unittest.TestCase):
  def test_raw(self):
    self.assertEqual(sollbeschl_raw(0.), SOLLBESCHL_ZERO)
    self.assertEqual(sollbeschl_raw(3.01), SOLLBESCHL_NEUTRAL - 1)  # clamped below 0x7FE: a request is never neutral
    for a, raw in ((-0.5, 156), (-1., 145), (-2., 124), (-3., 104), (-3.5, 93), (0., 166), (0.5, 166)):
      self.assertEqual(epb_raw(a), raw)
    self.assertAlmostEqual(handover_speed(-1.) * CV.MS_TO_KPH, 19.3)
    self.assertAlmostEqual(handover_speed(-3.) * CV.MS_TO_KPH, 22.9)

  def test_frames_parse_with_dbc(self):
    # pack through the controller and decode with the DBC (checksum/counter validated by the parser)
    parser = CANParser("vw_pq", [("ACC_System", 50), ("EPB_1", 50)], BUS)
    rig2 = Rig()
    frames = []
    for i in range(20):
      rig2.CS.out.vEgo = 5.
      CC = structs.CarControl(longActive=True)
      CC.actuators.accel = -1.
      sends, _ = rig2.ctrl.update(rig2.packer, BUS, CC, rig2.CS, i)
      frames.append((i * 10_000_000, [(a, d, b) for a, d, b in sends]))
    parser.update(frames)
    self.assertTrue(parser.can_valid)
    self.assertEqual(parser.vl["ACC_System"]["ACS_FreigSollB"], 1)
    self.assertEqual(parser.vl["EPB_1"]["EP1_Status_Kl_15"], 1)


class TestCommon(unittest.TestCase):
  def test_neutral_when_disengaged(self):
    for full in (False, True):
      rig = Rig(full)
      for i in range(50):
        e = rig.step(-1., long_active=False, v=20.)
        if "acc" in e:
          self.assertEqual((e["acc"]["freig"], e["acc"]["raw"], e["acc"]["sta_adr"]), (0, SOLLBESCHL_NEUTRAL, 2))
        if "epb" in e:
          self.assertEqual((e["epb"]["freigabe"], e["epb"]["raw"]), (0, EPB_RAW_NONE))
      self.assertEqual("epb" in rig.log[0], full)

  def test_cadence_counters_checksums(self):
    for full in (False, True):
      rig = Rig(full)
      for i in range(400):
        rig.step(-0.5 if i < 200 else 0.5, long_active=i % 97 > 10, v=15.)
      for key in ("acc", "epb") if full else ("acc",):
        frames = [e for e in rig.log if key in e]
        self.assertGreaterEqual(len(frames), 195)
        prev_frame = None
        prev_counter = None
        for e in frames:
          m = e[key]
          self.assertTrue(m["checksum_ok"])
          if prev_counter is not None:
            self.assertEqual(m["counter"], (prev_counter + 1) % 16)
            self.assertLessEqual(e["frame"] - prev_frame, 2)
          prev_counter, prev_frame = m["counter"], e["frame"]
        if key == "acc":
          self.assertTrue(all(e["acc"]["fehler"] == 0 and e["acc"]["sta_adr"] != 3 for e in frames))
        else:
          self.assertTrue(all(e["epb"]["static_zero"] and e["epb"]["kl15"] for e in frames))

  def test_jerk_and_comfort_cap(self):
    rig = Rig(False)
    for _ in range(300):
      rig.step(3.0, v=30.)
    raws = [e["acc"]["raw"] for e in rig.log if "acc" in e]
    self.assertEqual(max(raws), sollbeschl_raw(pq_acc.ACCEL_MAX))
    steps = [abs(b - a) for a, b in zip(raws, raws[1:])]
    self.assertLessEqual(max(steps), round(pq_acc.ACC_JERK * 2 * DT_CTRL / 0.005) + 1)


class TestModeA(unittest.TestCase):
  def test_no_epb_and_no_stop(self):
    rig = Rig(False)
    for _ in range(200):
      e = rig.step(-1., state=LongCtrlState.stopping, v=8.)
      self.assertNotIn("epb", e)
      if "acc" in e:
        self.assertEqual(e["acc"]["anhalten"], 0)

  def test_schubabsch(self):
    rig = Rig(False)
    for _ in range(200):
      rig.step(-1.2, v=25.)
    self.assertEqual(last(rig.log, "acc")["schub"], 1)
    for _ in range(200):
      rig.step(0.2, v=25.)
    self.assertEqual(last(rig.log, "acc")["schub"], 0)

  def test_brake_alert(self):
    rig = Rig(False)
    for i in range(100):
      e = rig.step(-2.0, v=30.)
      self.assertEqual(e["state"] == pq_acc.STATE_BRAKE, i >= pq_acc.BRAKE_ALERT_FRAMES)
    e = rig.step(-1.0, v=30.)
    self.assertEqual(e["state"], pq_acc.STATE_ACTIVE)

  def test_low_speed_warning(self):
    rig = Rig(False)
    v_min = ECU_ACC_MIN_ENABLE_SPEED
    self.assertEqual(rig.step(-0.5, v=v_min + 10 * CV.KPH_TO_MS)["state"], pq_acc.STATE_ACTIVE)
    self.assertEqual(rig.step(-0.5, v=v_min + 4 * CV.KPH_TO_MS)["state"], pq_acc.STATE_LOW_SPEED)
    self.assertEqual(rig.step(0.3, v=v_min + 4 * CV.KPH_TO_MS)["state"], pq_acc.STATE_ACTIVE)
    self.assertEqual(rig.step(0.3, v=v_min + 1 * CV.KPH_TO_MS)["state"], pq_acc.STATE_LOW_SPEED)


class TestModeBStop(unittest.TestCase):
  """Stop from 30 km/h at -1 m/s^2, hold, drive off (handoff section 6 and first car test 10.3)."""
  def run_stop(self, hold_s=3.0):
    rig = Rig(True)
    rig.v = 30 * CV.KPH_TO_MS
    # approach
    while rig.v > 0:
      stopping = rig.v < 0.3
      rig.step(-1.0 if not stopping else -0.55, state=LongCtrlState.stopping if stopping else LongCtrlState.pid)
      # the car follows the strongest active request
      a = min(rig.ctrl.acc_accel, rig.ctrl.epb_accel if rig.ctrl.phase in (pq_acc.PH_EPB, pq_acc.PH_HOLD) else 0.)
      rig.drive(a)
      if rig.frame > 2000:
        self.fail("never stopped")
    stop_frame = rig.frame
    for _ in range(int(hold_s / DT_CTRL)):
      rig.step(-0.55, state=LongCtrlState.stopping)
    hold_end = rig.frame
    for _ in range(100):
      rig.step(1.0, state=LongCtrlState.pid)
      if rig.frame - hold_end > 20:
        rig.drive(1.0)
    return rig, stop_frame, hold_end

  def test_choreography(self):
    rig, stop_frame, hold_end = self.run_stop()
    log = rig.log

    # EPB_1 is enabled exactly below the handover speed, with the same (bumpless) target
    first_epb = next(e for e in log if "epb" in e and e["epb"]["freigabe"])
    self.assertLessEqual(first_epb["v"], handover_speed(-1.0) + 0.05)
    self.assertGreater(first_epb["v"], 15 * CV.KPH_TO_MS)
    self.assertTrue(all(not e["epb"]["freigabe"] for e in log if "epb" in e and e["frame"] < first_epb["frame"]))
    self.assertGreaterEqual(first_epb["epb"]["raw"], epb_raw(-1.0) - 1)

    # EPB_1 jerk limit
    epb_raws = [e["epb"]["raw"] for e in log[:stop_frame] if "epb" in e and e["epb"]["freigabe"]]
    self.assertLessEqual(max(abs(b - a) for a, b in zip(epb_raws, epb_raws[1:])),
                         round(pq_acc.EPB_JERK_APPLY * 2 * DT_CTRL / 0.048) + 1)

    for e in log[:stop_frame]:
      if "acc" in e and e["v"] > 0 and e["frame"] >= 50:  # after the jerk-limited 0x368 ramp-in at engagement
        acc = e["acc"]
        # 0x368 is never ~0 (hold speed) while braking and moving
        self.assertEqual(acc["freig"], 1)
        self.assertLess(acc["raw"], sollbeschl_raw(-0.25), e)
        if e["phase"] == pq_acc.PH_EPB:
          self.assertEqual(acc["anhalten"], 1)
          # slightly weaker than EPB_1 (or the -0.3 floor)
          epb_a = last(log, "epb", log.index(e) + 1)["raw"] * 0.048 - 7.968
          self.assertGreaterEqual(acc["raw"] * 0.005 - 7.22, epb_a - 0.06)
      if "epb" in e and e["v"] < pq_acc.STOP_ZONE_KPH * CV.KPH_TO_MS:
        # real decel through the stop so the EC1 captures hold torque
        self.assertEqual(e["epb"]["freigabe"], 1)
        self.assertLessEqual(e["epb"]["raw"], epb_raw(pq_acc.STOP_DECEL))

    # the first standstill frame sends 0x368 real 0 at once
    stop_entry = log[stop_frame]
    self.assertEqual(stop_entry["v"], 0.)
    self.assertIn("acc", stop_entry)
    self.assertEqual(stop_entry["acc"]["raw"], SOLLBESCHL_ZERO)
    self.assertEqual(stop_entry["acc"]["freig"], 1)

    # holding: real 0, FreigSollB, Anhaltewunsch, EPB_1 Freigabe; never negative at v = 0
    for e in log[stop_frame:hold_end]:
      self.assertEqual(e["state"], pq_acc.STATE_HOLDING)
      if "acc" in e:
        self.assertEqual((e["acc"]["raw"], e["acc"]["freig"], e["acc"]["anhalten"]), (SOLLBESCHL_ZERO, 1, 1))
      if "epb" in e:
        self.assertEqual(e["epb"]["freigabe"], 1)
        self.assertGreaterEqual(e["epb"]["raw"], pq_acc.EPB_RAW_MIN)
    for e in log:
      if "acc" in e and e["v"] == 0. and e["acc"]["freig"]:
        self.assertGreaterEqual(e["acc"]["raw"], SOLLBESCHL_ZERO)

    # drive-off: 0x368 positive first, then Freigabe_Ver 0, Anhaltewunsch cleared
    after = log[hold_end:]
    first_pos = next(e for e in after if "acc" in e and e["acc"]["raw"] > SOLLBESCHL_ZERO)
    release = next(e for e in after if "epb" in e and not e["epb"]["freigabe"])
    self.assertLess(first_pos["frame"], release["frame"])
    self.assertEqual(first_pos["acc"]["anhalten"], 0)
    self.assertLessEqual(release["frame"] - first_pos["frame"], int(pq_acc.LAUNCH_RELEASE_S / DT_CTRL) + 3)
    self.assertEqual(release["epb"]["raw"], EPB_RAW_NONE)
    self.assertEqual(release["v"], 0.)  # still at the stop: the hold is released before moving

  def test_override_releases_at_once(self):
    for override in ("gas", "brake", "cancel", "inactive", "main_off"):
      with self.subTest(override=override):
        rig, stop_frame, hold_end = self.run_stop(hold_s=1.0)
        # back to a hold
        rig.v = 0.
        for _ in range(50):
          rig.step(-0.55, state=LongCtrlState.stopping)
        self.assertEqual(rig.ctrl.phase, pq_acc.PH_HOLD)
        kwargs = {"gas": override == "gas", "brake": override == "brake", "cancel": override == "cancel",
                  "long_active": override != "inactive"}
        if override == "main_off":
          rig.CS.out.cruiseState.available = False
        e = rig.step(-0.55, state=LongCtrlState.stopping, **kwargs)
        # both frames are sent in the override frame itself, off cadence if needed
        self.assertIn("epb", e)
        self.assertEqual((e["epb"]["freigabe"], e["epb"]["raw"]), (0, EPB_RAW_NONE))
        self.assertIn("acc", e)
        self.assertEqual((e["acc"]["freig"], e["acc"]["raw"]), (0, SOLLBESCHL_NEUTRAL))
        # no re-engagement by itself after the pedal is released
        rig.CS.out.cruiseState.available = True
        rig.step(-0.55, state=LongCtrlState.stopping, long_active=False)
        self.assertTrue(all(not x["epb"]["freigabe"] for x in rig.log[-3:] if "epb" in x))

  def test_override_while_braking(self):
    rig = Rig(True)
    for _ in range(100):
      rig.step(-1.0, v=10 * CV.KPH_TO_MS)
    self.assertEqual(rig.ctrl.phase, pq_acc.PH_EPB)
    e = rig.step(-1.0, gas=True)
    self.assertEqual(e["epb"]["freigabe"], 0)
    self.assertEqual(e["acc"]["freig"], 0)

  def test_hold_lost_alert(self):
    rig, stop_frame, hold_end = self.run_stop(hold_s=1.0)
    rig.v = 0.
    for _ in range(50):
      rig.step(-0.55, state=LongCtrlState.stopping)
    e = rig.step(-0.55, state=LongCtrlState.stopping, v=0.6)  # rolling while held
    self.assertEqual(e["state"], pq_acc.STATE_HOLD_LOST)
    self.assertEqual(rig.ctrl.phase, pq_acc.PH_EPB)
    for _ in range(10):
      e = rig.step(-0.55, state=LongCtrlState.stopping, v=0.6)
      self.assertEqual(e["state"], pq_acc.STATE_HOLD_LOST)
      if "acc" in e:
        self.assertLess(e["acc"]["raw"], SOLLBESCHL_ZERO)   # moving again: 0x368 negative, EPB_1 brakes
      if "epb" in e:
        self.assertEqual(e["epb"]["freigabe"], 1)

  def test_release_while_moving(self):
    rig = Rig(True)
    for _ in range(100):
      rig.step(-1.0, v=10 * CV.KPH_TO_MS)
    self.assertEqual(rig.ctrl.phase, pq_acc.PH_EPB)
    for _ in range(200):
      rig.step(0.5, v=10 * CV.KPH_TO_MS)
    self.assertEqual(rig.ctrl.phase, pq_acc.PH_ACC)
    epb = [e["epb"] for e in rig.log[100:] if "epb" in e]
    on = [m for m in epb if m["freigabe"]]
    self.assertTrue(on and not epb[-1]["freigabe"])
    raws = [m["raw"] for m in on]
    self.assertEqual(raws, sorted(raws))   # ramps out, no step


class TestCarState(unittest.TestCase):
  def run_cs(self, seq, full=False):
    flags = VolkswagenFlags.PQ | VolkswagenFlags.PQ_ECU_ACC | (VolkswagenFlags.PQ_FULL_ACC if full else 0)
    acs = AccCarState(structs.CarParams(flags=int(flags)))
    faults = []
    for sta_gra, commanding, standstill, v in seq:
      cp = SimpleNamespace(vl={"Motor_2": {"MO2_Sta_GRA": sta_gra}, "Bremse_5": {"BR5_Stillstand": 0}})
      ret = structs.CarState(standstill=standstill, vEgo=v)
      ret.cruiseState.speed = 30.
      acs.commanding = commanding
      acs.update(cp, ret)
      faults.append(ret.accFaulted)
      self.assertEqual(ret.cruiseState.speed, 0.)
    return faults

  def test_accepted(self):
    self.assertFalse(any(self.run_cs([(0, True, False, 10.)] * 30 + [(1, True, False, 10.)] * 300)))

  def test_not_accepted(self):
    faults = self.run_cs([(0, True, False, 10.)] * 150)
    self.assertFalse(faults[pq_acc.ACCEPT_TIMEOUT_FRAMES - 1])
    self.assertTrue(faults[-1])

  def test_ecu_fault(self):
    self.assertTrue(self.run_cs([(3, False, False, 10.)])[0])

  def test_lost_while_moving_not_at_stop(self):
    seq = [(1, True, False, 10.)] * 10 + [(0, True, True, 0.)] * 200
    self.assertFalse(any(self.run_cs(seq)))
    seq = [(1, True, False, 10.)] * 10 + [(0, True, False, 10.)] * 100
    self.assertTrue(self.run_cs(seq)[-1])


if __name__ == "__main__":
  unittest.main()
