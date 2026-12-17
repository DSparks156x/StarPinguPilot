#!/usr/bin/env python3
# StarPinguPilot: Audi TT Mk2 ECU ACC (ACC_System 0x368) and Full ACC (+ EPB_1 0x5C0), see volkswagen_pq_ecu_acc.h
import unittest

from opendbc.car.volkswagen.values import VolkswagenSafetyFlags as F
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety
import opendbc.safety.tests.test_volkswagen_pq as pq
from opendbc.safety.tests.test_volkswagen_pq import MSG_HCA_1, MSG_LDW_1, MSG_ACC_SYSTEM, MSG_ACC_GRA_ANZEIGE

MSG_EPB_1 = 0x5C0
BUS = 1
NEUTRAL = 3.01        # Sollbeschl raw 0x7FE
EPB_NONE = 166
EPB_MIN = 93
ECU_ACC_PARAM = (F.PQ_NO_EXT_CAN | F.LONG_CONTROL | F.PQ_ECU_ACC).value
FULL_ACC_PARAM = ECU_ACC_PARAM | F.PQ_FULL_ACC.value


def epb_accel(raw):
  return raw * 0.048 - 7.968


class TestVolkswagenPqEcuAccSafety(pq.TestVolkswagenPqLongSafety):
  """Mode A: ECU ACC, everything on bus 1, no EPB_1."""
  BUS = BUS
  PARAM = ECU_ACC_PARAM
  TX_MSGS = [[MSG_HCA_1, BUS], [MSG_LDW_1, BUS], [MSG_ACC_SYSTEM, BUS], [MSG_ACC_GRA_ANZEIGE, BUS]]
  FWD_BLACKLISTED_ADDRS: dict[int, list[int]] = {}
  RELAY_MALFUNCTION_ADDRS = {BUS: (MSG_HCA_1, MSG_LDW_1, MSG_ACC_SYSTEM, MSG_ACC_GRA_ANZEIGE)}

  def setUp(self):
    self.packer = CANPackerSafety("vw_pq")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.volkswagenPq, self.PARAM)
    self.safety.init_tests()

  # ---- bus 1 message helpers ---- #
  def _speed_msg(self, speed):
    return self.packer.make_can_msg_safety("Bremse_1", BUS, {"BR1_Rad_kmh": speed})

  def _torque_driver_msg(self, torque):
    return self.packer.make_can_msg_safety("Lenkhilfe_3", BUS, {"LH3_LM": abs(torque), "LH3_LMSign": torque < 0})

  def _torque_cmd_msg(self, torque, steer_req=1, hca_status=7):
    values = {"LM_Offset": abs(torque), "LM_OffSign": torque < 0, "HCA_Status": hca_status if steer_req else 3}
    return self.packer.make_can_msg_safety("HCA_1", BUS, values)

  def _motor_2_msg(self, brake_pressed=False, cruise_engaged=False):
    return self.packer.make_can_msg_safety("Motor_2", BUS, {"MO2_BLS": brake_pressed, "MO2_Sta_GRA": cruise_engaged})

  def _motor_5_msg(self, main_switch=False):
    return self.packer.make_can_msg_safety("Motor_5", BUS, {"MO5_GRA_Hauptsch": main_switch})

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("Motor_3", BUS, {"MO3_Pedalwert": gas})

  def _button_msg(self, _set=False, resume=False, cancel=False, bus=BUS):
    values = {"GRA_Neu_Setzen": _set, "GRA_Recall": resume, "GRA_Abbrechen": cancel}
    return self.packer.make_can_msg_safety("GRA_Neu", BUS, values)

  def _acc_msg(self, accel=NEUTRAL, freig=None, sta_adr=None, fehler=0, **extra):
    active = accel != NEUTRAL if freig is None else freig
    values = {"ACS_Sollbeschl": accel, "ACS_FreigSollB": int(active),
              "ACS_Sta_ADR": (1 if active else 2) if sta_adr is None else sta_adr, "ACS_Fehler": fehler, **extra}
    return self.packer.make_can_msg_safety("ACC_System", BUS, values)

  # the common accel test: an active request always carries FreigSollB 1, the inactive value FreigSollB 0
  def _accel_msg(self, accel):
    return self._acc_msg(accel)

  def _epb_msg(self, freigabe=0, raw=EPB_NONE, **extra):
    values = {"EP1_Freigabe_Ver": freigabe, "EP1_Verzoegerung": epb_accel(raw), "EP1_Status_Kl_15": 1,
              "EP1_Neig_winkel": 0, **extra}
    return self.packer.make_can_msg_safety("EPB_1", BUS, values)

  # ---- ACC_System ---- #
  def test_acc_neutral_always_allowed(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      for sta_adr in (0, 1, 2):
        self.assertTrue(self._tx(self._acc_msg(NEUTRAL, freig=0, sta_adr=sta_adr)))

  def test_acc_sta_adr_error_blocked(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      self.assertFalse(self._tx(self._acc_msg(NEUTRAL, freig=0, sta_adr=3)))
      self.assertFalse(self._tx(self._acc_msg(-1.0, sta_adr=3)))

  def test_acc_fehler_blocked(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_msg(-1.0)))
    self.assertFalse(self._tx(self._acc_msg(-1.0, fehler=1)))
    self.assertFalse(self._tx(self._acc_msg(NEUTRAL, freig=0, fehler=1)))

  def test_acc_freig_needs_long_allowed(self):
    for accel in (-1.0, 0.0, 1.0):
      self.safety.set_controls_allowed(False)
      self.assertFalse(self._tx(self._acc_msg(accel, freig=1)))
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._tx(self._acc_msg(accel, freig=1)))
    # FreigSollB 1 with the neutral value is "engaged, no request": still needs long allowed
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._acc_msg(NEUTRAL, freig=1)))

  def test_acc_real_zero_standstill(self):
    # raw 1444 = real 0 m/s^2 with FreigSollB (Full ACC hold), only while engaged
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_msg(0.0, freig=1, ACS_Anhaltewunsch=1)))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._acc_msg(0.0, freig=1, ACS_Anhaltewunsch=1)))

  def test_acc_request_without_freig_blocked(self):
    # FreigSollB 0 must carry the neutral request, even while engaged
    self.safety.set_controls_allowed(True)
    for accel in (-1.0, 0.0, 1.0):
      self.assertFalse(self._tx(self._acc_msg(accel, freig=0)))

  def test_acc_gas_override(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1))
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self._tx(self._acc_msg(0.5)))
    self.assertTrue(self._tx(self._acc_msg(NEUTRAL, freig=0)))

  def test_acc_brake_disengages(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._speed_msg(30))
    self._rx(self._motor_2_msg(brake_pressed=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._acc_msg(-1.0)))
    self.assertTrue(self._tx(self._acc_msg(NEUTRAL, freig=0)))

  # ---- EPB_1 never in Mode A ---- #
  def test_epb_never_allowed(self):
    if self.PARAM & F.PQ_FULL_ACC:
      self.skipTest("Full ACC")
    self.safety.set_controls_allowed(True)
    for bus in range(4):
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("EPB_1", bus, {"EP1_Verzoegerung": epb_accel(EPB_NONE),
                                                                              "EP1_Status_Kl_15": 1})))
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("EPB_1", bus, {"EP1_Freigabe_Ver": 1,
                                                                              "EP1_Verzoegerung": epb_accel(145),
                                                                              "EP1_Status_Kl_15": 1})))


class TestVolkswagenPqFullAccSafety(TestVolkswagenPqEcuAccSafety):
  """Mode B: + EPB_1 on bus 1 with relay check."""
  PARAM = FULL_ACC_PARAM
  TX_MSGS = TestVolkswagenPqEcuAccSafety.TX_MSGS + [[MSG_EPB_1, BUS]]
  RELAY_MALFUNCTION_ADDRS = {BUS: (MSG_HCA_1, MSG_LDW_1, MSG_ACC_SYSTEM, MSG_ACC_GRA_ANZEIGE, MSG_EPB_1)}

  def test_epb_idle_always_allowed(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      self.assertTrue(self._tx(self._epb_msg()))
      self.assertTrue(self._tx(self._epb_msg(EP1_Neig_winkel=10)))  # slope is free

  def test_epb_only_bus_1(self):
    self.safety.set_controls_allowed(True)
    for bus in (0, 2):
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("EPB_1", bus, {"EP1_Verzoegerung": epb_accel(EPB_NONE),
                                                                              "EP1_Status_Kl_15": 1})))

  def test_epb_release_needs_no_request(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      for raw in (EPB_MIN, 145, 165):
        self.assertFalse(self._tx(self._epb_msg(0, raw)))
      self.assertFalse(self._tx(self._epb_msg(0, EPB_NONE, EP1_Bremslicht=1)))

  def test_epb_freigabe_range(self):
    self.safety.set_controls_allowed(True)
    for raw in range(0, 256):
      with self.subTest(raw=raw):
        self.assertEqual(self._tx(self._epb_msg(1, raw, EP1_Bremslicht=1)), EPB_MIN <= raw <= EPB_NONE)

  def test_epb_freigabe_needs_controls(self):
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._epb_msg(1, 145)))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._epb_msg(1, 145)))

  def test_epb_gas_override(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self._tx(self._epb_msg(1, 145)))
    self.assertTrue(self._tx(self._epb_msg()))
    self._rx(self._user_gas_msg(0))
    self._rx(self._user_gas_msg(0))
    self.assertTrue(self._tx(self._epb_msg(1, 145)))

  def test_epb_brake_override(self):
    # brake held at a stop (no rising edge to clear controls): Freigabe_Ver is still blocked while the pedal is pressed
    self._rx(self._speed_msg(0))
    self._rx(self._motor_2_msg(brake_pressed=True))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._epb_msg(1, 145)))
    self.assertTrue(self._tx(self._epb_msg()))
    self._rx(self._motor_2_msg(brake_pressed=False))
    self.assertTrue(self._tx(self._epb_msg(1, 145)))

  def test_epb_cancel_and_main_off(self):
    self._rx(self._motor_5_msg(main_switch=True))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._epb_msg(1, 145)))
    self._rx(self._button_msg(cancel=True))
    self.assertFalse(self._tx(self._epb_msg(1, 145)))
    self.safety.set_controls_allowed(True)
    self._rx(self._motor_5_msg(main_switch=False))
    self.assertFalse(self._tx(self._epb_msg(1, 145)))

  def test_epb_static_fields(self):
    fields = {"EP1_Fehler_Sta": (1, 2, 3), "EP1_Sta_EPB": (1,), "EP1_Sta_Schalter": (1,), "EP1_Spannkraft": (1, 30),
              "EP1_Schalterinfo": (1, 2, 3), "EP1_Sta_NWS": (1,), "EP1_Fehlereintr": (1,), "EP1_AutoHold_zul": (1,),
              "EP1_AutoHold_aktiv": (1,), "EP1_SleepInd": (1,), "EP1_Lampe_AutoP": (1,), "EP1_Warnton1": (1,),
              "EP1_Warnton2": (1,), "EP1_AnfShLock": (1,), "EPB_Autoholdlampe": (1,), "EP1_QualNeigWi": (1,),
              "EP1_KuppModBer": (1, 3), "EP1_HydrHalten": (1,), "EP1_Fkt_Lampe": (1,), "EP1_Warnton": (1,),
              "EP1_Fehler_BKL": (1,), "EP1_Fehler_gelb": (1,), "EP1__Text": (1, 8)}
    self.safety.set_controls_allowed(True)
    for name, values in fields.items():
      for value in values:
        with self.subTest(name=name, value=value):
          self.assertFalse(self._tx(self._epb_msg(**{name: value})))
          self.assertFalse(self._tx(self._epb_msg(1, 145, **{name: value})))
    self.assertFalse(self._tx(self._epb_msg(EP1_Status_Kl_15=0)))


class TestVolkswagenPqEcuAccConfig(unittest.TestCase):
  """Mismatched host configurations send nothing at all."""
  def setUp(self):
    self.packer = CANPackerSafety("vw_pq")
    self.safety = libsafety_py.libsafety

  def _tx_any(self, param):
    self.safety.set_safety_hooks(CarParams.SafetyModel.volkswagenPq, param)
    self.safety.init_tests()
    self.safety.set_controls_allowed(False)
    msgs = [self.packer.make_can_msg_safety("HCA_1", BUS, {"HCA_Status": 3}),
            self.packer.make_can_msg_safety("LDW_Status", BUS, {}),
            self.packer.make_can_msg_safety("ACC_System", BUS, {"ACS_Sollbeschl": NEUTRAL, "ACS_Sta_ADR": 2}),
            self.packer.make_can_msg_safety("EPB_1", BUS, {"EP1_Verzoegerung": epb_accel(EPB_NONE), "EP1_Status_Kl_15": 1})]
    return [bool(self.safety.safety_tx_hook(m)) for m in msgs]

  def test_invalid_combos(self):
    base = F.PQ_NO_EXT_CAN.value
    for param in (base | F.PQ_ECU_ACC.value, base | F.PQ_FULL_ACC.value, base | F.LONG_CONTROL.value | F.PQ_FULL_ACC.value,
                  base | F.PQ_ECU_ACC.value | F.PQ_FULL_ACC.value):
      with self.subTest(param=param):
        self.assertEqual(self._tx_any(param), [False] * 4)

  def test_valid_combos(self):
    self.assertEqual(self._tx_any(ECU_ACC_PARAM), [True, True, True, False])
    self.assertEqual(self._tx_any(FULL_ACC_PARAM), [True, True, True, True])
    # plain PQ long (no ECU ACC): no EPB_1 either
    self.assertEqual(self._tx_any(F.PQ_NO_EXT_CAN.value | F.LONG_CONTROL.value), [True, True, True, False])


if __name__ == "__main__":
  unittest.main()
