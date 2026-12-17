#ifndef SAFETY_MODES_VOLKSWAGEN_PQ_ECU_ACC_H
#define SAFETY_MODES_VOLKSWAGEN_PQ_ECU_ACC_H

// StarPinguPilot: Audi TT Mk2 openpilot longitudinal through the ACC-coded engine ECU (ACC_System 0x368) and, with Full
// ACC, ABS braking through EPB_1 0x5C0. See openpilot/starpilot/car/volkswagen/TT_PLA_ACC_DESIGN.md section 3.
// Must match VolkswagenSafetyFlags.PQ_ECU_ACC / PQ_FULL_ACC in opendbc/car/volkswagen/values.py
#define FLAG_VOLKSWAGEN_PQ_ECU_ACC 2048U
#define FLAG_VOLKSWAGEN_PQ_FULL_ACC 4096U

#define MSG_EPB_1               0x5C0U   // TX by OP (Full ACC), ABS deceleration request / standstill hold

// EPB_1.EP1_Verzoegerung raw: (a + 7.968) / 0.048. 166 = no request, 93 = -3.5 m/s^2 (the long accel limit)
#define VW_PQ_EPB_DECEL_NONE 166U
#define VW_PQ_EPB_DECEL_MIN  93U

static bool vw_pq_ecu_acc_enabled = false;
static bool vw_pq_full_acc_enabled = false;

static void vw_pq_ecu_acc_init(uint16_t param) {
  vw_pq_ecu_acc_enabled = GET_FLAG(param, FLAG_VOLKSWAGEN_PQ_ECU_ACC) && GET_FLAG(param, FLAG_VOLKSWAGEN_LONG_CONTROL);
  vw_pq_full_acc_enabled = vw_pq_ecu_acc_enabled && GET_FLAG(param, FLAG_VOLKSWAGEN_PQ_FULL_ACC);
}

// ECU ACC without openpilot long, or Full ACC without ECU ACC, is a mismatched host configuration: send nothing.
static bool vw_pq_ecu_acc_config_invalid(uint16_t param) {
  const bool long_control = GET_FLAG(param, FLAG_VOLKSWAGEN_LONG_CONTROL);
  const bool ecu_acc = GET_FLAG(param, FLAG_VOLKSWAGEN_PQ_ECU_ACC);
  const bool full_acc = GET_FLAG(param, FLAG_VOLKSWAGEN_PQ_FULL_ACC);
  return (ecu_acc && !long_control) || (full_acc && !ecu_acc);
}

// Engagement, brake (Motor_2.MO2_BLS), gas (Motor_3) and main switch (Motor_5) come from the PQ long rx hook; the ECU ACC
// needs no extra RX state.
static void vw_pq_ecu_acc_rx(const CANPacket_t *msg, uint8_t bus) {
  SAFETY_UNUSED(msg);
  SAFETY_UNUSED(bus);
}

// ACC_System 0x368 (the generic accel range / inactive value check runs in volkswagen_pq_tx_hook):
// ACS_Sta_ADR (bits 12-13) never 3 (error), ACS_Fehler (bit 39) 0, ACS_FreigSollB (bit 23) only with long allowed,
// and FreigSollB 0 only with the neutral request 0x7FE (nothing for the ECU to act on).
static bool vw_pq_ecu_acc_system_allowed(const CANPacket_t *msg) {
  const uint32_t sta_adr = (msg->data[1] >> 4) & 0x3U;
  const bool fehler = GET_BIT(msg, 39U);
  const bool freig_soll_b = GET_BIT(msg, 23U);
  const uint32_t sollbeschl = ((msg->data[4] & 0x7U) << 8) | msg->data[3];

  bool allowed = (sta_adr != 3U) && !fehler;
  if (freig_soll_b) {
    allowed = allowed && get_longitudinal_allowed();
  } else {
    allowed = allowed && (sollbeschl == 0x7FEU);
  }
  return allowed;
}

// EPB_1 0x5C0 (Full ACC only): always a healthy, open EPB with no switch request; braking (EP1_Freigabe_Ver, bit 33) only
// while long is allowed and neither pedal is pressed, with the request inside [-3.5 m/s^2, no request].
static bool vw_pq_ecu_acc_epb_allowed(const CANPacket_t *msg) {
  // byte 0 bits 4-7: EP1_Fehler_Sta, EP1_Sta_EPB, EP1_Sta_Schalter (bits 0-3 are the counter)
  // byte 1: EP1_Spannkraft, EP1_Schalterinfo, EP1_Sta_NWS
  // byte 4: EP1_Fehlereintr (32), EP1_AutoHold_zul (34), EP1_AutoHold_aktiv (35), EP1_SleepInd (36), EP1_Lampe_AutoP (38)
  // bytes 5-6: warning tones, lamps, text
  // EP1_Status_Kl_15 (37) must be 1. Free: EP1_Neig_winkel (byte 2), EP1_Bremslicht (39) only while braking.
  const bool static_ok = ((msg->data[0] & 0xF0U) == 0U) && (msg->data[1] == 0U) && ((msg->data[4] & 0x5DU) == 0U) &&
                         (msg->data[5] == 0U) && (msg->data[6] == 0U) && GET_BIT(msg, 37U);
  const bool freigabe = GET_BIT(msg, 33U);
  const bool brake_light = GET_BIT(msg, 39U);
  const uint32_t decel = msg->data[3];

  bool allowed = static_ok;
  if (freigabe) {
    allowed = allowed && get_longitudinal_allowed() && !gas_pressed && !brake_pressed &&
              (decel >= VW_PQ_EPB_DECEL_MIN) && (decel <= VW_PQ_EPB_DECEL_NONE);
  } else {
    allowed = allowed && (decel == VW_PQ_EPB_DECEL_NONE) && !brake_light;
  }
  return allowed;
}

// Extra TX rules on top of volkswagen_pq_tx_hook; false blocks the frame.
static bool vw_pq_ecu_acc_tx_allowed(const CANPacket_t *msg) {
  bool allowed = true;
  if (msg->addr == MSG_EPB_1) {
    // Mode A (and any non-TT config): EPB_1 is not in the TX list either, this is defense in depth
    allowed = vw_pq_full_acc_enabled && vw_pq_ecu_acc_epb_allowed(msg);
  } else if (vw_pq_ecu_acc_enabled && (msg->addr == MSG_ACC_SYSTEM)) {
    allowed = vw_pq_ecu_acc_system_allowed(msg);
  } else {
  }
  return allowed;
}

#endif  // SAFETY_MODES_VOLKSWAGEN_PQ_ECU_ACC_H
