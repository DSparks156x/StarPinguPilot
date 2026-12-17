#ifndef SAFETY_MODES_VOLKSWAGEN_PQ_H
#define SAFETY_MODES_VOLKSWAGEN_PQ_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/volkswagen_common.h"

#define MSG_LENKHILFE_3         0x0D0U   // RX from EPS, for steering angle and driver steering torque
#define MSG_HCA_1               0x0D2U   // TX by OP, Heading Control Assist steering torque
#define MSG_BREMSE_1            0x1A0U   // RX from ABS, for ego speed
#define MSG_MOTOR_2             0x288U   // RX from ECU, for CC state and brake switch state
#define MSG_ACC_SYSTEM          0x368U   // TX by OP, longitudinal acceleration controls
#define MSG_MOTOR_3             0x380U   // RX from ECU, for driver throttle input
#define MSG_GRA_NEU             0x38AU   // TX by OP, ACC control buttons for cancel/resume
#define MSG_MOTOR_5             0x480U   // RX from ECU, for ACC main switch state
#define MSG_ACC_GRA_ANZEIGE     0x56AU   // TX by OP, ACC HUD
#define MSG_LDW_1               0x5BEU   // TX by OP, Lane line recognition and text alerts
#define MSG_MFLA_1              0x65AU   // TX by OP (StarPinguPilot), HBA camera frame carrying camera lights to the J519

#include "opendbc/safety/modes/volkswagen_pq_pingu_aol.h"  // StarPinguPilot

#include "opendbc/safety/modes/volkswagen_pq_aol.h"

#include "opendbc/safety/modes/volkswagen_pq_pla.h"      // StarPinguPilot: Audi TT PLA angle steering
#include "opendbc/safety/modes/volkswagen_pq_ecu_acc.h"  // StarPinguPilot: Audi TT ECU ACC / Full ACC

static uint32_t volkswagen_pq_get_checksum(const CANPacket_t *msg) {
  // StarPinguPilot: Lenkwinkel_1.LW1_CRC is in byte 7
  return (uint32_t)msg->data[((msg->addr == MSG_MOTOR_5) || (msg->addr == MSG_LENKWINKEL_1)) ? 7 : 0];
}

static uint8_t volkswagen_pq_get_counter(const CANPacket_t *msg) {
  uint8_t counter = 0U;

  if (msg->addr == MSG_LENKHILFE_3) {
    counter = (uint8_t)(msg->data[1] & 0xF0U) >> 4;
  }
  if (msg->addr == MSG_GRA_NEU) {
    counter = (uint8_t)(msg->data[2] & 0xF0U) >> 4;
  }
  // StarPinguPilot: Lenkwinkel_1.LW1_Zaehler (PLA measured angle)
  if (msg->addr == MSG_LENKWINKEL_1) {
    counter = (uint8_t)(msg->data[5] & 0xF0U) >> 4;
  }

  return counter;
}

static uint32_t volkswagen_pq_compute_checksum(const CANPacket_t *msg) {
  // StarPinguPilot: Lenkwinkel_1.LW1_CRC (K-matrix PQ35/46 ACAN): one's complement of the 8 bit sum of bytes 0-3 and 5
  if (msg->addr == MSG_LENKWINKEL_1) {
    uint32_t sum = (uint32_t)msg->data[0] + msg->data[1] + msg->data[2] + msg->data[3] + msg->data[5];
    return (~sum) & 0xFFU;
  }
  int len = GET_LEN(msg);
  uint8_t checksum = 0U;
  int checksum_byte = (msg->addr == MSG_MOTOR_5) ? 7 : 0;

  // Simple XOR over the payload, except for the byte where the checksum lives.
  for (int i = 0; i < len; i++) {
    if (i != checksum_byte) {
      checksum ^= (uint8_t)msg->data[i];
    }
  }

  return checksum;
}

// StarPinguPilot: cars without an extended CAN (e.g. Audi TT Mk2) have everything on bus 1
#define FLAG_VOLKSWAGEN_PQ_NO_EXT_CAN 4U

// StarPinguPilot: allow mFLA_1 (camera low beam / high beam assist for a patched J519) on bus 1.
// Must match VolkswagenSafetyFlags.PQ_LIGHT_TX in opendbc/car/volkswagen/values.py
#define FLAG_VOLKSWAGEN_PQ_LIGHT_TX 512U

// StarPinguPilot: user-selectable HCA rate limits, encoded as (table index + 1) in 3-bit fields of the safety param.
// A field value of 0 keeps the stock limits. Must match HCA_DELTA_RATES in opendbc/car/volkswagen/hca_tuning.py
#define VOLKSWAGEN_PQ_RATE_UP_SHIFT 3U
#define VOLKSWAGEN_PQ_RATE_DOWN_SHIFT 6U
#define VOLKSWAGEN_PQ_STOCK_RATE_UP 6
#define VOLKSWAGEN_PQ_STOCK_RATE_DOWN 10

static uint8_t volkswagen_pq_bus = 0U;
static int volkswagen_pq_max_rate_up = VOLKSWAGEN_PQ_STOCK_RATE_UP;
static int volkswagen_pq_max_rate_down = VOLKSWAGEN_PQ_STOCK_RATE_DOWN;

static int volkswagen_pq_hca_rate(uint16_t param, uint16_t shift, int stock_rate) {
  int rate = stock_rate;
#ifdef ALLOW_DEBUG
  static const int VOLKSWAGEN_PQ_HCA_DELTA_RATES[] = {10, 30, 50, 150, 300};
  int idx = (int)((param >> shift) & 0x7U);
  if ((idx >= 1) && (idx <= 5)) {
    rate = VOLKSWAGEN_PQ_HCA_DELTA_RATES[idx - 1];
  }
#else
  SAFETY_UNUSED(param);
  SAFETY_UNUSED(shift);
#endif
  return rate;
}

// StarPinguPilot: the Audi TT modes add TX messages (PLA_1, EPB_1) and an RX check (Lenkwinkel_1) to the selected config
static safety_config volkswagen_pq_extend_config(safety_config base) {
  static CanMsg tx_msgs[12];
  static RxCheck rx_checks[MAX_RX_CHECKS];
  safety_config ret = base;

  if (vw_pq_pla_enabled || vw_pq_full_acc_enabled) {
    int tx_len = 0;
    for (int i = 0; (i < base.tx_msgs_len) && (tx_len < 10); i++) {
      tx_msgs[tx_len] = base.tx_msgs[i];
      tx_len++;
    }
    if (vw_pq_pla_enabled) {
      tx_msgs[tx_len] = (CanMsg){MSG_PLA_1, volkswagen_pq_bus, 8, .check_relay = true};
      tx_len++;
    }
    if (vw_pq_full_acc_enabled) {
      tx_msgs[tx_len] = (CanMsg){MSG_EPB_1, volkswagen_pq_bus, 8, .check_relay = true};
      tx_len++;
    }
    ret.tx_msgs = tx_msgs;
    ret.tx_msgs_len = tx_len;
  }

  if (vw_pq_pla_enabled && (base.rx_checks_len < (int)MAX_RX_CHECKS)) {
    for (int i = 0; i < base.rx_checks_len; i++) {
      rx_checks[i] = base.rx_checks[i];
    }
    // Lenkwinkel_1 10 ms, LW1_CRC + LW1_Zaehler (see volkswagen_pq_compute_checksum)
    rx_checks[base.rx_checks_len] = (RxCheck){.msg = {{MSG_LENKWINKEL_1, volkswagen_pq_bus, 8, 100U, .max_counter = 15U,
                                                       .ignore_quality_flag = true}, { 0 }, { 0 }}};
    ret.rx_checks = rx_checks;
    ret.rx_checks_len = base.rx_checks_len + 1;
  }
  return ret;
}

static safety_config volkswagen_pq_init(uint16_t param) {
  // Transmit of GRA_Neu is allowed on bus 0 and 2 to keep compatibility with gateway and camera integration
  static CanMsg VOLKSWAGEN_PQ_STOCK_TX_MSGS[] = {
    {MSG_HCA_1, 0, 5, .check_relay = true},
    {MSG_LDW_1, 0, 8, .check_relay = true},
    {MSG_GRA_NEU, 0, 4, .check_relay = false},
    {MSG_GRA_NEU, 2, 4, .check_relay = false},
  };

  static CanMsg VOLKSWAGEN_PQ_LONG_TX_MSGS[] = {
    {MSG_HCA_1, 0, 5, .check_relay = true},
    {MSG_LDW_1, 0, 8, .check_relay = true},
    {MSG_ACC_SYSTEM, 0, 8, .check_relay = true},
    {MSG_ACC_GRA_ANZEIGE, 0, 8, .check_relay = true},
  };

  static const CanMsg VOLKSWAGEN_PQ_STOCK_TX_MSGS_BUS1[] = {
    {MSG_HCA_1, 1, 5, .check_relay = true},
    {MSG_LDW_1, 1, 8, .check_relay = true},
    {MSG_GRA_NEU, 1, 4, .check_relay = false},
  };

  static const CanMsg VOLKSWAGEN_PQ_LONG_TX_MSGS_BUS1[] = {
    {MSG_HCA_1, 1, 5, .check_relay = true},
    {MSG_LDW_1, 1, 8, .check_relay = true},
    {MSG_ACC_SYSTEM, 1, 8, .check_relay = true},
    {MSG_ACC_GRA_ANZEIGE, 1, 8, .check_relay = true},
  };

  // StarPinguPilot: + mFLA_1. No relay check: a factory FLA camera would also send 0x65A, and that must not stop steering.
  static const CanMsg VOLKSWAGEN_PQ_STOCK_TX_MSGS_BUS1_LIGHT[] = {
    {MSG_HCA_1, 1, 5, .check_relay = true},
    {MSG_LDW_1, 1, 8, .check_relay = true},
    {MSG_GRA_NEU, 1, 4, .check_relay = false},
    {MSG_MFLA_1, 1, 8, .check_relay = false},
  };

  static const CanMsg VOLKSWAGEN_PQ_LONG_TX_MSGS_BUS1_LIGHT[] = {
    {MSG_HCA_1, 1, 5, .check_relay = true},
    {MSG_LDW_1, 1, 8, .check_relay = true},
    {MSG_ACC_SYSTEM, 1, 8, .check_relay = true},
    {MSG_ACC_GRA_ANZEIGE, 1, 8, .check_relay = true},
    {MSG_MFLA_1, 1, 8, .check_relay = false},
  };

  static const RxCheck volkswagen_pq_rx_checks[] = {
    {.msg = {{MSG_LENKHILFE_3, 0, 6, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_BREMSE_1, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_MOTOR_2, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_MOTOR_3, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_MOTOR_5, 0, 8, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_GRA_NEU, 0, 4, 30U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const RxCheck volkswagen_pq_rx_checks_bus1[] = {
    {.msg = {{MSG_LENKHILFE_3, 1, 6, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_BREMSE_1, 1, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_MOTOR_2, 1, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_MOTOR_3, 1, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_MOTOR_5, 1, 8, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_GRA_NEU, 1, 4, 30U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  volkswagen_common_init();
  pq_aol_reset();
#ifdef ALLOW_DEBUG
  pq_aol_enabled = ((unsigned int)alternative_experience == 32U) && ((param == 8U) || (param == 9U));
#endif
  VOLKSWAGEN_PQ_STOCK_TX_MSGS[0].disable_static_blocking = pq_aol_enabled;
  VOLKSWAGEN_PQ_STOCK_TX_MSGS[1].disable_static_blocking = pq_aol_enabled;
  VOLKSWAGEN_PQ_LONG_TX_MSGS[0].disable_static_blocking = pq_aol_enabled;
  VOLKSWAGEN_PQ_LONG_TX_MSGS[1].disable_static_blocking = pq_aol_enabled;
  if (pq_aol_enabled) {
    static const AolSafetyPolicy policy = {
      .reset = pq_aol_reset,
      .host_request = pq_aol_request,
      .request_mask = pq_aol_request_mask,
      .permission_mask = pq_aol_permission,
      .rx_invalid = pq_aol_clear,
    };
    aol_policy = &policy;
  }


#ifdef ALLOW_DEBUG
  volkswagen_longitudinal = GET_FLAG(param, FLAG_VOLKSWAGEN_LONG_CONTROL);
#endif

  volkswagen_pq_bus = GET_FLAG(param, FLAG_VOLKSWAGEN_PQ_NO_EXT_CAN) ? 1U : 0U;
  volkswagen_pq_max_rate_up = volkswagen_pq_hca_rate(param, VOLKSWAGEN_PQ_RATE_UP_SHIFT, VOLKSWAGEN_PQ_STOCK_RATE_UP);
  volkswagen_pq_max_rate_down = volkswagen_pq_hca_rate(param, VOLKSWAGEN_PQ_RATE_DOWN_SHIFT, VOLKSWAGEN_PQ_STOCK_RATE_DOWN);

  vw_pq_aol_init(param);  // StarPinguPilot
  vw_pq_pla_init(param);  // StarPinguPilot
  vw_pq_ecu_acc_init(param);  // StarPinguPilot

  safety_config ret;
  if ((volkswagen_pq_bus == 1U) && GET_FLAG(param, FLAG_VOLKSWAGEN_PQ_LIGHT_TX)) {
    ret = volkswagen_longitudinal ? BUILD_SAFETY_CFG(volkswagen_pq_rx_checks_bus1, VOLKSWAGEN_PQ_LONG_TX_MSGS_BUS1_LIGHT) : \
                                    BUILD_SAFETY_CFG(volkswagen_pq_rx_checks_bus1, VOLKSWAGEN_PQ_STOCK_TX_MSGS_BUS1_LIGHT);
  } else if (volkswagen_pq_bus == 1U) {
    ret = volkswagen_longitudinal ? BUILD_SAFETY_CFG(volkswagen_pq_rx_checks_bus1, VOLKSWAGEN_PQ_LONG_TX_MSGS_BUS1) : \
                                    BUILD_SAFETY_CFG(volkswagen_pq_rx_checks_bus1, VOLKSWAGEN_PQ_STOCK_TX_MSGS_BUS1);
  } else {
    ret = volkswagen_longitudinal ? BUILD_SAFETY_CFG(volkswagen_pq_rx_checks, VOLKSWAGEN_PQ_LONG_TX_MSGS) : \
                                    BUILD_SAFETY_CFG(volkswagen_pq_rx_checks, VOLKSWAGEN_PQ_STOCK_TX_MSGS);
  }
  ret = volkswagen_pq_extend_config(ret);  // StarPinguPilot
  // StarPinguPilot: our PQ_AOL word owns its own config check; otherwise upstream's rule for the Sharan words 8/9
  // (exact words, since bits 3-8 carry the pingu HCA rates).
  const bool aol_config_invalid = GET_FLAG(param, FLAG_VOLKSWAGEN_PQ_AOL) ? vw_pq_aol_config_invalid(param) :
    ((((unsigned int)alternative_experience == 32U) || ((param & ~1U) == 8U)) && !pq_aol_enabled);
  if (aol_config_invalid || vw_pq_ecu_acc_config_invalid(param)) {
    ret.tx_msgs = NULL;
    ret.tx_msgs_len = 0;
  }
  return ret;
}

static void volkswagen_pq_rx_hook(const CANPacket_t *msg) {
  // Update in-motion state from speed value.
  // Signal: Bremse_1.BR1_Rad_kmh
  if (msg_matches(msg, MSG_BREMSE_1, volkswagen_pq_bus)) {
    int speed = ((msg->data[2] & 0xFEU) >> 1) | (msg->data[3] << 7);
    vehicle_moving = speed > 0;
    UPDATE_VEHICLE_SPEED(speed * 0.01 * KPH_TO_MS);  // StarPinguPilot: PLA angle limits (0.01 km/h)
  }

  // Update driver input torque samples
  // Signal: Lenkhilfe_3.LH3_LM (absolute torque)
  // Signal: Lenkhilfe_3.LH3_LMSign (direction)
  if (msg_matches(msg, MSG_LENKHILFE_3, volkswagen_pq_bus)) {
    int torque_driver_new = msg->data[2] | ((msg->data[3] & 0x3U) << 8);
    int sign = (msg->data[3] & 0x4U) >> 2;
    if (sign == 1) {
      torque_driver_new *= -1;
    }
    update_sample(&torque_driver, torque_driver_new);
  }

  if (volkswagen_longitudinal) {
    if (msg_matches(msg, MSG_MOTOR_5, volkswagen_pq_bus)) {
      // ACC main switch on is a prerequisite to enter controls, exit controls immediately on main switch off
      // Signal: Motor_5.MO5_GRA_Hauptsch
      acc_main_on = GET_BIT(msg, 50U);
      if (!acc_main_on) {
        controls_allowed = false;
      }
    }

    if (msg_matches(msg, MSG_GRA_NEU, volkswagen_pq_bus)) {
      // If ACC main switch is on, enter controls on falling edge of Set or Resume
      // Signal: GRA_Neu.GRA_Neu_Setzen
      // Signal: GRA_Neu.GRA_Neu_Recall
      bool set_button = GET_BIT(msg, 16U);
      bool resume_button = GET_BIT(msg, 17U);
      if ((volkswagen_set_button_prev && !set_button) || (volkswagen_resume_button_prev && !resume_button)) {
        if (acc_main_on) {
          enter_controls();
        } else {
          controls_allowed = false;
        }
      }
      volkswagen_set_button_prev = set_button;
      volkswagen_resume_button_prev = resume_button;
      // Exit controls on rising edge of Cancel, override Set/Resume if present simultaneously
      // Signal: GRA_ACC_01.GRA_Abbrechen
      if (GET_BIT(msg, 9U)) {
        controls_allowed = false;
      }
    }
  } else {
    if (msg_matches(msg, MSG_MOTOR_2, volkswagen_pq_bus)) {
      // Enter controls on rising edge of stock ACC, exit controls if stock ACC disengages
      // Signal: Motor_2.MO2_Sta_GRA
      int acc_status = (msg->data[2] & 0xC0U) >> 6;
      bool cruise_engaged = (acc_status == 1) || (acc_status == 2);
      pcm_cruise_check(cruise_engaged);
    }
  }

  // Signal: Motor_3.MO3_Pedalwert
  if (msg_matches(msg, MSG_MOTOR_3, volkswagen_pq_bus)) {
    gas_pressed = (msg->data[2]);
  }

  // Signal: Motor_2.MO2_BLS
  if (msg_matches(msg, MSG_MOTOR_2, volkswagen_pq_bus)) {
    brake_pressed = (msg->data[2] & 0x1U);
  }

  vw_pq_aol_rx(msg, volkswagen_pq_bus);  // StarPinguPilot
  vw_pq_pla_rx(msg, volkswagen_pq_bus);  // StarPinguPilot
  vw_pq_ecu_acc_rx(msg, volkswagen_pq_bus);  // StarPinguPilot
  pq_aol_rx(msg);
}

// StarPinguPilot: AOL sources outside the rx checks (Lenkhilfe_2 EPS status, Gate_Komf_1 reverse light)
static bool volkswagen_pq_tx_hook(const CANPacket_t *msg) {
  // lateral limits
  const TorqueSteeringLimits VOLKSWAGEN_PQ_STEERING_LIMITS = {
    .max_torque = 300,               // 3.0 Nm (EPS side max of 3.0Nm with fault if violated)
    // max rate up * 50Hz send rate * 250000 RT interval / 1000000, * 1.5 for safety pad (stock: 6 -> 113)
    .max_rt_delta = ((volkswagen_pq_max_rate_up * 75) + 3) / 4,
    .max_rate_up = volkswagen_pq_max_rate_up,      // stock 6: 3.0 Nm/s RoC limit (EPS rack has own soft-limit of 5.0 Nm/s)
    .max_rate_down = volkswagen_pq_max_rate_down,  // stock 10: 5.0 Nm/s RoC limit (EPS rack has own soft-limit of 5.0 Nm/s)
    .driver_torque_multiplier = 3,
    .driver_torque_allowance = 80,
    .type = TorqueDriverLimited,
  };

  // longitudinal limits
  // acceleration in m/s2 * 1000 to avoid floating point math
  const LongitudinalLimits VOLKSWAGEN_PQ_LONG_LIMITS = {
    .max_accel = 3000,
    .min_accel = -3500,
    .inactive_accel = 3010,  // VW sends one increment above the max range when inactive
  };

  bool tx = true;

  // Safety check for HCA_1 Heading Control Assist torque
  // Signal: HCA_1.LM_Offset (absolute torque)
  // Signal: HCA_1.LM_Offsign (direction)
  if (msg->addr == MSG_HCA_1) {
    int desired_torque = msg->data[2] | ((msg->data[3] & 0x7FU) << 8);
    desired_torque = desired_torque / 32;  // DBC scale from PQ network to centi-Nm
    int sign = (msg->data[3] & 0x80U) >> 7;
    if (sign == 1) {
      desired_torque *= -1;
    }

    uint32_t hca_status = ((msg->data[1] >> 4) & 0xFU);
    bool steer_req = ((hca_status == 5U) || (hca_status == 7U));

    if (steer_torque_cmd_checks(desired_torque, steer_req, VOLKSWAGEN_PQ_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // Safety check for acceleration commands
  // To avoid floating point math, scale upward and compare to pre-scaled safety m/s2 boundaries
  if (msg->addr == MSG_ACC_SYSTEM) {
    // Signal: ACC_System.ACS_Sollbeschl (acceleration in m/s2, scale 0.005, offset -7.22)
    int desired_accel = ((((msg->data[4] & 0x7U) << 8) | msg->data[3]) * 5U) - 7220U;

    if (longitudinal_accel_checks(desired_accel, VOLKSWAGEN_PQ_LONG_LIMITS)) {
      tx = false;
    }
  }

  // StarPinguPilot: mFLA_1 camera lights. Never latch the J519's sticky FLA defect (FL1_ISP_defekt, byte 1 bit 6),
  // and keep the high beam request within the 0..100 % range (the J519 doubles it unchecked, 127 = error).
  if (msg->addr == MSG_MFLA_1) {
    bool defect = GET_BIT(msg, 14U);
    uint32_t pwm = msg->data[3] & 0x7FU;
    if (defect || (pwm > 100U)) {
      tx = false;
    }
  }

  // FORCE CANCEL: ensuring that only the cancel button press is sent when controls are off.
  // This avoids unintended engagements while still allowing resume spam
  if ((msg->addr == MSG_GRA_NEU) && !controls_allowed) {
    // Signal: GRA_Neu.GRA_Neu_Setzen
    // Signal: GRA_Neu.GRA_Neu_Recall
    if (GET_BIT(msg, 16U) || GET_BIT(msg, 17U)) {
      tx = false;
    }
  }

  // StarPinguPilot: Audi TT PLA / ECU ACC rules
  tx = tx && vw_pq_pla_tx_allowed(msg) && vw_pq_ecu_acc_tx_allowed(msg);

  pq_aol_tx_commit(msg, tx && !relay_malfunction);
  return tx;
}

const safety_hooks volkswagen_pq_hooks = {
  .init = volkswagen_pq_init,
  .rx = volkswagen_pq_rx_hook,
  .optional_rx = pq_aol_optional_rx,
  .fwd = pq_aol_fwd,
  .tx = volkswagen_pq_tx_hook,
  .get_counter = volkswagen_pq_get_counter,
  .get_checksum = volkswagen_pq_get_checksum,
  .compute_checksum = volkswagen_pq_compute_checksum,
};

#endif  // SAFETY_MODES_VOLKSWAGEN_PQ_H
