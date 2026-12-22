#ifndef SAFETY_MODES_VOLKSWAGEN_PQ_PLA_H
#define SAFETY_MODES_VOLKSWAGEN_PQ_PLA_H

// StarPinguPilot: Audi TT Mk2 PLA angle steering (PLA_1 0x3D4), see
// openpilot/starpilot/car/volkswagen/TT_PLA_ACC_DESIGN.md section 2.2.
//
// The EPS drives hard (up to ~4.4 Nm, 2000 deg/s) to any request within 250 deg of the wheel while in PLA state 6, and a
// blocked frame does NOT stop it: the EPS keeps the last frame it received until its PLA_1 timeout. So every frame that
// reaches the EPS must be safe to hold, and openpilot ends every move with command 8 (which is never blocked while it
// carries the measured angle). All angles are in PLA_1 / Lenkwinkel_1 CAN units of 0.04375 deg, + = left.

// Must match VolkswagenSafetyFlags.PQ_PLA in opendbc/car/volkswagen/values.py
#define FLAG_VOLKSWAGEN_PQ_PLA 8192U

#define MSG_LENKWINKEL_1        0x0C2U   // RX from steering angle sensor, precise angle for PLA (0.04375 deg)
#define MSG_PLA_1               0x3D4U   // TX by OP, PLA angle request + command ladder

// PLA_1.PL1_Status_EPS is the ladder *command*: 9 idle/recover, 8 arm/end move, 4 pre-activate, 6 steer
#define VW_PQ_PLA_CMD_ACTIVE    6U
#define VW_PQ_PLA_CMD_PREACTIVE 4U
#define VW_PQ_PLA_CMD_ARM       8U
#define VW_PQ_PLA_CMD_IDLE      9U

#define VW_PQ_PLA_DEG_TO_CAN    (1.0f / 0.04375f)  // 22.857 units per deg
#define VW_PQ_PLA_MAX_ANGLE     13714   // 600 deg
#define VW_PQ_PLA_SEED_TOL      34      // 1.5 deg (1.4875): first CMD 6 after any other command, and every CMD 4
#define VW_PQ_PLA_INACTIVE_TOL  34      // 1.5 deg around the last 6 LW_1 samples for CMD 9/8 (latency margin)
#define VW_PQ_PLA_MAX_DELTA     275     // 600 deg/s at 50 Hz = 12 deg/frame (274.3) + 1
#define VW_PQ_PLA_MAX_DDELTA    28      // 3000 deg/s^2 at 50 Hz = 1.2 deg/frame^2 (27.4) + 1
#define VW_PQ_PLA_MAX_LATERAL_ACCEL (4.0f + (EARTH_G * AVERAGE_ROAD_ROLL))  // ~4.59 m/s^2
#define VW_PQ_PLA_MAX_LATERAL_JERK  (5.0f + (EARTH_G * AVERAGE_ROAD_ROLL))  // ~5.59 m/s^3 (matches controlsd 5.0 + roll)
#define VW_PQ_PLA_MAX_DRIVER_TORQUE 300 // 3.0 Nm, Lenkhilfe_3.LH3_LM units
#define VW_PQ_PLA_LW1_MAX_AGE_US 50000U // Lenkwinkel_1 is 100 Hz; 5 missed frames = stale angle, no CMD 4/6

static bool vw_pq_pla_enabled = false;
static bool vw_pq_pla_angle_valid = false;      // Lenkwinkel_1 status OK, sensor calibrated
static bool vw_pq_pla_lw1_seen = false;
static uint32_t vw_pq_pla_lw1_ts = 0U;
// What the EPS last received (the last *allowed* PLA_1): a blocked frame leaves the EPS on these
static uint8_t vw_pq_pla_cmd_last = VW_PQ_PLA_CMD_IDLE;
static int vw_pq_pla_req_last = 0;
static int vw_pq_pla_req_last2 = 0;

static void vw_pq_pla_init(uint16_t param) {
  vw_pq_pla_enabled = GET_FLAG(param, FLAG_VOLKSWAGEN_PQ_PLA);
  vw_pq_pla_angle_valid = false;
  vw_pq_pla_lw1_seen = false;
  vw_pq_pla_lw1_ts = 0U;
  vw_pq_pla_cmd_last = VW_PQ_PLA_CMD_IDLE;
  vw_pq_pla_req_last = 0;
  vw_pq_pla_req_last2 = 0;
}

static void vw_pq_pla_rx(const CANPacket_t *msg, uint8_t bus) {
  if (vw_pq_pla_enabled && msg_matches(msg, MSG_LENKWINKEL_1, bus)) {
    // Signal: Lenkwinkel_1.LW1_LRW (magnitude, 15 bit), LW1_LRW_Sign (1 = negative)
    int angle = (int)msg->data[0] | ((int)(msg->data[1] & 0x7FU) << 8);
    if (GET_BIT(msg, 15U)) {
      angle = -angle;
    }
    update_sample(&angle_meas, angle);
    // Signal: Lenkwinkel_1.LW1_Status (41..42, 0 = OK), LW1_Sta_KL30 (43, 1 = not initialized),
    // LW1_ID (bit 7 = zero point calibrated on PQ35/46, K-matrix)
    vw_pq_pla_angle_valid = ((msg->data[5] & 0x0EU) == 0U) && ((msg->data[4] & 0x80U) != 0U);
    vw_pq_pla_lw1_ts = microsecond_timer_get();
    vw_pq_pla_lw1_seen = true;
  }
}

static bool vw_pq_pla_near_meas(int angle, int tolerance) {
  return (angle <= (angle_meas.max + tolerance)) && (angle >= (angle_meas.min - tolerance));
}

// Maximum |request - measured| by vehicle speed: [0, 5, 10, 20, 30] m/s -> [90, 60, 36, 24, 18] deg
static int vw_pq_pla_window(void) {
  static const float bp[5] = {0.0f, 5.0f, 10.0f, 20.0f, 30.0f};
  static const float deg[5] = {90.0f, 60.0f, 36.0f, 24.0f, 18.0f};
  // highest recent speed: the tightest window
  const float speed = (float)vehicle_speed.max / (float)VEHICLE_SPEED_FACTOR;
  float window = deg[4];
  if (speed <= bp[0]) {
    window = deg[0];
  } else {
    for (int i = 0; i < 4; i++) {
      if ((speed > bp[i]) && (speed <= bp[i + 1])) {
        window = deg[i] + (((deg[i + 1] - deg[i]) * (speed - bp[i])) / (bp[i + 1] - bp[i]));
      }
    }
  }
  return (int)(window * VW_PQ_PLA_DEG_TO_CAN);
}

static bool vw_pq_pla_cmd_checks(const CANPacket_t *msg) {
  // Vehicle model of openpilot's PLA CarParams (opendbc/car/volkswagen/pq_modes.py: TT, steerRatio 17.2,
  // tire stiffness * 0.73); test_volkswagen_pq_pla.py checks these against calc_slip_factor(VehicleModel(CP))
  const AngleSteeringLimits VW_PQ_PLA_LIMITS = {
    .max_angle = VW_PQ_PLA_MAX_ANGLE,
    .angle_deg_to_can = VW_PQ_PLA_DEG_TO_CAN,
    .frequency = 50U,
  };
  const AngleSteeringParams VW_PQ_PLA_PARAMS = {
    .slip_factor = -0.0009309753713770485,  // calc_slip_factor(VM)
    .steer_ratio = 17.2,
    .wheelbase = 2.468,
  };

  // Signal: PLA_1.PL1_Status_EPS (command), PL1_ArcAngleReq (magnitude, 15 bit), PL1_AngleReqSign (1 = negative)
  const uint8_t cmd = (uint8_t)(msg->data[1] >> 4);
  int req = (int)msg->data[2] | ((int)(msg->data[3] & 0x7FU) << 8);
  if (GET_BIT(msg, 31U)) {
    req = -req;
  }

  bool violation = false;

  // PL1_Stat_PLA_ESP, PL1_Bremsmoment (a brake torque request for the ESP!) and the void bits stay zero
  violation |= (msg->data[4] | msg->data[5] | msg->data[6] | msg->data[7]) != 0U;

  const bool cmd_known = (cmd == VW_PQ_PLA_CMD_IDLE) || (cmd == VW_PQ_PLA_CMD_ARM) ||
                         (cmd == VW_PQ_PLA_CMD_PREACTIVE) || (cmd == VW_PQ_PLA_CMD_ACTIVE);
  violation |= !cmd_known;

  const bool lw1_fresh = vw_pq_pla_lw1_seen &&
                         (safety_get_ts_elapsed(microsecond_timer_get(), vw_pq_pla_lw1_ts) <= VW_PQ_PLA_LW1_MAX_AGE_US);
  const bool meas_ok = vw_pq_pla_angle_valid && lw1_fresh;

  if (cmd == VW_PQ_PLA_CMD_ACTIVE) {
    const bool first = vw_pq_pla_cmd_last != VW_PQ_PLA_CMD_ACTIVE;
    violation |= !lateral_controls_allowed() || !meas_ok;
    violation |= SAFETY_ABS(req) > VW_PQ_PLA_MAX_ANGLE;

    if (first) {
      // seed: the EPS snapshots the measured angle on 4 -> 6 and pulls hard toward any difference
      violation |= !vw_pq_pla_near_meas(req, VW_PQ_PLA_SEED_TOL);
    } else {
      // absolute rate and accel (second difference) against what the EPS holds, for its jerk observer
      const int delta = req - vw_pq_pla_req_last;
      const int ddelta = delta - (vw_pq_pla_req_last - vw_pq_pla_req_last2);
      violation |= SAFETY_ABS(delta) > VW_PQ_PLA_MAX_DELTA;
      violation |= SAFETY_ABS(ddelta) > VW_PQ_PLA_MAX_DDELTA;
    }

    // tracking window around the latest measured angle
    violation |= SAFETY_ABS(req - angle_meas.values[0]) > vw_pq_pla_window();

    // openpilot releases with CMD 8 long before this; a driver this firm gets no new steering request
    const int torque_driver_abs = SAFETY_MAX(SAFETY_ABS(torque_driver.max), SAFETY_ABS(torque_driver.min));
    violation |= torque_driver_abs > VW_PQ_PLA_MAX_DRIVER_TORQUE;

    // Lateral accel/jerk with the TT vehicle model, real time rate. Its reference is the last allowed request.
    desired_angle_last = vw_pq_pla_req_last;
    if (lateral_controls_allowed()) {
      const float fudged_speed = SAFETY_MAX(((float)vehicle_speed.min / (float)VEHICLE_SPEED_FACTOR) - 1.0f, 1.0f);
      const float curvature_factor = get_curvature_factor(fudged_speed, VW_PQ_PLA_PARAMS);

      const float max_curvature_rate_sec = VW_PQ_PLA_MAX_LATERAL_JERK / (fudged_speed * fudged_speed);
      const float max_angle_rate_sec = get_angle_from_curvature(max_curvature_rate_sec, curvature_factor, VW_PQ_PLA_PARAMS);
      const float max_angle_delta = max_angle_rate_sec / (float)VW_PQ_PLA_LIMITS.frequency;
      const int max_angle_delta_can = (int)((max_angle_delta * VW_PQ_PLA_LIMITS.angle_deg_to_can) + 1.0f);
      violation |= safety_max_limit_check(req, desired_angle_last + max_angle_delta_can, desired_angle_last - max_angle_delta_can);

      const float max_curvature = VW_PQ_PLA_MAX_LATERAL_ACCEL / (fudged_speed * fudged_speed);
      const float max_angle = get_angle_from_curvature(max_curvature, curvature_factor, VW_PQ_PLA_PARAMS);
      const int max_angle_can = (int)((max_angle * VW_PQ_PLA_LIMITS.angle_deg_to_can) + 1.0f);
      violation |= safety_max_limit_check(req, max_angle_can, -max_angle_can);

      violation |= rt_angle_rate_limit_check(VW_PQ_PLA_LIMITS);
    }
  } else if (cmd == VW_PQ_PLA_CMD_PREACTIVE) {
    violation |= !lateral_controls_allowed() || !meas_ok;
    violation |= !vw_pq_pla_near_meas(req, VW_PQ_PLA_SEED_TOL);
  } else {
    // CMD 9 / 8 (or an unknown command, already blocked): the EPS still steers toward this angle for up to 100 ms
    // while it leaves state 6, so it must be the measured angle. Never otherwise blocked: openpilot must always be able
    // to end a move or recover the EPS, even with controls not allowed or a stale/invalid angle sensor.
    violation |= !vw_pq_pla_near_meas(req, VW_PQ_PLA_INACTIVE_TOL);
  }

  if (!violation) {
    if ((cmd == VW_PQ_PLA_CMD_ACTIVE) && (vw_pq_pla_cmd_last == VW_PQ_PLA_CMD_ACTIVE)) {
      vw_pq_pla_req_last2 = vw_pq_pla_req_last;
    } else {
      // a move starts from rest (the EPS rate command starts at 0 on entering state 6)
      vw_pq_pla_req_last2 = req;
    }
    vw_pq_pla_req_last = req;
    vw_pq_pla_cmd_last = cmd;
  }
  // On a violation the EPS keeps the last allowed frame, so the rate/accel reference stays on it (re-seeding to the
  // measured angle would allow a step from the held request to the wheel). steer_angle_cmd_checks_vm re-seeds
  // desired_angle_last to measured on a violation; it is set from the last allowed request before every check.
  desired_angle_last = vw_pq_pla_req_last;
  return !violation;
}

// Extra TX rules on top of volkswagen_pq_tx_hook; false blocks the frame.
static bool vw_pq_pla_tx_allowed(const CANPacket_t *msg) {
  bool tx = true;
  if (!vw_pq_pla_enabled) {
    // not in the TX list either; belt and braces
    tx = msg->addr != MSG_PLA_1;
  } else if (msg->addr == MSG_HCA_1) {
    // HCA and PLA torques add in the EPS: HCA_1 keeps streaming, idle only (no HCA comm DTC)
    // Signal: HCA_1.HCA_Status, HCA_1.LM_Offset
    const uint8_t hca_status = (uint8_t)(msg->data[1] >> 4);
    const int hca_torque = (int)msg->data[2] | ((int)(msg->data[3] & 0x7FU) << 8);
    tx = (hca_status != 5U) && (hca_status != 7U) && (hca_torque == 0);
  } else if (msg->addr == MSG_PLA_1) {
    tx = vw_pq_pla_cmd_checks(msg);
  } else {
  }
  return tx;
}

#endif  // SAFETY_MODES_VOLKSWAGEN_PQ_PLA_H
