# Audi TT Mk2 (PQ35): PLA angle steering + ECU ACC / Full ACC — openpilot design

StarPinguPilot, 2026-12-16. Sources (outside the repo):
- `carstuff/EPSRe/notes/PLA_openpilot_protocol.md` (+ `PLA_tt3305.md`, `HCA_tt3305.md`, `PATCH_pla_fade_tt3305.md`)
- `carstuff/ECUStuff/ACC_openpilot_handoff.md`

## 0. Toggles (both latched at car start, parked-only)

| Param | Values | Notes |
|---|---|---|
| `VolkswagenHCAMode` ("Steering Mode") | 0 HCA 5, 1 HCA 7 (default), 2 PLA | HCA 5/7 switch live while not steering, as before. PLA vs HCA is latched at start (it changes `steerControlType`). Safe Mode -> HCA 7. |
| `VolkswagenPqLongMode` ("Cruise Mode") | 0 Stock CC (default), 1 ECU ACC, 2 Full ACC | Must match the ECU flash (coded ACC has no cruise of its own). Kept in Safe Mode: a wrong value means no cruise at all. Full ACC asks for confirmation (MK60EC1 fitted + ACC-coded, `dsparks_005_ACC_brk.bin`). |

TT only (`AUDI_TT_MK2`, NO_EXT_CAN, everything on bus 1). Other PQ cars ignore both.

## 1. Bits

| Name | VolkswagenFlags | VolkswagenSafetyFlags (safety param) |
|---|---|---|
| PQ_ECU_ACC | 2048 | 2048 (requires LONG_CONTROL 1) |
| PQ_FULL_ACC | 4096 | 4096 (requires PQ_ECU_ACC) |
| PQ_PLA | 8192 | 8192 |

Wiring: `openpilot/starpilot/car/volkswagen/pq_preferences.py` reads the params and calls
`opendbc/car/volkswagen/pq_modes.py: configure(cp, steer_mode, long_mode)`, which sets flags, safety bits and the CP
fields below. Panda config is invalid (no TX at all) when FULL_ACC without ECU_ACC, or ECU_ACC without LONG_CONTROL.

## 2. PLA (angle steering through the EPS)

### 2.1 What the EPS does (facts)
- PLA_1 0x3D4 (TX, 8 B, PQ XOR checksum byte 0, counter bits 8..11): `PL1_Status_EPS` = **command** 9/8/4/6,
  `PL1_ArcAngleReq` 15 bit 0.04375 deg, `PL1_AngleReqSign` bit 31 (1 = negative/right, + = left), rest 0.
- Lenkhilfe_2 0x3D2 (RX, 50 ms): `LH2_StatEPS_PLA` **bits 28..31** (the EPSRe protocol note's 24 is wrong):
  0 off, 1 init, 9 ready, 8 armed, 4 pre-active, 6 ACTIVE, 0xA aborted, 3 rejected, 2 fault. `LH2_PLA_Abbr` 52..55,
  `LH2_PLA_Err` 48..51.
- Ladder: EPS reaches 9 itself; CMD 8 -> 8; CMD 4 -> 4 (needs hands-off <7 Nm, patched speed/reverse gates); CMD 6 -> 6.
  Each step needs the command held 100 ms; send 50 Hz, hold ~150 ms. In 6 only 6 or 8 are legal (else abort 7). End with 8.
  Abort 0xA -> CMD 8. Fault/reject 2/3 -> CMD 9. No 8 -> 9.
- On 4 -> 6 the EPS snapshots the measured angle. First request > 100 deg off = abort 4 instantly; |req - meas| > 250 deg
  for 100 ms = abort 3. Inside that it **drives hard** to the request (outer gain 35 deg/s per deg, ceiling L ~4.4 Nm,
  2000 deg/s clamp). Stock override = abort 2 at 7.0 Nm (fade v2 patch later: give-way 0.5..1.5 Nm).
- Jerk observer 0x3999 fatal-latches (EPS safing, DTCs) above ~1.5e3 deg/s^2 wheel accel / ~900 deg/s.
- HCA and PLA torques **add** in the EPS with no interlock.
- PLA_1 absence: EPS holds the last request until its timeout, then state 2 + DTC 0x2B (self-heals with CMD 9).
  **A blocked frame does not stop PLA; it freezes the last allowed request.** So the panda must never let a bad
  request through, and openpilot must end moves with CMD 8.
- Assumed firmware (user, 2026-12-16): speed/rolling-engage/reverse gates patched, PLA works forward in any gear at road
  speed; fade v2 later. No openpilot speed cap; an EPS abort ends lateral.

### 2.2 Panda (`opendbc/safety/modes/volkswagen_pq_pla.h`, active only with PQ_PLA)
- TX PLA_1 on the PQ bus, `check_relay = true`. RX check LW_1 0x0C2 (Lenkwinkel_1) on the PQ bus, 100 Hz, counter
  `LW1_Zaehler` (bits 44..47), checksum ignored (LW1_CRC algorithm unknown). Measured angle = LW1_LRW (0..14) with sign
  bit 15 (1 = negative), same 0.04375 deg units as the request -> `angle_meas`. LW_1 required only in PLA mode.
- HCA_1 in PLA mode: only HCA_Status not in {5,7} and torque 0 (HCA_1 keeps streaming idle so the EPS logs no HCA DTC).
- Command field must be one of {9, 8, 4, 6}, else block.
- CMD 4 and CMD 6 need `lateral_controls_allowed()` (AOL aware).
- steer_control_enabled = (CMD == 6). Angle checks (all in CAN units, 0.04375 deg):
  1. `steer_angle_cmd_checks_vm` with TT params (`slip_factor`, SR, wheelbase **must match openpilot's PLA VehicleModel**,
     see 2.3) and `max_angle` = 600 deg. This covers ISO lateral jerk/accel, RT rate, inactive frames = measured.
  2. Seed: the first CMD 6 frame after any non-6 frame, and every CMD 4 frame: |req - meas| <= 1.5 deg.
  3. Absolute rate: |req - req_last| <= 500 deg/s / 50 Hz (+1 unit).
  4. Absolute accel: |(req - req_last) - (req_last - req_last2)| <= 1000 deg/s^2 * (1/50 s)^2 (+1 unit).
  5. The tracking window at [0, 5, 10, 20, 30] m/s is [90, 60, 36, 24, 18] deg, interpolated between breakpoints.
  6. Driver torque: |torque_driver| > 300 (3.0 Nm) blocks CMD 6 (openpilot must have released with CMD 8 long before).
- On any violation: block the frame and re-seed (`desired_angle_last` = measured) like the upstream angle checks.
- Panda tests: `opendbc/safety/tests/test_volkswagen_pq_pla.py`.

### 2.3 openpilot
- CP (PLA): `steerControlType = angle`, steerRatio 17.2, tire stiffness scaled by 0.73 (see memory tt-angle-map:
  the TT's low-speed map is ~6-7 % too much angle with SR 18.5 / stiffness 1.0), `steerActuatorDelay` 0.1,
  `steerAtStandstill` True. Panda VM constants are computed from exactly these values.
- `opendbc/car/volkswagen/pq_pla.py`: `PlaController`
  - Ladder driven off `LH2_StatEPS_PLA` (50 ms, so hold each command >= 150 ms and debounce state reads).
  - Sends PLA_1 every 20 ms **always** (heartbeat from the first frame: CMD 9 while idle/fault, CMD 8 when armed and
    not steering) so the EPS never times out.
  - While not in 6 the request angle = measured LW_1 angle (exact). On entering 6 keep request = measured until the EPS
    reports 6, then slew toward the target.
  - Apply vehicle-model lateral jerk and acceleration limits and a steering rate ceiling of 400 deg/s.
    Plan a stop within window(max(v, 1 m/s)) minus 2 deg using 5 CAN units/frame² (547 deg/s²).
    Cap steering acceleration and braking at 1,000 deg/s² at all speeds, rounded down to 9 units/frame²
    (984.375 deg/s²). The speed-dependent vehicle-model limits still apply. Release if no feasible rate exists.
  - Above or at 1.5 m/s, a target moving away with more than 3° remaining can keep the current request
    rate longer. The conservative stopping distance still applies at both the tracking and VM boundaries.
    Driver input disables this extra tracking behavior.
  - When the lane-change direction and physical signal agree and the corresponding blind spot is clear,
    ease an opposing target toward the wheel by up to 1.5° as matching driver torque rises from 0.8 to
    1.2 Nm. The lane-change confirmation logic still requires its own steering press.
  - Driver torque above 1.5 Nm for three 100 Hz samples or above 2.5 Nm once triggers CMD 8 at measured angle.
    Re-arming requires 0.5 s continuously below 0.8 Nm and wheel speed below 5 deg/s.
    At up to 5 m/s, a rate from 5 to under 10 deg/s at the first CMD 6 check can extend CMD 4
    by up to 100 ms at measured angle. All normal start checks must pass before CMD 6.
  - EPS 0xA / 3 / 2 while latActive -> `steerFaultTemporary` (alert, no lateral), recover via 8 / 9.
  - HCA_1: idle (status 3, torque 0) the whole time.
- CarState: Lenkhilfe_2 PLA state/abort/err, LW_1 precise angle (`CS.pla_meas_deg`); `steeringAngleDeg` keeps LH3.
  Exposed to starpilotCarState `pqPlaState @51`, `pqPlaAbort @52`.
- No HCA fallback: PLA mode outside its envelope = no lateral (user decision).

## 3. Longitudinal (`opendbc/car/volkswagen/pq_acc.py`, panda `volkswagen_pq_ecu_acc.h`)

### 3.1 Both ACC modes
- CP: `openpilotLongitudinalControl = True`, `pcmCruise = False`, safety LONG_CONTROL | PQ_ECU_ACC.
  PQ_CC_ONLY stays set (it means "no radar ACC"); ECU ACC branches check PQ_ECU_ACC first.
- ACC_System 0x368 every 20 ms **always** while onroad (neutral `Sollbeschl = 0x7FE`, `FreigSollB = 0` when not
  engaged / brake pause) - the ECU has a 60 ms timeout and no cruise fallback.
- Engaged: `FreigSollB = 1`, `Sta_ADR` active (never 3), `Sollbeschl` = planner accel, `max_AendGrad` = jerk limit,
  comfort cap positive accel (<= 2.0 m/s^2). Mode A: `Schubabsch = 1` when asking for decel beyond coast.
- Engage: main switch (Motor_5 MO5_GRA_Hauptsch) + Set/Resume falling edge (existing PQ long rules).
  `MO2_Sta_GRA` == 1 within ~1 s of engagement is the ECU's acceptance; not accepted -> accFaulted.
- Panda: existing accel checks (-3.5..3.0, inactive 3010 == raw 0x7FE), plus `ACS_Sta_ADR != 3`, `ACS_Fehler == 0`,
  `FreigSollB == 1` only with long controls allowed.
- Status for alerts: starpilotCarState `pqAccState @53` (0 off, 1 active, 2 brake now/insufficient decel, 3 below
  min speed take over, 4 holding, 5 hold lost).

### 3.2 Mode A - ECU ACC (no ABS braking)
- Decel is engine braking + DSG only (~0.5-2 m/s^2). Alert "BRAKE" when the planner wants < -1.5 m/s^2 for > 0.5 s.
- Cannot hold at a stop: `minEnableSpeed` ~ 20 km/h; warn before handing back; never command towards a stop.

### 3.3 Mode B - Full ACC (ECU + MK60EC1 via EPB_1 0x5C0)
- EPB_1 every 20 ms always while onroad, idle = all zero except COUNTER (bits 0..3), `EP1_Verzoegerung = 166`
  (no request), `EP1_Status_Kl_15 = 1`, CHECKSUM byte 7 = XOR of bytes 0..6. Never repeat a counter.
- `EP1_Verzoegerung` raw = clamp(round((a + 7.968) / 0.048), 0, 166); `EP1_Freigabe_Ver = 1` only while requesting/holding.
- Stop-and-go choreography exactly as handoff section 6: approach on 0x368; handover start at v = 15.5 + 1.8|a| + 2 km/h
  (EPB_1 = same a, 0x368 slightly weaker); below 15 keep 0x368 negative + `Anhaltewunsch`; keep real decel through
  ~1 km/h; at the dead stop 0x368 -> real 0 (raw 1444) within one frame; hold on EPB_1; drive-off: 0x368 positive
  first, then `Freigabe_Ver = 0`. Never ~0 on 0x368 while moving, never negative 0x368 at v = 0.
- Override: gas or brake or cancel or !longActive -> `Freigabe_Ver = 0` at once. Alert if the car moves while held.
- Panda (only with PQ_FULL_ACC): EPB_1 TX on the PQ bus, `check_relay = true`. Always: `Fehler_Sta`, `Sta_EPB`,
  `Sta_Schalter`, `Spannkraft`, `Schalterinfo`, AutoHold bits, warning bits = 0. `Freigabe_Ver = 1` only with long controls
  allowed and !gas_pressed and !brake_pressed, and raw decel in [93 (-3.5 m/s^2), 166]. `Freigabe_Ver = 0` -> raw 166.
  Mode A: EPB_1 not in the TX list at all.
- `minEnableSpeed = -1`, `autoResumeSng = True`.

## 4. AOL
TT always-on lateral (main switch) must keep working with ECU ACC long (lateral and long are separate axes) and with PLA
(steerControlType angle). Touches `pq_aol.py`, `volkswagen_pq_pingu_aol.h`, `starpilot/car/volkswagen/aol_policy.h`
(native pandad: CI must rebuild pandad), `starpilot/car/volkswagen/aol.py`.

## 5. First tests
PLA: parked, wheels on turntable/dry: ladder 9->8->4->6 with request = measured; small slews; driver grab -> CMD 8;
panda log no blocked TX. ACC: handoff section 10.
