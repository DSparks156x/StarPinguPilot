"""StarPinguPilot: Audi TT Mk2 ECU ACC (ACC_System 0x368) and Full ACC (+ EPB_1 0x5C0 ABS braking).

Design: openpilot/starpilot/car/volkswagen/TT_PLA_ACC_DESIGN.md section 3, spec: carstuff/ECUStuff/ACC_openpilot_handoff.md.

Engagement model: openpilot's. Set/Resume (falling edge, main switch on) engages, brake / cancel / main off disengage,
gas overrides (longActive False). Whenever openpilot is not actively commanding long, ACC_System streams the neutral
frame (FreigSollB 0, Sollbeschl 0x7FE) and EPB_1 streams idle (Freigabe_Ver 0, raw 166). The ECU's own brake-release
auto-resume (handoff 2.4) therefore never fires: openpilot does not re-engage by itself after a brake press, exactly like
the panda, which drops controls_allowed on the brake rising edge.

Mode B (Full ACC) stop-and-go, handoff section 6:
  ACC     moving, braking on 0x368 only (0x284 from the ECU does the ABS braking above 15 km/h)
  EPB     moving, braking below the handover speed 15.5 + 1.8|a| + 2 km/h: EPB_1 Freigabe_Ver 1 with the same target
          (bumpless start), 0x368 stays negative and slightly weaker, Anhaltewunsch 1; real decel through the stop
  HOLD    dead stop: 0x368 real 0 (raw 1444) sent at once (DTC 01314: 0x284 must clear within ~40 ms), EPB_1 holds
  LAUNCH  drive-off: 0x368 positive first, EPB_1 Freigabe_Ver 0 LAUNCH_RELEASE_S later
Overrides (gas, brake, cancel, !longActive): EPB_1 Freigabe_Ver 0 and the neutral 0x368 at once (handoff section 7).
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen.values import VolkswagenFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState

# starpilotCarState.pqAccState
STATE_OFF = 0         # not engaged (or not ECU ACC)
STATE_ACTIVE = 1      # commanding
STATE_BRAKE = 2       # Mode A: planner wants more decel than engine braking can give, driver must brake
STATE_LOW_SPEED = 3   # Mode A: approaching minEnableSpeed, openpilot hands back soon
STATE_HOLDING = 4     # Mode B: car held at a stop by the ABS (EPB_1)
STATE_HOLD_LOST = 5   # Mode B: car moved while it should have been held

# ACC_System 0x368
ACC_STEP = 2                      # 20 ms (ECU timeout 60 ms)
SOLLBESCHL_SCALE, SOLLBESCHL_OFFSET = 0.005, -7.22
SOLLBESCHL_NEUTRAL = 0x7FE        # engaged/no request; the panda's inactive value (3.01 m/s^2)
SOLLBESCHL_ZERO = 1444            # a real 0 m/s^2
SOLLBESCHL_MAX = 0x7FD
STA_ADR_OFF, STA_ADR_ACTIVE, STA_ADR_PASSIVE = 0, 1, 2   # never 3 (error)
ACCEL_MIN = -3.5                  # panda limit
ACCEL_MAX = 2.0                   # comfort cap (ECU allows +3.0, pulls hard in low gears)
ACC_JERK = 3.0                    # m/s^3: openpilot slew on 0x368 and ACS_max_AendGrad
ZUL_REGELABW_ACTIVE, ZUL_REGELABW_INACTIVE = 0.2, 1.27
AENDGRAD_INACTIVE = 5.08

# Mode A
SCHUB_ON, SCHUB_OFF = -0.6, -0.3          # fuel-cut request (more engine braking) hysteresis
BRAKE_ALERT_ACCEL = -1.5                  # engine braking + DSG cannot do more
BRAKE_ALERT_FRAMES = int(0.5 / DT_CTRL)
LOW_SPEED_MARGIN = 5 * CV.KPH_TO_MS       # pre-warning band above minEnableSpeed
LOW_SPEED_ALWAYS = 2 * CV.KPH_TO_MS       # inside this band warn even when not slowing

# EPB_1 0x5C0 (Mode B)
EPB_STEP = 2                              # 20 ms (EC1 timeout ~500 ms)
EPB_SCALE, EPB_OFFSET = 0.048, -7.968
EPB_RAW_NONE = 166                        # no request
EPB_RAW_MIN = 93                          # -3.5 m/s^2, panda limit
EPB_BRAKE_LIGHT = True                    # EP1_Bremslicht while braking/holding (reader unconfirmed, handoff 5.2)
EPB_JERK_APPLY, EPB_JERK_RELEASE = 2.0, 1.5   # m/s^3, the EC1 regulator itself would slew up to 15
EPB_ON_ACCEL = -0.2                       # start EPB braking below the handover speed at this request
EPB_KEEP_ACCEL = -0.05                    # keep EPB braking while the planner asks for more than this
EPB_OFF_ACCEL = -0.1                      # released once the slewed request is weaker than this (raw >= 164 = 0)
HANDOVER_KPH = (15.5, 1.8, 2.0)           # v = 15.5 + 1.8|a| + 2 km/h
STOP_ZONE_KPH = 3.0                       # last km/h: keep real decel so the EC1 captures hold torque
STOP_DECEL = -0.5
ACC_EPB_WEAKER = 0.2                      # 0x368 slightly weaker than EPB_1 while EPB_1 brakes
ACC_EPB_NEG_MIN = -0.3                    # ... and never near 0 (= "hold speed", ECU adds throttle) while moving
HOLD_EXIT_KPH = 1.5                       # rolling faster than this while held: hold lost
LAUNCH_ACCEL_MIN = 0.3                    # first drive-off request, engine torque in before the hold ramps out
LAUNCH_RELEASE_S = 0.1                    # 0x368 positive this long, then Freigabe_Ver 0 (hold ramps out ~70 ms)
LAUNCH_ACCEL = 0.1                        # planner request that counts as "wants to go" at a stop
HOLD_LOST_ALERT_S = 3.0

PH_IDLE, PH_ACC, PH_EPB, PH_HOLD, PH_LAUNCH = range(5)
PHASE_NAMES = ("idle", "acc", "epb", "hold", "launch")

# CarState: ECU acceptance (Motor_2.MO2_Sta_GRA 0 off, 1 lamp on, 2 overdriven, 3 fault)
ACCEPT_TIMEOUT_FRAMES = int(1.0 / DT_CTRL)
ACCEPT_LOST_FRAMES = int(0.5 / DT_CTRL)
FAULT_LATCH_FRAMES = int(2.0 / DT_CTRL)


def clip(x, lo, hi):
  return lo if x < lo else hi if x > hi else x


def sollbeschl_raw(accel: float) -> int:
  return int(clip(round((accel - SOLLBESCHL_OFFSET) / SOLLBESCHL_SCALE), 0, SOLLBESCHL_MAX))


def epb_raw(accel: float) -> int:
  return int(clip(round((accel - EPB_OFFSET) / EPB_SCALE), 0, EPB_RAW_NONE))


def handover_speed(accel: float) -> float:
  """m/s below which EPB_1 takes the braking over from 0x284 (handoff section 6.2)."""
  base, per_accel, margin = HANDOVER_KPH
  return (base + per_accel * abs(accel) + margin) * CV.KPH_TO_MS


def rate_limit(new, last, up, down):
  return clip(new, last - down, last + up)


def create_acc_system(packer, bus, counter, engaged, sollbeschl, sta_adr, schubabsch=False, anhalten=False):
  """ACC_System 0x368; the vw_pq packer fills the XOR checksum (byte 0)."""
  values = {
    "COUNTER": counter,
    "ACS_Sta_ADR": sta_adr,
    "ACS_Schubabsch": int(engaged and schubabsch),
    "ACS_FreigSollB": int(engaged),
    "ACS_Sollbeschl": (sollbeschl if engaged else SOLLBESCHL_NEUTRAL) * SOLLBESCHL_SCALE + SOLLBESCHL_OFFSET,
    "ACS_Anhaltewunsch": int(engaged and anhalten),
    "ACS_Fehler": 0,
    "ACS_zul_Regelabw": ZUL_REGELABW_ACTIVE if engaged else ZUL_REGELABW_INACTIVE,
    "ACS_max_AendGrad": ACC_JERK if engaged else AENDGRAD_INACTIVE,
  }
  return packer.make_can_msg("ACC_System", bus, values)


def create_epb_1(packer, bus, counter, freigabe, raw):
  """EPB_1 0x5C0: a healthy, open EPB; braking request only with Freigabe_Ver. Checksum (byte 7) by the packer."""
  raw = raw if freigabe else EPB_RAW_NONE
  values = {
    "COUNTER": counter,
    "EP1_Neig_winkel": 0,  # raw 128 = 0 %
    "EP1_Verzoegerung": raw * EPB_SCALE + EPB_OFFSET,
    "EP1_Freigabe_Ver": int(freigabe),
    "EP1_Status_Kl_15": 1,
    "EP1_Bremslicht": int(freigabe and EPB_BRAKE_LIGHT),
  }
  return packer.make_can_msg("EPB_1", bus, values)


class AccCarState:
  """CarState side: ECU acceptance (Motor_2), ABS standstill (Bremse_5, Full ACC), ACC status for alerts."""
  def __init__(self, CP):
    self.CP = CP
    self.full = bool(CP.flags & VolkswagenFlags.PQ_FULL_ACC)
    self.state = STATE_OFF        # written by AccController, published as starpilotCarState.pqAccState
    self.commanding = False       # written by AccController: FreigSollB 1 on the last frame
    self.sta_gra = 0
    self.stopped = False
    self.accepted = False
    self.commanding_frames = 0
    self.unaccepted_frames = 0
    self.fault_frames = 0

  def update(self, pt_cp, ret) -> None:
    self.sta_gra = int(pt_cp.vl["Motor_2"]["MO2_Sta_GRA"])
    # Bremse_5 is on the TT bus at 50 Hz; only read with the MK60EC1 (Full ACC) so Mode A never depends on it
    br5_standstill = bool(pt_cp.vl["Bremse_5"]["BR5_Stillstand"]) if self.full else False
    self.stopped = bool(ret.standstill) or br5_standstill

    # ECU acceptance: lamp on within ~1 s of commanding; once accepted, losing it while moving is a fault too
    if self.commanding:
      self.commanding_frames += 1
      if self.sta_gra in (1, 2):
        self.accepted = True
      lost = self.accepted and self.sta_gra not in (1, 2) and not self.stopped
      self.unaccepted_frames = self.unaccepted_frames + 1 if lost else 0
    else:
      self.commanding_frames = 0
      self.unaccepted_frames = 0
      self.accepted = False

    fault = (self.sta_gra == 3 or (self.commanding_frames > ACCEPT_TIMEOUT_FRAMES and not self.accepted) or
             self.unaccepted_frames > ACCEPT_LOST_FRAMES)
    self.fault_frames = FAULT_LATCH_FRAMES if fault else max(self.fault_frames - 1, 0)
    ret.accFaulted = bool(ret.accFaulted or self.fault_frames > 0)
    # set speed is openpilot's (pcmCruise False); MO2_GRA_Soll means nothing under ACC coding
    ret.cruiseState.speed = 0.


class AccController:
  """CarController side: ACC_System always streamed, EPB_1 choreography in Full ACC. Returns (can_sends, accel)."""
  def __init__(self, CP, CCP):
    self.CP = CP
    self.CCP = CCP
    self.full = bool(CP.flags & VolkswagenFlags.PQ_FULL_ACC)
    self.phase = PH_IDLE
    self.acc_counter = 0
    self.epb_counter = 0
    self.acc_next = 0          # next cadence frame
    self.epb_next = 0
    self.acc_accel = 0.        # slewed 0x368 request (m/s^2)
    self.epb_accel = 0.        # slewed EPB_1 request (m/s^2)
    self.schub = False
    self.brake_frames = 0
    self.launch_frames = 0
    self.hold_lost_frames = 0
    self.last_acc = None       # (engaged, raw, sta_adr, schub, anhalten) as last sent
    self.last_epb = None       # (freigabe, raw) as last sent
    self.state = STATE_OFF

  # ---- per-mode targets ------------------------------------------------------------------------------------------ #

  def _long_active(self, CC, CS) -> bool:
    out = CS.out
    return bool(CC.longActive and not out.gasPressed and not out.brakePressed and not CC.cruiseControl.cancel and
                out.cruiseState.available)

  def _slew_acc(self, target):
    step = ACC_JERK * DT_CTRL
    self.acc_accel = rate_limit(target, self.acc_accel, step, step)
    return self.acc_accel

  def _slew_epb(self, target):
    self.epb_accel = rate_limit(target, self.epb_accel, EPB_JERK_RELEASE * DT_CTRL, EPB_JERK_APPLY * DT_CTRL)
    return self.epb_accel

  def _mode_a(self, CS, a_plan):
    """Returns (acc_raw, schubabsch). Throttle and engine braking only; the driver stops the car."""
    accel = self._slew_acc(a_plan)
    if accel < SCHUB_ON:
      self.schub = True
    elif accel > SCHUB_OFF:
      self.schub = False

    self.brake_frames = self.brake_frames + 1 if a_plan < BRAKE_ALERT_ACCEL else 0
    v, v_min = CS.out.vEgo, max(self.CP.minEnableSpeed, 0.)
    low_speed = v < v_min + LOW_SPEED_ALWAYS or (v < v_min + LOW_SPEED_MARGIN and a_plan < 0.)
    if self.brake_frames > BRAKE_ALERT_FRAMES:
      self.state = STATE_BRAKE
    elif low_speed:
      self.state = STATE_LOW_SPEED
    else:
      self.state = STATE_ACTIVE
    return sollbeschl_raw(accel), self.schub

  def _mode_b(self, CS, a_plan, stopping):
    """Returns (acc_raw, anhaltewunsch, epb_freigabe, epb_raw). Phases per handoff section 6."""
    stopped = CS.pq_acc.stopped
    v = CS.out.vEgo
    want_go = not stopping and a_plan > LAUNCH_ACCEL
    stop_zone = stopping or v < STOP_ZONE_KPH * CV.KPH_TO_MS
    hold_exit = v > HOLD_EXIT_KPH * CV.KPH_TO_MS

    # ---- transitions ---- #
    if self.phase in (PH_IDLE, PH_ACC):
      if stopped and not want_go:
        self.epb_accel = min(self.acc_accel, STOP_DECEL)
        self.phase = PH_HOLD
      elif not stopped and (stopping or a_plan < EPB_ON_ACCEL) and v <= handover_speed(self.acc_accel):
        self.epb_accel = min(self.acc_accel, 0.)   # bumpless: the target 0x368 already asks for, then slewed
        self.phase = PH_EPB
      else:
        self.phase = PH_ACC

    if self.phase == PH_EPB and stopped:
      self.phase = PH_HOLD

    if self.phase == PH_HOLD:
      if want_go:
        self.launch_frames = 0
        self.acc_accel = max(min(a_plan, ACCEL_MAX), LAUNCH_ACCEL_MIN)
        self.phase = PH_LAUNCH
      elif hold_exit:
        # rolling while held (hold torque lost or overpowered): alert, brake closed-loop again, recapture at the stop
        self.hold_lost_frames = int(HOLD_LOST_ALERT_S / DT_CTRL)
        self.phase = PH_EPB

    if self.phase == PH_LAUNCH and not want_go:
      self.phase = PH_HOLD if stopped else PH_EPB

    # ---- outputs ---- #
    freigabe = anhalten = False
    if self.phase == PH_HOLD:
      # real 0 at the dead stop (never negative at v = 0), hold on EPB_1 (its request is ignored once stopped)
      self.acc_accel = 0.
      acc, anhalten, freigabe = 0., True, True
    elif self.phase == PH_LAUNCH:
      # engine torque first, then release the hold (it ramps out in ~70 ms)
      self.launch_frames += 1
      acc = self._slew_acc(max(a_plan, LAUNCH_ACCEL_MIN))
      freigabe = self.launch_frames * DT_CTRL <= LAUNCH_RELEASE_S and not hold_exit
      if not freigabe:
        self.phase = PH_ACC
    elif self.phase == PH_EPB:
      braking = stopping or a_plan < EPB_KEEP_ACCEL
      target = min(a_plan, STOP_DECEL) if stop_zone else (a_plan if braking else 0.)
      epb = self._slew_epb(clip(target, ACCEL_MIN, 0.))
      freigabe = braking or stop_zone or epb < EPB_OFF_ACCEL
      if freigabe:
        # EPB_1 leads (max-torque arbitration); 0x368 stays clearly negative so the ECU never adds throttle
        acc = self.acc_accel = min(self._slew_acc(epb + ACC_EPB_WEAKER), ACC_EPB_NEG_MIN)
        anhalten = True
      else:
        self.phase = PH_ACC
        acc = self._slew_acc(a_plan)
    else:
      acc = self._slew_acc(a_plan)

    if not freigabe:
      self.epb_accel = 0.
    self.hold_lost_frames = max(self.hold_lost_frames - 1, 0)
    if self.hold_lost_frames > 0:
      self.state = STATE_HOLD_LOST
    elif self.phase == PH_HOLD:
      self.state = STATE_HOLDING
    else:
      self.state = STATE_ACTIVE
    acc_raw = SOLLBESCHL_ZERO if self.phase == PH_HOLD else sollbeschl_raw(acc)
    return acc_raw, anhalten, freigabe, epb_raw(self.epb_accel)

  # ---- main --------------------------------------------------------------------------------------------------- #

  def update(self, packer, bus, CC, CS, frame) -> tuple[list, float]:
    can_sends = []
    actuators = CC.actuators
    engaged = self._long_active(CC, CS)
    stopping = actuators.longControlState == LongCtrlState.stopping
    a_plan = clip(float(actuators.accel), ACCEL_MIN, ACCEL_MAX)

    anhalten = freigabe = schub = False
    acc_raw, epb_req = SOLLBESCHL_NEUTRAL, EPB_RAW_NONE
    if not engaged:
      # override / disengaged: neutral 0x368 and EPB_1 released at once (handoff section 7)
      self.phase = PH_IDLE
      self.acc_accel = self.epb_accel = 0.
      self.schub = False
      self.brake_frames = 0
      self.state = STATE_HOLD_LOST if self.hold_lost_frames > 0 else STATE_OFF
      self.hold_lost_frames = max(self.hold_lost_frames - 1, 0)
    elif self.full:
      acc_raw, anhalten, freigabe, epb_req = self._mode_b(CS, a_plan, stopping)
    else:
      self.phase = PH_ACC
      acc_raw, schub = self._mode_a(CS, a_plan)

    main_on = CS.out.cruiseState.available
    sta_adr = STA_ADR_ACTIVE if engaged else (STA_ADR_PASSIVE if main_on else STA_ADR_OFF)
    acc_msg = (engaged, acc_raw, sta_adr, schub, anhalten)
    epb_msg = (freigabe, epb_req if freigabe else EPB_RAW_NONE)

    # Urgent frames break the 20 ms cadence once: the standstill real 0 (DTC 01314) and any release
    acc_urgent = self.last_acc is not None and acc_msg[:2] != self.last_acc[:2] and \
      (not engaged or (acc_raw == SOLLBESCHL_ZERO and self.last_acc[1] != SOLLBESCHL_ZERO))
    epb_urgent = self.last_epb is not None and self.last_epb[0] and not freigabe

    if frame >= self.acc_next or acc_urgent:
      can_sends.append(create_acc_system(packer, bus, self.acc_counter, engaged, acc_raw, sta_adr, schub, anhalten))
      self.acc_counter = (self.acc_counter + 1) % 16
      self.acc_next = frame + ACC_STEP
      self.last_acc = acc_msg
    if self.full and (frame >= self.epb_next or epb_urgent):
      can_sends.append(create_epb_1(packer, bus, self.epb_counter, freigabe, epb_req))
      self.epb_counter = (self.epb_counter + 1) % 16
      self.epb_next = frame + EPB_STEP
      self.last_epb = epb_msg

    CS.pq_acc.commanding = engaged
    CS.pq_acc.state = self.state

    accel = acc_raw * SOLLBESCHL_SCALE + SOLLBESCHL_OFFSET if engaged else 0.
    if freigabe:
      accel = min(accel, self.epb_accel)
    return can_sends, accel
