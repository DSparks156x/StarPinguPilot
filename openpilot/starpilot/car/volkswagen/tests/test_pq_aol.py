# StarPinguPilot: PQ always-on lateral qualification and safety word (car side of safety/modes/volkswagen_pq_aol.h).
from opendbc.car import structs
from types import SimpleNamespace
from opendbc.car.volkswagen.interface import CarInterface
import pytest

from opendbc.car.volkswagen import hca_tuning, pq_modes
from opendbc.car.volkswagen.values import CAR, VolkswagenFlags, VolkswagenSafetyFlags
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.aol.vehicle import native_matches_cp, native_profile_supported, policy_for as vehicle_policy_for
from openpilot.starpilot.car.volkswagen import aol

PQ_MODEL = int(structs.CarParams.SafetyModel.volkswagenPq)
# Bus 1 as fingerprinted on a real TT Mk2 (2026-11-03 swaglog), trimmed to what interface.py looks at.
TT_BUS1 = {0x1A0: 8, 0xC2: 8, 0x288: 8, 0x480: 8, 0x38A: 4, 0x3D2: 7, 0x390: 8}


def tt_cp(aol_word=True, steer_mode=None, long_mode=None):
  fingerprint = {b: {} for b in range(8)}
  fingerprint[1] = dict(TT_BUS1)
  CP = CarInterface.get_params(CAR.AUDI_TT_MK2, fingerprint, [], False, False, False)
  if steer_mode is not None or long_mode is not None:  # what pq_preferences.prepare does before card adds the AOL word
    pq_modes.configure(CP, steer_mode if steer_mode is not None else 1, long_mode or 0)
  if aol_word:  # what card.py does with the port policy
    policy = aol.policy_for(CP)
    CP.safetyConfigs[-1].safetyParam |= policy.safety_param_addition
    CP.alternativeExperience |= policy.alternative_experience_addition
  return CP


def test_tt_policy_adds_pq_aol_word():
  CP = tt_cp(aol_word=False)
  assert aol.qualified(CP) and not aol.qualified(CP, marked_only=True)
  policy = aol.policy_for(CP)
  assert policy.intent_supported and policy.runtime_supported and policy.normal_runtime_supported
  assert policy.safety_param_addition == VolkswagenSafetyFlags.PQ_AOL and policy.alternative_experience_addition == 32


def test_marked_tt_is_accepted_natively():
  CP = tt_cp()
  param = CP.safetyConfigs[-1].safetyParam
  assert param & VolkswagenSafetyFlags.PQ_NO_EXT_CAN and param & VolkswagenSafetyFlags.PQ_AOL
  assert aol.qualified(CP, marked_only=True)
  assert aol.native_accepts_cp(CP, PQ_MODEL, param)
  assert native_profile_supported(PQ_MODEL, param)
  assert vehicle_policy_for(CP).intent_supported


def test_profile_rejects_mismatched_words():
  assert not native_profile_supported(PQ_MODEL, int(VolkswagenSafetyFlags.PQ_NO_EXT_CAN))
  assert not native_profile_supported(PQ_MODEL, int(VolkswagenSafetyFlags.PQ_AOL | VolkswagenSafetyFlags.LONG_CONTROL))
  assert not aol.native_profile_supported(int(structs.CarParams.SafetyModel.volkswagen), int(VolkswagenSafetyFlags.PQ_AOL))


def test_openpilot_longitudinal_pq_not_qualified():
  CP = tt_cp(aol_word=False)
  CP.openpilotLongitudinalControl = True
  CP.pcmCruise = False
  assert not aol.qualified(CP)


def _tick(owner, available, tick):
  state = structs.CarState(canValid=True, vEgo=20., gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = available
  owner.update(state, now_ns=1_000_000_000 + tick * 10_000_000)


def test_main_on_at_startup_needs_off_first():
  # PQ stalks latch: a main switch already on at startup must not latch lateral; an off->on cycle does.
  owner = aol.create_intent(tt_cp(), AolSettings(True, 5., 0, 0, (0, 0, 0), (0, 0, 0)))
  for tick in range(15):
    _tick(owner, True, tick)
  assert not owner.allowed_latch
  for tick in range(15, 20):
    _tick(owner, False, tick)
  for tick in range(20, 35):
    _tick(owner, True, tick)
  assert owner.allowed_latch


def test_cancel_keeps_latch_main_off_clears_it():
  # StarPilot 6 conditions: the main switch owns lateral, the stalk's Cancel only ends stock cruise.
  owner = aol.create_intent(tt_cp(), AolSettings(True, 5., 0, 0, (0, 0, 0), (0, 0, 0)))
  _tick(owner, False, 0)
  for tick in range(1, 5):
    _tick(owner, True, tick)
  assert owner.allowed_latch
  state = structs.CarState(canValid=True, vEgo=20., gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  state.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.cancel, pressed=True)]
  owner.update(state, now_ns=1_100_000_000)
  _tick(owner, True, 11)
  assert owner.allowed_latch
  _tick(owner, False, 12)
  assert not owner.allowed_latch


def test_arm_survives_faults_and_refusals():
  # 2026-11-06: a no-entry (parking brake) failed the axis watchdog 0.21 s after every stalk flick
  owner = aol.create_intent(tt_cp(), AolSettings(True, 5., 0, 0, (0, 0, 0), (0, 0, 0)))
  _tick(owner, False, 0)
  _tick(owner, True, 1)
  assert owner.allowed_latch
  state = structs.CarState(canValid=True, vEgo=20., gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  owner.update(state, now_ns=1_100_000_000, fault_active=True, native_rejection_ns=1_100_000_000)
  assert owner.allowed_latch
  _tick(owner, True, 12)
  assert owner.allowed_latch


def test_permanent_fault_withdraws_then_recovers():
  owner = aol.create_intent(tt_cp(), AolSettings(True, 5., 0, 0, (0, 0, 0), (0, 0, 0)))
  _tick(owner, False, 0)
  _tick(owner, True, 1)
  state = structs.CarState(canValid=True, vEgo=20., steerFaultPermanent=True, gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  owner.update(state, now_ns=1_100_000_000)
  assert not owner.allowed_latch
  _tick(owner, True, 12)
  assert owner.allowed_latch


def test_stock_engagement_arms_a_switch_on_at_startup():
  owner = aol.create_intent(tt_cp(), AolSettings(True, 5., 0, 0, (0, 0, 0), (0, 0, 0)))
  _tick(owner, True, 0)
  assert not owner.allowed_latch
  state = structs.CarState(canValid=True, vEgo=20., gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  state.cruiseState.enabled = True
  owner.update(state, now_ns=1_100_000_000)
  assert owner.allowed_latch
  _tick(owner, True, 12)  # cruise cancelled, main still on
  assert owner.allowed_latch
  _tick(owner, False, 13)
  assert not owner.allowed_latch


def test_tt_keeps_lateral_at_standstill():
  from openpilot.starpilot.aol.runtime import ordinary_lateral_requested
  CP = tt_cp()
  assert CP.steerAtStandstill and CP.minSteerSpeed == 0
  state = structs.CarState(canValid=True, vEgo=0., standstill=True, gearShifter=structs.CarState.GearShifter.drive)
  assert ordinary_lateral_requested(True, state, CP)
  assert not aol.temporary_restriction(CP, state)  # a stop is not a pause for the native owner either


def test_native_matches_cp_tt():
  CP = tt_cp()
  assert native_matches_cp(CP, PQ_MODEL, CP.safetyConfigs[-1].safetyParam)


# Audi TT modes (pq_modes.py): {HCA, PLA} x {Stock CC, ECU ACC, Full ACC}. Lateral (main switch) and openpilot long
# (Set/Resume through the ECU ACC) are separate axes.
TT_MODES = [(steer, long) for steer in (1, hca_tuning.STEER_MODE_PLA)
            for long in (pq_modes.LONG_STOCK_CC, pq_modes.LONG_ECU_ACC, pq_modes.LONG_FULL_ACC)]


@pytest.mark.parametrize('steer_mode,long_mode', TT_MODES)
def test_every_tt_mode_qualifies(steer_mode, long_mode):
  CP = tt_cp(aol_word=False, steer_mode=steer_mode, long_mode=long_mode)
  pla = steer_mode == hca_tuning.STEER_MODE_PLA
  ecu_acc = long_mode != pq_modes.LONG_STOCK_CC
  assert (CP.steerControlType == structs.CarParams.SteerControlType.angle) == pla
  assert CP.openpilotLongitudinalControl == ecu_acc and CP.pcmCruise != ecu_acc
  assert aol.qualified(CP) and not aol.qualified(CP, marked_only=True)
  assert aol.policy_for(CP).safety_param_addition == VolkswagenSafetyFlags.PQ_AOL
  CP = tt_cp(steer_mode=steer_mode, long_mode=long_mode)
  param = CP.safetyConfigs[-1].safetyParam
  assert bool(param & VolkswagenSafetyFlags.LONG_CONTROL) == ecu_acc and bool(param & VolkswagenSafetyFlags.PQ_PLA) == pla
  assert aol.qualified(CP, marked_only=True)
  assert aol.native_accepts_cp(CP, PQ_MODEL, param)
  assert native_profile_supported(PQ_MODEL, param)
  assert native_matches_cp(CP, PQ_MODEL, param)
  assert vehicle_policy_for(CP).intent_supported
  assert aol.create_intent(CP, AolSettings(True, 5., 0, 0, (0, 0, 0), (0, 0, 0))).pq


@pytest.mark.parametrize('mutation', ('long_without_ecu_acc', 'ecu_acc_flag_without_long', 'full_without_ecu',
                                      'angle_without_pla', 'pla_flag_with_torque', 'pla_word_missing',
                                      'ecu_acc_word_missing', 'pcm_cruise_with_ecu_acc', 'tt_modes_on_other_pq'))
def test_inconsistent_tt_modes_not_qualified(mutation):
  steer = hca_tuning.STEER_MODE_PLA if 'pla' in mutation or 'angle' in mutation else 1
  CP = tt_cp(aol_word=False, steer_mode=steer, long_mode=pq_modes.LONG_ECU_ACC)
  safety = CP.safetyConfigs[-1]
  if mutation == 'long_without_ecu_acc':
    CP = tt_cp(aol_word=False)
    CP.openpilotLongitudinalControl, CP.pcmCruise = True, False
    CP.safetyConfigs[-1].safetyParam |= int(VolkswagenSafetyFlags.LONG_CONTROL)
  elif mutation == 'ecu_acc_flag_without_long':
    CP = tt_cp(aol_word=False)
    CP.flags |= int(VolkswagenFlags.PQ_ECU_ACC)
    CP.safetyConfigs[-1].safetyParam |= int(VolkswagenSafetyFlags.PQ_ECU_ACC)
  elif mutation == 'full_without_ecu':
    CP.flags = (int(CP.flags) & ~int(VolkswagenFlags.PQ_ECU_ACC)) | int(VolkswagenFlags.PQ_FULL_ACC)
    safety.safetyParam = (safety.safetyParam & ~int(VolkswagenSafetyFlags.PQ_ECU_ACC)) | int(VolkswagenSafetyFlags.PQ_FULL_ACC)
  elif mutation == 'angle_without_pla':
    CP.flags = int(CP.flags) & ~int(VolkswagenFlags.PQ_PLA)
    safety.safetyParam &= ~int(VolkswagenSafetyFlags.PQ_PLA)
  elif mutation == 'pla_flag_with_torque':
    CP.steerControlType = structs.CarParams.SteerControlType.torque
  elif mutation == 'pla_word_missing':
    safety.safetyParam &= ~int(VolkswagenSafetyFlags.PQ_PLA)
  elif mutation == 'ecu_acc_word_missing':
    safety.safetyParam &= ~int(VolkswagenSafetyFlags.PQ_ECU_ACC)
  elif mutation == 'pcm_cruise_with_ecu_acc':
    CP.pcmCruise = True
  elif mutation == 'tt_modes_on_other_pq':
    CP.carFingerprint = CAR.VOLKSWAGEN_PASSAT_NMS
  assert not aol.qualified(CP)


def test_native_words_for_tt_modes():
  base = int(VolkswagenSafetyFlags.PQ_NO_EXT_CAN | VolkswagenSafetyFlags.PQ_AOL)
  ecu = int(VolkswagenSafetyFlags.LONG_CONTROL | VolkswagenSafetyFlags.PQ_ECU_ACC)
  pla = int(VolkswagenSafetyFlags.PQ_PLA)
  full = int(VolkswagenSafetyFlags.PQ_FULL_ACC)
  for word in (base, base | pla, base | ecu, base | ecu | pla, base | ecu | full, base | ecu | full | pla):
    assert native_profile_supported(PQ_MODEL, word), word
  for word in (base | 1, base | int(VolkswagenSafetyFlags.PQ_ECU_ACC), base | full, base | 1 | full, base | 1 | pla):
    assert not native_profile_supported(PQ_MODEL, word), word


@pytest.mark.parametrize('steer_mode', (1, hca_tuning.STEER_MODE_PLA))
def test_ecu_acc_main_switch_owns_lateral(steer_mode):
  # Lateral with the main switch whether or not openpilot long is engaged; Cancel (ends long) keeps lateral.
  owner = aol.create_intent(tt_cp(steer_mode=steer_mode, long_mode=pq_modes.LONG_ECU_ACC),
                            AolSettings(True, 5., 0, 0, (0, 0, 0), (0, 0, 0)))
  for tick in range(5):
    _tick(owner, True, tick)
  assert not owner.allowed_latch  # latched main at startup
  _tick(owner, False, 5)
  _tick(owner, True, 6)
  assert owner.allowed_latch
  state = structs.CarState(canValid=True, vEgo=20., gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  state.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.cancel, pressed=True)]
  owner.update(state, now_ns=1_100_000_000)
  _tick(owner, True, 11)
  assert owner.allowed_latch
  _tick(owner, False, 12)
  assert not owner.allowed_latch


def test_ecu_acc_engagement_arms_a_switch_on_at_startup():
  # MO2_Sta_GRA (cruiseState.enabled) with ECU ACC: the ECU accepted openpilot's ACC, i.e. long is engaged
  owner = aol.create_intent(tt_cp(long_mode=pq_modes.LONG_FULL_ACC), AolSettings(True, 5., 0, 0, (0, 0, 0), (0, 0, 0)))
  _tick(owner, True, 0)
  assert not owner.allowed_latch
  state = structs.CarState(canValid=True, vEgo=20., gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  state.cruiseState.enabled = True
  owner.update(state, now_ns=1_100_000_000)
  assert owner.allowed_latch
  _tick(owner, True, 12)
  assert owner.allowed_latch


@pytest.mark.parametrize('steer_mode', (1, hca_tuning.STEER_MODE_PLA))
@pytest.mark.parametrize('speed', (0., 1., 5.5, 6.))
@pytest.mark.parametrize('was_engaged', (False, True))
def test_ecu_acc_cruise_minimum_preserves_only_armed_lateral(steer_mode, speed, was_engaged):
  from openpilot.cereal import log
  from openpilot.selfdrive.car.car_events import CarEvents
  from openpilot.selfdrive.selfdrived.state import StateMachine
  from openpilot.starpilot.aol.runtime import decide_axes
  from openpilot.starpilot.nostalgia import aol_no_entry

  CP = tt_cp(steer_mode=steer_mode, long_mode=pq_modes.LONG_ECU_ACC)
  state = structs.CarState(canValid=True, vEgo=speed, vEgoRaw=speed, standstill=speed == 0.,
                           gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  cc = structs.CarControl(enabled=was_engaged)
  events = CarEvents(CP).update(state, state, cc)
  events.add(log.OnroadEvent.EventName.buttonEnable)
  assert log.OnroadEvent.EventName.belowEngageSpeed in events.names

  ordinary = StateMachine()
  if was_engaged:
    ordinary.state = log.SelfdriveState.OpenpilotState.enabled
  enabled, active = ordinary.update(events)
  # Below the cruise floor, an existing long engagement ends immediately and a
  # fresh Set cannot engage. The 0.5 m/s admission margin only blocks fresh Set.
  if speed < CP.minEnableSpeed or not was_engaged:
    assert not enabled and not active
  else:
    assert enabled and active

  intent = SimpleNamespace(allowedLatch=True, lateralArmed=True, pauseLateral=False, pauseLongitudinal=False)
  native = SimpleNamespace(requestedLateral=True, requestedLongitudinal=False,
                           lateralAllowed=True, longitudinalAllowed=False)
  no_entry = aol_no_entry(events.names, state, paddle_only_cancel=False,
                         allow_below_engage_speed=aol.below_engage_lateral_allowed(CP, state, intent))
  decision = decide_axes(standard_lateral=active, standard_longitudinal=enabled, intent=intent, native=native,
                         car_state=state, initialized=True, model_ready=True, no_entry=no_entry,
                         immediate_disable=aol.lateral_immediate_disable(CP, state, intent, events.to_msg()),
                         dm_lockout=False, pause_brake_mps=0., lateral_inhibit=aol.lateral_output_inhibited(CP, state))
  assert decision.lateral_active
  if speed < CP.minEnableSpeed or not was_engaged:
    assert not decision.desired_longitudinal and not decision.longitudinal_active
  intent.allowedLatch = False
  assert not aol.below_engage_lateral_allowed(CP, state, intent)


@pytest.mark.parametrize('mutation', ('unmarked', 'mismatched', 'stock', 'full', 'invalid_can',
                                      'can_timeout', 'main_off', 'eps_temporary', 'eps_permanent', 'reverse'))
def test_ecu_acc_cruise_minimum_exception_keeps_profile_and_state_checks(mutation):
  CP = tt_cp(steer_mode=hca_tuning.STEER_MODE_PLA, long_mode=pq_modes.LONG_ECU_ACC)
  state = structs.CarState(canValid=True, vEgo=1., gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  intent = SimpleNamespace(allowedLatch=True, lateralArmed=True, pauseLateral=False)
  if mutation == 'unmarked':
    CP.alternativeExperience = 0
  elif mutation == 'mismatched':
    CP.safetyConfigs[-1].safetyParam &= ~int(VolkswagenSafetyFlags.PQ_ECU_ACC)
  elif mutation in ('stock', 'full'):
    CP = tt_cp(steer_mode=hca_tuning.STEER_MODE_PLA,
               long_mode=pq_modes.LONG_STOCK_CC if mutation == 'stock' else pq_modes.LONG_FULL_ACC)
  elif mutation == 'invalid_can':
    state.canValid = False
  elif mutation == 'can_timeout':
    state.canTimeout = True
  elif mutation == 'main_off':
    state.cruiseState.available = False
  elif mutation == 'eps_temporary':
    state.steerFaultTemporary = True
  elif mutation == 'eps_permanent':
    state.steerFaultPermanent = True
  elif mutation == 'reverse':
    state.gearShifter = structs.CarState.GearShifter.reverse
  assert not aol.below_engage_lateral_allowed(CP, state, intent)
  assert not aol.longitudinal_speed_event(CP, state)


def test_ecu_acc_speed_exception_keeps_other_faults_and_paused_intent():
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived.events import Events
  CP = tt_cp(long_mode=pq_modes.LONG_ECU_ACC)
  state = structs.CarState(canValid=True, vEgo=1., gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = True
  intent = SimpleNamespace(allowedLatch=True, lateralArmed=True, pauseLateral=False)
  events = Events()
  events.add(log.OnroadEvent.EventName.speedTooLow)
  assert not aol.lateral_immediate_disable(CP, state, intent, events.to_msg())
  intent.pauseLateral = True
  assert not aol.below_engage_lateral_allowed(CP, state, intent)
  assert aol.lateral_immediate_disable(CP, state, intent, events.to_msg())
  intent.pauseLateral = False
  intent.lateralArmed = False
  assert not aol.below_engage_lateral_allowed(CP, state, intent)
  intent.lateralArmed = True
  events.add(log.OnroadEvent.EventName.steerUnavailable)
  assert aol.lateral_immediate_disable(CP, state, intent, events.to_msg())
  state.accFaulted = True
  assert not aol.longitudinal_speed_event(CP, state)
  assert not aol.below_engage_lateral_allowed(CP, state, intent)


@pytest.mark.parametrize('steer_mode,long_mode', TT_MODES)
def test_tt_bus_interrupt_exception_in_every_mode(steer_mode, long_mode):
  from openpilot.cereal import log
  from openpilot.starpilot.aol.panda_faults import blocking_fault_list
  faults = [log.PandaState.FaultType.interruptRateCan1, log.PandaState.FaultType.interruptRateCan3]
  CP = tt_cp(steer_mode=steer_mode, long_mode=long_mode)
  assert not blocking_fault_list(faults, CP)
  if long_mode != pq_modes.LONG_STOCK_CC:
    CP.safetyConfigs[-1].safetyParam &= ~int(VolkswagenSafetyFlags.PQ_ECU_ACC)
    assert blocking_fault_list(faults, CP)
