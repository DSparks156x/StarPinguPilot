"""StarPinguPilot: Audi TT ECU ACC / Full ACC driver alerts from starpilotCarState.pqAccState.

States are set by opendbc/car/volkswagen/pq_acc.py (AccController) and published by card (lights.compose):
2 brake now (Mode A, engine braking is not enough), 3 hand-back below minEnableSpeed soon (Mode A),
5 car moved while it should have been held at a stop (Mode B). 0/1/4 need no alert.
"""
from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.volkswagen.pq_acc import STATE_BRAKE, STATE_LOW_SPEED, STATE_HOLD_LOST
from opendbc.car.volkswagen.pq_modes import ECU_ACC_ENTRY_MARGIN, ecu_acc_enabled
from opendbc.car.volkswagen.values import VolkswagenFlags

EVENT_TYPE = "pqEcuAcc"
MAX_AGE_FRAMES = 20  # starpilotCarState comes with every carState (100 Hz); older than 0.2 s = stale, no alert

AlertStatus = log.SelfdriveState.AlertStatus
AlertSize = log.SelfdriveState.AlertSize
AudibleAlert = log.SelfdriveState.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert


def event_rules(cp) -> dict:
  if not ecu_acc_enabled(cp):
    return {}
  from copy import copy
  from openpilot.selfdrive.selfdrived.events import ET, EVENTS, NoEntryAlert, get_display_speed

  def below_speed(CP, CS, sm, metric, soft_disable_time, personality):
    speed = get_display_speed(CP.minEnableSpeed + ECU_ACC_ENTRY_MARGIN, metric)
    return NoEntryAlert(f"Drive above {speed} for cruise", "Cruise Unavailable")

  event = log.OnroadEvent.EventName
  rules = {event.resumeBlocked: {ET.NO_ENTRY: NoEntryAlert("Press SET for Cruise", "Cruise Unavailable")}}
  if cp.minEnableSpeed > 0:
    rules[event.belowEngageSpeed] = {ET.NO_ENTRY: below_speed}
    canceled = copy(EVENTS[event.speedTooLow][ET.IMMEDIATE_DISABLE])
    canceled.alert_text_1 = "Cruise Canceled"
    rules[event.speedTooLow] = {ET.IMMEDIATE_DISABLE: canceled}
  return rules


def _alert(state: int, cp, is_metric: bool):
  from openpilot.selfdrive.selfdrived.events import Alert, Priority
  if state == STATE_BRAKE:
    alert = Alert("BRAKE", "Cruise cannot slow down enough", AlertStatus.userPrompt, AlertSize.mid,
                  Priority.HIGH, VisualAlert.none, AudibleAlert.promptRepeat, 1.)
  elif state == STATE_LOW_SPEED:
    speed = cp.minEnableSpeed * (3.6 if is_metric else 2.236936)
    unit = "km/h" if is_metric else "mph"
    alert = Alert("Take Over Soon", f"Cruise ends below {speed:.0f} {unit}", AlertStatus.userPrompt, AlertSize.mid,
                  Priority.MID, VisualAlert.none, AudibleAlert.prompt, 2.)
  elif state == STATE_HOLD_LOST:
    alert = Alert("BRAKE!", "Car Rolling: Stop Hold Lost", AlertStatus.critical, AlertSize.full,
                  Priority.HIGH, VisualAlert.none, AudibleAlert.warningImmediate, 3.)
  else:
    return None
  alert.alert_type, alert.event_type = f"pqEcuAcc{state}/warning", EVENT_TYPE
  return alert


def ecu_acc_alerts(cp, sm, is_metric: bool) -> list:
  """Alerts to add this frame (AlertManager keeps each for its duration)."""
  try:
    if cp.brand != "volkswagen" or not cp.flags & VolkswagenFlags.PQ_ECU_ACC or cp.passive:
      return []
    if not sm.seen["starpilotCarState"] or sm.frame - sm.recv_frame["starpilotCarState"] > MAX_AGE_FRAMES:
      return []
    alert = _alert(int(sm["starpilotCarState"].pqAccState), cp, is_metric)
    return [alert] if alert is not None else []
  except (AttributeError, KeyError, TypeError, ValueError):
    return []
