from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.volkswagen import pq_modes
from opendbc.car.volkswagen.tests.test_pq_acc import Rig, SOLLBESCHL_NEUTRAL
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Events
from openpilot.starpilot.car.events import event_rules
from openpilot.starpilot.car.volkswagen.ecu_acc import cancel_requested
from openpilot.starpilot.car.volkswagen.tests.test_pq_aol import tt_cp

Event = log.OnroadEvent.EventName


@pytest.mark.parametrize("full", [False, True])
def test_ecu_acknowledgement_keeps_command_active(full):
  cp = tt_cp(long_mode=pq_modes.LONG_FULL_ACC if full else pq_modes.LONG_ECU_ACC)
  assert pq_modes.ecu_acc_enabled(cp)
  rig = Rig(full)
  cs = rig.CS.out
  cc = structs.CarControl(enabled=True, longActive=True)
  for frame in range(200):
    # The ECU turns its cruise lamp on after receiving our first active frames.
    status = 0 if frame < 3 else 1 if frame < 150 else 2
    cs.cruiseState.enabled = status in (1, 2)
    signals = SimpleNamespace(vl={"Motor_2": {"MO2_Sta_GRA": status}, "Bremse_5": {"BR5_Stillstand": 0}})
    rig.CS.pq_acc.update(signals, cs)
    assert not cs.accFaulted
    entry = rig.step(.5, v=10., cancel=cancel_requested(cc, cs))
    if "acc" in entry:
      assert entry["acc"]["freig"] == 1
  assert rig.CS.pq_acc.accepted
  assert rig.ctrl.acc_accel == pytest.approx(.5)

  cs.buttonEvents = [structs.CarState.ButtonEvent(type="cancel", pressed=True)]
  release = rig.step(.5, v=10., cancel=cancel_requested(cc, cs))
  assert release["acc"]["freig"] == 0
  assert release["acc"]["raw"] == SOLLBESCHL_NEUTRAL
  cs.cruiseState.enabled = False
  assert cancel_requested(cc, cs)


def test_acknowledgement_exception_requires_active_control():
  for key in ("enabled", "longActive", "available", "gasPressed", "brakePressed"):
    cs = structs.CarState()
    cs.cruiseState.enabled = cs.cruiseState.available = True
    cc = structs.CarControl(enabled=True, longActive=True)
    if key == "available":
      cs.cruiseState.available = False
    elif key in ("enabled", "longActive"):
      setattr(cc, key, False)
    else:
      setattr(cs, key, True)
    assert cancel_requested(cc, cs)


def test_cruise_alerts_preserve_event_types_and_scope():
  stock = tt_cp()
  assert not pq_modes.ecu_acc_enabled(stock)
  assert not event_rules(stock)
  cp = tt_cp(long_mode=pq_modes.LONG_ECU_ACC)
  for name, kind, metric, expected in (
    (Event.belowEngageSpeed, ET.NO_ENTRY, False, "14 mph"),
    (Event.belowEngageSpeed, ET.NO_ENTRY, True, "22 km/h"),
    (Event.resumeBlocked, ET.NO_ENTRY, False, "Press SET for Cruise"),
    (Event.speedTooLow, ET.IMMEDIATE_DISABLE, False, "Cruise Canceled"),
  ):
    events = Events(event_rules(cp))
    events.add(name)
    alert, = events.create_alerts([kind], [cp, None, None, metric, 0, None])
    assert expected in str(alert)
    assert "openpilot" not in str(alert)
    assert alert.event_type == kind
  assert EVENTS[Event.speedTooLow][ET.IMMEDIATE_DISABLE].alert_text_1 == "openpilot Canceled"
