"""Cruise cancellation for the TT's openpilot-controlled ECU ACC."""
from opendbc.car import structs


def cancel_requested(CC, CS) -> bool:
  # Motor_2 reports our own ACC_System acknowledgement as cruise enabled.
  # Keep an explicit stalk cancel effective even before that acknowledgement.
  if any(b.pressed and b.type == structs.CarState.ButtonEvent.Type.cancel for b in CS.buttonEvents):
    return True
  return CS.cruiseState.enabled and not (CC.enabled and CC.longActive and CS.cruiseState.available and
                                         not CS.gasPressed and not CS.brakePressed)
