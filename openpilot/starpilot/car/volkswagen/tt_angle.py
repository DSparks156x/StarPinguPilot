"""Suppress small reversals of the TT PLA model target while braking to a stop."""
import math


def damp_stop_target(target: float, previous: float | None, CS) -> float:
  if previous is None or not CS.brakePressed or CS.steeringPressed or CS.gasPressed:
    return target
  if not all(map(math.isfinite, (target, previous, CS.vEgo, CS.steeringAngleDeg))):
    return target

  # A moving deadband keeps a settled request still, with no filter tail at rest.
  # Taper it out from 1 to 1.5 m/s and from 10 to 15 degrees off center.
  angle = max(abs(target), abs(CS.steeringAngleDeg))
  if CS.vEgo >= 1.5 or angle >= 15.0:
    return target
  band = 0.75 * min(1.0, (1.5 - CS.vEgo) / 0.5, (15.0 - angle) / 5.0)
  return max(target - band, min(target + band, previous))
