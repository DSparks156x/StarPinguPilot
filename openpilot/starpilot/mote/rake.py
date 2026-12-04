"""StarPinguPilot: Wii Remote steering rake, picked on the remote.

The rake is the steering axis' tilt up toward the driver (orientation.py): 0 = turning about the car's forward axis
(a wheel standing upright, or the remote flat, NES style), 45 = a wheel tipped back halfway.

  +  cycles  LED 1 (0 deg) -> LED 2 (45 deg) -> LED 3 (dynamic) -> LED 1
Dynamic takes the remote's face as the wheel: the rake is how far the face (buttons side) is tipped back, measured all the
time (turning about the face's normal doesn't change it). Right for a wheel holder or held buttons toward you; for a
face-up hold use 0. + does nothing while the remote is steering (the angle would jump). LED 4 is lit while armed. The
choice is stored per remote in /data/starpilot/mote_calibration.json.
"""
from __future__ import annotations

from pathlib import Path

from openpilot.starpilot.mote.calibrate import DEVICE_FILE, load_entry, save_entry
from openpilot.starpilot.mote.wiimote import BTN_PLUS

PRESETS = (0., 45.)
SLOTS = 3  # the two presets, then dynamic
LED_SLOTS = (0x1, 0x2, 0x4)
LED_ARMED = 0x8
RUMBLE_OK_S = 0.15


class RakeControl:
  def __init__(self, address: str = '', path: Path | None = DEVICE_FILE):
    self.address, self.path = address, path
    entry = load_entry(address, path) if path is not None else {}
    slot = entry.get('rake_slot', 0)
    self.slot = slot if isinstance(slot, int) and 0 <= slot < SLOTS else 0
    self.prev_buttons = 0

  @property
  def dynamic(self) -> bool:
    return self.slot == 2

  @property
  def preset_deg(self) -> float:
    """The fixed rake (the starting value in dynamic)."""
    return PRESETS[self.slot] if self.slot < len(PRESETS) else PRESETS[0]

  def leds(self, armed: bool) -> int:
    return LED_SLOTS[self.slot] | (LED_ARMED if armed else 0)

  def _save(self):
    if self.path is None:
      return
    try:
      save_entry(self.address, {'rake_slot': self.slot}, self.path)
    except OSError:
      pass

  def update(self, buttons: int, locked: bool) -> bool:
    """buttons: the remote's button bits; locked: the remote is steering (no changes). True when the slot changed."""
    pressed = buttons & ~self.prev_buttons
    self.prev_buttons = buttons
    if locked or not pressed & BTN_PLUS:
      return False
    self.slot = (self.slot + 1) % SLOTS
    self._save()
    return True
