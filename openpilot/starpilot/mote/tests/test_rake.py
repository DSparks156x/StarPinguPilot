import json

from openpilot.starpilot.mote.rake import LED_ARMED, RakeControl
from openpilot.starpilot.mote.wiimote import BTN_MINUS, BTN_PLUS


def press(rc, button, locked=False):
  changed = rc.update(button, locked)
  rc.update(0, locked)
  return changed


def test_plus_cycles_presets_then_dynamic_and_saves(tmp_path):
  path = tmp_path / 'cal.json'
  rc = RakeControl('AA:BB', path)
  assert rc.preset_deg == 0. and not rc.dynamic and rc.leds(False) == 0x1
  assert rc.update(BTN_PLUS, False)
  assert rc.preset_deg == 45. and rc.leds(True) == 0x2 | LED_ARMED
  assert not rc.update(BTN_PLUS, False)  # held: no repeat
  rc.update(0, False)
  assert press(rc, BTN_PLUS)
  assert rc.dynamic and rc.leds(False) == 0x4
  assert json.loads(path.read_text())['AA:BB']['rake_slot'] == 2
  assert RakeControl('AA:BB', path).dynamic
  press(rc, BTN_PLUS)
  assert rc.preset_deg == 0. and not rc.dynamic


def test_minus_does_nothing(tmp_path):
  rc = RakeControl('AA:BB', tmp_path / 'cal.json')
  assert not press(rc, BTN_MINUS) and rc.preset_deg == 0.


def test_locked_while_steering(tmp_path):
  rc = RakeControl('AA:BB', tmp_path / 'cal.json')
  assert not press(rc, BTN_PLUS, locked=True)
  assert rc.preset_deg == 0.


def test_bad_saved_slot(tmp_path):
  path = tmp_path / 'cal.json'
  path.write_text(json.dumps({'AA:BB': {'rake_slot': 7}}))
  assert RakeControl('AA:BB', path).slot == 0
