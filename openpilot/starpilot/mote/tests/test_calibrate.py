import json

from openpilot.starpilot.mote.calibrate import y_bias_for


def test_y_bias_lookup(tmp_path):
  f = tmp_path / 'cal.json'
  assert y_bias_for('00:11:22:33:44:55', f) == 0.  # no file
  f.write_text(json.dumps({'00:11:22:33:44:55': {'y_bias_g': 0.012}}))
  assert y_bias_for('00:11:22:33:44:55', f) == 0.012
  assert y_bias_for('', f) == 0.012  # one entry serves an unknown address
  f.write_text(json.dumps({'00:11:22:33:44:55': {'y_bias_g': 0.012}, 'AA:BB:CC:DD:EE:FF': {'y_bias_g': -0.01}}))
  assert y_bias_for('aa:bb:cc:dd:ee:ff', f) == -0.01
  assert y_bias_for('11:11:11:11:11:11', f) == 0.  # unknown remote among several
  f.write_text(json.dumps({'unknown': {'y_bias_g': 0.5}}))
  assert y_bias_for('', f) == 0.  # absurd values ignored
