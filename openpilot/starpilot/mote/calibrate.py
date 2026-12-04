#!/usr/bin/env python3
"""StarPinguPilot: one-time Wii Remote calibration on a flat table (no level table needed).

Steering reads the tilt of the remote's long axis (Y), so the one constant that matters is the Y accelerometer's zero
error. Lie the remote flat, buttons up, read Y; turn it end for end (180 deg about vertical), read Y again. The
table's slope flips sign between the two, the remote's own error doesn't:  bias = (y1 + y2) / 2.

Runs on the comma (hidraw) or a desktop with the remote paired there (`pip install hidapi`). Writes
{address: {"y_bias_g": ...}} into the JSON file (default: the comma's path when it exists, else ./mote_calibration.json);
copy it to /data/starpilot/mote_calibration.json on the comma if you ran it elsewhere.

  python -m openpilot.starpilot.mote.calibrate [--file PATH]
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

from openpilot.starpilot.mote.wiimote import open_reader

DEVICE_FILE = Path('/data/starpilot/mote_calibration.json')
SAMPLE_S = 2.0
MAX_STD_G = 0.01


def load(path: Path = DEVICE_FILE) -> dict:
  try:
    data = json.loads(path.read_text())
    return data if isinstance(data, dict) else {}
  except (OSError, ValueError):
    return {}


def _entry(address: str, path: Path) -> dict | None:
  """A lone entry serves any remote (one remote, address unknown somewhere)."""
  data = load(path)
  entry = data.get(address.upper()) if address else None
  if entry is None and len(data) == 1:
    entry = next(iter(data.values()))
  return entry if isinstance(entry, dict) else None


def _key(address: str, data: dict) -> str:
  if address:
    return address.upper()
  return next(iter(data)) if len(data) == 1 else 'unknown'


def load_entry(address: str, path: Path = DEVICE_FILE) -> dict:
  return dict(_entry(address, path) or {})


def save_entry(address: str, values: dict, path: Path = DEVICE_FILE) -> None:
  """Merge values into this remote's entry (atomic write)."""
  data = load(path)
  key = _key(address, data)
  entry = data.get(key) if isinstance(data.get(key), dict) else {}
  entry.update(values)
  data[key] = entry
  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_suffix('.tmp')
  tmp.write_text(json.dumps(data, indent=2) + '\n')
  tmp.replace(path)


def y_bias_for(address: str, path: Path = DEVICE_FILE) -> float:
  """Stored Y zero error (g) for this remote."""
  entry = _entry(address, path)
  try:
    bias = float(entry['y_bias_g']) if entry else 0.
  except (KeyError, TypeError, ValueError):
    return 0.
  return bias if math.isfinite(bias) and abs(bias) < 0.1 else 0.


def sample(reader, seconds: float = SAMPLE_S) -> np.ndarray:
  xs = []
  end = time.monotonic() + seconds
  while time.monotonic() < end:
    if reader.poll(0.02):
      xs.append(reader.state.accel)
  return np.array(xs)


def still_reading(reader, label: str) -> np.ndarray:
  while True:
    input(f'{label}, hands off, then press Enter... ')
    xs = sample(reader)
    if len(xs) < 50:
      print(f'  only {len(xs)} samples arrived; is the remote awake (press 1+2)?')
      continue
    std = xs.std(axis=0)
    if std.max() > MAX_STD_G:
      print(f'  it moved (std {std.max():.3f} g), again')
      continue
    mean = xs.mean(axis=0)
    print(f'  x {mean[0]:+.4f}  y {mean[1]:+.4f}  z {mean[2]:+.4f} g   |g| {np.linalg.norm(mean):.3f}')
    return mean


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('--file', type=Path, default=DEVICE_FILE if DEVICE_FILE.parent.exists() else Path('mote_calibration.json'))
  ap.add_argument('--address', default='', help='Bluetooth address to store it under, if the reader cannot tell')
  args = ap.parse_args()

  reader = open_reader(want_motionplus=False)
  if reader is None:
    raise SystemExit('No Wii Remote found (paired and connected? press 1+2 to wake it)')
  address = (args.address or reader.address).upper()
  print(f'Wii Remote {address or "(address unknown: pass --address)"}')
  t0 = time.monotonic()
  while not reader.state.calibration.from_eeprom and time.monotonic() - t0 < 3.:
    reader.poll(0.05)
  print('factory calibration:', 'read' if reader.state.calibration.from_eeprom else 'NOT read, using defaults (redo it)')

  a = still_reading(reader, '1) Lay it flat on a table, buttons up')
  b = still_reading(reader, '2) Turn it end for end (IR end the other way), still flat and buttons up')
  if abs(a[2]) < 0.9 or abs(b[2]) < 0.9:
    raise SystemExit('Z should read ~1 g flat on its back; was it flat and buttons up?')
  bias = float((a[1] + b[1]) / 2.)
  slope = math.degrees(math.asin(float(np.clip((a[1] - b[1]) / 2., -1., 1.))))
  print(f'Y zero error {bias:+.4f} g = {math.degrees(math.asin(bias)):+.2f} deg of tilt (table slope along it {slope:+.2f} deg)')

  save_entry(address, {'y_bias_g': round(bias, 5), 'when': time.strftime('%Y-%m-%d %H:%M')}, args.file)
  print(f'saved to {args.file}')


if __name__ == '__main__':
  main()
