"""StarPinguPilot: userspace Wii Remote reader over /dev/hidraw.

BlueZ gives a paired Wii Remote a hidraw node with or without the kernel's hid-wiimote driver, so like
tools/joystick/steam_controller.py this talks the raw protocol (wiibrew.org "Wiimote") and needs no driver:
  * report 0x12 sets continuous reporting: 0x31 (buttons + accel) or 0x35 (+ 16 extension bytes, MotionPlus)
  * report 0x17 reads the factory accelerometer calibration from EEPROM 0x16
  * report 0x16 writes 0x55 to register 0xA600FE to switch a MotionPlus (or a Wii Remote Plus) on
A 0x20 status report (extension plugged/unplugged) turns continuous reporting off; it is re-sent each time.

Accelerometer axes are the remote's own: +Y along the body toward the IR end, +Z out of the button face, X across.
Readings are specific force in g (face up at rest: z = +1). orientation.py only uses Y and the face plane, so the
sign of X never matters.
"""
from __future__ import annotations

import os
import select
import time
from dataclasses import dataclass, field
from pathlib import Path

NINTENDO_VID = 0x057E
WIIMOTE_PIDS = {0x0306, 0x0330}  # RVL-CNT-01, RVL-CNT-01-TR (Wii Remote Plus, MotionPlus inside)

READ_SIZE = 32
STALE_TIMEOUT = 0.25

# output reports
OUT_LEDS = 0x11
OUT_MODE = 0x12
OUT_STATUS = 0x15
OUT_WRITE = 0x16
OUT_READ = 0x17
# input reports
IN_STATUS = 0x20
IN_READ = 0x21
IN_ACK = 0x22
IN_CORE_ACCEL = 0x31
IN_CORE_ACCEL_EXT16 = 0x35

CALIB_ADDR = 0x0016
MOTIONPLUS_ENABLE = (0xA600FE, 0x04)  # write 0x04 = MotionPlus alone (0x55 activates on some clones)
MOTIONPLUS_INIT = (0xA600F0, 0x55)

# buttons, as one 16 bit word (byte 1 << 8 | byte 2)
BTN_LEFT, BTN_RIGHT, BTN_DOWN, BTN_UP, BTN_PLUS = 0x0100, 0x0200, 0x0400, 0x0800, 0x1000
BTN_TWO, BTN_ONE, BTN_B, BTN_A, BTN_MINUS, BTN_HOME = 0x0001, 0x0002, 0x0004, 0x0008, 0x0010, 0x0080
BUTTON_MASK = 0x1F9F

# MotionPlus: counts per deg/s in slow mode; fast mode reads 2000/440 times coarser. 8192 is the nominal zero.
MP_SLOW_COUNTS_PER_DPS = 20.0
MP_FAST_SCALE = 2000.0 / 440.0
MP_ZERO = 8192


def hidraw_address(path: str, sysfs_root: str = '/sys/class/hidraw') -> str:
  """Bluetooth address of a hidraw node (HID_UNIQ), upper case, '' if unknown."""
  try:
    uevent = (Path(sysfs_root) / Path(path).name / 'device' / 'uevent').read_text()
  except OSError:
    return ''
  return next((line.split('=', 1)[1].strip().upper() for line in uevent.splitlines() if line.startswith('HID_UNIQ=')), '')


def find_hidraw_paths(sysfs_root: str = '/sys/class/hidraw') -> list[str]:
  paths = []
  for node in sorted(Path(sysfs_root).glob('hidraw*')):
    try:
      uevent = (node / 'device' / 'uevent').read_text()
    except OSError:
      continue
    hid_id = next((line.split('=', 1)[1] for line in uevent.splitlines() if line.startswith('HID_ID=')), '')
    try:
      _bus, vid, pid = (int(v, 16) for v in hid_id.split(':'))
    except ValueError:
      continue
    name = next((line.split('=', 1)[1] for line in uevent.splitlines() if line.startswith('HID_NAME=')), '')
    if (vid == NINTENDO_VID and pid in WIIMOTE_PIDS) or 'RVL-CNT-01' in name:
      paths.append(f'/dev/{node.name}')
  return paths


@dataclass
class AccelCalibration:
  zero: tuple[float, float, float] = (512., 512., 512.)
  one_g: tuple[float, float, float] = (616., 616., 616.)  # typical; replaced by the EEPROM read
  from_eeprom: bool = False

  @staticmethod
  def parse(data: bytes) -> AccelCalibration | None:
    """EEPROM 0x16: X0 Y0 Z0 (high 8 bits), low bits, XG YG ZG, low bits, ..., checksum."""
    if len(data) < 8:
      return None
    def ten(b, low, shift):
      return float((b << 2) | ((low >> shift) & 3))
    zero = (ten(data[0], data[3], 4), ten(data[1], data[3], 2), ten(data[2], data[3], 0))
    one_g = (ten(data[4], data[7], 4), ten(data[5], data[7], 2), ten(data[6], data[7], 0))
    if any(g - z < 30 for g, z in zip(one_g, zero, strict=True)):
      return None
    return AccelCalibration(zero, one_g, True)

  def to_g(self, raw: tuple[int, int, int]) -> tuple[float, float, float]:
    return tuple((r - z) / (g - z) for r, z, g in zip(raw, self.zero, self.one_g, strict=True))  # type: ignore[return-value]


@dataclass
class WiimoteState:
  connected: bool = False
  buttons: int = 0
  accel: tuple[float, float, float] = (0., 0., 1.)  # g, remote frame
  accel_t: float = 0.  # monotonic seconds of the last accel sample
  gyro: tuple[float, float, float] | None = None  # deg/s (yaw, roll, pitch), uncalibrated sign; None without MotionPlus
  motionplus: bool = False
  calibration: AccelCalibration = field(default_factory=AccelCalibration)

  def pressed(self, mask: int) -> bool:
    return bool(self.buttons & mask)


def decode_core_accel(data: bytes) -> tuple[int, tuple[int, int, int]]:
  """Buttons word and 10 bit accel from a 0x31/0x35 report (bytes after the report id)."""
  b1, b2 = data[0], data[1]
  buttons = ((b1 << 8) | b2) & BUTTON_MASK
  x = (data[2] << 2) | ((b1 >> 5) & 3)
  y = (data[3] << 2) | (((b2 >> 5) & 1) << 1)
  z = (data[4] << 2) | (((b2 >> 6) & 1) << 1)
  return buttons, (x, y, z)


def decode_motionplus(ext: bytes) -> tuple[float, float, float] | None:
  """MotionPlus 6 byte block -> (yaw, roll, pitch) deg/s around the remote's own axes, sign as reported."""
  if len(ext) < 6 or not (ext[5] & 0x02):  # bit 1 of byte 5 is set on MotionPlus data, clear on pass-through ext data
    return None
  yaw = ext[0] | ((ext[3] >> 2) << 8)
  roll = ext[1] | ((ext[4] >> 2) << 8)
  pitch = ext[2] | ((ext[5] >> 2) << 8)
  slow_yaw, slow_pitch, slow_roll = bool(ext[3] & 2), bool(ext[3] & 1), bool(ext[4] & 2)
  def dps(raw, slow):
    return (raw - MP_ZERO) / MP_SLOW_COUNTS_PER_DPS * (1. if slow else MP_FAST_SCALE)
  return dps(yaw, slow_yaw), dps(roll, slow_roll), dps(pitch, slow_pitch)


class WiimoteReader:
  def __init__(self, want_motionplus: bool = True):
    self.state = WiimoteState()
    self.fd: int | None = None
    self.path = ''
    self.address = ''  # Bluetooth address, keys the calibration
    self.want_motionplus = want_motionplus
    self.last_report = 0.
    self._mode = IN_CORE_ACCEL
    self._mp_tries = 0
    self._calib_requested = 0.

  @property
  def is_open(self) -> bool:
    return self.fd is not None

  def close(self):
    if self.fd is not None:
      try:
        os.close(self.fd)
      except OSError:
        pass
    self.fd = None
    self.state = WiimoteState()

  def open(self) -> bool:
    if self.fd is not None:
      return True
    for path in find_hidraw_paths():
      try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
      except PermissionError:
        os.system(f'sudo chmod a+rw {path}')  # hidraw nodes are root-only on AGNOS
        try:
          fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        except OSError:
          continue
      except OSError:
        continue
      self.fd, self.path, self.address = fd, path, hidraw_address(path)
      self._start()
      return True
    return False

  def _start(self):
    self.last_report = time.monotonic()
    self._mode = IN_CORE_ACCEL
    self._mp_tries = 0
    self._write(bytes([OUT_LEDS, 0x10]))  # LED 1: we own it
    self._request_calibration()
    if self.want_motionplus:
      self._enable_motionplus()
    self._set_mode()

  # --- output ---
  def _write(self, report: bytes) -> bool:
    if self.fd is None:
      return False
    try:
      os.write(self.fd, report)
      return True
    except OSError:
      return False

  def _set_mode(self):
    self._write(bytes([OUT_MODE, 0x04, self._mode]))

  def _request_calibration(self):
    self._calib_requested = time.monotonic()
    self._write(bytes([OUT_READ, 0x00]) + CALIB_ADDR.to_bytes(3, 'big') + (10).to_bytes(2, 'big'))

  def _write_register(self, addr: int, value: int):
    payload = bytes([value]) + bytes(15)
    self._write(bytes([OUT_WRITE, 0x04]) + addr.to_bytes(3, 'big') + bytes([1]) + payload)

  def _enable_motionplus(self):
    self._mp_tries += 1
    self._write_register(*MOTIONPLUS_INIT)
    self._write_register(*MOTIONPLUS_ENABLE)

  def set_leds(self, leds: int, rumble: bool = False):
    self._write(bytes([OUT_LEDS, ((leds & 0xF) << 4) | int(rumble)]))

  # --- input ---
  def handle_report(self, data: bytes, now: float) -> bool:
    if not data:
      return False
    rid, body = data[0], data[1:]
    st = self.state
    if rid == IN_STATUS and len(body) >= 3:
      extension = bool(body[2] & 0x02)
      st.buttons = ((body[0] << 8) | body[1]) & BUTTON_MASK
      if extension and self.want_motionplus and not st.motionplus and self._mp_tries < 3:
        self._enable_motionplus()
      self._mode = IN_CORE_ACCEL_EXT16 if extension else IN_CORE_ACCEL
      if not extension:
        st.motionplus, st.gyro = False, None
      self._set_mode()  # a status report always ends continuous reporting
      return True
    if rid == IN_READ and len(body) >= 5:
      size = (body[2] >> 4) + 1
      err = body[2] & 0x0F
      offset = (body[3] << 8) | body[4]
      if err == 0 and offset == CALIB_ADDR:
        cal = AccelCalibration.parse(body[5:5 + size])
        if cal is not None:
          st.calibration = cal
      return True
    if rid in (IN_CORE_ACCEL, IN_CORE_ACCEL_EXT16) and len(body) >= 5:
      st.buttons, raw = decode_core_accel(body)
      st.accel = st.calibration.to_g(raw)
      st.accel_t = now
      st.connected = True
      if rid == IN_CORE_ACCEL_EXT16 and len(body) >= 11:
        gyro = decode_motionplus(body[5:11])
        st.gyro = gyro
        st.motionplus = gyro is not None
      self.last_report = now
      return True
    return rid == IN_ACK

  def _read_reports(self, timeout: float) -> list[bytes] | None:
    """Pending input reports; None when the device is gone."""
    try:
      readable, _, _ = select.select([self.fd], [], [], timeout)
    except OSError:
      return None
    out = []
    if readable:
      while True:
        try:
          data = os.read(self.fd, READ_SIZE)
        except BlockingIOError:
          break
        except OSError:
          return None  # disconnected / powered off
        if not data:
          break
        out.append(data)
    return out

  def poll(self, timeout: float = 0.02) -> bool:
    """Read pending reports. Returns True if an accel sample arrived."""
    if not self.is_open:
      return False
    reports = self._read_reports(timeout)
    if reports is None:
      self.close()
      return False
    got = False
    for data in reports:
      now = time.monotonic()
      if self.handle_report(data, now) and data[0] in (IN_CORE_ACCEL, IN_CORE_ACCEL_EXT16):
        got = True
    now = time.monotonic()
    if not self.state.calibration.from_eeprom and now - self._calib_requested > 1.0:
      self._request_calibration()
    if now - self.last_report > STALE_TIMEOUT:
      self.state.connected = False
      if now - self.last_report > 1.0:
        self._set_mode()  # it may have dropped continuous mode; ask again
        self.last_report = now - STALE_TIMEOUT
    return got


class HidapiWiimoteReader(WiimoteReader):
  """Same reader over hidapi (`pip install hidapi`), for a desktop (Windows/macOS) with the remote paired there."""
  def __init__(self, want_motionplus: bool = True):
    super().__init__(want_motionplus)
    self.dev = None

  @property
  def is_open(self) -> bool:
    return self.dev is not None

  def close(self):
    if self.dev is not None:
      try:
        self.dev.close()
      except OSError:
        pass
    self.dev = None
    self.state = WiimoteState()

  def open(self) -> bool:
    import hid
    if self.dev is not None:
      return True
    for info in hid.enumerate(NINTENDO_VID):
      if info['product_id'] not in WIIMOTE_PIDS:
        continue
      dev = hid.device()
      try:
        dev.open_path(info['path'])
      except OSError:
        continue
      dev.set_nonblocking(True)
      self.dev, self.path = dev, info['path'].decode(errors='replace')
      self.address = (info.get('serial_number') or '').replace('-', ':').upper()
      self._start()
      return True
    return False

  def _write(self, report: bytes) -> bool:
    if self.dev is None:
      return False
    try:
      return self.dev.write(list(report)) > 0
    except OSError:
      return False

  def _read_reports(self, timeout: float) -> list[bytes] | None:
    out = []
    deadline = time.monotonic() + timeout
    try:
      while True:
        data = self.dev.read(READ_SIZE)
        if data:
          out.append(bytes(data))
        elif out or time.monotonic() >= deadline:
          return out
        else:
          time.sleep(0.002)
    except OSError:
      return None


def open_reader(want_motionplus: bool = True) -> WiimoteReader | None:
  """hidraw on Linux (the comma), hidapi elsewhere."""
  linux = os.name == 'posix' and Path('/sys/class/hidraw').exists()
  reader = WiimoteReader(want_motionplus) if linux else HidapiWiimoteReader(want_motionplus)
  return reader if reader.open() else None


def main():
  import argparse
  ap = argparse.ArgumentParser()
  ap.add_argument('--deg', action='store_true', help='steering angle as moted computes it (car parked level); + cycles the rake')
  args = ap.parse_args()
  reader = open_reader()
  if reader is None:
    raise SystemExit('No Wii Remote found (paired and connected? press 1+2 to wake it)')
  print(f'Wii Remote {reader.address or "(no address)"} at {reader.path}')
  if args.deg:
    deg_view(reader)
  last = 0.
  while True:
    reader.poll(0.02)
    if time.monotonic() - last > 0.1:
      last = time.monotonic()
      s = reader.state
      gyro = 'none' if s.gyro is None else ' '.join(f'{g:7.1f}' for g in s.gyro)
      print(f'conn={int(s.connected)} buttons={s.buttons:04x} accel=' + ' '.join(f'{a:+.3f}' for a in s.accel) +
            f' cal={"eeprom" if s.calibration.from_eeprom else "default"} gyro(dps)={gyro}', flush=True)


def deg_view(reader: WiimoteReader):
  import numpy as np
  from openpilot.starpilot.mote.calibrate import DEVICE_FILE, y_bias_for
  from openpilot.starpilot.mote.orientation import MoteOrientation
  from openpilot.starpilot.mote.rake import RUMBLE_OK_S, RakeControl
  from openpilot.starpilot.mote.servo import wheel_target
  path = DEVICE_FILE if DEVICE_FILE.parent.exists() else Path('mote_calibration.json')
  rake = RakeControl(reader.address, path)
  orient = MoteOrientation(y_bias_g=y_bias_for(reader.address, path), rake_deg=rake.preset_deg,
                           dynamic_rake=rake.dynamic)
  level = np.array([0., 0., 1.])
  print(f'rake {"dynamic" if rake.dynamic else rake.preset_deg} (+ cycles 0 / 45 / dynamic), calibration {path}')
  last = t_prev = time.monotonic()
  rumble_until, leds = 0., None
  while True:
    got = reader.poll(0.02)
    now = time.monotonic()
    if got and reader.state.connected:
      orient.update(np.asarray(reader.state.accel, float), level * 9.81, min(max(now - t_prev, 1e-4), 0.05), reader.state.gyro)
      t_prev = now
      if rake.update(reader.state.buttons, False):
        orient.set_rake(rake.preset_deg, rake.dynamic)
        rumble_until = now + RUMBLE_OK_S
        print(f'*** rake {"dynamic" if rake.dynamic else rake.preset_deg}', flush=True)
    out = (rake.leds(False), now < rumble_until)
    if out != leds:
      reader.set_leds(*out)
      leds = out
    if now - last > 0.1:
      last = now
      a = orient.angle
      bar = ('#' * int(abs(a) / 5)).rjust(18) if a > 0 else ''.rjust(18)
      bar += '|' + ('#' * int(abs(a) / 5) if a < 0 else '')
      state = f'rake {orient.rake_deg:4.1f}' + (' dynamic' if rake.dynamic else '')
      print(f'{a:+7.1f} deg  wheel@0m/s {wheel_target(a, 0.):+6.0f}  {state}  {bar}', flush=True)


if __name__ == '__main__':
  main()
