import os

import pytest

from openpilot.starpilot.mote.wiimote import (AccelCalibration, BTN_A, BTN_HOME, BTN_LEFT, IN_CORE_ACCEL, IN_CORE_ACCEL_EXT16,
                                              IN_READ, IN_STATUS, OUT_MODE, WiimoteReader, decode_core_accel, decode_motionplus)


def test_decode_core_accel_bits():
  # buttons: Left (byte1 bit0), A + Home (byte2); accel LSBs: X in byte1 bits 5-6, Y byte2 bit5, Z byte2 bit6
  b1 = 0x01 | (0b11 << 5)
  b2 = 0x08 | 0x80 | (1 << 5) | (1 << 6)
  buttons, (x, y, z) = decode_core_accel(bytes([b1, b2, 0x80, 0x81, 0x9A]))
  assert buttons == BTN_LEFT | BTN_A | BTN_HOME
  assert x == (0x80 << 2) | 3
  assert y == (0x81 << 2) | 2
  assert z == (0x9A << 2) | 2


def test_calibration_parse_and_scale():
  # zero 0x80 + low bits 1, one-g 0x9A + low bits 2, for all axes
  low0 = (1 << 4) | (1 << 2) | 1
  low1 = (2 << 4) | (2 << 2) | 2
  cal = AccelCalibration.parse(bytes([0x80, 0x80, 0x80, low0, 0x9A, 0x9A, 0x9A, low1, 0, 0]))
  assert cal is not None and cal.from_eeprom
  zero = (0x80 << 2) | 1
  one = (0x9A << 2) | 2
  assert cal.to_g((zero, one, zero + 2 * (one - zero))) == pytest.approx((0., 1., 2.))
  assert AccelCalibration.parse(bytes(10)) is None


def test_decode_motionplus():
  raw = 8192 + 200  # +10 deg/s in slow mode
  ext = bytes([raw & 0xFF, raw & 0xFF, 8192 & 0xFF, ((raw >> 8) << 2) | 0b11, ((raw >> 8) << 2) | 0b10, ((8192 >> 8) << 2) | 0b10])
  yaw, roll, pitch = decode_motionplus(ext)
  assert yaw == pytest.approx(10.)
  assert roll == pytest.approx(10.)
  assert pitch == pytest.approx(0.)
  assert decode_motionplus(ext[:5] + bytes([ext[5] & ~0x02])) is None  # pass-through extension data


@pytest.fixture
def reader():
  r, w = os.pipe()
  rd = WiimoteReader()
  rd.fd = w
  yield rd, r
  os.close(r)
  os.close(w)


def test_status_report_resends_mode(reader):
  rd, out = reader
  rd.want_motionplus = False
  assert rd.handle_report(bytes([IN_STATUS, 0, 0, 0x00, 0, 0, 0x50]), 1.0)
  sent = os.read(out, 64)
  assert sent == bytes([OUT_MODE, 0x04, IN_CORE_ACCEL])
  rd.handle_report(bytes([IN_STATUS, 0, 0, 0x02, 0, 0, 0x50]), 1.0)  # extension plugged
  assert os.read(out, 64)[-3:] == bytes([OUT_MODE, 0x04, IN_CORE_ACCEL_EXT16])


def test_accel_report_and_calibration_reply(reader):
  rd, _ = reader
  low0, low1 = 0, 0
  rd.handle_report(bytes([IN_READ, 0, 0, (10 - 1) << 4, 0x00, 0x16, 0x80, 0x80, 0x80, low0, 0x9A, 0x9A, 0x9A, low1, 0, 0]), 1.0)
  assert rd.state.calibration.from_eeprom
  assert rd.handle_report(bytes([IN_CORE_ACCEL, 0x00, 0x08, 0x80, 0x80, 0x9A]), 2.0)
  st = rd.state
  assert st.connected and st.pressed(BTN_A) and st.accel_t == 2.0
  assert st.accel == pytest.approx((0., 0., 1.), abs=0.01)
