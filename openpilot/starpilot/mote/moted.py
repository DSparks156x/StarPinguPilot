#!/usr/bin/env python3
"""StarPinguPilot: moted reads a Wii Remote and publishes its car-compensated steering angle on testJoystick.

  axes    [0, remote_deg / 90, remote_deg, accel_only_deg, rake_deg]
  buttons [connected, motionplus, gyro_trusted, A, B, home, rake_dynamic]

controlsd (starpilot/mote/steering.py) owns arming and steering. moted rumbles on arm / disarm, lights LED 4 while
armed, and runs the rake button (+ cycles 0 / 45 / dynamic; rake.py) with LEDs 1-3 showing the rake.
There is no zeroing: level is measured against the car (orientation.py), and the remote's own accelerometer
error comes from a one-time table calibration (calibrate.py, /data/starpilot/mote_calibration.json).
"""
import time

import numpy as np

from openpilot.cereal import messaging
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.starpilot.mote.calibrate import y_bias_for
from openpilot.starpilot.mote.orientation import MoteOrientation, car_specific_force
from openpilot.starpilot.mote.rake import RUMBLE_OK_S, RakeControl
from openpilot.starpilot.mote.wiimote import BTN_A, BTN_B, BTN_HOME, WiimoteReader

RESCAN_S = 2.0
RUMBLE_S = 0.25


class Moted:
  def __init__(self):
    self.reader = WiimoteReader()
    self.orientation = MoteOrientation()
    self.rake = RakeControl(path=None)
    self.sm = messaging.SubMaster(['accelerometer', 'extrinsicsCalibration', 'starpilotLateralState'],
                                  ignore_alive=['starpilotLateralState'], ignore_valid=['starpilotLateralState'])
    self.pm = messaging.PubMaster(['testJoystick'])
    self.calib_from_device = np.eye(3)
    self.car_f = np.array([0., 0., 9.81])
    self.last_scan = 0.
    self.last_sample_t = 0.
    self.armed = False
    self.steering = False
    self.arm_count = None
    self.rumble_until = 0.
    self.leds = 0

  def _update_car(self):
    self.sm.update(0)
    if self.sm.updated['extrinsicsCalibration'] and len(self.sm['extrinsicsCalibration'].rpyCalib) == 3:
      self.calib_from_device = rot_from_euler(np.array(self.sm['extrinsicsCalibration'].rpyCalib)).T
    if self.sm.updated['accelerometer'] and self.sm['accelerometer'].which() == 'acceleration':
      v = list(self.sm['accelerometer'].acceleration.v)
      if len(v) == 3:
        self.car_f = car_specific_force(v, self.calib_from_device)
    if self.sm.seen['starpilotLateralState']:
      mote = self.sm['starpilotLateralState'].mote
      if self.arm_count is not None and mote.armCount != self.arm_count:
        self.rumble_until = time.monotonic() + RUMBLE_S
      self.arm_count = mote.armCount
      self.armed, self.steering = mote.armed, mote.steering

  def _feedback(self):
    leds = self.rake.leds(self.armed)
    rumble = time.monotonic() < self.rumble_until
    if (leds, rumble) != self.leds:
      self.reader.set_leds(leds, rumble)
      self.leds = (leds, rumble)

  def _publish(self, connected: bool):
    st = self.reader.state
    o = self.orientation
    msg = messaging.new_message('testJoystick')
    msg.valid = True
    deg = float(o.angle) if connected else 0.
    msg.testJoystick.axes = [0., deg / 90., deg, float(o.acc_angle) if connected else 0., float(o.rake_deg)]
    msg.testJoystick.buttons = [connected, st.motionplus, o.gyro_scale.trusted,
                                st.pressed(BTN_A), st.pressed(BTN_B), st.pressed(BTN_HOME), self.rake.dynamic]
    self.pm.send('testJoystick', msg)

  def step(self):
    self._update_car()
    now = time.monotonic()
    if not self.reader.is_open:
      if now - self.last_scan > RESCAN_S:
        self.last_scan = now
        if self.reader.open():
          bias = y_bias_for(self.reader.address)
          self.rake = RakeControl(self.reader.address)
          cloudlog.info(f'moted: Wii Remote {self.reader.address} at {self.reader.path}, y bias {bias:+.4f} g, ' +
                        f'rake {"dynamic" if self.rake.dynamic else self.rake.preset_deg}')
          self.orientation = MoteOrientation(y_bias_g=bias, rake_deg=self.rake.preset_deg, dynamic_rake=self.rake.dynamic)
          self.leds = 0
      self._publish(False)
      time.sleep(0.1)
      return

    got = self.reader.poll(timeout=0.02)
    st = self.reader.state
    if not got:
      if not st.connected:
        self._publish(False)
      return

    dt = st.accel_t - self.last_sample_t if self.last_sample_t else 0.01
    self.last_sample_t = st.accel_t
    o = self.orientation
    o.update(st.accel, self.car_f, float(np.clip(dt, 0., 0.05)), st.gyro)
    if self.rake.update(st.buttons, self.steering):
      o.set_rake(self.rake.preset_deg, self.rake.dynamic)
      cloudlog.info(f'moted: rake {"dynamic" if self.rake.dynamic else self.rake.preset_deg}')
      self.rumble_until = now + RUMBLE_OK_S
    self._feedback()
    self._publish(st.connected)


def main():
  moted = Moted()
  rk = Ratekeeper(200, print_delay_threshold=None)  # the remote paces it (~100 Hz); this only caps a busy loop
  while True:
    moted.step()
    rk.keep_time()


if __name__ == '__main__':
  main()
