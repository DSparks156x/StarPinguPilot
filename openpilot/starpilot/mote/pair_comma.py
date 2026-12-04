#!/usr/bin/env python3
"""StarPinguPilot: pair a Wii Remote with the comma (BlueZ).

StarPilot's own Bluetooth pairing can't do it: its PIN prompt takes printable text (the Wii PIN is six raw address
bytes), its "pair phone" window only admits phones, and outside that window it runs no agent, so nothing would trust
the remote or authorize its HID channel. BlueZ's built-in wiimote plugin answers the PIN itself (host address first,
then the remote's), so this needs no agent: it trusts the remote before pairing (HID is then authorized without
asking), pairs and connects. It holds StarPilot's adapter lock meanwhile, so it never overlaps a StarPilot pairing.

Press the red SYNC button under the battery cover (not 1+2): a SYNC pairing is remembered by the remote, so later any
button press reconnects it to the comma. Run over SSH, Bluetooth on:

  /usr/local/venv/bin/python3 -m openpilot.starpilot.mote.pair_comma
"""
from __future__ import annotations

import argparse
import fcntl
import time

from jeepney import DBusAddress, new_method_call
from jeepney.io.blocking import open_dbus_connection
from jeepney.low_level import HeaderFields, MessageType

from openpilot.starpilot.bluetooth.owner import ADMISSION_LOCK
from openpilot.starpilot.mote.wiimote import find_hidraw_paths

BLUEZ = 'org.bluez'
ADAPTER = 'org.bluez.Adapter1'
DEVICE = 'org.bluez.Device1'
NAMES = ('Nintendo RVL-CNT-01', 'Nintendo RVL-CNT-01-TR', 'Nintendo RVL-CNT-01-UC')


class BlueZError(RuntimeError):
  pass


class Bus:
  def __init__(self):
    self.conn = open_dbus_connection(bus='SYSTEM')

  def call(self, path, interface, method, signature=None, body=(), timeout=10.):
    msg = new_method_call(DBusAddress(path, bus_name=BLUEZ, interface=interface), method, signature, body)
    reply = self.conn.send_and_get_reply(msg, timeout=timeout)
    if reply.header.message_type == MessageType.error:
      raise BlueZError(f'{method}: {reply.header.fields.get(HeaderFields.error_name)} {reply.body}')
    return reply.body

  def objects(self) -> dict[str, dict[str, dict]]:
    raw = self.call('/', 'org.freedesktop.DBus.ObjectManager', 'GetManagedObjects')[0]
    return {path: {iface: {k: v[1] for k, v in props.items()} for iface, props in ifaces.items()} for path, ifaces in raw.items()}

  def set(self, path, interface, prop, signature, value):
    self.call(path, 'org.freedesktop.DBus.Properties', 'Set', 'ssv', (interface, prop, (signature, value)))


def find_remote(objects, address: str = '') -> tuple[str, dict] | None:
  for path, ifaces in objects.items():
    dev = ifaces.get(DEVICE)
    if dev is None:
      continue
    name = str(dev.get('Name') or dev.get('Alias') or '')
    if (address and str(dev.get('Address', '')).upper() == address.upper()) or (not address and name in NAMES):
      return path, dev
  return None


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('--seconds', type=float, default=40.)
  ap.add_argument('--address', default='', help='a specific remote')
  args = ap.parse_args()

  ADMISSION_LOCK.parent.mkdir(parents=True, exist_ok=True)
  lock = open(ADMISSION_LOCK, 'a+')  # held for the whole run
  try:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
  except OSError:
    raise SystemExit('StarPilot is using the Bluetooth adapter (scan or pairing open in the UI/Galaxy); close it and retry') from None

  bus = Bus()
  objects = bus.objects()
  adapter = next((p for p, i in objects.items() if ADAPTER in i), None)
  if adapter is None:
    raise SystemExit('No Bluetooth adapter (is Bluetooth on in Settings?)')
  if objects[adapter][ADAPTER].get('Powered') is not True:
    raise SystemExit('Bluetooth is off; turn it on in Settings (parked)')

  print('Press the red SYNC button under the battery cover now')
  found = None
  discovering = False
  try:
    bus.call(adapter, ADAPTER, 'StartDiscovery')
    discovering = True
    end = time.monotonic() + args.seconds
    while time.monotonic() < end and found is None:
      found = find_remote(bus.objects(), args.address)
      if found is None:
        time.sleep(0.5)
  except BlueZError as e:
    raise SystemExit(f'Discovery failed: {e}') from None
  finally:
    if discovering:
      try:
        bus.call(adapter, ADAPTER, 'StopDiscovery')
      except BlueZError:
        pass
  if found is None:
    raise SystemExit('No Wii Remote seen. Press SYNC again (it is visible ~20 s per press) and rerun.')

  path, dev = found
  print(f'found {dev.get("Name")} {dev.get("Address")} paired={dev.get("Paired")} connected={dev.get("Connected")}')
  bus.set(path, DEVICE, 'Trusted', 'b', True)
  if not dev.get('Paired'):
    try:
      bus.call(path, DEVICE, 'Pair', timeout=60.)
      print('paired')
    except BlueZError as e:
      hint = (' The remote may have gone back to sleep (press SYNC and retry quickly).'
              if 'AuthenticationFailed' in str(e) or 'AuthenticationCanceled' in str(e) else '')
      raise SystemExit(f'Pairing failed: {e}.{hint} If it keeps failing, bluetoothd may lack its wiimote plugin.') from None
  if not bus.objects().get(path, {}).get(DEVICE, {}).get('Connected'):
    try:
      bus.call(path, DEVICE, 'Connect', timeout=30.)
    except BlueZError as e:
      print(f'connect: {e} (press any button on the remote; a trusted remote connects by itself)')
  time.sleep(1.)
  paths = find_hidraw_paths()
  print(f'hidraw: {", ".join(paths) if paths else "none yet"}')
  print('done. Check it with: /usr/local/venv/bin/python3 -m openpilot.starpilot.mote.wiimote')


if __name__ == '__main__':
  main()
