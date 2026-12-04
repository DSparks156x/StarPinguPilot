#!/usr/bin/env python3
"""StarPinguPilot: pair a Wii Remote with Windows (no PIN box can type its PIN).

A Wii Remote's PIN is six raw bytes: the host's Bluetooth address, byte-reversed, when you press the red SYNC button
(a lasting pairing; the remote reconnects to this host on any button), or the remote's own address when you hold 1+2
(temporary). Windows' Add device dialog can't enter that, so this does what Dolphin's "Pair Up" does through the
Bluetooth API (bthprops.cpl): inquiry, BluetoothAuthenticateDevice with the raw PIN, then enable its HID service.

  python openpilot/starpilot/mote/pair_windows.py            # press SYNC (under the battery cover) first
  python openpilot/starpilot/mote/pair_windows.py --one-two  # or hold 1+2 (not remembered)
"""
import argparse
import ctypes
import sys
import time
from ctypes import wintypes

NAMES = ('Nintendo RVL-CNT-01', 'Nintendo RVL-CNT-01-TR', 'Nintendo RVL-CNT-01-UC')
ERROR_SUCCESS = 0
BLUETOOTH_SERVICE_ENABLE = 1
BLUETOOTH_MAX_NAME_SIZE = 248


class GUID(ctypes.Structure):
  _fields_ = [('Data1', wintypes.DWORD), ('Data2', wintypes.WORD), ('Data3', wintypes.WORD), ('Data4', ctypes.c_ubyte * 8)]


HID_SERVICE = GUID(0x00001124, 0x0000, 0x1000, (ctypes.c_ubyte * 8)(0x80, 0x00, 0x00, 0x80, 0x5F, 0x9B, 0x34, 0xFB))


class BLUETOOTH_ADDRESS(ctypes.Union):
  _fields_ = [('ullLong', ctypes.c_ulonglong), ('rgBytes', ctypes.c_ubyte * 6)]

  def __str__(self):
    return ':'.join(f'{b:02X}' for b in reversed(bytes(self.rgBytes)))


class SYSTEMTIME(ctypes.Structure):
  _fields_ = [(n, wintypes.WORD) for n in ('wYear', 'wMonth', 'wDayOfWeek', 'wDay', 'wHour', 'wMinute', 'wSecond',
                                           'wMilliseconds')]


class BLUETOOTH_FIND_RADIO_PARAMS(ctypes.Structure):
  _fields_ = [('dwSize', wintypes.DWORD)]


class BLUETOOTH_RADIO_INFO(ctypes.Structure):
  _fields_ = [('dwSize', wintypes.DWORD), ('address', BLUETOOTH_ADDRESS), ('szName', wintypes.WCHAR * BLUETOOTH_MAX_NAME_SIZE),
              ('ulClassofDevice', wintypes.ULONG), ('lmpSubversion', wintypes.USHORT), ('manufacturer', wintypes.USHORT)]


class BLUETOOTH_DEVICE_SEARCH_PARAMS(ctypes.Structure):
  _fields_ = [('dwSize', wintypes.DWORD), ('fReturnAuthenticated', wintypes.BOOL), ('fReturnRemembered', wintypes.BOOL),
              ('fReturnUnknown', wintypes.BOOL), ('fReturnConnected', wintypes.BOOL), ('fIssueInquiry', wintypes.BOOL),
              ('cTimeoutMultiplier', ctypes.c_ubyte), ('hRadio', wintypes.HANDLE)]


class BLUETOOTH_DEVICE_INFO(ctypes.Structure):
  _fields_ = [('dwSize', wintypes.DWORD), ('Address', BLUETOOTH_ADDRESS), ('ulClassofDevice', wintypes.ULONG),
              ('fConnected', wintypes.BOOL), ('fRemembered', wintypes.BOOL), ('fAuthenticated', wintypes.BOOL),
              ('stLastSeen', SYSTEMTIME), ('stLastUsed', SYSTEMTIME), ('szName', wintypes.WCHAR * BLUETOOTH_MAX_NAME_SIZE)]


def api():
  bt = ctypes.WinDLL('bthprops.cpl')
  bt.BluetoothFindFirstRadio.argtypes = [ctypes.POINTER(BLUETOOTH_FIND_RADIO_PARAMS), ctypes.POINTER(wintypes.HANDLE)]
  bt.BluetoothFindFirstRadio.restype = wintypes.HANDLE
  bt.BluetoothFindRadioClose.argtypes = [wintypes.HANDLE]
  bt.BluetoothGetRadioInfo.argtypes = [wintypes.HANDLE, ctypes.POINTER(BLUETOOTH_RADIO_INFO)]
  bt.BluetoothGetRadioInfo.restype = wintypes.DWORD
  bt.BluetoothFindFirstDevice.argtypes = [ctypes.POINTER(BLUETOOTH_DEVICE_SEARCH_PARAMS), ctypes.POINTER(BLUETOOTH_DEVICE_INFO)]
  bt.BluetoothFindFirstDevice.restype = wintypes.HANDLE
  bt.BluetoothFindNextDevice.argtypes = [wintypes.HANDLE, ctypes.POINTER(BLUETOOTH_DEVICE_INFO)]
  bt.BluetoothFindNextDevice.restype = wintypes.BOOL
  bt.BluetoothFindDeviceClose.argtypes = [wintypes.HANDLE]
  bt.BluetoothRemoveDevice.argtypes = [ctypes.POINTER(BLUETOOTH_ADDRESS)]
  bt.BluetoothRemoveDevice.restype = wintypes.DWORD
  bt.BluetoothAuthenticateDevice.argtypes = [wintypes.HWND, wintypes.HANDLE, ctypes.POINTER(BLUETOOTH_DEVICE_INFO),
                                             ctypes.c_void_p, wintypes.ULONG]
  bt.BluetoothAuthenticateDevice.restype = wintypes.DWORD
  bt.BluetoothSetServiceState.argtypes = [wintypes.HANDLE, ctypes.POINTER(BLUETOOTH_DEVICE_INFO), ctypes.POINTER(GUID), wintypes.DWORD]
  bt.BluetoothSetServiceState.restype = wintypes.DWORD
  return bt


def radio(bt):
  params = BLUETOOTH_FIND_RADIO_PARAMS(ctypes.sizeof(BLUETOOTH_FIND_RADIO_PARAMS))
  h = wintypes.HANDLE()
  find = bt.BluetoothFindFirstRadio(ctypes.byref(params), ctypes.byref(h))
  if not find:
    raise SystemExit('No Bluetooth radio found')
  bt.BluetoothFindRadioClose(find)
  info = BLUETOOTH_RADIO_INFO()
  info.dwSize = ctypes.sizeof(info)
  if bt.BluetoothGetRadioInfo(h, ctypes.byref(info)) != ERROR_SUCCESS:
    raise SystemExit('Could not read the radio address')
  return h, info


def devices(bt, h, inquiry: bool):
  sp = BLUETOOTH_DEVICE_SEARCH_PARAMS(ctypes.sizeof(BLUETOOTH_DEVICE_SEARCH_PARAMS), True, True, True, True, inquiry, 2, h)
  info = BLUETOOTH_DEVICE_INFO()
  info.dwSize = ctypes.sizeof(info)
  find = bt.BluetoothFindFirstDevice(ctypes.byref(sp), ctypes.byref(info))
  out = []
  if not find:
    return out
  while True:
    out.append(info)
    info = BLUETOOTH_DEVICE_INFO()
    info.dwSize = ctypes.sizeof(info)
    if not bt.BluetoothFindNextDevice(find, ctypes.byref(info)):
      break
  bt.BluetoothFindDeviceClose(find)
  return out


def raw_pin(address: BLUETOOTH_ADDRESS):
  """rgBytes is least significant byte first, i.e. the address reversed, which is the PIN: one byte per WCHAR.
  A real buffer, since an address byte can be 0."""
  buf = (wintypes.WCHAR * 6)()
  for i, b in enumerate(bytes(address.rgBytes)):
    buf[i] = chr(b)
  return buf


def main():
  if sys.platform != 'win32':
    raise SystemExit('Windows only; on the comma use bluetoothctl (BlueZ answers the PIN itself)')
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('--one-two', action='store_true', help='remote woken with 1+2 instead of SYNC (temporary pairing)')
  ap.add_argument('--seconds', type=float, default=40., help='how long to keep searching')
  args = ap.parse_args()

  bt = api()
  h, rinfo = radio(bt)
  print(f'radio {rinfo.szName} {rinfo.address}')
  print('Press the red SYNC button under the battery cover now' if not args.one_two else 'Hold 1+2 now')
  done = set()
  end = time.monotonic() + args.seconds
  while time.monotonic() < end:
    for d in devices(bt, h, inquiry=True):
      name, addr = d.szName, str(d.Address)
      if name not in NAMES or addr in done:
        continue
      state = f'connected={bool(d.fConnected)} remembered={bool(d.fRemembered)} authenticated={bool(d.fAuthenticated)}'
      print(f'found {name} {addr} {state}')
      if d.fRemembered and not d.fConnected:
        # a stale pairing (e.g. made with the wrong PIN) blocks a fresh one
        bt.BluetoothRemoveDevice(ctypes.byref(d.Address))
        print('  removed the stale pairing')
      pin = raw_pin(d.Address if args.one_two else rinfo.address)
      res = bt.BluetoothAuthenticateDevice(None, h, ctypes.byref(d), ctypes.cast(pin, ctypes.c_void_p), 6)
      print(f'  authenticate: {"ok" if res == ERROR_SUCCESS else f"error {res}"}')
      res = bt.BluetoothSetServiceState(h, ctypes.byref(d), ctypes.byref(HID_SERVICE), BLUETOOTH_SERVICE_ENABLE)
      print(f'  HID service: {"ok" if res == ERROR_SUCCESS else f"error {res}"}')
      done.add(addr)
    if done:
      print('done. The LEDs should stop blinking within a few seconds; then run the calibration.')
      return
  raise SystemExit('No Wii Remote seen. Press SYNC again (it searches ~20 s per press) and rerun.')


if __name__ == '__main__':
  main()
