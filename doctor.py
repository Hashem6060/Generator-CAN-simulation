#!/usr/bin/env python3
"""
doctor.py — verify the PCAN stack is usable from Python.

Checks, in order:
  1. Python bitness (must match the PCANBasic.dll you installed)
  2. PCANBasic.dll is loadable
  3. python-can is installed
  4. the PCAN-USB channel opens at 250k

Run:  python doctor.py
"""

from __future__ import annotations

import ctypes
import platform
import sys

print("python       :", sys.version.split()[0], platform.architecture()[0])

ok = True

# ---- 1/2. PCANBasic.dll --------------------------------------------------- #
try:
    ctypes.WinDLL("PCANBasic.dll")
    print("PCANBasic.dll: loaded")
except OSError as exc:
    ok = False
    bits = platform.architecture()[0]
    target = "System32" if bits == "64bit" else "SysWOW64"
    print("PCANBasic.dll: NOT FOUND ->", exc)
    print(f"  copy the matching DLL to C:\\Windows\\{target}\\ "
          f"({'x64' if bits == '64bit' else 'Win32'}\\PCANBasic.dll),")
    print("  or drop it next to main.py. It must match your Python bitness.")

# ---- 3. python-can -------------------------------------------------------- #
try:
    import can
    print("python-can   :", can.__version__)
except ImportError:
    print("python-can   : missing ->  pip install python-can")
    sys.exit(1)

# ---- 4. channel ----------------------------------------------------------- #
try:
    bus = can.Bus(interface="pcan", channel="PCAN_USBBUS1", bitrate=250000)
    print("channel      : PCAN_USBBUS1 open @ 250k")
    bus.shutdown()
except Exception as exc:                       # noqa: BLE001 - report anything
    ok = False
    msg = str(exc)
    low = msg.lower()
    print("channel      : FAILED ->", msg)
    if "in use" in low or "occupied" in low:
        print("  -> close PCAN-View or anything else holding the channel")
    elif "initialize" in low or "not found" in low or "no device" in low:
        print("  -> driver missing: install the PCAN-USB driver, then reboot")
    else:
        print("  -> check the adapter is plugged in; Device Manager should list PCAN-USB")

print("RESULT:", "READY" if ok else "NOT READY")
sys.exit(0 if ok else 1)
