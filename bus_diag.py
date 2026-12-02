#!/usr/bin/env python3
"""
bus_diag.py — PCAN-Basic bus health probe for the genset simulator.

Separates the two things that raise "error counter reached the heavy/warning
limit":

  * receive side  -> bitrate / wiring / termination  (errors while only listening)
  * transmit side -> no ACK, i.e. no live node at this bitrate (errors on TX)

Talks to PCANBasic.dll directly so it can use listen-only mode, which the
python-can PCAN backend does not expose.

Usage:
    python bus_diag.py                       # probe 250k
    python bus_diag.py --bitrate 500K
    python bus_diag.py --scan                # try 1M/500K/250K/125K/50K
    python bus_diag.py --channel PCAN_USBBUS2
    python bus_diag.py --seconds 3
"""

from __future__ import annotations

import argparse
import ctypes
import sys
import time

# --------------------------------------------------------------------------- #
# PCAN-Basic constants (from PCANBasic.h)
# --------------------------------------------------------------------------- #
HANDLES = {
    "PCAN_USBBUS1": 0x51,
    "PCAN_USBBUS2": 0x52,
    "PCAN_USBBUS3": 0x53,
    "PCAN_USBBUS4": 0x54,
}
BAUDS = {
    "1M": 0x0014,
    "800K": 0x0016,
    "500K": 0x001C,
    "250K": 0x011C,
    "125K": 0x031C,
    "100K": 0x432F,
    "50K": 0x472F,
}
PCAN_MESSAGE_EXTENDED = 0x02
PCAN_LISTEN_ONLY = 0x08          # TPCANParameter — verify against your PCANBasic.h


class TPCANMsg(ctypes.Structure):
    _fields_ = [
        ("ID", ctypes.c_uint32),
        ("MSGTYPE", ctypes.c_uint8),
        ("LEN", ctypes.c_uint8),
        ("DATA", ctypes.c_uint8 * 8),
    ]


class TPCANTimestamp(ctypes.Structure):
    _fields_ = [
        ("millis", ctypes.c_uint32),
        ("millis_overflow", ctypes.c_uint16),
        ("micros", ctypes.c_uint16),
    ]


def load_dll():
    for name in ("PCANBasic.dll", "PCANBasic_x64.dll"):
        try:
            return ctypes.WinDLL(name)
        except OSError:
            continue
    sys.exit("PCANBasic.dll not found. Install PEAK PCAN-Basic, or copy the DLL "
             "next to this script.")


def bind(p):
    p.CAN_Initialize.argtypes = [ctypes.c_uint16, ctypes.c_uint16, ctypes.c_uint8,
                                 ctypes.c_uint32, ctypes.c_uint16]
    p.CAN_Initialize.restype = ctypes.c_uint32
    p.CAN_Uninitialize.argtypes = [ctypes.c_uint16]
    p.CAN_Uninitialize.restype = ctypes.c_uint32
    p.CAN_GetStatus.argtypes = [ctypes.c_uint16, ctypes.POINTER(ctypes.c_uint32)]
    p.CAN_GetStatus.restype = ctypes.c_uint32
    p.CAN_GetErrorText.argtypes = [ctypes.c_uint32, ctypes.c_uint16,
                                   ctypes.POINTER(ctypes.c_char)]
    p.CAN_GetErrorText.restype = ctypes.c_uint32
    p.CAN_SetValue.argtypes = [ctypes.c_uint16, ctypes.c_uint8, ctypes.c_void_p,
                               ctypes.c_uint32]
    p.CAN_SetValue.restype = ctypes.c_uint32
    p.CAN_Write.argtypes = [ctypes.c_uint16, ctypes.POINTER(TPCANMsg)]
    p.CAN_Write.restype = ctypes.c_uint32
    p.CAN_Read.argtypes = [ctypes.c_uint16, ctypes.POINTER(TPCANMsg),
                           ctypes.POINTER(TPCANTimestamp)]
    p.CAN_Read.restype = ctypes.c_uint32


def err_text(p, code: int) -> str:
    buf = ctypes.create_string_buffer(256)
    p.CAN_GetErrorText(code, 0, buf)
    return buf.value.decode("ascii", "replace")


def get_status(p, handle: int) -> int:
    st = ctypes.c_uint32(0)
    p.CAN_GetStatus(handle, ctypes.byref(st))
    return st.value


def count_frames(p, handle: int, seconds: float):
    msg = TPCANMsg()
    ts = TPCANTimestamp()
    n = 0
    ids: set[int] = set()
    first: list[tuple[int, str]] = []
    end = time.time() + seconds
    while time.time() < end:
        r = p.CAN_Read(handle, ctypes.byref(msg), ctypes.byref(ts))
        if r != 0:                       # PCAN_ERROR_QRCVEMPTY when nothing queued
            time.sleep(0.005)
            continue
        n += 1
        ids.add(msg.ID)
        if len(first) < 8:
            first.append((msg.ID, bytes(msg.DATA[:msg.LEN]).hex(" ").upper()))
    return n, ids, first


def send_eec1(p, handle: int) -> int:
    msg = TPCANMsg()
    msg.ID = 0x0CF00400                  # EEC1, 1500 rpm
    msg.MSGTYPE = PCAN_MESSAGE_EXTENDED
    msg.LEN = 8
    for i, b in enumerate((0x00, 0x00, 0x00, 0x00, 0xE4, 0x2E, 0x00, 0x00)):
        msg.DATA[i] = b
    return p.CAN_Write(handle, ctypes.byref(msg))


def probe(p, handle: int, baud_name: str, seconds: float, do_tx: bool) -> None:
    baud = BAUDS[baud_name]
    r = p.CAN_Initialize(handle, baud, 0, 0, 0)
    if r != 0:
        print(f"  {baud_name:5s}  OPEN FAILED  0x{r:08X}  {err_text(p, r)}")
        return

    # ---- receive-only pass (listen-only so we do not drive error frames) ----
    v = ctypes.c_uint32(1)
    lo_rc = p.CAN_SetValue(handle, PCAN_LISTEN_ONLY, ctypes.byref(v), 4)
    n, ids, first = count_frames(p, handle, seconds)
    st_rx = get_status(p, handle)
    print(f"  {baud_name:5s}  listen-only {seconds:.1f}s: {n} frames, {len(ids)} ids"
          + ("" if lo_rc == 0 else "  [listen-only not settable, ran normal]"))
    for cid, d in first:
        print(f"         0x{cid:08X}  {d}")
    if st_rx:
        print(f"         RX status 0x{st_rx:08X}  {err_text(p, st_rx)}")
    p.CAN_Uninitialize(handle)

    if not do_tx:
        return

    # ---- transmit pass (normal mode: needs a live node to ACK) ----
    r = p.CAN_Initialize(handle, baud, 0, 0, 0)
    if r != 0:
        print(f"  {baud_name:5s}  reopen failed 0x{r:08X}  {err_text(p, r)}")
        return
    _ = get_status(p, handle)            # clear latched flags
    rc = send_eec1(p, handle)
    time.sleep(0.20)
    st_tx = get_status(p, handle)
    p.CAN_Uninitialize(handle)

    print(f"  {baud_name:5s}  TX test: write=0x{rc:08X}  status=0x{st_tx:08X}", end="")
    if st_tx == 0:
        print("  -> ACK ok, a live node is acknowledging")
    else:
        print(f"  -> {err_text(p, st_tx)}")


def main() -> None:
    ap = argparse.ArgumentParser(description="PCAN bus health probe")
    ap.add_argument("--channel", default="PCAN_USBBUS1", choices=list(HANDLES))
    ap.add_argument("--bitrate", default="250K", choices=list(BAUDS))
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--scan", action="store_true",
                    help="probe 1M/500K/250K/125K/50K, listen-only")
    args = ap.parse_args()

    p = load_dll()
    bind(p)
    handle = HANDLES[args.channel]

    print(f"PCAN bus probe on {args.channel} (0x{handle:02X})")
    print("interpretation:")
    print("  RX status error while listening  -> bitrate / wiring / termination")
    print("  RX clean, TX status error        -> no ACK (no live node at this rate)")
    print("  TX status 0                      -> bus healthy\n")

    if args.scan:
        for name in ("1M", "500K", "250K", "125K", "50K"):
            probe(p, handle, name, args.seconds, do_tx=False)
        print("\nwhichever rate showed frames is the controller's actual bitrate.")
        return

    probe(p, handle, args.bitrate, args.seconds, do_tx=True)


if __name__ == "__main__":
    main()
