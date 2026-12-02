#!/usr/bin/env python3
"""
sniff.py — who is actually on this bus, and what are they saying.

`main.py --mode monitor` prints one line per frame, which is unreadable at
250 kbit/s. This aggregates instead: one row per CAN ID with the PGN, the
source address, the observed period, the last payload and a decode.

Use it before blaming the simulator. If the controller already has an engine
ECU on the wire, the answer to "why does the panel say Bad Data" is in that
ECU's payloads, not in your wiring.

A J1939 signal whose raw value is all ones (0xFF / 0xFFFF / 0xFFFFFFFF) means
"not available" — the controller shows that as Bad Data. This tool says so
explicitly instead of printing 8191 rpm.

Usage
-----
    python sniff.py                     # 5 s at 250K
    python sniff.py --bitrate 500000 --seconds 10
    python sniff.py --ids               # also print every distinct payload
"""

from __future__ import annotations

import argparse
import time
from collections import defaultdict

try:
    import can
except ImportError:
    raise SystemExit("python-can not installed.  Run:  pip install python-can")

import j1939 as j

NAMES = {
    j.PGN_EEC1: "EEC1  engine speed/torque",
    j.PGN_EEC2: "EEC2  pedal/load",
    j.PGN_EEC3: "EEC3  friction/desired speed",
    j.PGN_ET1: "ET1   coolant/oil temp",
    j.PGN_EFL_P1: "EFL/P1 oil pressure/levels",
    j.PGN_LFE: "LFE   fuel rate",
    j.PGN_AMB: "AMB   ambient conditions",
    j.PGN_DD: "DD    dash display",
    j.PGN_VES: "VES   battery voltage",
    j.PGN_DM1: "DM1   active DTCs",
    j.PGN_REQUEST: "REQ   request",
    j.PGN_ADDR_CLAIM: "ADDR  address claimed",
    j.PGN_VDS: "VDS   vehicle distance",
    0: "TSC1  torque/speed control",
    65253: "HOURS engine hours",
    65257: "LFC   fuel consumption",
    65242: "SOFT  software identification",
    65259: "CI    component identification",
    65260: "VI    vehicle identification",
}


def decode(pgn: int, data: bytes) -> str:
    """Decode with explicit not-available handling."""
    if pgn == j.PGN_EEC1 and len(data) >= 5:
        raw = int.from_bytes(data[3:5], "little")
        if raw >= 0xFFFE:
            return "engine speed = NOT AVAILABLE (0xFFFE)  <- panel shows Bad Data"
        return f"engine speed {raw * 0.125:.0f} rpm"
    if pgn == j.PGN_EEC2 and len(data) >= 3:
        return f"load {data[2]}%" if data[2] != 0xFF else "load = NOT AVAILABLE"
    if pgn == j.PGN_ET1 and len(data) >= 8:
        c = data[0]
        o = int.from_bytes(data[2:4], "little")
        return (f"coolant {'NA' if c == 0xFF else f'{c - 40}C'}  "
                f"oil {'NA' if o >= 0xFFFE else f'{o * 0.03125 - 273:.0f}C'}")
    if pgn == j.PGN_VES and len(data) >= 6:
        alt = int.from_bytes(data[2:4], "little") * 0.05
        batt = int.from_bytes(data[4:6], "little") * 0.05
        return f"alternator {alt:.1f} V  battery {batt:.1f} V"
    if pgn == j.PGN_DM1 and len(data) >= 2:
        return f"lamps 0x{data[0]:02X} flash 0x{data[1]:02X}"
    if pgn == j.PGN_TSC1 and len(data) >= 3:
        mode = data[0] & 0x03
        raw = int.from_bytes(data[1:3], "little")
        kind = {0: "torque", 1: "speed"}.get(mode, f"mode{mode}")
        val = "NA" if raw >= 0xFFFE else f"{raw * 0.125:.0f}"
        return f"TSC1 {kind} request -> {val}"
    if pgn == j.PGN_REQUEST and len(data) >= 3:
        req = int.from_bytes(data[0:3], "little")
        return f"request PGN {req} ({NAMES.get(req, 'unknown')})"
    if pgn == j.PGN_ADDR_CLAIM:
        name = int.from_bytes(data[:8], "little")
        return f"NAME 0x{name:016X}"
    return j.decode(pgn, data)


def main() -> None:
    ap = argparse.ArgumentParser(description="aggregate J1939 traffic by CAN ID")
    ap.add_argument("--interface", default="pcan")
    ap.add_argument("--channel", default="PCAN_USBBUS1")
    ap.add_argument("--bitrate", type=int, default=250000)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--ids", action="store_true", help="print every distinct payload")
    args = ap.parse_args()

    bus = can.Bus(interface=args.interface, channel=args.channel,
                  bitrate=args.bitrate)
    count: dict[int, int] = defaultdict(int)
    last: dict[int, bytes] = {}
    first_t: dict[int, float] = {}
    last_t: dict[int, float] = {}
    payloads: dict[int, set[bytes]] = defaultdict(set)

    print(f"sniffing {args.interface}:{args.channel} @ {args.bitrate} for "
          f"{args.seconds:.0f}s ...")
    t_end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < t_end:
            msg = bus.recv(timeout=0.1)
            if msg is None or not msg.is_extended_id:
                continue
            cid = msg.arbitration_id
            count[cid] += 1
            last[cid] = bytes(msg.data)
            last_t[cid] = time.monotonic()
            first_t.setdefault(cid, time.monotonic())
            payloads[cid].add(bytes(msg.data))
    finally:
        bus.shutdown()

    if not count:
        print("\nno frames. either wrong bitrate, or nothing is transmitting.")
        return

    print(f"\n{sum(count.values())} frames, {len(count)} distinct ids\n")
    print(f"{'CAN ID':>10}  {'PGN':>6}  {'SA':>4}  {'n':>5}  {'period':>8}  name")
    print("-" * 96)
    for cid, n in sorted(count.items(), key=lambda kv: -kv[1]):
        _pr, pgn, sa, _da = j.unpack_id(cid)
        span = last_t[cid] - first_t[cid]
        period = f"{span / max(1, n - 1) * 1000:.0f} ms" if n > 2 else "-"
        name = NAMES.get(pgn, "proprietary" if pgn >= 0xFD00 else "unknown")
        print(f"0x{cid:08X}  {pgn:6d}  0x{sa:02X}  {n:5d}  {period:>8}  {name}")
        print(f"{'':>10}  {last[cid].hex(' ').upper():<26}  {decode(pgn, last[cid])}")
        if args.ids and len(payloads[cid]) > 1:
            for p in list(payloads[cid])[:6]:
                print(f"{'':>12}  variant {p.hex(' ').upper()}")

    print("\nsource addresses seen:",
          ", ".join(f"0x{sa:02X}" for sa in sorted({j.unpack_id(c)[2] for c in count})))


if __name__ == "__main__":
    main()
