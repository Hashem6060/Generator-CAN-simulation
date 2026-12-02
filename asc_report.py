#!/usr/bin/env python3
"""asc_report.py - aggregate a python-can ASC/LOG capture by (can id, direction).

Shows who transmitted what, at what period, with the last payload - RX and TX
separated, so the panel's own traffic is never confused with the simulator's.
"""
from __future__ import annotations

import argparse
import collections

import can

import j1939 as j

NAMES = {
    0: "TSC1", j.PGN_EEC1: "EEC1", j.PGN_EEC2: "EEC2", j.PGN_EEC3: "EEC3",
    j.PGN_ET1: "ET1", j.PGN_EFL_P1: "EFL/P1", j.PGN_LFE: "LFE",
    j.PGN_AMB: "AMB", j.PGN_DD: "DD", j.PGN_VES: "VES", j.PGN_DM1: "DM1",
    j.PGN_REQUEST: "REQ", j.PGN_ADDR_CLAIM: "ADDRCLAIM", 65227: "DM2",
    65253: "HOURS", 65242: "SOFTID", 65259: "COMPID", 65260: "VEHID",
    65257: "LFC", 65228: "DM3", 65235: "DM11",
}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--top", type=int, default=60)
    args = ap.parse_args()

    cnt: collections.Counter = collections.Counter()
    last: dict = {}
    first: dict = {}
    lasts: dict = {}
    n = 0
    for m in can.LogReader(args.file):
        n += 1
        key = (m.arbitration_id, bool(m.is_rx))
        cnt[key] += 1
        last[key] = bytes(m.data)
        first.setdefault(key, m.timestamp)
        lasts[key] = m.timestamp

    print(f"{n} messages, {len(cnt)} distinct id+direction\n")
    print(f"{'CAN ID':>10} {'dir':>3} {'n':>7} {'period':>8}  {'PGN':>6} {'SA':>4}  name")
    print("-" * 92)
    for key, c in sorted(cnt.items(), key=lambda kv: -kv[1])[: args.top]:
        cid, is_rx = key
        _, pgn, sa, _da = j.unpack_id(cid)
        span = lasts[key] - first[key]
        period = f"{span / max(1, c - 1) * 1000:.0f}ms" if c > 2 else "-"
        name = NAMES.get(pgn, "prop" if pgn >= 0xFD00 else "?")
        print(f"0x{cid:08X} {'RX' if is_rx else 'TX':>3} {c:7d} {period:>8}  "
              f"{pgn:6d} 0x{sa:02X}  {name}")
        print(f"{'':>10}   {'':>3} {'':>7} {'':>8}  {last[key].hex(' ').upper()}")

    print("\nsources: RX " + ", ".join(
        f"0x{j.unpack_id(c)[2]:02X}" for c, r in cnt if r) +
        "   TX " + ", ".join(f"0x{j.unpack_id(c)[2]:02X}" for c, r in cnt if not r))


if __name__ == "__main__":
    main()
