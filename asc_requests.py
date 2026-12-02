#!/usr/bin/env python3
"""asc_requests.py - every distinct Request (PGN 59904) in a capture, and
whether anyone answered it within 2 s.  The unanswered row is the fault."""
from __future__ import annotations

import argparse
import collections

import can

import j1939 as j


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    args = ap.parse_args()

    reqs: collections.Counter = collections.Counter()
    answered: dict = collections.Counter()
    t_req: dict = collections.defaultdict(list)

    msgs = []
    for m in can.LogReader(args.file):
        msgs.append(m)

    # index TX frames by (pgn, sa) with timestamps
    tx: dict = collections.defaultdict(list)
    for m in msgs:
        if not m.is_rx and m.is_extended_id:
            _p, pgn, sa, _d = j.unpack_id(m.arbitration_id)
            tx[(pgn, sa)].append(m.timestamp)

    for i, m in enumerate(msgs):
        if not (m.is_rx and m.is_extended_id):
            continue
        _p, pgn, sa, da = j.unpack_id(m.arbitration_id)
        if pgn != j.PGN_REQUEST or len(m.data) < 3:
            continue
        want = int.from_bytes(m.data[0:3], "little")
        reqs[(want, da, sa)] += 1
        t_req[want].append(m.timestamp)
        # did sa==da node answer with that pgn within 2 s?
        hits = [t for t in tx.get((want, da), []) if m.timestamp - 0.001 <= t <= m.timestamp + 2.0]
        if hits:
            answered[(want, da, sa)] += 1

    print(f"{'requested PGN':>13} {'DA':>4} {'from':>5} {'count':>7} {'answered':>9}")
    print("-" * 48)
    for (want, da, sa), n in sorted(reqs.items(), key=lambda kv: -kv[1]):
        a = answered[(want, da, sa)]
        flag = "" if a else "   <-- NEVER ANSWERED"
        print(f"{want:13d} 0x{da:02X} 0x{sa:02X} {n:7d} {a:9d}{flag}")

    print("\nperiod of the unanswered one:")
    for want, ts in t_req.items():
        if len(ts) > 2:
            span = ts[-1] - ts[0]
            print(f"  PGN {want}: {len(ts)} requests over {span:.1f}s "
                  f"= every {span / (len(ts) - 1) * 1000:.0f} ms")


if __name__ == "__main__":
    main()
