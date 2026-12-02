#!/usr/bin/env python3
"""integration_test.py — TX/RX through python-can's virtual bus. No hardware."""
from __future__ import annotations

import argparse
import time

import can

import j1939 as j
import main as app
from engine import EngineConfig, EngineModel

tx = can.Bus(interface="virtual", channel="vcan0")
rx = can.Bus(interface="virtual", channel="vcan0")

model = EngineModel(EngineConfig())
model.force_run(load_pct=55.0)

sent = {}
for pgn in (j.PGN_EEC1, j.PGN_EEC2, j.PGN_ET1, j.PGN_DM1):
    fr = app.build_frame(pgn, model, j.SA_ENGINE)
    msg = can.Message(arbitration_id=fr.can_id(), data=fr.data, is_extended_id=True)
    tx.send(msg)
    sent[pgn] = fr.data

seen = {}
deadline = time.time() + 1.0
while time.time() < deadline:
    m = rx.recv(timeout=0.1)
    if m is None:
        break
    _pr, pg, _sa, _da = j.unpack_id(m.arbitration_id)
    seen[pg] = m.data

fail = 0
print(f"sent {len(sent)} frames, received {len(seen)} distinct PGNs")

for pgn, data in seen.items():
    print(f"  pgn={pgn:6d} {data.hex(' ').upper()}  {j.decode(pgn, data)}")

if j.PGN_EEC1 in seen:
    d = seen[j.PGN_EEC1]
    rpm = int.from_bytes(d[3:5], "little") * 0.125
    ok = abs(rpm - 1500) < 5
    fail += 0 if ok else 1
    print(f"EEC1 rpm on wire -> {rpm:.0f}  {'ok' if ok else 'BAD'}")
else:
    fail += 1
    print("EEC1 missing")

if j.PGN_EEC2 in seen:
    load = seen[j.PGN_EEC2][2]
    ok = abs(load - 55) <= 2
    fail += 0 if ok else 1
    print(f"EEC2 load on wire -> {load}%  {'ok' if ok else 'BAD'}")
else:
    fail += 1
    print("EEC2 missing")

# TSC1 governor command from the wire: SPN 898 in bytes 2-3
class _RxLink:
    def __init__(self, bus):
        self.bus = bus

gov = EngineModel(EngineConfig())
tsc = j.J1939Frame(3, j.PGN_TSC1, 0x27, j.build_tsc1(1200.0))
tx.send(can.Message(arbitration_id=tsc.can_id(), data=tsc.data, is_extended_id=True))
time.sleep(0.05)
app.handle_rx(_RxLink(rx), gov, j.SA_ENGINE, argparse.Namespace(verbose=False), None)
ok = abs(gov.governor_rpm - 1200) < 0.2
fail += 0 if ok else 1
print(f"TSC1 1200 rpm on wire -> governor {gov.governor_rpm:.1f}  {'ok' if ok else 'BAD'}")
tx.shutdown()
rx.shutdown()
print("RESULT:", "PASS" if fail == 0 else f"{fail} FAILURES")
raise SystemExit(1 if fail else 0)
