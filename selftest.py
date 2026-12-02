#!/usr/bin/env python3
"""selftest.py — verify J1939 identifiers and signal round-trips. No hardware."""
from __future__ import annotations

import j1939 as j
from engine import EngineConfig, EngineModel, State

EXPECTED = {
    "EEC1": (j.PGN_EEC1, 3, 0x0CF00400),
    "EEC2": (j.PGN_EEC2, 3, 0x0CF00300),
    "EEC3": (j.PGN_EEC3, 3, 0x0CFEDF00),
    "ET1": (j.PGN_ET1, 3, 0x0CFEEE00),
    "EFL/P1": (j.PGN_EFL_P1, 3, 0x0CFEEF00),
    "LFE": (j.PGN_LFE, 3, 0x0CFEF200),
    "AMB": (j.PGN_AMB, 6, 0x18FEF500),
    "DD": (j.PGN_DD, 6, 0x18FEFC00),
    "VES": (j.PGN_VES, 6, 0x18FEF700),
    "DM1": (j.PGN_DM1, 6, 0x18FECA00),
    "Request": (j.PGN_REQUEST, 6, 0x18EAFF00),
}

fail = 0
for name, (pgn, prio, want) in EXPECTED.items():
    got = j.pack_id(prio, pgn, j.SA_ENGINE)
    ok = got == want
    fail += 0 if ok else 1
    print(f"{'ok ' if ok else 'BAD'} {name:8s} pgn={pgn:6d} id=0x{got:08X} want=0x{want:08X}")

# round-trip
for name, (pgn, prio, _want) in EXPECTED.items():
    cid = j.pack_id(prio, pgn, j.SA_ENGINE)
    pr, pg, sa, _da = j.unpack_id(cid)
    ok = (pr, pg, sa) == (prio, pgn, j.SA_ENGINE)
    fail += 0 if ok else 1
    if not ok:
        print(f"BAD round-trip {name}: {(pr, pg, sa)}")

# EEC1 encode -> decode
data = j.build_eec1(1500.0, 60.0, 62.0, 0, 0, 9)
rpm = ((data[5] << 8) | data[4]) * 0.125
print(f"\nEEC1 rpm field -> {rpm:.0f} (want 1500)  {'ok' if abs(rpm - 1500) < 0.2 else 'BAD'}")
fail += 0 if abs(rpm - 1500) < 0.2 else 1

# ET1 coolant round trip
et1 = j.build_et1(82.0, 30.0, 96.0, 90.0, 35.0, 400.0)
cool = et1[0] - 40
print(f"ET1 coolant -> {cool:.0f}C (want 82)  {'ok' if cool == 82 else 'BAD'}")
fail += 0 if cool == 82 else 1

# EEC3 desired operating speed (SPN 519, 16-bit)
eec3 = j.build_eec3(10.0, 1500.0)
ds = int.from_bytes(eec3[1:3], "little") * 0.125
print(f"EEC3 desired -> {ds:.0f} rpm (want 1500)  {'ok' if abs(ds - 1500) < 0.2 else 'BAD'}")
fail += 0 if abs(ds - 1500) < 0.2 else 1

# AMB ambient air temperature (SPN 171, 16-bit)
amb = j.build_amb(25.0, 30.0, 320.0)
a = int.from_bytes(amb[0:2], "little") * 0.03125 - 273.0
print(f"AMB ambient -> {a:.1f}C (want 25)  {'ok' if abs(a - 25) < 0.1 else 'BAD'}")
fail += 0 if abs(a - 25) < 0.1 else 1

# VES battery potential (SPN 168, 16-bit, 0.05 V/bit)
ves = j.build_ves(27.6)
bv = int.from_bytes(ves[0:2], "little") * 0.05
print(f"VES battery -> {bv:.2f}V (want 27.60)  {'ok' if abs(bv - 27.6) < 0.06 else 'BAD'}")
fail += 0 if abs(bv - 27.6) < 0.06 else 1

# DM1 no fault
dm1 = j.build_dm1(0x00, [])
print(f"DM1 no-fault bytes -> {dm1.hex(' ').upper()}")

# engine trajectory
cfg = EngineConfig()
m = EngineModel(cfg)
m.start()
traj = []
for i in range(4000):           # 40 s at 10 ms
    m.update(0.01)
    if i in (0, 50, 100, 200, 500, 1000, 2000, 3999):
        traj.append((i * 0.01, m.state.value, round(m.rpm), round(m.load_pct, 1)))

print("\nengine trajectory (t, state, rpm, load):")
for row in traj:
    print("  ", row)

m.set_load(80)
for _ in range(3000):
    m.update(0.01)
print(f"\nafter load 80 for 30s: state={m.state.value} rpm={m.rpm:.0f} load={m.load_pct:.1f} "
      f"coolant={m.coolant_c:.1f} oilP={m.oil_press_kpa():.0f} fuel={m.fuel_rate_lph():.1f}")
fail += 0 if m.state == State.RUN and abs(m.rpm - cfg.rated_rpm) < 5 else 1

m.stop()
for _ in range(4000):
    m.update(0.01)
print(f"after stop 40s: state={m.state.value} rpm={m.rpm:.0f}")
fail += 0 if m.state == State.OFF and m.rpm == 0 else 1

print("\nRESULT:", "PASS" if fail == 0 else f"{fail} FAILURES")
raise SystemExit(1 if fail else 0)
