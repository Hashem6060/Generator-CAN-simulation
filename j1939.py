"""
j1939.py — SAE J1939 identifier packing, PGN constants and J1939-71 signal
encoding for a generator (genset) engine ECU simulator.

References:
    SAE J1939-21  Data link layer (29-bit identifier, PGN, transport)
    SAE J1939-71  Vehicle application layer (EEC1/2/3, ET1, EFL/P1, LFE, AMB, DD)
    SAE J1939-73  Diagnostics (DM1)

All multi-byte J1939 signals are little-endian (Intel bit order).
"""

from __future__ import annotations

from dataclasses import dataclass

# --------------------------------------------------------------------------- #
# PGN constants (decimal, hex in comment)
# --------------------------------------------------------------------------- #
PGN_EEC1 = 61444        # 0xF004  Electronic Engine Controller 1  (rpm, torque)
PGN_EEC2 = 61443        # 0xF003  Electronic Engine Controller 2  (pedal, load)
PGN_EEC3 = 65247        # 0xFEDF  Electronic Engine Controller 3  (friction, desired rpm)
PGN_ET1 = 65262         # 0xFEEE  Engine Temperature 1              (coolant/oil/fuel)
PGN_EFL_P1 = 65263      # 0xFEEF  Engine Fluid Level / Pressure 1    (oil press, levels)
PGN_DM1 = 65226         # 0xFECA  Active Diagnostic Trouble Codes
PGN_LFE = 65266         # 0xFEF2  Fuel Economy (liquid)
PGN_AMB = 65269         # 0xFEF5  Ambient Conditions
PGN_DD = 65276          # 0xFEFC  Dash Display (fuel level)
PGN_VES = 65271         # 0xFEF7  Vehicle Electrical System (battery voltage)
PGN_VDS = 65217         # 0xFEC1  Vehicle Distance
PGN_REQUEST = 59904     # 0xEA00  Request
PGN_ADDR_CLAIM = 60928  # 0xEE00  Address Claimed

SA_ENGINE = 0x00        # J1939 source address 0 = Engine #1
SA_BROADCAST = 0xFF


# --------------------------------------------------------------------------- #
# 29-bit identifier <-> (priority, PGN, source, destination)
# --------------------------------------------------------------------------- #
def pack_id(priority: int, pgn: int, sa: int, da: int = SA_BROADCAST) -> int:
    """Build a 29-bit J1939 CAN identifier from its fields."""
    pgn &= 0x3FFFF
    edp = (pgn >> 17) & 0x1
    dp = (pgn >> 16) & 0x1
    pf = (pgn >> 8) & 0xFF
    ps = pgn & 0xFF
    if pf < 240:                       # PDU1: PS field carries the destination
        ps = da & 0xFF
    return (((priority & 0x7) << 26) | (edp << 25) | (dp << 24)
            | (pf << 16) | (ps << 8) | (sa & 0xFF))


def unpack_id(can_id: int) -> tuple[int, int, int, int]:
    """Return (priority, pgn, source, destination) for a 29-bit J1939 id."""
    priority = (can_id >> 26) & 0x7
    edp = (can_id >> 25) & 0x1
    dp = (can_id >> 24) & 0x1
    pf = (can_id >> 16) & 0xFF
    ps = (can_id >> 8) & 0xFF
    sa = can_id & 0xFF
    if pf < 240:
        pgn = (edp << 17) | (dp << 16) | (pf << 8)
        da = ps
    else:
        pgn = (edp << 17) | (dp << 16) | (pf << 8) | ps
        da = SA_BROADCAST
    return priority, pgn, sa, da


@dataclass(frozen=True)
class J1939Frame:
    priority: int
    pgn: int
    sa: int
    data: bytes
    da: int = SA_BROADCAST

    def can_id(self) -> int:
        return pack_id(self.priority, self.pgn, self.sa, self.da)


# --------------------------------------------------------------------------- #
# Signal encoding helpers
# --------------------------------------------------------------------------- #
def encode(value: float, scale: float, offset: float, bits: int,
           signed: bool = False) -> int:
    """Quantise an engineering value into a raw J1939 field value."""
    raw = int(round((value - offset) / scale))
    if signed:
        lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    else:
        lo, hi = 0, (1 << bits) - 1
    raw = max(lo, min(hi, raw))
    if raw < 0:
        raw += 1 << bits
    return raw


def _le(value: int, nbytes: int) -> bytes:
    return (value & ((1 << (8 * nbytes)) - 1)).to_bytes(nbytes, "little")


# --------------------------------------------------------------------------- #
# Frame builders — each returns the 8-byte CAN payload
# --------------------------------------------------------------------------- #
def build_eec1(rpm: float, actual_torque_pct: float, demand_torque_pct: float,
               starter_mode: int = 0, src_addr: int = SA_ENGINE,
               torque_mode: int = 0) -> bytes:
    """PGN 61444 — Electronic Engine Controller 1.  Engine speed = SPN 190."""
    b = bytearray(8)
    tq415 = encode(actual_torque_pct, 1.0, -125.0, 12)          # SPN 415, 12 bit
    b[0] = (torque_mode & 0x0F) | ((tq415 & 0x0F) << 4)         # SPN 899 | SPN 415 low
    b[1] = (tq415 >> 4) & 0xFF                                  # SPN 415 high
    b[2] = encode(demand_torque_pct, 1.0, -125.0, 8)            # SPN 512
    b[3] = encode(actual_torque_pct, 1.0, -125.0, 8)            # SPN 513
    b[4:6] = _le(encode(rpm, 0.125, 0.0, 16), 2)                # SPN 190, 0.125 rpm/bit
    b[6] = src_addr & 0xFF                                      # SPN 1483
    b[7] = (starter_mode & 0x0F) | ((encode(demand_torque_pct, 1.0, -125.0, 4) & 0x0F) << 4)
    return bytes(b)


def build_eec2(pedal_pct: float, load_pct: float) -> bytes:
    """PGN 61443 — Electronic Engine Controller 2.  Engine load = SPN 92."""
    b = bytearray(8)
    b[0] = encode(pedal_pct, 0.4, 0.0, 8)      # SPN 91  accelerator pedal position 1
    b[1] = encode(load_pct, 1.0, 0.0, 8)       # SPN 92  engine percent load
    b[2] = encode(0.0, 0.4, 0.0, 8)            # SPN 974 remote accelerator pedal
    b[3] = encode(pedal_pct, 0.4, 0.0, 8)      # SPN 29  accelerator pedal position 2
    b[4] = 0x00                                # low idle / kickdown switches off
    b[5] = 0xFF
    b[6] = 0x00                                # road speed limit status off
    b[7] = 0xFF
    return bytes(b)


def build_eec3(nominal_friction_pct: float, desired_rpm: float) -> bytes:
    """PGN 65247 — Electronic Engine Controller 3."""
    b = bytearray(8)
    b[0] = encode(nominal_friction_pct, 1.0, -125.0, 8)     # SPN 515
    b[1:3] = _le(encode(desired_rpm, 0.125, 0.0, 16), 2)    # SPN 519, 16 bit
    b[3] = 0xFF                                             # SPN 520 not available
    b[4:6] = _le(encode(0.0, 1.0, -125.0, 16), 2)           # SPN 1085 parasitic losses
    b[6:8] = b"\xFF\xFF"
    return bytes(b)

def build_et1(coolant_c: float, fuel_c: float, oil_c: float,
              turbo_oil_c: float, intercooler_c: float,
              oil_press_kpa: float) -> bytes:
    """PGN 65262 — Engine Temperature 1."""
    b = bytearray(8)
    b[0] = encode(coolant_c, 1.0, -40.0, 8)                     # SPN 110
    b[1] = encode(fuel_c, 1.0, -40.0, 8)                        # SPN 174
    b[2:4] = _le(encode(oil_c, 0.03125, -273.0, 16), 2)         # SPN 175
    b[4:6] = _le(encode(turbo_oil_c, 0.03125, -273.0, 16), 2)   # SPN 52
    b[6] = encode(intercooler_c, 1.0, -40.0, 8)                 # SPN 51
    b[7] = encode(oil_press_kpa, 4.0, 0.0, 8)                   # SPN 100
    return bytes(b)


def build_efl_p1(fuel_delivery_kpa: float, oil_level_pct: float,
                 oil_press_kpa: float, crankcase_kpa: float,
                 coolant_press_kpa: float, coolant_level_pct: float) -> bytes:
    """PGN 65263 — Engine Fluid Level / Pressure 1."""
    b = bytearray(8)
    b[0] = encode(fuel_delivery_kpa, 4.0, 0.0, 8)                    # SPN 94
    b[1] = encode(0.0, 0.05, 0.0, 8)                                 # SPN 22 blow-by
    b[2] = encode(oil_level_pct, 0.4, 0.0, 8)                        # SPN 98
    b[3] = encode(oil_press_kpa, 4.0, 0.0, 8)                        # SPN 100
    b[4:6] = _le(encode(crankcase_kpa, 0.0078125, -250.0, 16), 2)    # SPN 101
    b[6] = encode(coolant_press_kpa, 2.0, 0.0, 8)                    # SPN 109
    b[7] = encode(coolant_level_pct, 0.4, 0.0, 8)                    # SPN 111
    return bytes(b)


def build_lfe(fuel_rate_lph: float) -> bytes:
    """PGN 65266 — Fuel Economy (liquid)."""
    b = bytearray(8)
    b[0:2] = _le(encode(fuel_rate_lph, 0.05, 0.0, 16), 2)   # SPN 183 fuel rate
    b[2:4] = _le(encode(0.0, 1 / 512, 0.0, 16), 2)          # SPN 184 instant economy
    b[4:6] = _le(encode(0.0, 1 / 512, 0.0, 16), 2)          # SPN 185 average economy
    b[6] = 0xFF
    b[7] = 0xFF
    return bytes(b)


def build_amb(ambient_c: float, inlet_c: float, exhaust_c: float) -> bytes:
    """PGN 65269 — Ambient Conditions."""
    b = bytearray(8)
    b[0:2] = _le(encode(ambient_c, 0.03125, -273.0, 16), 2)   # SPN 171, 16 bit
    b[2] = encode(inlet_c, 1.0, -40.0, 8)                     # SPN 172
    b[3:5] = _le(encode(exhaust_c, 0.03125, -273.0, 16), 2)   # SPN 173, 16 bit
    b[5:8] = b"\xFF\xFF\xFF"
    return bytes(b)


def build_dd(fuel_level_pct: float) -> bytes:
    """PGN 65276 — Dash Display."""
    b = bytearray(8)
    b[0] = encode(fuel_level_pct, 0.4, 0.0, 8)      # SPN 96
    b[1:8] = b"\xFF" * 7
    return bytes(b)


def build_ves(battery_v: float, keyswitch_v: float | None = None) -> bytes:
    """
    PGN 65271 — Vehicle Electrical System.

    SPN 168 Battery Potential / Power Input 1 (bytes 1-2, 0.05 V/bit).
    SPN 158 Keyswitch Battery Potential      (bytes 3-4, 0.05 V/bit).
    This is the CAN-visible charging voltage; the DSE charge-alternator D+
    input is a separate hardwired terminal and is NOT carried on J1939.
    """
    b = bytearray(8)
    b[0:2] = _le(encode(battery_v, 0.05, 0.0, 16), 2)              # SPN 168
    kv = battery_v if keyswitch_v is None else keyswitch_v
    b[2:4] = _le(encode(kv, 0.05, 0.0, 16), 2)                     # SPN 158
    b[4:8] = b"\xFF\xFF\xFF\xFF"
    return bytes(b)


# --------------------------------------------------------------------------- #
# Diagnostics — DM1
# --------------------------------------------------------------------------- #
def lamp_bits(mil: int = 0, red_stop: int = 0,
              amber_warning: int = 0, protect: int = 0) -> int:
    """Build DM1 byte 1. 2 bits per lamp: 0=off, 1=on, 2=reserved, 3=NA."""
    return ((mil & 0x3) | ((red_stop & 0x3) << 2)
            | ((amber_warning & 0x3) << 4) | ((protect & 0x3) << 6))


def build_dm1(lamp_status: int, dtcs: list[tuple[int, int, int]] | None = None,
              no_fault_byte: int = 0xFF) -> bytes:
    """
    PGN 65226 — Active Diagnostic Trouble Codes.

    lamp_status    : byte 1 from lamp_bits().
    dtcs           : list of (SPN, FMI, occurrence_count); first is encoded.
    no_fault_byte  : fill for the unused DTC field when dtcs is empty.
    """
    b = bytearray(8)
    b[0] = lamp_status & 0xFF
    b[1] = 0x00                                     # flash status: all steady
    if not dtcs:
        b[2:8] = bytes([no_fault_byte] * 6)
        return bytes(b)
    spn, fmi, oc = dtcs[0]
    spn &= 0x7FFFF
    b[2] = spn & 0xFF                               # SPN bits 0-7
    b[3] = (spn >> 8) & 0xFF                        # SPN bits 8-15
    b[4] = ((spn >> 16) & 0x07) | ((fmi & 0x1F) << 3)  # SPN 16-18 | FMI
    b[5] = (oc & 0x7F)                              # OC | CM=0
    b[6] = 0xFF
    b[7] = 0xFF
    return bytes(b)


# --------------------------------------------------------------------------- #
# Network management
# --------------------------------------------------------------------------- #
def build_address_claim(name: int, sa: int = SA_ENGINE) -> bytes:
    """PGN 60928 — Address Claimed.  `name` is the 64-bit NAME field."""
    return _le(name, 8)


def build_request(pgn: int, da: int = SA_BROADCAST, sa: int = 0x27) -> bytes:
    """PGN 59904 — Request.  3-byte little-endian PGN."""
    return _le(pgn, 3)


# --------------------------------------------------------------------------- #
# Quick decode for monitor mode
# --------------------------------------------------------------------------- #
def decode(pgn: int, data: bytes) -> str:
    """Best-effort one-line decode of a received frame."""
    try:
        if pgn == PGN_EEC1 and len(data) >= 6:
            rpm = ((data[5] << 8) | data[4]) * 0.125
            return f"EEC1 rpm={rpm:.0f}"
        if pgn == PGN_EEC2 and len(data) >= 2:
            return f"EEC2 load={data[1]}%"
        if pgn == PGN_ET1 and len(data) >= 8:
            return f"ET1 coolant={data[0] - 40}C oilP={data[7] * 4}kPa"
        if pgn == PGN_EFL_P1 and len(data) >= 8:
            return f"EFL/P1 oilP={data[3] * 4}kPa"
        if pgn == PGN_LFE and len(data) >= 2:
            return f"LFE fuel={int.from_bytes(data[0:2], 'little') * 0.05:.1f}L/h"
        if pgn == PGN_VES and len(data) >= 2:
            return f"VES battery={int.from_bytes(data[0:2], 'little') * 0.05:.1f}V"
        if pgn == PGN_DM1 and len(data) >= 8:
            return f"DM1 lamps=0x{data[0]:02X}"
        if pgn == PGN_REQUEST and len(data) >= 3:
            return f"REQ pgn={int.from_bytes(data[0:3], 'little')}"
        if pgn == PGN_ADDR_CLAIM:
            return "ADDR_CLAIM"
    except Exception:
        return ""
    return ""
