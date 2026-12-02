#!/usr/bin/env python3
"""
make_dbc.py — generate genset.dbc from the PGN/signal definitions.

Run:  python make_dbc.py
Writes genset.dbc next to this file. Load it in PCAN-View, CANoe, BUSMASTER,
SavvyCAN or any tool that reads Vector DBC.
"""

from __future__ import annotations

from pathlib import Path

import j1939 as j

SA = j.SA_ENGINE

# (message name, pgn, priority, signals)
# signal = (name, start_bit, length, factor, offset, min, max, unit)
MESSAGES = [
    ("EEC1", j.PGN_EEC1, 3, [
        ("EngineTorqueMode",            0,  4, 1.0,  0.0,  0.0,  15.0, ""),
        ("DriversDemandPercentTorque",  8,  8, 1.0, -125.0, -125.0, 125.0, "%"),
        ("ActualEnginePercentTorque",  16,  8, 1.0, -125.0, -125.0, 125.0, "%"),
        ("EngineSpeed",                24, 16, 0.125, 0.0, 0.0, 8031.875, "rpm"),
        ("EngineControlSourceAddress", 40,  8, 1.0,  0.0,  0.0, 255.0, ""),
        ("EngineStarterMode",          48,  4, 1.0,  0.0,  0.0,  15.0, ""),
        ("EngineDemandPercentTorque",  56,  8, 1.0, -125.0, -125.0, 125.0, "%"),
    ]),
    ("EEC2", j.PGN_EEC2, 3, [
        ("AcceleratorPedalLowIdle",     0, 2, 1.0, 0.0, 0.0, 3.0, ""),
        ("AcceleratorPedalKickdown",    2, 2, 1.0, 0.0, 0.0, 3.0, ""),
        ("RoadSpeedLimitStatus",        4, 2, 1.0, 0.0, 0.0, 3.0, ""),
        ("AcceleratorPedalPosition1",   8, 8, 0.4, 0.0, 0.0, 100.0, "%"),
        ("EnginePercentLoadCurrent",   16, 8, 1.0, 0.0, 0.0, 250.0, "%"),
        ("RemoteAcceleratorPedal",     24, 8, 0.4, 0.0, 0.0, 100.0, "%"),
    ]),
    ("EEC3", j.PGN_EEC3, 3, [
        ("NominalFrictionPercentTorque", 0, 8, 1.0, -125.0, -125.0, 125.0, "%"),
        ("DesiredOperatingSpeed",        8, 16, 0.125, 0.0, 0.0, 8031.875, "rpm"),
        ("OperatingSpeedAsymmetry",     24, 8, 1.0, 0.0, -125.0, 125.0, "%"),
        ("EstimatedParasiticLosses",    32, 16, 1.0, -125.0, -125.0, 125.0, "%"),
    ]),
    ("ET1", j.PGN_ET1, 3, [
        ("EngineCoolantTemperature",    0,  8, 1.0, -40.0, -40.0, 210.0, "degC"),
        ("FuelTemperature",             8,  8, 1.0, -40.0, -40.0, 210.0, "degC"),
        ("EngineOilTemperature",       16, 16, 0.03125, -273.0, -273.0, 1735.0, "degC"),
        ("TurbochargerOilTemperature", 32, 16, 0.03125, -273.0, -273.0, 1735.0, "degC"),
        ("EngineIntercoolerTemp",      48,  8, 1.0, -40.0, -40.0, 210.0, "degC"),
        ("EngineOilPressure",          56,  8, 4.0, 0.0, 0.0, 1000.0, "kPa"),
    ]),
    ("EFL_P1", j.PGN_EFL_P1, 3, [
        ("FuelDeliveryPressure",        0,  8, 4.0, 0.0, 0.0, 1000.0, "kPa"),
        ("CrankcaseBlowbyPressure",     8,  8, 0.05, 0.0, 0.0, 12.75, "kPa"),
        ("EngineOilLevel",             16,  8, 0.4, 0.0, 0.0, 100.0, "%"),
        ("EngineOilPressure2",         24,  8, 4.0, 0.0, 0.0, 1000.0, "kPa"),
        ("CrankcasePressure",          32, 16, 0.0078125, -250.0, -250.0, 251.99, "kPa"),
        ("CoolantPressure",            48,  8, 2.0, 0.0, 0.0, 500.0, "kPa"),
        ("CoolantLevel",               56,  8, 0.4, 0.0, 0.0, 100.0, "%"),
    ]),
    ("LFE", j.PGN_LFE, 3, [
        ("EngineFuelRate",               0, 16, 0.05, 0.0, 0.0, 3212.75, "L/h"),
        ("InstantaneousFuelEconomy",    16, 16, 0.001953125, 0.0, 0.0, 125.0, "km/L"),
        ("AverageFuelEconomy",          32, 16, 0.001953125, 0.0, 0.0, 125.0, "km/L"),
    ]),
    ("AMB", j.PGN_AMB, 6, [
        ("AmbientAirTemperature",      32, 16, 0.03125, -273.0, -273.0, 1735.0, "degC"),
        ("EngineAirInletTemperature",  48,  8, 1.0, -40.0, -40.0, 210.0, "degC"),
    ]),
    ("DD", j.PGN_DD, 6, [
        ("FuelLevel", 8, 8, 0.4, 0.0, 0.0, 100.0, "%"),
    ]),
    ("VES", j.PGN_VES, 6, [
        ("AlternatorPotential",       16, 16, 0.05, 0.0, 0.0, 3212.75, "V"),
        ("ElectricalPotential",       32, 16, 0.05, 0.0, 0.0, 3212.75, "V"),
        ("BatteryPotentialSwitched",  48, 16, 0.05, 0.0, 0.0, 3212.75, "V"),
    ]),
    ("DM1", j.PGN_DM1, 6, [
        ("LampStatus",        0, 8, 1.0, 0.0, 0.0, 255.0, ""),
        ("FlashStatus",       8, 8, 1.0, 0.0, 0.0, 255.0, ""),
        ("SuspectParameter", 16, 19, 1.0, 0.0, 0.0, 524287.0, ""),
        ("FailureModeID",    35, 5, 1.0, 0.0, 0.0, 31.0, ""),
        ("OccurrenceCount",  40, 7, 1.0, 0.0, 0.0, 127.0, ""),
        ("SPNConversion",    47, 1, 1.0, 0.0, 0.0, 1.0, ""),
    ]),
    ("TSC1", j.PGN_TSC1, 3, [
        ("OverrideControlMode",           0, 2, 1.0, 0.0, 0.0, 3.0, ""),
        ("EngineRequestedSpeedControl",   8, 16, 0.125, 0.0, 0.0, 8031.875, "rpm"),
    ]),
]

HEADER = """VERSION ""

NS_ :
\tNS_DESC_
\tCM_
\tBA_DEF_
\tBA_
\tVAL_
\tCAT_DEF_
\tCAT_
\tFILTER
\tBA_DEF_DEF_
\tEV_DATA_
\tENVVAR_DATA_
\tSGTYPE_
\tSGTYPE_VAL_
\tBA_DEF_SGTYPE_
\tBA_SGTYPE_
\tSIG_TYPE_REF_
\tVAL_TABLE_
\tSIG_GROUP_
\tSIG_VALTYPE_
\tSIGTYPE_VALTYPE_
\tBO_TX_BU_
\tBA_DEF_REL_
\tBA_REL_
\tBA_DEF_DEF_REL_
\tBU_SG_REL_
\tBU_EV_REL_
\tBU_BO_REL_
\tSG_MUL_VAL_

BS_:

BU_: Engine Controller
"""


def build_dbc() -> str:
    out = [HEADER]
    for name, pgn, prio, signals in MESSAGES:
        can_id = j.pack_id(prio, pgn, SA)
        ext_id = 0x80000000 | can_id
        out.append(f"BO_ {ext_id} {name}: 8 Engine")
        for (sname, start, length, factor, offset, lo, hi, unit) in signals:
            out.append(
                f' SG_ {sname} : {start}|{length}@1+ '
                f'({factor},{offset}) [{lo}|{hi}] "{unit}" Controller'
            )
        out.append("")
    out.append('BA_DEF_ BO_  "VFrameFormat" ENUM  "StandardCAN","ExtendedCAN","reserved","J1939PG";')
    out.append('BA_DEF_DEF_  "VFrameFormat" "J1939PG";')
    for name, pgn, prio, _signals in MESSAGES:
        ext_id = 0x80000000 | j.pack_id(prio, pgn, SA)
        out.append(f'BA_ "VFrameFormat" BO_ {ext_id} 3;')
    out.append("")
    return "\n".join(out)


def main() -> None:
    path = Path(__file__).with_name("genset.dbc")
    path.write_text(build_dbc(), encoding="utf-8")
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
