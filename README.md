# genset_can_sim — J1939 generator engine ECU simulator

Drives a PEAK PCAN-USB (or any `python-can` interface) so a genset controller,
display panel, or test rig sees a live generator engine: crank, idle, rated
speed under load, cooldown, stop — plus the standard J1939 engine PGNs and DM1
diagnostics.

Target: SAE J1939-21 / -71 / -73, source address 0x00 (Engine #1).

---

## 1. Bench wiring

PCAN-USB uses a DB9 (male) CAN connector:

| DB9 pin | Signal |
|---------|--------|
| 2       | CAN_L  |
| 3       | CAN_GND|
| 7       | CAN_H  |

- Wire CAN_H (pin 7) to CAN_H on the controller, CAN_L (pin 2) to CAN_L,
  ground (pin 3) to the controller ground.
- **120 Ω termination at both ends** of the bus. The PCAN-USB has an internal
  switchable terminator (PCAN-View → Connect → Termination, or the DIP switch
  on older units). Enable it only if the PCAN is an end node.
- Keep the stub length short (< 0.3 m at 250 kbit/s).

## 2. Bitrate

J1939 default is **250 kbit/s**. Many genset controllers also run 500 kbit/s.
Match the controller — a mismatched rate produces error frames and silence.

```powershell
# 250k (J1939 default)
python main.py --channel PCAN_USBBUS1 --bitrate 250000

# 500k
python main.py --channel PCAN_USBBUS1 --bitrate 500000
```

## 3. Install

```powershell
pip install -r requirements.txt
```

### PCAN-Basic runtime (required for `--interface pcan`)

This repository does not include PEAK's PCAN-Basic files. Install the PEAK
driver and PCAN-Basic, then copy `PCANBasic.dll` next to the scripts:

- 64-bit Python: `PCAN-Basic\x64\PCANBasic.dll`
- 32-bit Python: `PCAN-Basic\x86\PCANBasic.dll`

Check your bitness with `python -c "import struct; print(struct.calcsize('P')*8)"`
(64 = x64 DLL). `python doctor.py` reports whether the DLL loads.
`pcan_basic_send.c` also needs `PCAN-Basic\Include\PCANBasic.h` and a
`PCANBasic.lib`, which the package does not ship in `x64`/`x86`.

## 4. Workflow (do this order)

**Step 1 — sniff first.** Put the controller on the bus and see who else is
already talking before you simulate anything:

```powershell
python sniff.py --seconds 5                     # aggregate table, 250K
python sniff.py --bitrate 500000 --seconds 10   # try the other rate
```

`sniff.py` prints one row per CAN ID with PGN, source address, observed period,
last payload and a decode — including explicit `NOT AVAILABLE` flags. A J1939
signal set to all ones is "not available", and that is exactly what a panel
renders as **Bad Data**. Read the source addresses: the controller polls one
engine address, and only that address satisfies it.

**Step 2 — simulate.**

```powershell
# full start sequence, then hold at rated speed
python main.py --channel PCAN_USBBUS1 --bitrate 250000

# already hot at 1500 rpm, 60 % load (fastest path to "engine running")
python main.py --channel PCAN_USBBUS1 --bitrate 250000 --auto-start --load 60

# 60 Hz set: rated 1800 rpm
python main.py --channel PCAN_USBBUS1 --profile 60hz --auto-start --load 50
```

**Step 3 — record** the session for regression replay:

```powershell
python main.py --channel PCAN_USBBUS1 --record run1.asc --duration 120
python main.py --mode replay --replay run1.asc --channel PCAN_USBBUS1
```

## 4a. GUI

```powershell
python gui.py
```

- **Engine**: pick a preset from the list. `engines/generic_j1939.json` is one preset
  (Generic J1939, 1500 rpm; set `rated_rpm` to 1800 for 60 Hz). `engines/j1939_ecu_catalog.json`
  lists about 120 engine ECUs by brand and model (Caterpillar, Cummins, Perkins, Volvo Penta,
  Kohler, MTU, Scania, John Deere, Deutz, MAN, Yanmar and more), taken from the DSE, ComAp and
  DEIF engine-support lists. Pick the entry that matches the ECU type set in the DSE.
  Every entry shares the same engine values and transmits as source address `0x00`, the usual
  ECU address: the DSE sends its speed commands and requests to `0x00`, so a profile at another
  address would not receive them. Ratings are placeholders: replace them with real engine data.
  A preset may set its own `sa` (shown in the *Source addr* box). Reconnect after changing
  preset, because the source address is set at connect.
  Not simulated: brand-specific proprietary frames, and the older DM1 encodings (conversion
  methods 1-3) that some ECUs use. To add an engine, add an entry to the catalog's `presets`
  list, with optional `engine` overrides.
- **Parameters**: edit the form, then *Apply to running engine*. Changes take
  effect on the live model. *Reload from preset* discards edits. Selecting another
  preset resets the engine to OFF.
- **Bus**: interface, channel, bitrate and source address default to the CLI
  values (`pcan`, `PCAN_USBBUS1`, `250000`, `0x00`). *Dry run* builds and logs
  frames without hardware. *Connect* opens the bus and sends an address claim.
- **Commands**: start, stop, hot start at rated speed, load set and ±10 %,
  governor set and ±50 rpm. Same behavior as the CLI keys in section 5.
- Transmit runs only while connected. On a tick error the GUI disconnects and
  logs the error instead of retrying every tick.
- **Fuel and battery**: fuel burns down while running. An empty tank stops the engine and blocks start. Battery sits at `battery_rest_v` when off, rises to `charge_v` while running, and drops to `cranking_v` during crank.
- **Live signal control**: tick a signal (engine speed, load, coolant, oil temperature, oil pressure, fuel rate, fuel level, battery, alternator) to force its value with the slider or by typing a number and pressing Enter. The forced value is what the model reports and what goes on the bus; DM1 lamps follow it, so coolant 110 °C sets the red stop lamp. Untick to return to the model. Ticking starts from the current value, so nothing jumps. Selecting another preset clears all overrides.
- **Governor vs. speed override**: the governor setpoint only drives speed while the engine is in RUN and is limited to idle … rated × 1.10. The engine-speed override has no such limit (0–4000 rpm).
- Boolean parameters take `true` / `false`.

## 5. Live keys (sim mode)

| key | action |
|-----|--------|
| `s` | start (crank → idle → run) |
| `x` | stop (cooldown → off) |
| `+` / `-` | load +10 % / −10 % |
| `r` / `f` | governor +50 / −50 rpm |
| `p` | print status |
| `q` | quit |

## 6. What the ECU transmits

| PGN | Name | Period | Key signals |
|-----|------|--------|-------------|
| 61444 | EEC1 | 50 ms | Demand byte 2 (SPN 512), actual torque byte 3 (SPN 513), engine speed bytes 4–5 (SPN 190, 0.125 rpm), starter mode byte 7 |
| 61443 | EEC2 | 100 ms | Pedal byte 2 (SPN 91), engine percent load byte 3 (SPN 92) |
| 65247 | EEC3 | 500 ms | Nominal friction, desired operating speed |
| 65262 | ET1 | 1000 ms | Coolant temp, oil temp, oil pressure |
| 65263 | EFL/P1 | 500 ms | Oil pressure, fuel delivery, levels |
| 65266 | LFE | 500 ms | Engine fuel rate |
| 65269 | AMB | 1000 ms | Ambient air bytes 4–5 (SPN 171), engine inlet air byte 6 (SPN 172) |
| 65276 | DD | 1000 ms | Fuel level byte 2 (SPN 96) |
| 65271 | VES | 1000 ms | Alternator voltage bytes 3–4 (SPN 167), battery bytes 5–6 (SPN 168), switched battery bytes 7–8 (SPN 158) |
| 65226 | DM1 | 1000 ms | Lamp status + DTCs; DSE-class red/amber rules (coolant, oil, fuel, battery) |

The simulator also answers **Request (PGN 59904)** for any of the above, and
can emit an **Address Claimed (PGN 60928)** frame.

### Received: TSC1 (speed command)

The controller sends TSC1 to the engine address. Byte 1 bits 1–2 = override control mode (1 = speed). SPN 898 = bytes 2–3, little-endian, 0.125 rpm/bit; `0xFFFF` = not available. The simulator sets the governor from it, clamped to idle … rated × 1.10.


## 7. Configuration

`config.json` holds the engine model: rated/idle/crank rpm, thermal setpoints,
oil pressure curve, fuel map, DM1 thresholds, and per-PGN transmit periods.
Edit and rerun — no code change needed.

Generator-controller inputs (all `EngineConfig` fields, also settable in the GUI):

| key | meaning |
|---|---|
| `fuel_level_pct`, `fuel_tank_l`, `fuel_low_pct` | tank level, capacity, DM1 amber threshold |
| `battery_rest_v`, `cranking_v`, `charge_v`, `battery_low_v`, `battery_high_v` | battery voltage per engine state; DM1 amber thresholds |
| `alternator_ok` | false = alternator fault; battery stays at rest voltage |
| `coolant_warn_c`, `coolant_shutdown_c` | DM1 amber / red stop thresholds |

`--profile 50hz|60hz` overrides `rated_rpm` to 1500 / 1800.

## 8. DBC

`genset.dbc` (regenerate with `python make_dbc.py`) loads into PCAN-View,
CANoe, BUSMASTER, SavvyCAN or any Vector-DBC tool so received frames decode to
engineering units. It covers every PGN the simulator transmits plus TSC1, the speed command the controller sends.

## 9. Verification

```powershell
python selftest.py        # identifier map + signal round-trips + engine trajectory
python integration_test.py # TX/RX through the virtual bus
```

Both must print `RESULT: PASS`.

## 10. When the panel says Bad Data

`Bad Data` on a DSE8610 is not a fault — it is the panel saying "the signal I am
subscribed to is not present, or is present and marked not-available". Two
different causes, told apart by `sniff.py`:

| what sniff shows | meaning | fix |
|---|---|---|
| nothing at any rate | no node is transmitting at that rate | bitrate, 0 V, H/L swap, termination |
| traffic, engine data at SA `0x2C` | an ECU already owns that bus and the panel is reading it | the panel is subscribed to SA `0x2C`, not to you — match `--sa 0x2C` |
| traffic, `TSC1 -> DA 0x00` and `REQ 65227 -> DA 0x00` from some SA | the controller is polling **Engine #1** | run the simulator with `--sa 0x00` (the default) at that bitrate |

A DSE8610 sends `TSC1` (speed command) and `Request PGN 65227` (DM2) addressed
to the engine source address it is configured for. That destination byte *is*
the answer to "which address do I simulate". A frame with engine speed
`FF FF` in bytes 4-5 decodes to 65534 — not 8191 rpm, but "not available", and
the panel shows Bad Data for it.

Run the simulator against the live rate the sniffer reported:

```powershell
python main.py --bitrate 250000 --auto-start --load 60 --record run1.asc
```

## 11. Extending to a proprietary controller

If the controller speaks a non-J1939 protocol, use `--mode monitor` to capture
its frames, or use `--mode replay` with a capture from a known-good engine.

## 12. Files

```
genset_can_sim/
  j1939.py            identifier packing, PGN constants, signal encoders, decode
  engine.py           engine state machine and signal derivation
  main.py             CLI: sim / monitor / replay, TX scheduler, RX handling
  gui.py              tkinter GUI: engine presets, parameters, operator commands
  session.py          headless session the GUI drives (reuses main.py TX/RX)
  engines/*.json      engine presets: one file = one preset, or a catalog (shared engine + presets list)
  config.json         engine + timing configuration
  sniff.py            aggregate what is on the bus, flag not-available signals
  bus_diag.py         PCAN-Basic bus probe (listen-only + TX/ACK)
  make_dbc.py         DBC generator
  genset.dbc          generated DBC
  selftest.py         offline verification
  integration_test.py virtual-bus verification
  pcan_basic_send.c   native PCAN-Basic reference sender (no Python)
```

## 13. Notes

- `--dry-run` prints frames without opening hardware — safe for a first look.
- `--duration N` stops after N seconds; use it for automated bench runs.
- A PCAN channel latches bus-off until it is reinitialised. `main.py` reopens
  the channel and keeps running instead of exiting, and resumes on its own when
  the controller starts acknowledging; the dropped-frame count prints on exit.
- `--record` writes an ASC log with both directions; direction comes from
  python-can's `Message.is_rx`, since 4.6 has no `on_message_sent` hook.
- Source address is configurable with `--sa 0xNN` if the controller expects a
  specific engine address — check what its `Request`/`TSC1` destination byte
  says before guessing.
- Charge alternator: DSE controllers read the D+ charge input hardwired, not over J1939. SPN 167 carries the simulated alternator voltage only; it does not drive D+.
- DM1 sends only the first active DTC (red stop first). Multi-DTC is not implemented.

