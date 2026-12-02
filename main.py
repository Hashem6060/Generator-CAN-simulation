#!/usr/bin/env python3
"""
main.py — genset_can_sim

Simulates a J1939 generator engine ECU on a PEAK PCAN-USB (or any python-can
interface) so a genset controller, display panel or test rig sees a live engine.

Modes
-----
  sim       engine state machine -> periodic J1939 TX, plus RX request handling
  monitor   decode and print everything on the bus
  replay    re-transmit a captured .asc / .blf / .log with original timing

Examples
--------
  python main.py --channel PCAN_USBBUS1 --bitrate 250000
  python main.py --mode monitor --channel PCAN_USBBUS1 --bitrate 250000
  python main.py --mode replay --replay capture.asc
  python main.py --dry-run --auto-start --load 60     # no hardware, print frames
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

try:
    import can
except ImportError:
    sys.exit("python-can not installed.  Run:  pip install python-can")

import j1939 as j
from engine import EngineConfig, EngineModel, State


# PGN <-> config key
PERIOD_KEYS: dict[str, int] = {
    "eec1": j.PGN_EEC1,
    "eec2": j.PGN_EEC2,
    "eec3": j.PGN_EEC3,
    "et1": j.PGN_ET1,
    "efl_p1": j.PGN_EFL_P1,
    "lfe": j.PGN_LFE,
    "amb": j.PGN_AMB,
    "dd": j.PGN_DD,
    "ves": j.PGN_VES,
    "dm1": j.PGN_DM1,
}

DEFAULT_RATES_MS: dict[str, int] = {
    "eec1": 50,
    "eec2": 100,
    "eec3": 500,
    "et1": 1000,
    "efl_p1": 500,
    "lfe": 500,
    "amb": 1000,
    "dd": 1000,
    "ves": 1000,
    "dm1": 1000,
}

# Placeholder 64-bit J1939 NAME for the simulated engine ECU.
DEFAULT_NAME = 0x0000000000000001


# --------------------------------------------------------------------------- #
# Frame assembly
# --------------------------------------------------------------------------- #
def build_frame(pgn: int, model: EngineModel, sa: int,
                no_fault_byte: int = 0xFF) -> j.J1939Frame | None:
    c = model.cfg
    if pgn == j.PGN_EEC1:
        return j.J1939Frame(3, pgn, sa, j.build_eec1(
            model.rpm_out(), model.torque_pct(), model.demand_pct(),
            model.starter_mode(), sa, model.torque_mode()))
    if pgn == j.PGN_EEC2:
        return j.J1939Frame(3, pgn, sa, j.build_eec2(0.0, model.load_out()))
    if pgn == j.PGN_EEC3:
        return j.J1939Frame(3, pgn, sa, j.build_eec3(model.friction_pct(), model.governor_rpm))
    if pgn == j.PGN_ET1:
        return j.J1939Frame(3, pgn, sa, j.build_et1(
            model.coolant_c, c.fuel_c, model.oil_c, c.turbo_oil_c,
            c.intercooler_c, model.oil_press_kpa()))
    if pgn == j.PGN_EFL_P1:
        return j.J1939Frame(3, pgn, sa, j.build_efl_p1(
            c.fuel_delivery_kpa, c.oil_level_pct, model.oil_press_kpa(),
            c.crankcase_kpa, c.coolant_press_kpa, c.coolant_level_pct))
    if pgn == j.PGN_LFE:
        return j.J1939Frame(3, pgn, sa, j.build_lfe(model.fuel_rate_lph()))
    if pgn == j.PGN_AMB:
        return j.J1939Frame(6, pgn, sa, j.build_amb(c.ambient_c, c.inlet_c))
    if pgn == j.PGN_DD:
        return j.J1939Frame(6, pgn, sa, j.build_dd(c.fuel_level_pct))
    if pgn == j.PGN_VES:
        return j.J1939Frame(6, pgn, sa, j.build_ves(model.battery_v, model.alternator_v()))
    if pgn == j.PGN_DM1:
        lamps, dtcs = model.dm1()
        return j.J1939Frame(6, pgn, sa, j.build_dm1(lamps, dtcs, no_fault_byte))
    return None


# --------------------------------------------------------------------------- #
# Bus helpers
# --------------------------------------------------------------------------- #
def make_bus(args: argparse.Namespace):
    if args.dry_run:
        return None
    kwargs: dict = {"interface": args.interface, "channel": args.channel}
    if args.fd:
        kwargs.update(fd=True, bitrate=args.bitrate, data_bitrate=args.data_bitrate)
    else:
        kwargs["bitrate"] = args.bitrate
    return can.Bus(**kwargs)


BUS_FAULT_HINT = (
    "bus fault - the controller is not acknowledging. Check, in order:\n"
    "  1. the bus bitrate - run:  python sniff.py --bitrate 250000\n"
    "     (traffic at some rate means the bus lives there; no traffic at any\n"
    "      rate means nothing is listening - wiring or controller powered off)\n"
    "  2. 0 V (CAN_GND) wired to the controller's CAN 0V terminal\n"
    "  3. CAN_H/CAN_L not swapped on the harness\n"
    "  4. 120 ohm termination at both ends (~60 ohm pin2-pin7, power off)\n"
    "  5. controller CAN port enabled and engine type = J1939"
)


def log_msg(writer, msg, sent: bool = False) -> None:
    """
    python-can 4.6 writers expose on_message_received only; direction comes from
    Message.is_rx. Newer/older versions may have on_message_sent - use it first.
    """
    if writer is None:
        return
    fn = getattr(writer, "on_message_sent", None)
    if fn is not None:
        fn(msg)
        return
    if sent:
        msg.is_rx = False
    fn = getattr(writer, "on_message_received", None)
    if fn is not None:
        fn(msg)


class Link:
    """
    Owns the python-can bus and survives a latched bus error.

    A PCAN channel latches BUSLIGHT -> BUSHEAVY -> BUSOFF and stays there until
    the channel is reinitialised, so one unacknowledged frame used to take the
    whole simulator down before the controller had even finished booting. Here
    a fault costs one reopen: the state machine keeps running, frames are
    dropped while the link is down, and transmission resumes on its own when
    the controller starts acknowledging.
    """

    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.bus = make_bus(args)
        self.sent = 0
        self.dropped = 0
        self.reopens = 0
        self._retry_at = 0.0
        self._hinted = False
        self._down = False

    # -- transmit ---------------------------------------------------------- #
    def send(self, frame: j.J1939Frame, dry_run: bool = False, writer=None) -> bool:
        msg = can.Message(arbitration_id=frame.can_id(), data=frame.data,
                          is_extended_id=True)
        if dry_run:
            print(f"  TX pgn={frame.pgn:6d} id=0x{frame.can_id():08X}  "
                  f"{frame.data.hex(' ').upper()}")
            return True
        if self.bus is None:
            self.dropped += 1
            self._maybe_reopen()
            return False
        try:
            self.bus.send(msg)
        except can.CanError as exc:
            self._fault(exc)
            return False
        self.sent += 1
        if self._down:
            self._down = False
            self._hinted = False
            print(f"[bus] link restored after {self.reopens} reopen(s)", file=sys.stderr)
        log_msg(writer, msg, sent=True)
        return True

    # -- recovery ---------------------------------------------------------- #
    def _fault(self, exc: Exception) -> None:
        self.dropped += 1
        self.reopens += 1
        if not self._hinted:
            print(f"\n[bus] {exc}\n{BUS_FAULT_HINT}\n"
                  f"[bus] retrying in the background - the simulator keeps running. "
                  f"Frames are dropped while the link is down.", file=sys.stderr)
            self._hinted = True
        self._down = True
        self._retry_at = time.monotonic() + min(4.0, 0.5 * self.reopens)
        self._reopen()

    def _maybe_reopen(self) -> None:
        if time.monotonic() >= self._retry_at:
            self._reopen()

    def _reopen(self) -> None:
        try:
            if self.bus is not None:
                self.bus.shutdown()
        except Exception:
            pass
        self.bus = None
        time.sleep(0.05)                     # let the driver release the handle
        try:
            self.bus = make_bus(self.args)
        except Exception as exc:             # channel still held elsewhere
            print(f"[bus] reopen failed: {exc}", file=sys.stderr)
            self._retry_at = time.monotonic() + 3.0

    def close(self) -> None:
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception:
                pass
            self.bus = None


# --------------------------------------------------------------------------- #
# Keyboard (non-blocking)
# --------------------------------------------------------------------------- #
def read_key():
    if os.name == "nt":
        import msvcrt
        if msvcrt.kbhit():
            return msvcrt.getwch()
        return None
    import select
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1)
    return None


def print_status(model: EngineModel) -> None:
    m = model
    print(f"  [{m.state.value:9s}] rpm={m.rpm:6.0f}  load={m.load_pct:5.1f}%  "
          f"coolant={m.coolant_c:5.1f}C  oilP={m.oil_press_kpa():5.0f}kPa  "
          f"fuel={m.fuel_rate_lph():5.1f}L/h  gov={m.governor_rpm:.0f}")


def handle_key(k: str, model: EngineModel) -> bool:
    k = k.lower()
    if k == "q":
        return False
    if k == "s":
        model.start()
    elif k == "x":
        model.stop()
    elif k in ("+", "="):
        model.set_load(model.load_setpoint + 10)
    elif k == "-":
        model.set_load(model.load_setpoint - 10)
    elif k == "r":
        model.set_governor(model.governor_rpm + 50)
    elif k == "f":
        model.set_governor(model.governor_rpm - 50)
    elif k == "p":
        print_status(model)
    print_status(model)
    return True


# --------------------------------------------------------------------------- #
# sim mode
# --------------------------------------------------------------------------- #
def run_sim(args: argparse.Namespace, cfg: dict) -> None:
    engine_cfg = EngineConfig.from_dict(cfg.get("engine", {}))
    if args.profile == "50hz":
        engine_cfg.rated_rpm = 1500.0
    elif args.profile == "60hz":
        engine_cfg.rated_rpm = 1800.0

    model = EngineModel(engine_cfg)
    sa = args.sa
    no_fault = cfg.get("dm1_no_fault_byte", 0xFF)
    if isinstance(no_fault, str):
        no_fault = int(no_fault, 0)

    rates_ms = dict(DEFAULT_RATES_MS)
    rates_ms.update({k: v for k, v in cfg.get("rates_ms", {}).items() if k in rates_ms})
    periods = {PERIOD_KEYS[k]: v / 1000.0 for k, v in rates_ms.items()}

    if args.auto_start:
        model.force_run(load_pct=args.load, rpm=args.rpm)
    else:
        if args.rpm:
            model.set_governor(args.rpm)
        model.set_load(args.load)

    link = Link(args)
    writer = can.ASCWriter(args.record) if args.record else None

    print(f"genset_can_sim: {args.interface}:{args.channel} @ {args.bitrate} bps "
          f"sa=0x{sa:02X} rated={engine_cfg.rated_rpm:.0f}rpm")
    print("keys: s=start x=stop +/-=load r/f=governor p=status q=quit")
    print_status(model)

    if not args.no_claim:
        claim = j.J1939Frame(6, j.PGN_ADDR_CLAIM, sa,
                             j.build_address_claim(DEFAULT_NAME, sa))
        link.send(claim, False, writer)

    next_tx = {pgn: time.monotonic() for pgn in periods}
    last = time.monotonic()
    t_start = last
    running = True
    try:
        while running:
            now = time.monotonic()
            if args.duration and (now - t_start) >= args.duration:
                break
            model.update(now - last)
            last = now

            try:
                for pgn, period in periods.items():
                    if now >= next_tx[pgn]:
                        fr = build_frame(pgn, model, sa, no_fault)
                        if fr is not None:
                            link.send(fr, args.dry_run, writer)
                        next_tx[pgn] += period
                        if next_tx[pgn] < now:
                            next_tx[pgn] = now + period
            except Exception as exc:                 # never let one frame kill the run
                print(f"[tx] {exc}", file=sys.stderr)

            if link.bus is not None:
                handle_rx(link, model, sa, args, writer)

            key = read_key()
            if key is not None:
                running = handle_key(key, model)

            time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
        if writer is not None:
            writer.stop()
        if link.dropped:
            print(f"\n[bus] {link.sent} frames sent, {link.dropped} dropped, "
                  f"{link.reopens} reopen(s) - run python sniff.py to see who is on "
                  f"the wire", file=sys.stderr)
        print("\nstopped.")


def handle_rx(link: Link, model: EngineModel, sa: int, args: argparse.Namespace,
              writer) -> None:
    bus = link.bus
    while True:
        msg = bus.recv(timeout=0.0)
        if msg is None:
            return
        log_msg(writer, msg)
        if not msg.is_extended_id:
            continue
        _pr, pgn, src, da = j.unpack_id(msg.arbitration_id)

        # TSC1 (PGN 0) — torque/speed control. DSE8610 commands engine speed here.
        if pgn == j.PGN_TSC1 and len(msg.data) >= 3:
            mode = msg.data[0] & 0x03                       # SPN 695, 1 = speed control
            raw = int.from_bytes(msg.data[1:3], "little")   # SPN 898, bytes 2-3, 0.125 rpm/bit
            if mode == 1 and raw != 0xFFFF:
                target = raw * 0.125
                if target > 50.0:
                    model.set_governor(target)
                    if args.verbose:
                        print(f"  TSC1 -> governor {target:.0f} rpm")

        if pgn == j.PGN_REQUEST and len(msg.data) >= 3:
            req = int.from_bytes(msg.data[0:3], "little")
            if da in (sa, j.SA_BROADCAST):
                if req == j.PGN_ADDR_CLAIM:
                    claim = j.J1939Frame(6, j.PGN_ADDR_CLAIM, sa,
                                         j.build_address_claim(DEFAULT_NAME, sa))
                    link.send(claim, False, writer)
                elif req in periods_for(sa):
                    fr = build_frame(req, model, sa)
                    if fr is not None:
                        link.send(fr, False, writer)

        if args.verbose:
            print(f"  RX id=0x{msg.arbitration_id:08X} pgn={pgn:6d} sa=0x{src:02X}  "
                  f"{msg.data.hex(' ').upper()}  {j.decode(pgn, msg.data)}")


def periods_for(_sa: int) -> set[int]:
    return set(PERIOD_KEYS.values())


# --------------------------------------------------------------------------- #
# monitor mode
# --------------------------------------------------------------------------- #
def run_monitor(args: argparse.Namespace) -> None:
    bus = make_bus(args)
    writer = can.ASCWriter(args.record) if args.record else None
    print(f"monitoring {args.interface}:{args.channel} @ {args.bitrate} bps  (Ctrl+C to stop)")
    try:
        while True:
            msg = bus.recv(timeout=0.5)
            if msg is None:
                continue
            log_msg(writer, msg)
            ts = time.strftime("%H:%M:%S")
            if msg.is_extended_id:
                _pr, pgn, src, _da = j.unpack_id(msg.arbitration_id)
                print(f"{ts} 0x{msg.arbitration_id:08X} pgn={pgn:6d} sa=0x{src:02X}  "
                      f"{msg.data.hex(' ').upper()}  {j.decode(pgn, msg.data)}")
            else:
                print(f"{ts} 0x{msg.arbitration_id:03X}  {msg.data.hex(' ').upper()}")
    except KeyboardInterrupt:
        pass
    finally:
        if bus is not None:
            bus.shutdown()
        if writer is not None:
            writer.stop()


# --------------------------------------------------------------------------- #
# replay mode
# --------------------------------------------------------------------------- #
def run_replay(args: argparse.Namespace) -> None:
    bus = make_bus(args)
    reader = can.LogReader(args.replay)
    print(f"replaying {args.replay} -> {args.interface}:{args.channel}")
    t0 = None
    wall0 = time.monotonic()
    try:
        for msg in reader:
            if msg.is_error_frame:
                continue
            if t0 is None:
                t0 = msg.timestamp
            target = wall0 + (msg.timestamp - t0)
            delay = target - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            bus.send(msg)
    except KeyboardInterrupt:
        pass
    finally:
        if bus is not None:
            bus.shutdown()


# --------------------------------------------------------------------------- #
# entry point
# --------------------------------------------------------------------------- #
def main() -> None:
    p = argparse.ArgumentParser(description="J1939 generator engine ECU simulator")
    p.add_argument("--interface", default="pcan",
                   help="python-can interface: pcan, socketcan, virtual, vector, kvaser ...")
    p.add_argument("--channel", default="PCAN_USBBUS1",
                   help="PCAN_USBBUS1 / PCAN_USBBUS2 / can0 / vcan0")
    p.add_argument("--bitrate", type=int, default=250000,
                   help="J1939 default 250000; some gensets use 500000")
    p.add_argument("--fd", action="store_true", help="CAN-FD mode")
    p.add_argument("--data-bitrate", type=int, default=2000000)
    p.add_argument("--sa", type=lambda x: int(x, 0), default=0x00,
                   help="source address (default 0x00 = Engine #1)")
    p.add_argument("--mode", choices=["sim", "monitor", "replay"], default="sim")
    p.add_argument("--config", default=str(Path(__file__).with_name("config.json")))
    p.add_argument("--profile", choices=["50hz", "60hz"], default=None)
    p.add_argument("--load", type=float, default=0.0, help="initial load percent")
    p.add_argument("--rpm", type=float, default=None, help="governor speed")
    p.add_argument("--auto-start", action="store_true",
                   help="start already hot at rated speed (skip crank/idle)")
    p.add_argument("--replay", default=None, help="capture file for replay mode")
    p.add_argument("--record", default=None, help="write TX/RX to an ASC log")
    p.add_argument("--dry-run", action="store_true", help="no hardware, print frames")
    p.add_argument("--no-claim", action="store_true",
                   help="do not send Address Claimed at startup")
    p.add_argument("--duration", type=float, default=0.0,
                   help="run for N seconds then exit (0 = forever)")
    p.add_argument("--verbose", "-v", action="store_true", help="print RX frames")
    args = p.parse_args()

    cfg: dict = {}
    if args.config and Path(args.config).exists():
        try:
            cfg = json.loads(Path(args.config).read_text(encoding="utf-8"))
        except json.JSONDecodeError as exc:
            sys.exit(f"config parse error: {exc}")

    if args.mode == "monitor":
        run_monitor(args)
    elif args.mode == "replay":
        if not args.replay:
            p.error("--mode replay requires --replay <file>")
        run_replay(args)
    else:
        run_sim(args, cfg)


if __name__ == "__main__":
    main()
