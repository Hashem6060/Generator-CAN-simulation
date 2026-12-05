"""
session.py — headless simulation session behind the GUI.

Reuses main.py's frame builder, Link (bus with fault recovery) and RX handler,
so the GUI transmits what the CLI sim mode transmits. No tkinter here.
"""

from __future__ import annotations

import argparse
import json
import time
from dataclasses import dataclass
from pathlib import Path

import j1939 as j
import main as app
from engine import EngineConfig, EngineModel

HERE = Path(__file__).resolve().parent
ENGINES_DIR = HERE / "engines"
CONFIG_PATH = HERE / "config.json"

_FIELDS = set(EngineConfig.__dataclass_fields__)


@dataclass(frozen=True)
class Preset:
    name: str
    description: str
    engine: dict            # EngineConfig fields
    sa: int = 0             # J1939 source address the engine ECU transmits as


def list_presets(folder: Path = ENGINES_DIR) -> list[Preset]:
    """Presets from engines/*.json.

    A file is either one preset (name, description, sa, engine) or a catalog: a shared
    `engine` block plus a `presets` list whose entries may override name, description,
    sa and engine fields.
    """
    out = []
    for p in sorted(folder.glob("*.json")):
        d = json.loads(p.read_text(encoding="utf-8"))
        catalog = "presets" in d
        for e in d["presets"] if catalog else [d]:
            engine = {**d.get("engine", {}), **(e.get("engine", {}) if catalog else {})}
            unknown = set(engine) - _FIELDS
            if unknown:
                raise ValueError(f"{p.name}: unknown engine keys {sorted(unknown)}")
            out.append(Preset(e.get("name", p.stem), e.get("description", d.get("description", "")),
                              engine, int(e.get("sa", d.get("sa", 0)))))
    return out


def load_engine(preset: Preset) -> EngineConfig:
    return EngineConfig.from_dict(preset.engine)


def load_base_config(path: Path = CONFIG_PATH) -> tuple[dict[str, int], int]:
    """Transmit periods (ms) and DM1 no-fault byte from config.json, as the CLI reads them."""
    cfg = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    rates = dict(app.DEFAULT_RATES_MS)
    rates.update({k: v for k, v in cfg.get("rates_ms", {}).items() if k in rates})
    no_fault = cfg.get("dm1_no_fault_byte", 0xFF)
    if isinstance(no_fault, str):
        no_fault = int(no_fault, 0)
    return rates, no_fault


class Session:
    def __init__(self, engine: EngineConfig, rates_ms: dict[str, int], no_fault: int):
        self.model = EngineModel(engine)
        self.periods = {app.PERIOD_KEYS[k]: v / 1000.0 for k, v in rates_ms.items()}
        self.no_fault = no_fault
        self.sa = j.SA_ENGINE
        self.args: argparse.Namespace | None = None
        self.link: app.Link | None = None
        self.next_tx: dict[int, float] = {}
        self.last = time.monotonic()

    @property
    def connected(self) -> bool:
        return self.link is not None

    # -- connection -------------------------------------------------------- #
    def connect(self, interface: str, channel: str, bitrate: int, sa: int,
                dry_run: bool) -> None:
        self.disconnect()
        args = argparse.Namespace(interface=interface, channel=channel, bitrate=bitrate,
                                  fd=False, data_bitrate=2000000, dry_run=dry_run,
                                  verbose=False)
        link = app.Link(args)                    # raises if the interface cannot open
        self.args, self.link, self.sa = args, link, sa
        now = time.monotonic()
        self.next_tx = {pgn: now for pgn in self.periods}
        self.last = now
        self.send_address_claim()

    def disconnect(self) -> None:
        if self.link is not None:
            self.link.close()
        self.link = None
        self.args = None

    def send_address_claim(self) -> None:
        if self.link is None:
            raise RuntimeError("not connected")
        claim = j.J1939Frame(6, j.PGN_ADDR_CLAIM, self.sa,
                             j.build_address_claim(app.DEFAULT_NAME, self.sa))
        self.link.send(claim, self.args.dry_run)

    # -- engine ------------------------------------------------------------ #
    def set_engine(self, cfg: EngineConfig) -> None:
        """Swap engine model. The new engine starts OFF."""
        self.model = EngineModel(cfg)

    def set_params(self, values: dict[str, float]) -> None:
        cfg = self.model.cfg
        for name, value in values.items():
            if name not in _FIELDS:
                raise KeyError(name)
            setattr(cfg, name, type(getattr(cfg, name))(value))

    # -- scheduler (call from the UI loop) --------------------------------- #
    def tick(self, now: float) -> None:
        self.model.update(now - self.last)
        self.last = now
        if self.link is None:
            return
        for pgn, period in self.periods.items():
            if now >= self.next_tx[pgn]:
                fr = app.build_frame(pgn, self.model, self.sa, self.no_fault)
                if fr is not None:
                    self.link.send(fr, self.args.dry_run)
                self.next_tx[pgn] += period
                if self.next_tx[pgn] < now:
                    self.next_tx[pgn] = now + period
        if self.link.bus is not None:
            app.handle_rx(self.link, self.model, self.sa, self.args, None)

    def status(self) -> dict:
        m = self.model
        link = self.link
        return {
            "state": m.state.value,
            "rpm": m.rpm,
            "governor": m.governor_rpm,
            "load": m.load_pct,
            "load_sp": m.load_setpoint,
            "coolant": m.coolant_c,
            "oil_c": m.oil_c,
            "oil_kpa": m.oil_press_kpa(),
            "fuel_lph": m.fuel_rate_lph(),
            "fuel_pct": m.cfg.fuel_level_pct,
            "battery_v": m.battery_v,
            "alt_v": m.alternator_v(),
            "connected": link is not None,
            "sent": link.sent if link else 0,
            "dropped": link.dropped if link else 0,
            "reopens": link.reopens if link else 0,
        }
