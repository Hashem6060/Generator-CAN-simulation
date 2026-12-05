"""
engine.py — lightweight generator engine model.

Not a physics engine. It produces plausible, monotonic J1939 signals for a
genset: crank -> idle -> rated speed under load -> cooldown -> stop.

The model is deterministic given a seed; small Gaussian jitter is added at read
time so frames breathe like a real ECU.
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field
from enum import Enum


class State(str, Enum):
    OFF = "OFF"
    CRANK = "CRANK"
    IDLE = "IDLE"
    RUN = "RUN"
    COOLDOWN = "COOLDOWN"
    STOPPING = "STOPPING"


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v

RUNNING_RPM = 300.0            # above this the engine runs and the alternator charges

# Live signals the operator can force, regardless of what the model computes.
# key, label, unit, min, max (ranges follow the J1939 SPN limits)
SIGNALS = (
    ("rpm", "Engine speed", "rpm", 0.0, 4000.0),
    ("load_pct", "Load", "%", 0.0, 100.0),
    ("coolant_c", "Coolant temp", "C", -40.0, 210.0),
    ("oil_c", "Oil temp", "C", -40.0, 210.0),
    ("oil_kpa", "Oil pressure", "kPa", 0.0, 1000.0),
    ("fuel_lph", "Fuel rate", "L/h", 0.0, 500.0),
    ("fuel_pct", "Fuel level", "%", 0.0, 100.0),
    ("battery_v", "Battery", "V", 0.0, 36.0),
    ("alt_v", "Alternator", "V", 0.0, 36.0),
)
SIGNAL_RANGE = {k: (lo, hi) for k, _label, _unit, lo, hi in SIGNALS}


@dataclass
class EngineConfig:
    # speed / timing
    rated_rpm: float = 1500.0       # 1500 = 50 Hz (4-pole), 1800 = 60 Hz
    idle_rpm: float = 800.0
    crank_rpm: float = 220.0
    crank_time_s: float = 1.2
    idle_time_s: float = 3.0
    cooldown_time_s: float = 8.0
    rpm_accel: float = 1400.0       # rpm per second
    rpm_decel: float = 1000.0
    load_rate: float = 45.0         # percent per second

    # temperatures (deg C)
    ambient_c: float = 25.0
    coolant_rated_c: float = 82.0
    oil_rated_c: float = 96.0
    fuel_c: float = 30.0
    inlet_c: float = 30.0
    intercooler_c: float = 35.0
    turbo_oil_c: float = 90.0

    # pressures / flows
    oil_press_idle_kpa: float = 180.0
    oil_press_rated_kpa: float = 420.0
    fuel_rate_idle_lph: float = 1.8
    fuel_rate_rated_lph: float = 42.0
    fuel_delivery_kpa: float = 350.0
    coolant_press_kpa: float = 90.0
    crankcase_kpa: float = 0.4

    # levels (percent)
    fuel_level_pct: float = 75.0
    fuel_tank_l: float = 200.0      # tank size; fuel_level_pct falls as fuel is burned
    fuel_low_pct: float = 20.0      # amber warning at or below this level
    coolant_level_pct: float = 90.0
    oil_level_pct: float = 80.0

    # electrical (V). Defaults are a 24 V system; set the 12 V values for a 12 V engine.
    battery_rest_v: float = 25.2    # engine off
    cranking_v: float = 18.0        # while cranking
    charge_v: float = 27.6          # alternator regulated output while running
    alternator_ok: bool = True      # False = alternator fault, battery is not charged
    battery_low_v: float = 20.0     # amber, SPN 168 FMI 4
    battery_high_v: float = 31.0    # amber, SPN 168 FMI 3

    # DM1 thresholds
    coolant_warn_c: float = 98.0
    coolant_shutdown_c: float = 105.0   # red stop, SPN 110 FMI 0
    oil_press_warn_kpa: float = 120.0

    # friction / misc
    friction_pct: float = 10.0
    seed: int = 1234

    @classmethod
    def from_dict(cls, d: dict) -> "EngineConfig":
        known = set(cls.__dataclass_fields__)
        return cls(**{k: v for k, v in d.items() if k in known})


@dataclass
class EngineModel:
    cfg: EngineConfig
    state: State = State.OFF
    t: float = 0.0
    state_t: float = 0.0
    rpm: float = 0.0
    load_pct: float = 0.0
    load_setpoint: float = 0.0
    governor_rpm: float = 0.0
    coolant_c: float = 0.0
    oil_c: float = 0.0
    battery_v: float = 0.0          # runtime battery voltage (V), follows charge/rest/crank
    overrides: dict[str, float] = field(default_factory=dict)   # signal key -> forced value
    _rng: random.Random | None = None

    def __post_init__(self) -> None:
        self._rng = random.Random(self.cfg.seed)
        self.coolant_c = self.cfg.ambient_c
        self.oil_c = self.cfg.ambient_c
        self.governor_rpm = self.cfg.rated_rpm
        self.battery_v = self.cfg.battery_rest_v

    # ------------------------------------------------------------------ #
    # operator controls
    # ------------------------------------------------------------------ #
    def start(self) -> None:
        if self.state in (State.OFF, State.STOPPING) and self.cfg.fuel_level_pct > 0:
            self._enter(State.CRANK)

    def stop(self) -> None:
        if self.state in (State.CRANK, State.IDLE, State.RUN):
            self._enter(State.COOLDOWN)

    def set_load(self, pct: float) -> None:
        self.load_setpoint = clamp(pct, 0.0, 100.0)

    def set_governor(self, rpm: float) -> None:
        self.governor_rpm = clamp(rpm, self.cfg.idle_rpm, self.cfg.rated_rpm * 1.10)

    def set_override(self, key: str, value: float) -> float:
        """Force a live signal to `value` (clamped to its range). Returns the value used."""
        lo, hi = SIGNAL_RANGE[key]
        self.overrides[key] = clamp(value, lo, hi)
        return self.overrides[key]

    def clear_override(self, key: str) -> None:
        self.overrides.pop(key, None)

    def signal(self, key: str) -> float:
        """Current (un-jittered) value of a live signal."""
        return {
            "rpm": self.rpm, "load_pct": self.load_pct, "coolant_c": self.coolant_c,
            "oil_c": self.oil_c, "oil_kpa": self.oil_press_kpa(),
            "fuel_lph": self.fuel_rate_lph(), "fuel_pct": self.cfg.fuel_level_pct,
            "battery_v": self.battery_v, "alt_v": self.alternator_v(),
        }[key]

    def force_run(self, load_pct: float = 0.0, rpm: float | None = None) -> None:
        """Jump straight to a hot engine at rated speed — skips crank/idle."""
        if rpm is not None:
            self.governor_rpm = rpm
        self.load_pct = clamp(load_pct, 0.0, 100.0)
        self.load_setpoint = self.load_pct
        self.rpm = self.governor_rpm
        self.coolant_c = self.cfg.coolant_rated_c
        self.oil_c = self.cfg.oil_rated_c
        self._enter(State.RUN)

    def _enter(self, s: State) -> None:
        self.state = s
        self.state_t = 0.0

    # ------------------------------------------------------------------ #
    # integration
    # ------------------------------------------------------------------ #
    def update(self, dt: float) -> None:
        dt = clamp(dt, 0.0, 0.25)
        self.t += dt
        self.state_t += dt
        c = self.cfg

        target_load = 0.0
        target_rpm = 0.0

        if self.state == State.CRANK:
            target_rpm = c.crank_rpm
            if self.state_t >= c.crank_time_s:
                self._enter(State.IDLE)
                target_rpm = c.idle_rpm
        elif self.state == State.IDLE:
            target_rpm = c.idle_rpm
            if self.state_t >= c.idle_time_s:
                self._enter(State.RUN)
                target_rpm = self.governor_rpm
        elif self.state == State.RUN:
            target_rpm = self.governor_rpm
            target_load = self.load_setpoint
        elif self.state == State.COOLDOWN:
            target_rpm = c.idle_rpm
            if self.state_t >= c.cooldown_time_s:
                self._enter(State.STOPPING)
        elif self.state == State.STOPPING:
            target_rpm = 0.0
            if self.rpm <= 1.0:
                self._enter(State.OFF)

        # speed slew
        if self.rpm < target_rpm:
            self.rpm = min(target_rpm, self.rpm + c.rpm_accel * dt)
        else:
            self.rpm = max(target_rpm, self.rpm - c.rpm_decel * dt)

        # load slew
        if self.load_pct < target_load:
            self.load_pct = min(target_load, self.load_pct + c.load_rate * dt)
        else:
            self.load_pct = max(target_load, self.load_pct - c.load_rate * dt)

        # operator overrides replace the computed speed and load
        ov = self.overrides
        if "rpm" in ov:
            self.rpm = ov["rpm"]
        if "load_pct" in ov:
            self.load_pct = ov["load_pct"]

        # thermal lag
        rpm_frac = self.rpm / c.rated_rpm if c.rated_rpm else 0.0
        load_frac = self.load_pct / 100.0
        cool_eq = c.ambient_c + (c.coolant_rated_c - c.ambient_c) * clamp(
            0.30 * rpm_frac + 0.70 * load_frac, 0.0, 1.0)
        self.coolant_c += (cool_eq - self.coolant_c) * clamp(dt / 55.0, 0.0, 1.0)

        oil_eq = c.ambient_c + (c.oil_rated_c - c.ambient_c) * clamp(
            0.35 * rpm_frac + 0.65 * load_frac, 0.0, 1.0)
        self.oil_c += (oil_eq - self.oil_c) * clamp(dt / 80.0, 0.0, 1.0)
        if "coolant_c" in ov:
            self.coolant_c = ov["coolant_c"]
        if "oil_c" in ov:
            self.oil_c = ov["oil_c"]

        # fuel burn from the tank; empty tank starves the engine
        if "fuel_pct" in ov:
            c.fuel_level_pct = ov["fuel_pct"]
        elif c.fuel_tank_l > 0:
            burn_pct = self.fuel_rate_lph() * dt / 3600.0 / c.fuel_tank_l * 100.0
            c.fuel_level_pct = max(0.0, c.fuel_level_pct - burn_pct)
        if c.fuel_level_pct <= 0.0 and self.state in (State.CRANK, State.IDLE, State.RUN):
            self._enter(State.STOPPING)

        # battery voltage: rest, cranking, or alternator charging
        if self.state == State.CRANK:
            v_target = c.cranking_v
        elif self.rpm > RUNNING_RPM and c.alternator_ok:
            v_target = c.charge_v
        else:
            v_target = c.battery_rest_v
        self.battery_v += (v_target - self.battery_v) * clamp(dt / 2.0, 0.0, 1.0)
        if "battery_v" in ov:
            self.battery_v = ov["battery_v"]

    # ------------------------------------------------------------------ #
    # signal accessors (jittered)
    # ------------------------------------------------------------------ #
    def rpm_out(self) -> float:
        return max(0.0, self.rpm + self._rng.gauss(0.0, 0.5))

    def load_out(self) -> float:
        return clamp(self.load_pct + self._rng.gauss(0.0, 0.4), 0.0, 100.0)

    def alternator_v(self) -> float:
        """Alternator potential on J1939 (SPN 167): charge voltage when running, else 0."""
        if "alt_v" in self.overrides:
            return self.overrides["alt_v"]
        return self.cfg.charge_v if (self.rpm > RUNNING_RPM and self.cfg.alternator_ok) else 0.0

    def torque_pct(self) -> float:
        return clamp(self.load_out() - self.cfg.friction_pct * 0.3, -125.0, 125.0)

    def demand_pct(self) -> float:
        return self.load_out()

    def friction_pct(self) -> float:
        return self.cfg.friction_pct

    def starter_mode(self) -> int:
        return 1 if self.state == State.CRANK else 0

    def torque_mode(self) -> int:
        if self.state in (State.CRANK, State.IDLE):
            return 0        # low idle governor
        if self.state == State.RUN:
            return 9        # high speed governor
        return 15           # not available

    def oil_press_kpa(self) -> float:
        if "oil_kpa" in self.overrides:
            return self.overrides["oil_kpa"]
        c = self.cfg
        frac = clamp(self.rpm / c.rated_rpm, 0.0, 1.0) if c.rated_rpm else 0.0
        p = c.oil_press_idle_kpa + (c.oil_press_rated_kpa - c.oil_press_idle_kpa) * frac
        p += 25.0 * (self.load_pct / 100.0)
        return clamp(p, 0.0, 1000.0)

    def fuel_rate_lph(self) -> float:
        if "fuel_lph" in self.overrides:
            return self.overrides["fuel_lph"]
        c = self.cfg
        if self.state == State.OFF:
            return 0.0
        rpm_frac = clamp(self.rpm / c.rated_rpm, 0.0, 1.0) if c.rated_rpm else 0.0
        load_frac = self.load_pct / 100.0
        return c.fuel_rate_idle_lph + (c.fuel_rate_rated_lph - c.fuel_rate_idle_lph) * clamp(
            0.25 * rpm_frac + 0.75 * load_frac, 0.0, 1.0)

    def dm1(self) -> tuple[int, list[tuple[int, int, int]]]:
        """Return (lamp_status_byte, dtc_list). build_dm1 sends dtcs[0] only: red stop first.

        Lamp bits (J1939-73): red stop 0x04, amber warning 0x10.
        """
        c = self.cfg
        red: list[tuple[int, int, int]] = []
        amber: list[tuple[int, int, int]] = []
        if self.coolant_c >= c.coolant_shutdown_c:
            red.append((110, 0, 1))                  # coolant above normal, most severe
        if self.rpm > RUNNING_RPM and self.oil_press_kpa() < c.oil_press_warn_kpa:
            red.append((100, 1, 1))                  # oil pressure below normal
        if c.coolant_shutdown_c > self.coolant_c >= c.coolant_warn_c:
            amber.append((110, 16, 1))               # coolant above normal, moderate
        if c.fuel_level_pct <= c.fuel_low_pct:
            amber.append((96, 17, 1))                # fuel level low
        if self.battery_v < c.battery_low_v:
            amber.append((168, 4, 1))                # electrical potential below normal
        elif self.battery_v > c.battery_high_v:
            amber.append((168, 3, 1))                # electrical potential above normal
        if red:
            return 0x14, red + amber                 # red stop + amber warning
        if amber:
            return 0x10, amber
        return 0, []
