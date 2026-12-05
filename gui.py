"""
gui.py — tkinter front end for the J1939 genset engine simulator.

Pick an engine preset (engines/*.json), edit its parameters, drive the engine
with the operator controls, and transmit the J1939 set on a PEAK PCAN-USB (or
any python-can interface). Simulation logic lives in session.py.

  python gui.py
"""

from __future__ import annotations

import contextlib
import dataclasses
import io
import time
import tkinter as tk
from tkinter import messagebox, ttk

import session as s
from engine import SIGNALS, SIGNAL_RANGE, EngineConfig, clamp

TICK_MS = 5
REFRESH_MS = 200
LOG_MAX_LINES = 500
PARAM_COLS = 3

# seed only seeds the RNG at model creation, so it is not editable here.
PARAM_FIELDS = [f.name for f in dataclasses.fields(EngineConfig) if f.name != "seed"]
STATUS_FIELDS = [
    ("state", "State"), ("rpm", "Engine speed"), ("governor", "Governor setpoint"),
    ("load", "Load"), ("coolant", "Coolant"), ("oil_c", "Oil temp"),
    ("oil_kpa", "Oil pressure"), ("fuel_lph", "Fuel rate"), ("fuel_pct", "Fuel level"),
    ("battery_v", "Battery"), ("alt_v", "Alternator"), ("bus", "Bus"),
]


class App(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("genset_can_sim - J1939 engine simulator")
        self.presets = {p.name: p for p in s.list_presets()}
        if not self.presets:
            raise SystemExit(f"no engine presets in {s.ENGINES_DIR}")
        rates, no_fault = s.load_base_config()
        first = next(iter(self.presets.values()))
        self.session = s.Session(s.load_engine(first), rates, no_fault)
        self._build(first)
        self._reload_params()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(TICK_MS, self._tick)
        self.after(REFRESH_MS, self._refresh)

    # ------------------------------------------------------------------ #
    # layout
    # ------------------------------------------------------------------ #
    def _build(self, first: s.Preset) -> None:
        pad = {"padx": 6, "pady": 3}

        eng = ttk.LabelFrame(self, text="Engine")
        eng.grid(row=0, column=0, columnspan=2, sticky="ew", **pad)
        self.engine_var = tk.StringVar(value=first.name)
        box = ttk.Combobox(eng, textvariable=self.engine_var, values=list(self.presets),
                           state="readonly", width=34)
        box.grid(row=0, column=0, sticky="w", padx=6, pady=4)
        box.bind("<<ComboboxSelected>>", lambda _e: self._select_engine())
        self.desc_var = tk.StringVar(value=first.description)
        ttk.Label(eng, textvariable=self.desc_var).grid(row=0, column=1, sticky="w", padx=6)

        conn = ttk.LabelFrame(self, text="Bus")
        conn.grid(row=1, column=0, sticky="nsew", **pad)
        self.iface_var = tk.StringVar(value="pcan")
        self.chan_var = tk.StringVar(value="PCAN_USBBUS1")
        self.bitrate_var = tk.StringVar(value="250000")
        self.sa_var = tk.StringVar(value=f"0x{first.sa:02X}")
        self.dry_var = tk.BooleanVar(value=False)
        for i, (label, var) in enumerate([("Interface", self.iface_var),
                                          ("Channel", self.chan_var),
                                          ("Bitrate", self.bitrate_var),
                                          ("Source addr", self.sa_var)]):
            ttk.Label(conn, text=label).grid(row=i, column=0, sticky="w", padx=6, pady=2)
            ttk.Entry(conn, textvariable=var, width=18).grid(row=i, column=1, sticky="ew",
                                                             padx=6, pady=2)
        ttk.Checkbutton(conn, text="Dry run (no hardware)", variable=self.dry_var).grid(
            row=4, column=0, columnspan=2, sticky="w", padx=6)
        self.connect_btn = ttk.Button(conn, text="Connect", command=self._toggle_connect)
        self.connect_btn.grid(row=5, column=0, sticky="ew", padx=6, pady=4)
        ttk.Button(conn, text="Send address claim", command=self._claim).grid(
            row=5, column=1, sticky="ew", padx=6, pady=4)

        stat = ttk.LabelFrame(self, text="Engine status")
        stat.grid(row=1, column=1, sticky="nsew", **pad)
        self.status_vars: dict[str, tk.StringVar] = {}
        for i, (key, label) in enumerate(STATUS_FIELDS):
            var = tk.StringVar(value="-")
            self.status_vars[key] = var
            ttk.Label(stat, text=label).grid(row=i, column=0, sticky="w", padx=6, pady=1)
            ttk.Label(stat, textvariable=var, font=("Consolas", 10)).grid(
                row=i, column=1, sticky="w", padx=6, pady=1)

        cmd = ttk.LabelFrame(self, text="Operator commands")
        cmd.grid(row=2, column=0, columnspan=2, sticky="ew", **pad)
        self.load_var = tk.StringVar(value="0")
        self.gov_var = tk.StringVar(value="1500")
        ttk.Button(cmd, text="Start (crank)", command=self._start).grid(
            row=0, column=0, sticky="ew", padx=6, pady=3)
        ttk.Button(cmd, text="Stop (cooldown)", command=self._stop).grid(
            row=0, column=1, sticky="ew", padx=6, pady=3)
        ttk.Button(cmd, text="Hot start at rated speed (uses load below)",
                   command=self._force_run).grid(row=0, column=2, columnspan=2, sticky="ew",
                                                 padx=6, pady=3)
        ttk.Label(cmd, text="Load %").grid(row=1, column=0, sticky="e", padx=6)
        ttk.Entry(cmd, textvariable=self.load_var, width=10).grid(row=1, column=1, sticky="w")
        ttk.Button(cmd, text="Set load", command=self._set_load).grid(
            row=1, column=2, sticky="ew", padx=6)
        ttk.Button(cmd, text="Load -10", command=lambda: self._nudge_load(-10)).grid(
            row=1, column=3, sticky="ew", padx=2)
        ttk.Button(cmd, text="Load +10", command=lambda: self._nudge_load(10)).grid(
            row=1, column=4, sticky="ew", padx=2)
        ttk.Label(cmd, text="Governor rpm").grid(row=2, column=0, sticky="e", padx=6)
        ttk.Entry(cmd, textvariable=self.gov_var, width=10).grid(row=2, column=1, sticky="w")
        ttk.Button(cmd, text="Set governor", command=self._set_governor).grid(
            row=2, column=2, sticky="ew", padx=6)
        ttk.Button(cmd, text="Gov -50", command=lambda: self._nudge_governor(-50)).grid(
            row=2, column=3, sticky="ew", padx=2)
        ttk.Button(cmd, text="Gov +50", command=lambda: self._nudge_governor(50)).grid(
            row=2, column=4, sticky="ew", padx=2)

        live = ttk.LabelFrame(self, text="Live signal control (tick a signal to force its value)")
        live.grid(row=3, column=0, columnspan=2, sticky="ew", **pad)
        self.ov_on: dict[str, tk.BooleanVar] = {}
        self.ov_val: dict[str, tk.StringVar] = {}
        self.ov_scale: dict[str, ttk.Scale] = {}
        for i, (key, label, unit, lo, hi) in enumerate(SIGNALS):
            on = tk.BooleanVar(value=False)
            val = tk.StringVar(value="0.0")
            self.ov_on[key], self.ov_val[key] = on, val
            ttk.Checkbutton(live, text=f"{label} ({unit})", variable=on, width=24,
                            command=lambda k=key: self._override_toggled(k)).grid(
                row=i, column=0, sticky="w", padx=6)
            scale = ttk.Scale(live, from_=lo, to=hi, length=420,
                              command=lambda v, k=key: self._override_slid(k, float(v)))
            scale.grid(row=i, column=1, sticky="ew", padx=6, pady=1)
            self.ov_scale[key] = scale
            entry = ttk.Entry(live, textvariable=val, width=10)
            entry.grid(row=i, column=2, padx=6)
            entry.bind("<Return>", lambda _e, k=key: self._override_typed(k))
        live.columnconfigure(1, weight=1)

        form = ttk.LabelFrame(self, text="Engine parameters (selected preset)")
        form.grid(row=4, column=0, columnspan=2, sticky="ew", **pad)
        self.param_vars: dict[str, tk.StringVar] = {}
        for i, name in enumerate(PARAM_FIELDS):
            r, c = divmod(i, PARAM_COLS)
            var = tk.StringVar()
            self.param_vars[name] = var
            ttk.Label(form, text=name).grid(row=r, column=c * 2, sticky="e", padx=(8, 2), pady=1)
            ttk.Entry(form, textvariable=var, width=10).grid(
                row=r, column=c * 2 + 1, sticky="w", padx=(0, 8), pady=1)
        btn_row = (len(PARAM_FIELDS) + PARAM_COLS - 1) // PARAM_COLS
        ttk.Button(form, text="Apply to running engine", command=self._apply_params).grid(
            row=btn_row, column=0, columnspan=3, sticky="ew", padx=8, pady=4)
        ttk.Button(form, text="Reload from preset", command=self._reload_params).grid(
            row=btn_row, column=3, columnspan=3, sticky="ew", padx=8, pady=4)

        self.log_text = tk.Text(self, height=8, width=110, state="disabled")
        self.log_text.grid(row=5, column=0, columnspan=2, sticky="nsew", **pad)

        self.columnconfigure(0, weight=1)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(5, weight=1)

    # ------------------------------------------------------------------ #
    # log and error helpers
    # ------------------------------------------------------------------ #
    def log(self, msg: str) -> None:
        self.log_text.configure(state="normal")
        self.log_text.insert("end", f"{time.strftime('%H:%M:%S')} {msg}\n")
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > LOG_MAX_LINES:
            self.log_text.delete("1.0", f"{lines - LOG_MAX_LINES}.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _run(self, action: str, fn) -> bool:
        try:
            fn()
            return True
        except Exception as exc:
            self.log(f"{action} failed: {exc}")
            messagebox.showerror(action, str(exc))
            return False

    def _float(self, var: tk.StringVar, name: str) -> float:
        try:
            return float(var.get())
        except ValueError:
            raise ValueError(f"{name}: not a number: {var.get()!r}") from None

    # ------------------------------------------------------------------ #
    # bus
    # ------------------------------------------------------------------ #
    def _toggle_connect(self) -> None:
        if self.session.connected:
            self.session.disconnect()
            self.log("disconnected")
            return

        def connect() -> None:
            self.session.connect(interface=self.iface_var.get().strip(),
                                 channel=self.chan_var.get().strip(),
                                 bitrate=int(self.bitrate_var.get()),
                                 sa=int(self.sa_var.get(), 0),
                                 dry_run=self.dry_var.get())
            self.log(f"connected: {self.iface_var.get()}:{self.chan_var.get()} "
                     f"@ {self.bitrate_var.get()} bps, sa={self.sa_var.get()}")

        self._run("connect", connect)

    def _claim(self) -> None:
        if self._run("address claim", self.session.send_address_claim):
            self.log("address claimed sent")

    # ------------------------------------------------------------------ #
    # engine selection and parameters
    # ------------------------------------------------------------------ #
    def _select_engine(self) -> None:
        preset = self.presets[self.engine_var.get()]

        def select() -> None:
            self.session.set_engine(s.load_engine(preset))
            self.desc_var.set(preset.description)
            self._reload_params()
            self._reset_overrides()
            self.sa_var.set(f"0x{preset.sa:02X}")
            if self.session.connected:
                self.log("source address changes on next connect")
            self.log(f"engine: {preset.name} (reset to OFF)")

        self._run("load preset", select)

    def _reload_params(self) -> None:
        cfg = self.session.model.cfg
        for name, var in self.param_vars.items():
            var.set(str(getattr(cfg, name)))

    def _apply_params(self) -> None:
        def apply() -> None:
            cfg = self.session.model.cfg
            values: dict[str, float] = {}
            for n, v in self.param_vars.items():
                if isinstance(getattr(cfg, n), bool):
                    values[n] = 1.0 if v.get().strip().lower() in ("1", "true", "yes", "on") else 0.0
                else:
                    values[n] = self._float(v, n)
            self.session.set_params(values)
            self.log("parameters applied to running engine")

        self._run("apply parameters", apply)

    # ------------------------------------------------------------------ #
    # live signal overrides
    # ------------------------------------------------------------------ #
    def _override_toggled(self, key: str) -> None:
        model = self.session.model
        if self.ov_on[key].get():
            # start from the current value so forcing it does not jump
            value = clamp(model.signal(key), *SIGNAL_RANGE[key])
            self.ov_scale[key].set(value)
            self.ov_val[key].set(f"{value:.1f}")
            model.set_override(key, value)
        else:
            model.clear_override(key)

    def _override_slid(self, key: str, value: float) -> None:
        self.ov_val[key].set(f"{value:.1f}")
        if self.ov_on[key].get():
            self.session.model.set_override(key, value)

    def _override_typed(self, key: str) -> None:
        def apply() -> None:
            value = clamp(self._float(self.ov_val[key], key), *SIGNAL_RANGE[key])
            self.ov_scale[key].set(value)
            self.ov_val[key].set(f"{value:.1f}")
            if self.ov_on[key].get():
                self.session.model.set_override(key, value)

        self._run(f"set {key}", apply)

    def _reset_overrides(self) -> None:
        for var in self.ov_on.values():
            var.set(False)

    # ------------------------------------------------------------------ #
    # operator commands
    # ------------------------------------------------------------------ #
    def _start(self) -> None:
        if self.session.model.cfg.fuel_level_pct <= 0:
            self.log("start refused: fuel tank empty")
            return
        self._run("start", self.session.model.start)
        self.log("start (crank)")

    def _stop(self) -> None:
        self._run("stop", self.session.model.stop)
        self.log("stop (cooldown)")

    def _force_run(self) -> None:
        load = self._float(self.load_var, "load")
        if self._run("hot start", lambda: self.session.model.force_run(load_pct=load)):
            self.log(f"hot start at rated speed, load {load:.0f} %")

    def _set_load(self) -> None:
        self._run("set load",
                  lambda: self.session.model.set_load(self._float(self.load_var, "load")))

    def _nudge_load(self, delta: float) -> None:
        self._run("load",
                  lambda: self.session.model.set_load(self.session.model.load_setpoint + delta))

    def _set_governor(self) -> None:
        self._run("set governor",
                  lambda: self.session.model.set_governor(self._float(self.gov_var, "governor")))

    def _nudge_governor(self, delta: float) -> None:
        self._run("governor",
                  lambda: self.session.model.set_governor(self.session.model.governor_rpm + delta))

    # ------------------------------------------------------------------ #
    # loops
    # ------------------------------------------------------------------ #
    def _tick(self) -> None:
        buf = io.StringIO()
        try:
            with contextlib.redirect_stderr(buf):
                self.session.tick(time.monotonic())
        except Exception as exc:
            # stop transmitting rather than repeat the same error every tick
            self.session.disconnect()
            self.log(f"transmit stopped, tick error: {exc}")
        for line in buf.getvalue().splitlines():
            if line.strip():
                self.log(line)
        self.after(TICK_MS, self._tick)

    def _refresh(self) -> None:
        st = self.session.status()
        bus = "connected" if st["connected"] else "disconnected"
        values = {
            "state": st["state"],
            "rpm": f"{st['rpm']:.0f} rpm",
            "governor": f"{st['governor']:.0f} rpm",
            "load": f"{st['load']:.1f} % (setpoint {st['load_sp']:.0f} %)",
            "coolant": f"{st['coolant']:.1f} C",
            "oil_c": f"{st['oil_c']:.1f} C",
            "oil_kpa": f"{st['oil_kpa']:.0f} kPa",
            "fuel_lph": f"{st['fuel_lph']:.1f} L/h",
            "fuel_pct": f"{st['fuel_pct']:.1f} %",
            "battery_v": f"{st['battery_v']:.2f} V",
            "alt_v": f"{st['alt_v']:.2f} V",
            "bus": f"{bus}  sent {st['sent']}  dropped {st['dropped']}  reopens {st['reopens']}",
        }
        for key, text in values.items():
            self.status_vars[key].set(text)
        self.connect_btn.configure(text="Disconnect" if st["connected"] else "Connect")
        self.after(REFRESH_MS, self._refresh)

    def _on_close(self) -> None:
        self.session.disconnect()
        self.destroy()


def main() -> None:
    App().mainloop()


if __name__ == "__main__":
    main()
