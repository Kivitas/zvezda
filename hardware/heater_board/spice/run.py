#!/usr/bin/env python3
"""Run the ngspice decks headless, check them, and write results/*.txt and results/*.png.

Usage (from any directory):  python3 hardware/heater_board/spice/run.py
Needs ngspice, numpy and matplotlib. Exit status is non-zero if a check fails.
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
FAILED: list[str] = []


def check(name: str, ok: bool) -> str:
    if not ok:
        FAILED.append(name)
    return f"[{'PASS' if ok else 'FAIL'}] {name}"


def ngspice(deck: str) -> str:
    proc = subprocess.run(["ngspice", "-b", deck], cwd=HERE, capture_output=True, text=True, check=True)
    out = proc.stdout + proc.stderr
    if re.search(r"(?im)^\s*(error|fatal)\b|aborted|timestep too small", out):
        raise SystemExit(f"ngspice error in {deck}:\n{out}")
    return out


def switch(model: str, duty: float, fly: int = 1) -> tuple[dict[str, float], np.ndarray]:
    deck = (HERE / "mosfet_switch.cir").read_text()
    deck = deck.replace(".param DUTY=0.714", f".param DUTY={duty}").replace(".param FLY=1", f".param FLY={fly}")
    deck = deck.replace("M1    d gate 0 AO3400A_TYP", f"M1    d gate 0 {model}")
    (HERE / "_run.cir").write_text(deck)
    out = ngspice("_run.cir")
    meas = {k: float(v) for k, v in re.findall(r"(?m)^(\w+)\s*=\s*([-+\d.eE]+)", out)}
    wave = np.loadtxt(RES / "mosfet_wave.txt", skiprows=1)
    (HERE / "_run.cir").unlink()
    return meas, wave


def edge_ns(t: np.ndarray, v: np.ndarray, t0: float, lo: float, hi: float, rising: bool) -> float:
    """10-90 % (or 90-10 %) time of the first edge after t0, ns."""
    m = (t > t0 - 2e-6) & (t < t0 + 8e-6)
    t, v = t[m], v[m]
    a, b = (lo, hi) if rising else (hi, lo)
    first = np.argmax(v >= a) if rising else np.argmax(v <= a)
    rest = v[first:]
    second = first + (np.argmax(rest >= b) if rising else np.argmax(rest <= b))
    return float((t[second] - t[first]) * 1e9)


def run_switch() -> None:
    lines = ["ZVEZDA low-side switch, ngspice results (12 V, 2 x 10 ohm, 1 kHz)",
             "MOSFET model is a hand-fitted approximation of the AO3400A, not a vendor model.", ""]
    keys = ["p_load", "p_mos", "p_mos_peak", "p_shunt", "id_peak", "vsh_peak", "vsh_avg",
            "vds_peak", "vgs_peak", "ig_peak"]
    for model, fly in (("AO3400A_TYP", 1), ("AO3400A_MAX", 1), ("AO3400A_TYP", 0)):
        m, w = switch(model, 5.0 / 7.0, fly)
        t, vgate, vdrain = w[:, 0], w[:, 2], w[:, 3]
        t_on, t_off = 1.1e-3, 1.1e-3 + 5.0 / 7.0 * 1e-3
        fall = edge_ns(t, vdrain, t_on, 1.2, 10.8, rising=False)
        rise = edge_ns(t, vdrain, t_off, 1.2, 10.8, rising=True)
        lines.append(f"--- {model}, flyback diode {'fitted' if fly else 'REMOVED'}, duty 0.714 ---")
        lines += [f"  {k:11s} = {m[k]:.6g}" for k in keys]
        lines.append(f"  vds_fall_ns = {fall:.0f}   (turn-on, 90-10 %)")
        lines.append(f"  vds_rise_ns = {rise:.0f}   (turn-off, 10-90 %)")
        dt = m["p_mos"] * 125.0
        lines.append(f"  junction rise at 125 K/W = {dt:.1f} K")
        lines.append("  " + check(f"{model}/fly={fly}: Vds peak < 30 V", m["vds_peak"] < 30))
        lines.append("  " + check(f"{model}/fly={fly}: gate peak current <= 24 mA", m["ig_peak"] <= 0.024))
        lines.append("  " + check(f"{model}/fly={fly}: MOSFET dissipation < 0.1 W", m["p_mos"] < 0.1))
        lines.append("  " + check(f"{model}/fly={fly}: edges < 1 % of period", max(rise, fall) < 10_000))
        lines.append("")
        if model == "AO3400A_TYP" and fly:
            fig, ax = plt.subplots(3, 2, figsize=(11, 7), sharex="col")
            for col, (t0, title) in enumerate(((t_on, "turn-on"), (t_off, "turn-off"))):
                s = (t > t0 - 0.5e-6) & (t < t0 + 2.5e-6)
                x = (t[s] - t0) * 1e6
                ax[0, col].plot(x, w[s, 1], label="gate driver")
                ax[0, col].plot(x, vgate[s], label="Vgs")
                ax[0, col].legend()
                ax[0, col].set_title(title)
                ax[1, col].plot(x, vdrain[s])
                ax[2, col].plot(x, w[s, 4])
                ax[2, col].set_xlabel("time from PWM edge (us)")
            for row, label in enumerate(("gate (V)", "drain (V)", "drain current (A)")):
                ax[row, 0].set_ylabel(label)
            fig.tight_layout()
            fig.savefig(RES / "mosfet_edges.png", dpi=110)
            plt.close(fig)

    lines += ["--- duty sweep, AO3400A_TYP (power in R1+R2) ---",
              "  duty   P_load_W  P_ideal_D*7.2  P_mos_mW"]
    duties = [0.05, 0.14, 0.25, 0.5, 0.694, 0.9, 0.99]
    powers = []
    for d in duties:
        m, _ = switch("AO3400A_TYP", d)
        powers.append(m["p_load"])
        lines.append(f"  {d:5.3f}  {m['p_load']:8.3f}  {d * 7.2:8.3f}       {m['p_mos'] * 1e3:8.2f}")
    err = max(abs(p / (d * 7.2) - 1) for d, p in zip(duties, powers))
    lines.append(f"  worst deviation from D*12^2/20 = {err * 100:.1f} % (series resistance outside R1+R2)")
    lines.append("  " + check("load power within 5 % of D*V^2/R", err < 0.05))
    (RES / "mosfet_switch.txt").write_text("\n".join(lines) + "\n")
    (RES / "mosfet_wave.txt").unlink()   # large raw waveform, regenerated by this script
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.plot(duties, powers, "o-", label="ngspice")
    ax.plot([0, 1], [0, 7.2], "--", label="D * 12^2 / 20")
    ax.axhline(5.0, color="grey", lw=0.8, label="software clamp 5 W")
    ax.set_xlabel("PWM duty")
    ax.set_ylabel("heater power (W)")
    ax.legend()
    fig.tight_layout()
    fig.savefig(RES / "duty_to_watts.png", dpi=110)
    plt.close(fig)


def run_interlock() -> None:
    ngspice("interlock.cir")
    w = np.loadtxt(RES / "interlock_wave.txt", skiprows=1)
    t = w[:, 0]
    cases = [  # label, gate expected to switch
        ("PWM=0 ARM=0 OT_OK=0", False), ("PWM=0 ARM=0 OT_OK=1", False),
        ("PWM=0 ARM=1 OT_OK=0", False), ("PWM=0 ARM=1 OT_OK=1", False),
        ("PWM=1 ARM=0 OT_OK=0", False), ("PWM=1 ARM=0 OT_OK=1", False),
        ("PWM=1 ARM=1 OT_OK=0", False), ("PWM=1 ARM=1 OT_OK=1", True),
        ("GPIO5 high-Z (boot/reset), ARM=1 OT_OK=1", False),
        ("ARM wire broken, PWM=1 OT_OK=1", False),
        ("OT wire broken, PWM=1 ARM=1", False),
        ("bimetal open (hot), PWM=1 ARM=1", False),
        ("3V3 logic unpowered", False),
    ]
    lines = ["ZVEZDA interlock truth table, ngspice behavioural model",
             "(checks the wiring logic and pull-downs; it is not a model of the real IC's analog input)", "",
             f"{'window':>6}  {'case':44s} {'gate_max_V':>10} {'gate_avg_V':>10}  result"]
    for i, (label, on) in enumerate(cases):
        m = (t > i * 4e-3 + 0.2e-3) & (t < (i + 1) * 4e-3 - 0.2e-3)
        vmax = float(w[m, 5].max())
        vavg = float(np.trapezoid(w[m, 5], t[m]) / (t[m][-1] - t[m][0]))
        ok = (vmax > 2.5 and 1.0 < vavg < 2.0) if on else vmax < 0.1
        lines.append(f"{i:6d}  {label:44s} {vmax:10.3f} {vavg:10.3f}  {check(label, ok)[:6]}")
    (RES / "interlock.txt").write_text("\n".join(lines) + "\n")
    fig, ax = plt.subplots(5, 1, figsize=(11, 7), sharex=True)
    for k, label in enumerate(("PWM in", "ARM in", "OT_OK in", "3V3", "GATE")):
        ax[k].plot(t * 1e3, w[:, k + 1], lw=0.7)
        ax[k].set_ylabel(label)
        ax[k].set_ylim(-0.3, 3.6)
        for i in range(len(cases) + 1):
            ax[k].axvline(i * 4, color="grey", lw=0.4)
    for i in range(len(cases)):
        ax[0].text(i * 4 + 1.6, 3.75, str(i))
    ax[-1].set_xlabel("time (ms); window numbers as in interlock.txt")
    fig.tight_layout()
    fig.savefig(RES / "interlock.png", dpi=110)
    plt.close(fig)
    (RES / "interlock_wave.txt").unlink()


def sampling_error(duty: float, t_conv: float) -> float:
    """Worst relative error of a 64-sample INA226 average of a 1 kHz PWM current, over start phase.

    Shunt and bus conversions alternate, so shunt windows of length t_conv start every 2*t_conv.
    Each conversion is modelled as an ideal integrator. Error is relative to full-on current.
    """
    period = 1e-3

    def integral(x: np.ndarray) -> np.ndarray:  # on-time accumulated from 0 to x
        n = np.floor(x / period)
        return n * duty * period + np.minimum(x - n * period, duty * period)

    starts = np.linspace(0, period, 500)[:, None] + 2 * t_conv * np.arange(64)[None, :]
    avg = ((integral(starts + t_conv) - integral(starts)) / t_conv).mean(axis=1)
    return float(np.abs(avg - duty).max())


def run_shunt() -> None:
    ngspice("shunt.cir")
    w = np.loadtxt(RES / "shunt_dc.txt", skiprows=1)
    i, v = w[:, 0], w[:, 1]
    full_scale = 0.08192
    lines = ["ZVEZDA INA226 shunt sizing, 0.1 ohm (ngspice DC sweep + sampling calculation)", "",
             f"full-scale current = {full_scale / 0.1:.4f} A (range +/-81.92 mV)",
             f"current LSB = 2.5 uV / 0.1 ohm = {2.5e-6 / 0.1 * 1e6:.0f} uA", ""]
    for label, amps in (("heater peak, 12 V / 20.3 ohm", 0.591), ("heater average at 5 W", 0.417),
                        ("bus_5v dummy loads 22 || 27 ohm", 0.413), ("PSU current limit (fault)", 1.5)):
        vs = float(np.interp(amps, i, v))
        lines.append(f"  {label:34s} {amps:6.3f} A  {vs * 1e3:7.2f} mV  {vs / full_scale * 100:5.0f} % FS  "
                     f"{amps ** 2 * 0.1 * 1e3:6.1f} mW" + ("  SATURATES" if vs > full_scale else ""))
    lines.append("")
    lines.append("  " + check("heater peak below 80 % of range", float(np.interp(0.591, i, v)) < 0.8 * full_scale))
    lines += ["", "PWM averaging error (64 x 1.1 ms nominal, datasheet max 1.21 ms), % of peak current:"]
    worst = 0.0
    for t_conv in (0.99e-3, 1.0e-3, 1.05e-3, 1.1e-3, 1.15e-3, 1.21e-3, 1.25e-3):
        e = max(sampling_error(d, t_conv) for d in np.linspace(0.02, 0.98, 49))
        in_spec = t_conv <= 1.21e-3
        worst = max(worst, e) if in_spec else worst
        lines.append(f"  t_conv {t_conv * 1e3:5.2f} ms: {e * 100:5.2f}"
                     + ("" if in_spec else "   (above datasheet max, shown for sensitivity only)"))
    lines.append(f"  worst {worst * 100:.2f} % of peak = {worst * 7.0:.3f} W "
                 "(supervisor overcurrent margin is 0.5 W)")
    lines.append("  " + check("averaging error below 0.25 W", worst * 7.0 < 0.25))
    (RES / "shunt.txt").write_text("\n".join(lines) + "\n")
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.plot(i, v * 1e3)
    ax.axhline(81.92, color="red", lw=0.8, label="+81.92 mV full scale")
    for amps, label in ((0.413, "bus_5v"), (0.591, "heater peak")):
        ax.axvline(amps, color="grey", ls=":")
        ax.text(amps, 5, label, rotation=90, va="bottom", ha="right")
    ax.set_xlabel("load current (A)")
    ax.set_ylabel("shunt voltage (mV)")
    ax.legend()
    fig.tight_layout()
    fig.savefig(RES / "shunt.png", dpi=110)
    plt.close(fig)
    (RES / "shunt_dc.txt").unlink()


if __name__ == "__main__":
    RES.mkdir(exist_ok=True)
    run_switch()
    run_interlock()
    run_shunt()
    print("FAILED: " + ", ".join(FAILED) if FAILED else "all checks passed")
    sys.exit(1 if FAILED else 0)
