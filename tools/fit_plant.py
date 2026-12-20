#!/usr/bin/env python3
"""Fit the motor model to an identification run (JOINT_MODE_IDENTIFY) and print the
JOINT_PLANT_* lines for main/joint_config.h.

    python tools/fit_plant.py ident.txt            # also writes ident_fit.png
    python tools/fit_plant.py ident.txt --no-plot

The input is the saved serial monitor output: the lines between #IDENT_BEGIN and #IDENT_END are
used, everything else (boot messages, log lines) is ignored. With several runs in one file the last
complete one is used (--run picks another, counting from 1).

Each PWM step starts from rest. Its position is fitted with the first-order model the controller is
designed for, plus a dead time theta:
    speed(t) = v_ss * (1 - exp(-(t - theta) / tau))      for t > theta
Across the steps, the steady speeds give the gain K, the friction and a constant load:
    v_ss = K * (pwm - u_fric * sign(pwm) - u_load)
Needs numpy and scipy; matplotlib for the plot.
"""

import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
TS = 0.001            # control period of the firmware [s]
VEL_TF = 0.002        # JOINT_VEL_TF default [s]
MIN_MOVE = 20         # counts: a step that moves the joint less than this is left out of the fit


def parse_kv(line):
    out = {}
    for part in line.strip().split(",")[1:]:
        if "=" in part:
            k, v = part.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def read_runs(path):
    """All #IDENT_BEGIN..#IDENT_END blocks in the file: list of (header, status, rows)."""
    runs, rows, header, inside = [], [], {}, False
    with open(path, errors="replace") as f:
        for raw in f:
            line = ANSI.sub("", raw).strip()
            if line.startswith("#IDENT_BEGIN"):
                inside, rows, header = True, [], parse_kv(line)
            elif line.startswith("#IDENT_END"):
                if inside:
                    runs.append((header, parse_kv(line).get("status", "?"), rows))
                inside = False
            elif inside:
                parts = line.split(",")
                if len(parts) == 4:
                    try:
                        rows.append([int(p) for p in parts])
                    except ValueError:
                        pass          # header line or a line garbled by the terminal
    if inside and rows:
        runs.append((header, "incomplete (no #IDENT_END: was the capture cut off?)", rows))
    return runs


def ramp(x, tau):
    """Position of a first-order system after a unit speed step, x seconds after it starts."""
    x = np.maximum(x, 0.0)
    return x - tau * (1.0 - np.exp(-x / tau))


def find_steps(u):
    """(first, last) sample index of every run of equal, non-zero PWM."""
    steps, i, n = [], 0, len(u)
    while i < n:
        if u[i] != 0:
            j = i
            while j + 1 < n and u[j + 1] == u[i]:
                j += 1
            steps.append((i, j))
            i = j + 1
        else:
            i += 1
    return steps


def fit_step(t, p, i0, i1):
    """Fit p = p0 + v_ss * ramp(t - t0 - theta, tau) to samples i0..i1+1.
    The position logged at sample i is read just before the PWM of sample i is applied."""
    j1 = min(i1 + 1, len(t) - 1)
    tt = t[i0:j1 + 1] - t[i0]
    pp = p[i0:j1 + 1].astype(float)
    half = len(tt) // 2
    v_guess = (pp[-1] - pp[half]) / max(tt[-1] - tt[half], 1e-6)
    if v_guess == 0:
        v_guess = 1.0

    def resid(x):
        v, tau, theta, p0 = x
        return p0 + v * ramp(tt - theta, tau) - pp

    x0 = [v_guess, 0.01, 0.0005, pp[0]]
    lo = [-np.inf, 2e-4, 0.0, pp[0] - 2]
    hi = [np.inf, 0.5, 0.05, pp[0] + 2]
    r = least_squares(resid, x0, bounds=(lo, hi), x_scale=[abs(v_guess), 0.01, 0.001, 1.0])
    v, tau, theta, p0 = r.x
    # speed just before the step (should be ~0: every step is meant to start from rest)
    k0 = max(0, i0 - 20)
    v_before = (p[i0] - p[k0]) / max(t[i0] - t[k0], 1e-6) if i0 > k0 else 0.0
    return dict(v=v, tau=tau, theta=theta, p0=p0, rms=float(np.sqrt(np.mean(r.fun ** 2))),
                v_before=v_before, duration=tt[-1], tt=tt, pp=pp)


def fit_gain(u, v):
    """v = K*u - F*sign(u) - B  ->  K, u_fric = F/K, u_load = B/K."""
    u, v = np.asarray(u, float), np.asarray(v, float)
    s = np.sign(u)
    both = (s > 0).any() and (s < 0).any()
    cols = [u, -s, -np.ones_like(u)] if both and len(u) >= 3 else [u, -s]
    A = np.column_stack(cols)
    coef, *_ = np.linalg.lstsq(A, v, rcond=None)
    K, F = coef[0], coef[1]
    B = coef[2] if len(coef) > 2 else 0.0
    return K, F / K, B / K


def phase_margin(wc, theta):
    return 90.0 - math.degrees(wc * (theta + VEL_TF + TS))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("file", help="saved monitor output of a JOINT_MODE_IDENTIFY run")
    ap.add_argument("--run", type=int, default=0, help="which run in the file (1 = first; default: last)")
    ap.add_argument("--no-plot", action="store_true", help="do not write the PNG")
    ap.add_argument("--plot", help="PNG to write (default: <file>_fit.png)")
    a = ap.parse_args()

    runs = read_runs(a.file)
    if not runs:
        sys.exit("No #IDENT_BEGIN ... #IDENT_END block found. Was the firmware built with "
                 "JOINT_MODE_IDENTIFY, and was the whole output saved?")
    header, status, rows = runs[a.run - 1] if a.run else runs[-1]
    print(f"{a.file}: {len(runs)} run(s), using {'run ' + str(a.run) if a.run else 'the last'}: "
          f"{len(rows)} samples, status {status}")
    if status != "ok":
        print(f"  WARNING: the run ended with status '{status}'; fitting the steps it completed.")
    data = np.array(rows, dtype=np.int64)
    t, u, p, adc = data[:, 0] * 1e-6, data[:, 1], data[:, 2], data[:, 3]
    duty_max = float(header.get("duty_max", 624))
    reach = int(np.max(np.abs(p - p[0])))
    print(f"  the joint moved up to {reach} counts from where it started")
    if len(t) > 1 and np.any(np.diff(t) > 3 * TS):
        print(f"  note: {int(np.sum(np.diff(t) > 3 * TS))} gaps longer than 3 ms in the time column")

    steps = find_steps(u)
    if not steps:
        sys.exit("No PWM steps in the data.")
    fits = []
    for n_step, (i0, i1) in enumerate(steps, 1):
        if i1 - i0 < 10:
            print(f"  skipping a {i1 - i0 + 1}-sample step at t={t[i0]:.3f} s (too short)")
            continue
        f = fit_step(t, p, i0, i1)
        j1 = min(i1 + 1, len(p) - 1)
        f.update(n=n_step, u=int(u[i0]), i0=i0, i1=i1, adc_max=int(adc[i0:i1 + 1].max()),
                 moved=int(np.max(np.abs(p[i0:j1 + 1] - p[i0]))))
        fits.append(f)
    if not fits:
        sys.exit("No step long enough to fit.")

    # A step that hardly moved the joint (PWM below the friction, a blocked joint, no motor supply,
    # no encoder) says nothing about K or tau: leave it out.
    still = [f for f in fits if f["moved"] < MIN_MOVE]
    fits = [f for f in fits if f["moved"] >= MIN_MOVE]
    for f in still:
        print(f"  step {f['n']} (PWM {f['u']}): the joint moved only {f['moved']} counts, so it is left out")
    if len(fits) < 2:
        most = max([f["moved"] for f in fits + still])
        sys.exit(f"\nOnly {len(fits)} step(s) moved the joint {MIN_MOVE} counts or more (the most was {most}), "
                 "so there is nothing to fit. Check that:\n"
                 "  - the motor supply is on and the motor is connected to the driver;\n"
                 "  - the encoder is powered and connected (A to GPIO 1, B to GPIO 9);\n"
                 "  - the joint is free to move (not against an end stop, not blocked).\n"
                 "If only the small steps stood still, the PWM was below the friction: raise the smallest\n"
                 "JOINT_IDENT_STEPS_PCT in main/joint_config.h.")

    # Forward PWM should make the count go up. If most steps ran the other way, the encoder sign is
    # reversed: report everything as it will be once JOINT_ENCODER_SIGN is flipped.
    against = sum(1 for f in fits if f["v"] * f["u"] < 0)
    flipped = against > len(fits) - against
    if flipped:
        for f in fits:
            f["v"], f["v_before"] = -f["v"], -f["v_before"]
            f["pp"] = -f["pp"]
    K, u_fric, u_load = fit_gain([f["u"] for f in fits], [f["v"] for f in fits])
    if not K > 0:
        for f in fits:
            print(f"  step {f['n']}: PWM {f['u']}, steady speed {f['v']:.0f} counts/s")
        sys.exit(f"\nThe steady speeds above do not fit a motor (fitted K = {K:.3g}). Does a load drive the joint "
                 "(gravity)? Run the identification again with the joint in a position where it is balanced.")

    print()
    print("  step  PWM [ticks]  speed [counts/s]  K_step   tau [ms]  dead [ms]  fit rms [counts]  max ADC")
    for f in fits:
        drive = f["u"] - u_fric * np.sign(f["u"]) - u_load
        k_step = f["v"] / drive if abs(drive) > 1e-9 else float("nan")
        f["k_step"] = k_step
        print(f"  {f['n']:4d}  {f['u']:11d}  {f['v']:16.0f}  {k_step:6.2f}  {f['tau'] * 1e3:9.2f}  {f['theta'] * 1e3:9.2f}"
              f"  {f['rms']:16.2f}  {f['adc_max']:7d}")

    taus = np.array([f["tau"] for f in fits])
    thetas = np.array([f["theta"] for f in fits])
    tau, theta = float(np.median(taus)), float(np.median(thetas))

    print()
    if flipped:
        print("  ENCODER SIGN: bdc_motor_forward() made the count go DOWN. Flip JOINT_ENCODER_SIGN in")
        print("  main/joint_config.h (or swap the encoder A/B wires), then run the identification again.")
        print("  The numbers below already assume the flipped sign.")
        print()
    warnings = []
    short = [f["n"] for f in fits if f["duration"] < 5 * f["tau"]]
    if short:
        need = int(math.ceil(8 * float(np.median([f["tau"] for f in fits])) * 100) * 10)
        warnings.append(f"step(s) {', '.join(map(str, short))} lasted less than 5 time constants, so the fit "
                        f"of tau is less certain: raise JOINT_IDENT_ON_MS to about {need} ms (8 time constants)")
    for f in fits:
        n = f["n"]
        if f["tau"] >= 0.49 or f["theta"] >= 0.049:
            warnings.append(f"step {n}: the fit hit its limit (tau or dead time); check the plot")
        if abs(f["v_before"]) > 0.05 * abs(f["v"]):
            warnings.append(f"step {n} did not start from rest ({f['v_before']:.0f} counts/s before it): if the "
                            "joint was still coasting, raise JOINT_IDENT_OFF_MS; if a load (gravity) moves it while "
                            "the PWM is 0, identify in a position where the joint is balanced")
        if f["adc_max"] >= 2047:
            warnings.append(f"step {n}: the current reading clipped at 2047 (normal at the start of large steps)")
    ks = np.array([f["k_step"] for f in fits])
    if np.all(np.isfinite(ks)) and ks.min() > 0 and ks.max() / ks.min() > 1.15:
        warnings.append(f"K varies from {ks.min():.2f} to {ks.max():.2f} between steps: the motor is not linear "
                        "over this range. Tune at the speeds you will use.")
    if taus.max() / taus.min() > 1.5:
        warnings.append(f"tau varies from {taus.min() * 1e3:.1f} to {taus.max() * 1e3:.1f} ms between steps; the "
                        "median is used")
    if u_fric < 0:
        warnings.append(f"the fitted friction is negative ({u_fric:.1f} ticks): treat it as 0")
    for w in warnings:
        print("  note: " + w)
    if warnings:
        print()

    top = K * duty_max
    print("Paste into main/joint_config.h:")
    print("#define JOINT_PLANT_MEASURED 1")
    print(f"#define JOINT_PLANT_K        {K:.2f}f")
    print(f"#define JOINT_PLANT_TAU      {tau:.4f}f")
    print(f"#define JOINT_PLANT_DEADTIME {theta:.4f}f")
    print(f"#define JOINT_U_FRICTION     {max(u_fric, 0.0):.1f}f")
    if flipped:
        old_sign = int(header.get("encoder_sign", "1"))
        print(f"#define JOINT_ENCODER_SIGN   ({-old_sign:+d})    /* was ({old_sign:+d}) */")
    print()
    print(f"Top speed at full PWM: {top:.0f} counts/s, so keep JOINT_MOVE_VMAX at or below {0.6 * top:.0f}.")
    if abs(u_load) > max(2.0, 0.2 * abs(u_fric)):
        side = "positive" if u_load > 0 else "negative"
        print(f"Constant load: {u_load:.1f} ticks (pushes towards {'negative' if u_load > 0 else 'positive'} counts;"
              f" {side} PWM is needed to hold). Gravity, probably: the integrator takes care of it.")
    print()
    print("Velocity-loop bandwidth: start at 40 rad/s, then try 80 and 120 (TUNING.md, step 6).")
    print("     wc   phase margin   velocity kp   ki [ticks/count]   PWM step per encoder count")
    a_lpf = TS / (VEL_TF + TS)
    for wc in (40, 80, 120, 160, 200):
        kp = wc * tau / K
        print(f"  {wc:5d}   {phase_margin(wc, theta):8.0f} deg   {kp:11.4f}   {wc / K:16.3f}"
              f"   {kp * a_lpf / TS:12.1f} ticks")
    print("  Keep the phase margin above 50 deg. The last column is how far the PWM jumps when the encoder")
    print("  count arrives one millisecond early or late. If the motor sounds rough or u looks noisy in")
    print("  plot_moves.py, this is the cause: lower wc, or raise JOINT_VEL_TF (which costs phase margin).")

    if not a.no_plot:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            print("\n(matplotlib not installed: no plot)")
            return
        out = a.plot or str(Path(a.file).with_name(Path(a.file).stem + "_fit.png"))
        n = len(fits)
        fig, axes = plt.subplots(2, n + 1, figsize=(3.2 * (n + 1), 6), squeeze=False)
        for c, f in enumerate(fits):
            tt, pp = f["tt"], f["pp"]
            model = f["p0"] * (-1 if flipped else 1) + f["v"] * ramp(tt - f["theta"], f["tau"])
            ax = axes[0][c]
            ax.plot(tt * 1e3, pp - pp[0], ".", ms=2, color="#888888", label="measured")
            ax.plot(tt * 1e3, model - pp[0], color="#257de0", lw=1.5, label="model")
            ax.set_title(f"step {f['n']}: PWM {f['u']}", fontsize=9)
            ax.set_xlabel("ms")
            if c == 0:
                ax.set_ylabel("position change [counts]")
                ax.legend(fontsize=7, frameon=False)
            ax = axes[1][c]
            w = 5     # speed over 5 ms: a 1 ms difference only takes multiples of 1000 counts/s
            vel = (pp[w:] - pp[:-w]) / (tt[w:] - tt[:-w])
            ax.plot((tt[w:] + tt[:-w]) * 0.5e3, vel, ".", ms=2, color="#888888")
            vm = f["v"] * (1 - np.exp(-np.maximum(tt - f["theta"], 0) / f["tau"]))
            ax.plot(tt * 1e3, vm, color="#257de0", lw=1.5)
            ax.set_xlabel("ms")
            if c == 0:
                ax.set_ylabel("speed [counts/s]")
        ax = axes[0][n]
        us = np.array([f["u"] for f in fits])
        vs = np.array([f["v"] for f in fits])
        ax.plot(us, vs, "o", color="#257de0")
        uu = np.linspace(-duty_max, duty_max, 201)
        ax.plot(uu, K * (uu - u_fric * np.sign(uu) - u_load), color="#888888", lw=1)
        ax.axhline(0, color="#cccccc", lw=0.8)
        ax.axvline(0, color="#cccccc", lw=0.8)
        ax.set_title(f"K {K:.2f}, friction {u_fric:.1f} ticks", fontsize=9)
        ax.set_xlabel("PWM [ticks]")
        ax.set_ylabel("steady speed [counts/s]")
        axes[1][n].axis("off")
        fig.tight_layout()
        fig.savefig(out, dpi=110)
        print(f"\nPlot: {out}")


if __name__ == "__main__":
    main()
