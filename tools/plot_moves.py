#!/usr/bin/env python3
"""Summarise and plot closed-loop runs (JOINT_MODE_CONTROL).

    python tools/plot_moves.py run.txt                    # table of all moves + plot of move 1
    python tools/plot_moves.py run.txt --move 3           # plot move 3
    python tools/plot_moves.py wc40.txt wc80.txt          # compare runs: same move, overlaid

The input is the saved serial monitor output. The table comes from the #MOVE_SUMMARY lines the
firmware prints after every move; the plot from the samples between #MOVE_BEGIN and #MOVE_END.
A run that tripped is plotted at the trip by default. Needs matplotlib for the plot.
"""

import argparse
import re
import sys
from pathlib import Path

ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
COLS = ["t_ms", "p_ref", "pos", "v_ref", "vel", "u", "adc"]


def parse_kv(line):
    out = {}
    for part in line.strip().split(",")[1:]:
        if "=" in part:
            k, v = part.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def read_file(path):
    moves, summaries, faults = [], [], []
    cur = None
    with open(path, errors="replace") as f:
        for raw in f:
            line = ANSI.sub("", raw).strip()
            if line.startswith("#MOVE_BEGIN"):
                cur = dict(head=parse_kv(line), rows=[])
            elif line.startswith("#MOVE_END"):
                if cur is not None:
                    cur["end"] = parse_kv(line)
                    moves.append(cur)
                cur = None
            elif line.startswith("#MOVE_SUMMARY"):
                summaries.append(parse_kv(line))
            elif line.startswith("#FAULT"):
                faults.append(parse_kv(line))
            elif cur is not None:
                parts = line.split(",")
                if len(parts) == len(COLS):
                    try:
                        cur["rows"].append([int(p) for p in parts])
                    except ValueError:
                        pass
    return moves, summaries, faults


def print_table(name, summaries, faults):
    print(f"{name}:")
    if not summaries:
        print("  no #MOVE_SUMMARY lines (was the firmware built with JOINT_MODE_CONTROL?)")
    else:
        print("  move  max follow  overshoot  settle ms  final err  max PWM  at limit ms  hold PWM  max ADC  status")
        for s in summaries:
            if s.get("status", "ok") != "ok":
                settle = "-"                      # the move tripped: it never got to settle
            elif s.get("settled") != "1":
                settle = "no"                     # still outside JOINT_SETTLE_BAND at the end of the log
            else:
                settle = s.get("settle_ms", "?")
            print(f"  {s.get('n', '?'):>4}  {s.get('max_follow', '?'):>10}  {s.get('overshoot', '?'):>9}  {settle:>9}"
                  f"  {s.get('final_err', '?'):>9}  {s.get('max_u', '?'):>7}  {s.get('sat_ms', '?'):>11}"
                  f"  {s.get('rest_u', '?'):>8}  {s.get('max_adc', '?'):>7}  {s.get('status', '?')}")
    for f in faults:
        when = {"hold": f"while holding after move {f.get('move')}", "move": f"during move {f.get('move')}"}.get(
            f.get("during"), f"around move {f.get('move')}")       # older logs have no during= field
        print(f"  FAULT: {f.get('reason')} at t={f.get('t_ms', '?')} ms {when}, "
              f"position {f.get('pos')}, reference {f.get('p_ref')}, ADC {f.get('adc')}")
    print()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("files", nargs="+", help="saved monitor output of JOINT_MODE_CONTROL runs")
    ap.add_argument("--move", type=int, help="move number to plot (default: the tripped one, else 1)")
    ap.add_argument("--out", help="PNG to write (default: <first file>_move<N>.png)")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()

    runs = []
    for path in a.files:
        moves, summaries, faults = read_file(path)
        print_table(path, summaries, faults)
        runs.append((Path(path).stem, moves, faults))
    if a.no_plot:
        return

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        sys.exit("(matplotlib not installed: no plot)")

    want = a.move
    if want is None:
        tripped = [int(f["move"]) for _, _, faults in runs for f in faults if "move" in f]
        want = tripped[0] if tripped else 1
    fig, ax = plt.subplots(5, 1, figsize=(9, 11), sharex=True)
    # colour-blind-safe categorical order (validated); runs past the eighth are not plotted
    colors = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
    plotted = 0
    for (name, moves, _), color in zip(runs, colors):
        sel = [m for m in moves if int(m["head"].get("n", -1)) == want]
        if not sel:
            print(f"{name}: no logged samples for move {want}")
            continue
        m = sel[-1]
        rows = m["rows"]
        if not rows:
            continue
        t = [r[0] for r in rows]
        col = {c: [r[i] for r in rows] for i, c in enumerate(COLS)}
        label = name if len(runs) > 1 else None
        ax[0].plot(t, col["p_ref"], "--", color=color, lw=1)
        ax[0].plot(t, col["pos"], color=color, lw=1.5, label=label)
        ax[1].plot(t, [p - q for p, q in zip(col["p_ref"], col["pos"])], color=color, lw=1.2, label=label)
        ax[2].plot(t, col["v_ref"], "--", color=color, lw=1)
        ax[2].plot(t, col["vel"], color=color, lw=1.2)
        ax[3].plot(t, col["u"], color=color, lw=1.2)
        ax[4].plot(t, col["adc"], color=color, lw=1.2)
        traj_ms = float(m["head"].get("traj_ms", 0))
        if traj_ms <= t[-1]:                  # a move that tripped early ends before its trajectory does
            for x in ax:
                x.axvline(traj_ms, color=color, lw=0.8, alpha=0.4)
        duty = float(m["head"].get("duty_max", 624))
        plotted += 1
    if not plotted:
        sys.exit(f"Nothing to plot for move {want}.")
    ax[3].axhline(duty, color="#999999", lw=0.8, ls=":")
    ax[3].axhline(-duty, color="#999999", lw=0.8, ls=":")
    ax[4].axhline(2047, color="#999999", lw=0.8, ls=":")
    ax[0].set_ylabel("position [counts]\n(dashed: reference)")
    ax[1].set_ylabel("following error\nreference - position")
    ax[1].axhline(0, color="#cccccc", lw=0.8)
    ax[2].set_ylabel("speed [counts/s]\n(dashed: reference)")
    ax[3].set_ylabel("PWM [ticks]\n(dotted: limit)")
    ax[4].set_ylabel("current [ADC code]\n(dotted: full scale)")
    ax[4].set_xlabel("ms since the move started (vertical line: trajectory ends)")
    title = "hold before move 1" if want == 0 else f"move {want}"
    ax[0].set_title(title)
    if len(runs) > 1:
        ax[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    out = a.out or str(Path(a.files[0]).with_name(f"{Path(a.files[0]).stem}_move{want}.png"))
    fig.savefig(out, dpi=110)
    print(f"Plot: {out}")


if __name__ == "__main__":
    main()
