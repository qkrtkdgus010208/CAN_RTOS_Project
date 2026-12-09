#!/usr/bin/env python3
"""
Open-loop vs closed-loop comparison from a drive_controller.py --profile step log.

For each accel step (30/60/100 %) the OPEN and PI segments are aligned at the step
start and overlaid (RPM and PWM), and per-step metrics are printed:
  start delay  : step start -> encoder RPM > 10 and staying there for 0.5 s
                 (brief twitches from a failed kick do not count)
  start PWM    : duty at that moment (break-away duty)
  steady RPM   : mean +- std over the last 3 s of the 6 s hold
  ripple       : mean |RPM - 3-sample moving average| (smoothness)
  PWM          : mean duty over the last 3 s
If the profile was repeated, run k of each mode is drawn with its own line style.

  python3 compare_profile.py logs/drive_20261209_155346.csv      # -> <csv>_compare.png
"""

from __future__ import annotations

import argparse
import csv
import os
import statistics
import sys
from typing import Dict, List, Tuple

STEPS = ("30", "60", "100")
MOVE_RPM = 10.0
MOVE_HOLD_S = 0.5
STEADY_WINDOW_S = 3.0


def load_runs(path: str) -> Dict[Tuple[str, str], List[List[Tuple[float, float, int, float]]]]:
    """{(mode, step): [run1 samples, run2 samples, ...]}; samples = (t_rel, rpm, pwm, target)."""
    runs: Dict[Tuple[str, str], List[List[Tuple[float, float, int, float]]]] = {}
    prev_label = None
    cur: List[Tuple[float, float, int, float]] = []
    t0 = 0.0
    with open(path, newline="", encoding="ascii") as f:
        for row in csv.DictReader(f):
            label = row.get("profile", "")
            t = float(row["t_s"])
            if label != prev_label:
                cur = []
                t0 = t
                if "-accel" in label:
                    mode, step = label.split("-accel")
                    runs.setdefault((mode, step), []).append(cur)
                prev_label = label
            if "-accel" in label:
                cur.append((t - t0, float(row["rpm"]), int(row["pwm_pct"]), float(row["target_rpm"])))
    return runs


def _dedupe(samples):
    """Motor feedback is 10 Hz but telemetry 20 Hz: drop repeated (rpm, pwm) rows."""
    out, last = [], None
    for s in samples:
        if last is None or (s[1], s[2]) != (last[1], last[2]):
            out.append(s)
        last = s
    return out


def metrics(samples) -> Dict[str, float]:
    if not samples:
        return {}
    hold = samples[-1][0]
    start, start_pwm = float("nan"), float("nan")
    for i, s in enumerate(samples):
        if s[1] > MOVE_RPM:
            later = [x for x in samples[i:] if x[0] <= s[0] + MOVE_HOLD_S]
            if all(x[1] > MOVE_RPM for x in later) and later[-1][0] >= s[0] + MOVE_HOLD_S - 0.06:
                start, start_pwm = s[0], s[2]
                break
    steady = _dedupe([s for s in samples if s[0] >= hold - STEADY_WINDOW_S])
    rpms = [s[1] for s in steady]
    dev = [abs(rpms[i] - (rpms[i - 1] + rpms[i] + rpms[i + 1]) / 3) for i in range(1, len(rpms) - 1)]
    return {
        "start_s": start,
        "start_pwm": start_pwm,
        "rpm_mean": statistics.fmean(rpms) if rpms else float("nan"),
        "rpm_std": statistics.pstdev(rpms) if len(rpms) > 1 else float("nan"),
        "ripple": statistics.fmean(dev) if dev else float("nan"),
        "pwm_mean": statistics.fmean(s[2] for s in steady) if steady else float("nan"),
        "target": steady[-1][3] if steady else 0.0,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Compare OPEN vs PI steps of a --profile log")
    ap.add_argument("csv")
    ap.add_argument("-o", "--output", help="PNG path (default: <csv>_compare.png)")
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()

    runs = load_runs(args.csv)
    if not runs:
        print("[ERROR] no '<MODE>-accel<N>' profile segments in this CSV", file=sys.stderr)
        sys.exit(1)

    print(f"{'step':>5} {'mode':>4} {'run':>3} | {'start[s]':>8} {'@PWM':>5} {'rpm mean±std':>14} "
          f"{'target':>6} {'ripple':>6} {'PWM%':>5}")
    for step in STEPS:
        for mode in ("OPEN", "PI"):
            for k, samples in enumerate(runs.get((mode, step), []), 1):
                if not samples or samples[-1][0] < 5.0:
                    print(f"{step:>4}% {mode:>4} {k:>3} | (incomplete, skipped)")
                    continue
                m = metrics(samples)
                tgt = f"{m['target']:6.0f}" if mode == "PI" else "     -"
                print(f"{step:>4}% {mode:>4} {k:>3} | {m['start_s']:8.2f} {m['start_pwm']:5.0f} "
                      f"{m['rpm_mean']:7.1f}±{m['rpm_std']:5.1f} {tgt} {m['ripple']:6.1f} {m['pwm_mean']:5.1f}")

    try:
        import matplotlib
        if not args.show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[WARN] matplotlib not installed: metrics only", file=sys.stderr)
        return

    fig, axes = plt.subplots(2, len(STEPS), sharex=True, figsize=(14, 7), squeeze=False)
    fig.suptitle(f"Open loop vs closed loop (PI) - {os.path.basename(args.csv)}")
    colors = {"OPEN": "tab:orange", "PI": "tab:blue"}
    styles = ("-", "--", ":")
    for col, step in enumerate(STEPS):
        ax_r, ax_p = axes[0][col], axes[1][col]
        for mode in ("OPEN", "PI"):
            for k, samples in enumerate(runs.get((mode, step), [])):
                if not samples or samples[-1][0] < 5.0:
                    continue
                t = [s[0] for s in samples]
                ls = styles[k % len(styles)]
                ax_r.plot(t, [s[1] for s in samples], color=colors[mode], linestyle=ls,
                          label=f"{mode} run{k + 1}")
                ax_p.plot(t, [s[2] for s in samples], color=colors[mode], linestyle=ls,
                          drawstyle="steps-post")
                if mode == "PI" and k == 0:
                    ax_r.plot(t, [s[3] for s in samples], color="black", linewidth=0.8,
                              linestyle=(0, (2, 2)), label="PI target")
        ax_r.set_title(f"accel {step} %")
        ax_r.set_ylabel("RPM")
        ax_p.set_ylabel("PWM [%]")
        ax_p.set_xlabel("time since step [s]")
        for ax in (ax_r, ax_p):
            ax.grid(True, alpha=0.3)
        ax_r.legend(fontsize=7, loc="lower right")
    fig.tight_layout()
    out = args.output or os.path.splitext(args.csv)[0] + "_compare.png"
    fig.savefig(out, dpi=120)
    print(f"[PLOT] -> {out}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
