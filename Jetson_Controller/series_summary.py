#!/usr/bin/env python3
"""Summarize several --profile step logs taken under different conditions.

Each argument is LABEL=CSV (label shown on the x axis, e.g. "8V 그리스 전").
For every pedal step it shows the steady RPM and PWM of OPEN vs PI per condition:
open loop keeps the duty and lets the speed drift, closed loop keeps the speed and
moves the duty. Run 1 of each mode is used (use --run to pick another).

  python3 series_summary.py "8V 전=logs/a.csv" "9V 전=logs/b.csv" "8V 후=logs/c.csv" "9V 후=logs/d.csv"
  -> logs/series_summary.png  (+ table on stdout)

Needs matplotlib (only this tool and the other plot scripts do).
"""
import argparse
import math
import os
from typing import Dict, List, Tuple

import compare_profile as cp

OPEN_COLOR = "#f47230"   # same identity as compare_profile: OPEN orange, PI blue
PI_COLOR = "#257de0"
TEXT = "#222222"
MUTED = "#6b6b6b"
GRID = "#e6e6e6"


def collect(entries: List[Tuple[str, str]], run: int, window: float):
    cp.STEADY_WINDOW_S = window
    table: Dict[Tuple[str, str, str], Dict[str, float]] = {}
    for label, path in entries:
        runs = cp.load_runs(path)
        for step in cp.STEPS:
            for mode in ("OPEN", "PI"):
                rs = runs.get((mode, step), [])
                if len(rs) >= run:
                    table[(label, step, mode)] = cp.metrics(rs[run - 1])
    return table


def print_table(entries, table) -> None:
    print(f"{'condition':<14} {'step':>4} | {'OPEN rpm':>8} {'PWM':>4} {'start':>6} | "
          f"{'PI rpm':>7} {'PWM':>5} {'start':>6} {'target':>6}")
    for step in cp.STEPS:
        for label, _ in entries:
            o = table.get((label, step, "OPEN"), {})
            p = table.get((label, step, "PI"), {})

            def st(m):
                s = m.get("start_s", float("nan"))
                return "  fail" if math.isnan(s) else f"{s:6.2f}"
            print(f"{label.replace(chr(10), ' '):<14} {step:>3}% | {o.get('rpm_mean', float('nan')):8.0f} "
                  f"{o.get('pwm_mean', float('nan')):4.0f} {st(o)} | "
                  f"{p.get('rpm_mean', float('nan')):7.0f} {p.get('pwm_mean', float('nan')):5.1f} "
                  f"{st(p)} {p.get('target', float('nan')):6.0f}")
        print()


def plot(entries, table, out: str, title: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    # Hangul font: matplotlib indexes the Noto CJK .ttc under its JP name, so match by file
    for f in font_manager.fontManager.ttflist:
        if "NotoSansCJK-Regular" in f.fname or "NanumGothic" in f.fname:
            plt.rcParams["font.family"] = f.name
            break
    plt.rcParams.update({"axes.edgecolor": MUTED, "axes.labelcolor": TEXT,
                         "xtick.color": MUTED, "ytick.color": MUTED, "text.color": TEXT})

    labels = [lab for lab, _ in entries]
    n = len(labels)
    fig, axes = plt.subplots(2, len(cp.STEPS), figsize=(4.6 * len(cp.STEPS), 7.6),
                             sharex=True, gridspec_kw={"height_ratios": [1.25, 1]})
    w = 0.38
    xs = list(range(n))
    for c, step in enumerate(cp.STEPS):
        ax_r, ax_p = axes[0][c], axes[1][c]
        for k, (mode, color, dx) in enumerate((("OPEN", OPEN_COLOR, -w / 2), ("PI", PI_COLOR, w / 2))):
            rpm = [table.get((lab, step, mode), {}).get("rpm_mean", float("nan")) for lab in labels]
            pwm = [table.get((lab, step, mode), {}).get("pwm_mean", float("nan")) for lab in labels]
            starts = [table.get((lab, step, mode), {}).get("start_s", float("nan")) for lab in labels]
            name = "개루프 (듀티 고정)" if mode == "OPEN" else "폐루프 PI (속도 고정)"
            for ax, vals, fmt in ((ax_r, rpm, "{:.0f}"), (ax_p, pwm, "{:.0f}%")):
                bars = ax.bar([x + dx for x in xs], [0 if math.isnan(v) else v for v in vals], w,
                              color=color, edgecolor="white", linewidth=2,
                              label=name if (ax is ax_r and c == 0) else None, zorder=2)
                for b, v, s in zip(bars, vals, starts):
                    if math.isnan(v):
                        continue
                    if ax is ax_r and math.isnan(s):
                        ax.text(b.get_x() + b.get_width() / 2, 6, "출발\n실패", ha="center",
                                va="bottom", fontsize=9, color=TEXT, fontweight="bold")
                    else:
                        ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 4 if ax is ax_r else b.get_height() + 1,
                                fmt.format(v), ha="center", va="bottom", fontsize=8.5, color=TEXT)
        tgt = next((table[(lab, step, "PI")]["target"] for lab in labels if (lab, step, "PI") in table), None)
        if tgt:
            ax_r.axhline(tgt, color=TEXT, ls="--", lw=1, zorder=3,
                         label="PI 목표 RPM" if c == 0 else None)
        ax_r.set_title(f"악셀 {step}%" + (f"  ·  PI 목표 {tgt:.0f} RPM" if tgt else ""), fontsize=12)
        ax_r.set_ylim(0, 560)
        ax_p.set_ylim(0, 92)
        for ax in (ax_r, ax_p):
            ax.grid(axis="y", color=GRID, zorder=0)
            ax.spines[["top", "right"]].set_visible(False)
        ax_p.set_xticks(xs)
        ax_p.set_xticklabels(labels, fontsize=10)
        if c == 0:
            ax_r.set_ylabel("정상 상태 RPM")
            ax_p.set_ylabel("정상 상태 PWM 듀티")
    fig.legend(loc="upper center", ncol=3, frameon=False, bbox_to_anchor=(0.5, 0.955), fontsize=11)
    fig.suptitle(title, fontsize=14, y=0.995)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(out, dpi=150)
    print(f"[PLOT] -> {out}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("entries", nargs="+", help="LABEL=CSV")
    ap.add_argument("--run", type=int, default=1, help="which repeat of each mode to use (default 1)")
    ap.add_argument("--window", type=float, default=2.0, help="steady-state window at step end [s] (default 2)")
    ap.add_argument("--title", default="조건 변화(전압·윤활)에 따른 개루프 vs 폐루프 — 바퀴 띄움, 같은 펌웨어")
    ap.add_argument("-o", "--out", default=None)
    args = ap.parse_args()
    entries = []
    for e in args.entries:
        label, _, path = e.partition("=")
        if not path:
            ap.error(f"expected LABEL=CSV, got {e!r}")
        entries.append((label, path))
    table = collect(entries, args.run, args.window)
    print_table(entries, table)
    out = args.out or os.path.join(os.path.dirname(entries[0][1]) or ".", "series_summary.png")
    plot(entries, table, out, args.title)


if __name__ == "__main__":
    main()
