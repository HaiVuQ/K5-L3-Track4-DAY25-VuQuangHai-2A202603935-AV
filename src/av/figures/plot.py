"""Plot Day 25 AV experiment results from results/*.csv into PNG figures (< 500 KB each)."""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RES_DIR = ROOT / "results"
FIG_DIR = Path(__file__).resolve().parent


def read_csv(path: Path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_delay_sweep():
    rows = read_csv(RES_DIR / "delay_sweep.csv")
    speeds = sorted({float(r["v_set"]) for r in rows})
    series_defs = [
        ("pure_pursuit", False, "Pure Pursuit", "#1f77b4", "o"),
        ("stanley", False, "Stanley", "#d62728", "s"),
        ("mpc", False, "MPC (không bù trễ)", "#ff7f0e", "^"),
        ("mpc", True, "MPC (+bù trễ)", "#2ca02c", "D"),
    ]

    fig, axes = plt.subplots(1, len(speeds), figsize=(12.5, 4.0), sharey=True)
    for ax, v in zip(axes, speeds):
        for kind, comp, label, color, marker in series_defs:
            sub = [
                r for r in rows
                if r["kind"] == kind
                and (float(r["comp_delay"] or 0.0) > 0.0) == comp
                and float(r["v_set"]) == v
            ]
            if not sub:
                continue
            sub.sort(key=lambda r: float(r["delay"]))
            xs = [float(r["delay"]) for r in sub]
            ys = [float(r["cte_rms"]) for r in sub]
            ok = [int(r["completed"]) == 1 for r in sub]
            ax.plot(xs, ys, color=color, linewidth=2.0, label=label, alpha=0.9)
            for x, y, o in zip(xs, ys, ok):
                if o:
                    ax.scatter([x], [y], color=color, marker=marker, s=55, zorder=4)
                else:
                    ax.scatter([x], [y], facecolors="white", edgecolors=color, marker="X", s=85, linewidths=1.8, zorder=5)

        ax.set_title(f"Tốc độ v = {v:.0f} m/s", fontsize=11, fontweight="bold")
        ax.set_xlabel("Trễ actuator τ (s)", fontsize=10)
        ax.set_xticks([0.0, 0.1, 0.2, 0.3])
        ax.grid(True, linestyle="--", alpha=0.4)

    axes[0].set_ylabel("CTE rms (m)", fontsize=10)
    handles, labels = axes[0].get_legend_handles_labels()
    # Add legend marker explanation for failed runs
    fail_handle = plt.Line2D([0], [0], marker="X", color="gray", markerfacecolor="white",
                             markersize=8, linestyle="None", label="Không hoàn thành (off_road)")
    fig.legend(handles + [fail_handle], labels + ["Không hoàn thành (off_road)"],
               loc="upper center", ncol=5, frameon=False, fontsize=9, bbox_to_anchor=(0.5, 1.02))
    fig.suptitle("TN A · Sai số bám làn (CTE rms) theo trễ actuator và tốc độ (đường trống)", y=1.08, fontsize=12, fontweight="bold")
    fig.tight_layout()
    out = FIG_DIR / "delay_sweep_cte.png"
    fig.savefig(out, dpi=140, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out} ({out.stat().st_size / 1024:.1f} KB)")


def plot_eval_safety():
    rows = read_csv(RES_DIR / "eval.csv")
    delays = sorted({float(r["delay"]) for r in rows})
    has_safety = any(int(r["safety"]) == 1 for r in rows)

    def agg(safety_flag):
        comp_rate, cte_med, jerk_med = [], [], []
        for d in delays:
            sub = [r for r in rows if int(r["safety"]) == safety_flag and float(r["delay"]) == d]
            comp_rate.append(100.0 * sum(int(r["completed"]) for r in sub) / max(len(sub), 1))
            cte_med.append(float(np.median([float(r["cte_rms"]) for r in sub])))
            jerk_med.append(float(np.median([float(r["jerk_max_settled"]) for r in sub])))
        return comp_rate, cte_med, jerk_med

    c0, e0, j0 = agg(0)
    fig, axes = plt.subplots(1, 3, figsize=(12.5, 3.8))
    x = np.arange(len(delays))
    w = 0.35 if has_safety else 0.5

    if has_safety:
        c1, e1, j1 = agg(1)
        axes[0].bar(x - w / 2, c0, w, label="Controller gốc", color="#1f77b4")
        axes[0].bar(x + w / 2, c1, w, label="Controller + Safety Filter", color="#2ca02c")
        axes[1].plot(delays, e0, "-o", color="#1f77b4", linewidth=2, label="Controller gốc")
        axes[1].plot(delays, e1, "-s", color="#2ca02c", linewidth=2, label="Controller + Safety Filter")
        axes[2].plot(delays, j0, "-o", color="#1f77b4", linewidth=2, label="Controller gốc")
        axes[2].plot(delays, j1, "-s", color="#2ca02c", linewidth=2, label="Controller + Safety Filter")
    else:
        axes[0].bar(x, c0, w, label="Controller gốc", color="#1f77b4")
        axes[1].plot(delays, e0, "-o", color="#1f77b4", linewidth=2, label="Controller gốc")
        axes[2].plot(delays, j0, "-o", color="#1f77b4", linewidth=2, label="Controller gốc")

    axes[0].set_title("Tỉ lệ hoàn thành (%)", fontsize=10, fontweight="bold")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels([f"{d:.1f}" for d in delays])
    axes[0].set_xlabel("Trễ actuator τ (s)")
    axes[0].set_ylabel("Hoàn thành (%)")
    axes[0].set_ylim(0, 115)
    axes[0].grid(True, axis="y", linestyle="--", alpha=0.4)

    axes[1].set_title("CTE rms trung vị (m)", fontsize=10, fontweight="bold")
    axes[1].axhline(0.30, color="gray", linestyle=":", label="Ngưỡng 0,30 m")
    axes[1].set_xticks(delays)
    axes[1].set_xlabel("Trễ actuator τ (s)")
    axes[1].set_ylabel("CTE rms (m)")
    axes[1].grid(True, linestyle="--", alpha=0.4)

    axes[2].set_title("jerk_max_settled trung vị (m/s³)", fontsize=10, fontweight="bold")
    axes[2].set_yscale("log")
    axes[2].axhline(8.0, color="gray", linestyle=":", label="Ngưỡng 8 m/s³")
    axes[2].set_xticks(delays)
    axes[2].set_xlabel("Trễ actuator τ (s)")
    axes[2].set_ylabel("jerk_max_settled (m/s³, log)")
    axes[2].grid(True, linestyle="--", alpha=0.4)

    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=2, frameon=False, fontsize=9.5, bbox_to_anchor=(0.5, 1.03))
    fig.suptitle("TN B · Đánh giá Controller trên 4 seed eval theo mức trễ (có/không Safety Filter)", y=1.10, fontsize=12, fontweight="bold")
    fig.tight_layout()
    out = FIG_DIR / "eval_safety_comparison.png"
    fig.savefig(out, dpi=140, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out} ({out.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    plot_delay_sweep()
    plot_eval_safety()
