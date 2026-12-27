#!/usr/bin/env python3
"""
Generate 4 side-by-side comparison PNG plots (vs. Number of Nodes and vs. Speed)
with mean +/- std error bars for Standard OLSR vs. 3D LET-OLSR.

Outputs:
  - plots/pdr.png, plots/throughput.png, plots/delay.png, plots/overhead.png
  - plots/connected/pdr.png, plots/connected/throughput.png,
    plots/connected/delay.png, plots/connected/overhead.png
"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
RESULTS_DIR = ROOT / "results"
PLOTS_DIR = ROOT / "plots"

plt.rcParams.update(
    {
        "font.size": 11,
        "axes.titlesize": 12,
        "axes.labelsize": 11,
        "legend.fontsize": 10,
        "figure.titlesize": 12,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "grid.linestyle": "--",
    }
)

STYLES = {
    "standard": {
        "label": "Standard OLSR",
        "color": "#1f77b4",
        "marker": "o",
        "linestyle": "-",
    },
    "let": {
        "label": "LET-OLSR (3D LET ≥ 2 s)",
        "color": "#d62728",
        "marker": "s",
        "linestyle": "--",
    },
}

METRICS_CFG = [
    ("pdr_pct", "Packet Delivery Ratio (%)", "Packet Delivery Ratio", "pdr.png", (0, None)),
    ("throughput_kbps", "Average Throughput (Kbps)", "Average Throughput", "throughput.png", (0, None)),
    ("delay_ms", "End-to-End Delay (ms)", "End-to-End Delay", "delay.png", (0, None)),
    ("routing_overhead", "Routing Overhead ((HELLO + TC) / Data Tx)", "Routing Overhead", "overhead.png", (0, None)),
]


def plot_scenario(summary_csv: Path, out_dir: Path, scenario_subtitle: str):
    out_dir.mkdir(parents=True, exist_ok=True)
    df = pd.read_csv(summary_csv)

    sweep_nodes = df[df["sweep"] == "nodes"].copy()
    sweep_speed = df[df["sweep"] == "speed"].copy()

    for col, ylabel, short_title, filename, ylim in METRICS_CFG:
        mean_col = f"{col}_mean"
        std_col = f"{col}_std"

        fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.6), sharey=False)

        # Panel 1: vs. Number of Nodes (speed = 20 m/s)
        ax = axes[0]
        for mode in ["standard", "let"]:
            sub = sweep_nodes[sweep_nodes["mode"] == mode].sort_values("nNodes")
            x = sub["nNodes"].to_numpy()
            y = sub[mean_col].to_numpy(dtype=float)
            yerr = np.nan_to_num(sub[std_col].to_numpy(dtype=float), nan=0.0)
            valid = ~np.isnan(y)
            st = STYLES[mode]
            if valid.any():
                ax.errorbar(
                    x[valid],
                    y[valid],
                    yerr=yerr[valid],
                    label=st["label"],
                    color=st["color"],
                    marker=st["marker"],
                    linestyle=st["linestyle"],
                    linewidth=2.0,
                    markersize=6.5,
                    capsize=4,
                )
        ax.set_title("vs. Number of UAVs (Speed = 20 m/s)")
        ax.set_xlabel("Number of Nodes")
        ax.set_ylabel(ylabel)
        ax.set_xticks([10, 20, 30, 40, 50])
        if ylim[0] is not None:
            ax.set_ylim(bottom=ylim[0])
        ax.legend(frameon=True, loc="best")

        # Panel 2: vs. Node Speed (30 nodes)
        ax = axes[1]
        for mode in ["standard", "let"]:
            sub = sweep_speed[sweep_speed["mode"] == mode].sort_values("speed")
            x = sub["speed"].to_numpy()
            y = sub[mean_col].to_numpy(dtype=float)
            yerr = np.nan_to_num(sub[std_col].to_numpy(dtype=float), nan=0.0)
            valid = ~np.isnan(y)
            st = STYLES[mode]
            if valid.any():
                ax.errorbar(
                    x[valid],
                    y[valid],
                    yerr=yerr[valid],
                    label=st["label"],
                    color=st["color"],
                    marker=st["marker"],
                    linestyle=st["linestyle"],
                    linewidth=2.0,
                    markersize=6.5,
                    capsize=4,
                )
        ax.set_title("vs. UAV Speed (30 Nodes)")
        ax.set_xlabel("UAV Speed (m/s)")
        ax.set_ylabel(ylabel)
        ax.set_xticks([5, 10, 20, 30, 40, 50])
        if ylim[0] is not None:
            ax.set_ylim(bottom=ylim[0])
        ax.legend(frameon=True, loc="best")

        fig.suptitle(f"{short_title} — {scenario_subtitle}", fontweight="bold")
        fig.tight_layout(rect=[0, 0, 1, 0.94])
        out_path = out_dir / filename
        fig.savefig(out_path, dpi=180)
        plt.close(fig)
        print(f"Saved {out_path}")


def main():
    plot_scenario(
        RESULTS_DIR / "summary.csv",
        PLOTS_DIR,
        "3D Cube Scenario (3000×3000×3000 m, r = 500 m, 5 seeds)",
    )
    connected_csv = RESULTS_DIR / "connected_summary.csv"
    if connected_csv.exists():
        plot_scenario(
            connected_csv,
            PLOTS_DIR / "connected",
            "Connected 3D Scenario (1500×1500×300 m, r = 500 m, 5 seeds)",
        )


if __name__ == "__main__":
    main()
