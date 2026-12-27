#!/usr/bin/env python3
"""
Run paired Standard OLSR vs. 3D LET-OLSR simulation sweeps in ns-3.

Outputs:
  - results/raw.csv                (3000x3000x3000 m 3D scenario)
  - results/summary.csv            (mean & std across seeds for 3000x3000x3000 m)
  - results/connected_raw.csv      (supplementary connected 1500x1500x300 m 3D scenario)
  - results/connected_summary.csv  (mean & std across seeds for 1500x1500x300 m)
  - results/pilot.csv              (LetThreshold pilot over {0, 2, 5, 10} s)
"""

import concurrent.futures
import io
import os
import subprocess
import time
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
BIN = ROOT / "ns-3-dev/build/scratch/ns3.49-fanet-olsr-let-optimized"
RESULTS_DIR = ROOT / "results"

SEEDS = [1, 2, 3, 4, 5]
LET_THRESHOLD = 2.0  # Chosen from pilot study (equals HelloInterval = 2.0 s)

NODE_SWEEP = [(n, 20.0) for n in [10, 20, 30, 40, 50]]
SPEED_SWEEP = [(30, float(v)) for v in [5, 10, 20, 30, 40, 50]]

METRICS = [
    "pdr_pct",
    "throughput_kbps",
    "delay_ms",
    "routing_overhead",
    "hello_tx",
    "tc_tx",
    "data_packets_sent",
    "fm_tx_packets",
    "data_packets_rx",
    "let_filtered_count",
    "uncovered_n2_count",
    "avg_degree",
    "two_hop_ratio",
    "avg_two_hop_count",
    "flow_conn_ratio",
    "avg_actual_speed",
]


def run_single(job):
    scenario, mode, n_nodes, speed, let_thr, seed, ax, ay, az = job
    cmd = [
        str(BIN),
        f"--mode={mode}",
        f"--nNodes={n_nodes}",
        f"--speed={speed}",
        f"--letThreshold={let_thr}",
        f"--seed={seed}",
        f"--areaX={ax}",
        f"--areaY={ay}",
        f"--areaZ={az}",
        "--printHeader=true",
    ]
    out = subprocess.check_output(cmd, text=True).strip().splitlines()
    df = pd.read_csv(io.StringIO("\n".join(out)))
    df.insert(0, "scenario", scenario)
    return df


def summarize_sweeps(raw_df: pd.DataFrame) -> pd.DataFrame:
    rows = []
    # Sweep A: vary nNodes at speed = 20 m/s
    sweep_a = raw_df[raw_df["speed"] == 20.0].copy()
    for (mode, n_nodes, speed), g in sweep_a.groupby(["mode", "nNodes", "speed"]):
        row = {"sweep": "nodes", "mode": mode, "nNodes": int(n_nodes), "speed": float(speed), "n_seeds": len(g)}
        for col in METRICS:
            vals = g[col].dropna()
            row[f"{col}_mean"] = float(vals.mean()) if len(vals) > 0 else np.nan
            row[f"{col}_std"] = float(vals.std(ddof=1)) if len(vals) > 1 else (0.0 if len(vals) == 1 else np.nan)
        row["delay_valid_seeds"] = int(g["delay_ms"].notna().sum())
        rows.append(row)

    # Sweep B: vary speed at nNodes = 30
    sweep_b = raw_df[raw_df["nNodes"] == 30].copy()
    for (mode, n_nodes, speed), g in sweep_b.groupby(["mode", "nNodes", "speed"]):
        row = {"sweep": "speed", "mode": mode, "nNodes": int(n_nodes), "speed": float(speed), "n_seeds": len(g)}
        for col in METRICS:
            vals = g[col].dropna()
            row[f"{col}_mean"] = float(vals.mean()) if len(vals) > 0 else np.nan
            row[f"{col}_std"] = float(vals.std(ddof=1)) if len(vals) > 1 else (0.0 if len(vals) == 1 else np.nan)
        row["delay_valid_seeds"] = int(g["delay_ms"].notna().sum())
        rows.append(row)

    summary_df = pd.DataFrame(rows).sort_values(["sweep", "mode", "nNodes", "speed"]).reset_index(drop=True)
    return summary_df


def run_scenario(scenario_name: str, area: tuple, raw_path: Path, summary_path: Path, workers: int):
    ax, ay, az = area
    unique_points = sorted(set(NODE_SWEEP + SPEED_SWEEP))
    jobs = []
    for n_nodes, speed in unique_points:
        for seed in SEEDS:
            jobs.append((scenario_name, "standard", n_nodes, speed, LET_THRESHOLD, seed, ax, ay, az))
            jobs.append((scenario_name, "let", n_nodes, speed, LET_THRESHOLD, seed, ax, ay, az))

    t0 = time.time()
    print(f"[{scenario_name}] Running {len(jobs)} simulations ({len(unique_points)} configs x 2 modes x {len(SEEDS)} seeds)...")
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as ex:
        dfs = list(ex.map(run_single, jobs))

    raw_df = pd.concat(dfs, ignore_index=True)
    raw_df = raw_df.sort_values(["nNodes", "speed", "seed", "mode"]).reset_index(drop=True)
    raw_df.to_csv(raw_path, index=False)

    summary_df = summarize_sweeps(raw_df)
    summary_df.to_csv(summary_path, index=False)
    print(f"[{scenario_name}] Done in {time.time() - t0:.1f}s -> {raw_path.name}, {summary_path.name}")
    return raw_df, summary_df


def main():
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    workers = min(8, os.cpu_count() or 4)

    # Move existing pilot CSV into results/ if present at project root
    old_pilot = ROOT / "results_pilot.csv"
    pilot_path = RESULTS_DIR / "pilot.csv"
    if old_pilot.exists():
        old_pilot.replace(pilot_path)

    # 1. 3000 x 3000 x 3000 m 3D scenario
    run_scenario(
        "cube_3000x3000x3000",
        (3000.0, 3000.0, 3000.0),
        RESULTS_DIR / "raw.csv",
        RESULTS_DIR / "summary.csv",
        workers,
    )

    # 2. Supplementary connected 3D UAV scenario (1500 x 1500 x 300 m)
    run_scenario(
        "connected_1500x1500x300",
        (1500.0, 1500.0, 300.0),
        RESULTS_DIR / "connected_raw.csv",
        RESULTS_DIR / "connected_summary.csv",
        workers,
    )


if __name__ == "__main__":
    main()
