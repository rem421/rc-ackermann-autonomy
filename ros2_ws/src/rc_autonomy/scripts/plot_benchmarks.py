#!/usr/bin/env python3
"""Analyze CSV telemetry logs from nav_benchmark_logger and generate thesis comparison plots.

Usage:
    python3 plot_benchmarks.py --nav2 logs/nav2_baseline_*.csv --custom logs/custom_bspline_*.csv --out out_plots/
"""

import argparse
import csv
import math
import os
import statistics


def load_csv(path: str) -> dict:
    cols = {
        "t": [], "x": [], "y": [], "yaw": [], "cte": [],
        "kappa": [], "v": [], "delta": [], "loop_ms": [],
        "cpu": [], "temp": [],
    }
    with open(path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            cols["t"].append(float(row["timestamp_s"]))
            cols["x"].append(float(row["x"]))
            cols["y"].append(float(row["y"]))
            cols["yaw"].append(float(row["yaw"]))
            cols["cte"].append(float(row["cte_m"]))
            cols["kappa"].append(float(row["curvature"]))
            cols["v"].append(float(row["cmd_v"]))
            cols["delta"].append(float(row["cmd_delta"]))
            cols["loop_ms"].append(float(row["loop_ms"]))
            cols["cpu"].append(float(row["cpu_pct"]))
            cols["temp"].append(float(row["temp_c"]))
    return cols


def summarize(d: dict) -> dict:
    n = len(d["t"])
    if n == 0:
        return {}
    rmse_cte = math.sqrt(sum(e * e for e in d["cte"]) / n)
    max_cte = max(abs(e) for e in d["cte"])
    max_kappa = max(abs(k) for k in d["kappa"])
    deltas = [d["delta"][i] - d["delta"][i - 1] for i in range(1, n)]
    var_ddelta = statistics.variance(deltas) if len(deltas) > 1 else 0.0
    duration = d["t"][-1] - d["t"][0]
    mean_loop = statistics.mean(d["loop_ms"])
    mean_cpu = statistics.mean(d["cpu"])
    max_temp = max(d["temp"])
    return {
        "rmse_cte": rmse_cte,
        "max_cte": max_cte,
        "max_kappa": max_kappa,
        "var_ddelta": var_ddelta,
        "duration_s": duration,
        "mean_loop_ms": mean_loop,
        "mean_cpu_pct": mean_cpu,
        "max_temp_c": max_temp,
    }


def main():
    parser = argparse.ArgumentParser(description="Plot and tabulate Variant A vs Variant B navigation benchmarks.")
    parser.add_argument("--nav2", required=True, help="CSV log for Variant A (Nav2 Baseline)")
    parser.add_argument("--custom", required=True, help="CSV log for Variant B (Custom B-Spline + Pure Pursuit)")
    parser.add_argument("--out", default="benchmark_plots", help="Output directory for PNG/PDF plots")
    args = parser.parse_args()

    a = load_csv(args.nav2)
    b = load_csv(args.custom)
    sa = summarize(a)
    sb = summarize(b)

    print("=== BENCHMARK SUMMARY (LaTeX Table Rows) ===")
    rows = [
        ("RMSE CTE [m]", "rmse_cte", "{:.4f}"),
        ("Max CTE [m]", "max_cte", "{:.4f}"),
        ("Max curvature kappa [1/m]", "max_kappa", "{:.3f}"),
        ("Var(delta_steer) [rad^2]", "var_ddelta", "{:.5f}"),
        ("Run duration T [s]", "duration_s", "{:.2f}"),
        ("Mean loop time [ms]", "mean_loop_ms", "{:.3f}"),
        ("Mean CPU RPi5 [%]", "mean_cpu_pct", "{:.1f}"),
        ("Max SoC temp [C]", "max_temp_c", "{:.1f}"),
    ]
    for label, key, fmt in rows:
        print(f"{label:28s} | Nav2: {fmt.format(sa[key]):>10s} | Custom: {fmt.format(sb[key]):>10s}")

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skipping figure export.")
        return

    os.makedirs(args.out, exist_ok=True)

    # 1. Trajectory XY comparison
    fig, ax = plt.subplots(figsize=(7, 5))
    ax.plot(a["x"], a["y"], "--", label="Variant A: Nav2 Baseline", linewidth=1.8)
    ax.plot(b["x"], b["y"], "-", label="Variant B: Custom C^2 B-Spline + RPP", linewidth=2.0)
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_title("Comparison of Driven Trajectories (EKF Odometry)")
    ax.axis("equal")
    ax.grid(True, alpha=0.35)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "trajectory_comparison.png"), dpi=200)
    plt.close(fig)

    # 2. CTE and Steering Angle over time
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax1.plot(a["t"], a["cte"], "--", label="Variant A (Nav2)")
    ax1.plot(b["t"], b["cte"], "-", label="Variant B (Custom)")
    ax1.set_ylabel("CTE [m]")
    ax1.set_title("Cross-Track Error & Steering Smoothness")
    ax1.grid(True, alpha=0.35)
    ax1.legend()

    ax2.plot(a["t"], a["delta"], "--", label="Variant A (Nav2)")
    ax2.plot(b["t"], b["delta"], "-", label="Variant B (Custom)")
    ax2.set_xlabel("Time [s]")
    ax2.set_ylabel("Steering angle delta [rad]")
    ax2.grid(True, alpha=0.35)
    ax2.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "cte_and_steering.png"), dpi=200)
    plt.close(fig)
    print(f"Saved plots to {args.out}/")


if __name__ == "__main__":
    main()
