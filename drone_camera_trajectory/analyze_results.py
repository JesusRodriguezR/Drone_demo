"""
Post-flight analysis and plotting.
Reads CSV files from experiments/data/ and produces:
  1. Per-flight summary table (RMS error, packets, energy proxy)
  2. Aggregate comparison: HETC vs periodic (with stats)
  3. Publication-quality figures

Usage
-----
    python analyze_results.py                 # analyse all data
    python analyze_results.py --filter circle # only circle experiments
"""

import argparse
import glob
import os
import re
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy import stats as sp_stats

plt.rcParams.update({
    "font.family": "serif",
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.labelsize": 10,
    "figure.dpi": 150,
    "savefig.dpi": 300,
})


import config as cfg
DATA_DIR = Path(__file__).parent / cfg.DATA_DIR
FIG_DIR = Path(__file__).parent / "figures"


# ─────────────────────────────────────────────────────────────────
# CSV loading
# ─────────────────────────────────────────────────────────────────
def load_all(filter_str: str | None = None) -> dict[str, list[pd.DataFrame]]:
    """
    Load all CSVs, grouped by experiment label.
    Returns { label: [df_run1, df_run2, …] }
    """
    groups: dict[str, list[pd.DataFrame]] = {}
    pattern = DATA_DIR / "*.csv"
    files = sorted(glob.glob(str(pattern)))
    for fp in files:
        fname = os.path.basename(fp)
        if filter_str and filter_str not in fname:
            continue
        # Extract label: everything before _run\d
        m = re.match(r"(.+?)_run\d+", fname)
        if not m:
            continue
        label = m.group(1)
        df = pd.read_csv(fp)
        groups.setdefault(label, []).append(df)
    return groups


# ─────────────────────────────────────────────────────────────────
# Per-flight metrics
# ─────────────────────────────────────────────────────────────────
def compute_metrics(df: pd.DataFrame) -> dict:
    """Compute summary metrics for one flight."""
    # Position tracking error
    ex = df["x_ref"] - df["x"]
    ey = df["y_ref"] - df["y"]
    ez = df["z_ref"] - df["z"]
    err = np.sqrt(ex**2 + ey**2 + ez**2)

    # Energy proxy: sum of motor PWM squared, integrated over time
    dt = df["t"].diff().fillna(0)
    motor_sq = df["m1"]**2 + df["m2"]**2 + df["m3"]**2 + df["m4"]**2
    e_act = (motor_sq * dt).sum()

    # Packet count (only triggered transmissions)
    total_triggers = df["triggered"].sum()
    duration = df["t"].iloc[-1] - df["t"].iloc[0]

    # Battery energy: voltage drop × time (rough proxy)
    v_start = df["vbat"].iloc[0]
    v_end = df["vbat"].iloc[-1]

    return {
        "duration_s": duration,
        "rms_error_m": float(np.sqrt(np.mean(err**2))),
        "max_error_m": float(err.max()),
        "mean_error_m": float(err.mean()),
        "packets": int(total_triggers),
        "pkt_rate_hz": total_triggers / max(duration, 0.01),
        "e_act": float(e_act),
        "v_start": float(v_start),
        "v_end": float(v_end),
        "v_drop": float(v_start - v_end),
    }


# ─────────────────────────────────────────────────────────────────
# Summary table
# ─────────────────────────────────────────────────────────────────
def build_summary(groups: dict) -> pd.DataFrame:
    rows = []
    for label, dfs in groups.items():
        for i, df in enumerate(dfs):
            m = compute_metrics(df)
            m["label"] = label
            m["run"] = i + 1
            rows.append(m)
    return pd.DataFrame(rows)


def print_aggregate(summary: pd.DataFrame):
    """Print mean ± std for each label."""
    print(f"\n{'Label':<25s} {'Pkts':>8s} {'RMS[m]':>10s} "
          f"{'E_act':>12s} {'V_drop':>8s}")
    print("-" * 70)
    for label, grp in summary.groupby("label"):
        n = len(grp)
        pkts = f"{grp['packets'].mean():.0f}±{grp['packets'].std():.0f}"
        rms = f"{grp['rms_error_m'].mean():.4f}±{grp['rms_error_m'].std():.4f}"
        eact = f"{grp['e_act'].mean():.1f}±{grp['e_act'].std():.1f}"
        vd = f"{grp['v_drop'].mean():.3f}±{grp['v_drop'].std():.3f}"
        print(f"  {label:<23s} {pkts:>8s} {rms:>10s} {eact:>12s} {vd:>8s}  (n={n})")


def compare_periodic_vs_hetc(summary: pd.DataFrame):
    """Statistical comparison (Wilcoxon) for each trajectory."""
    trajectories = set()
    for label in summary["label"].unique():
        traj = label.split("_")[0]
        trajectories.add(traj)

    print(f"\n{'='*60}")
    print(f"  Statistical Comparison: HETC vs Periodic")
    print(f"{'='*60}")

    for traj in sorted(trajectories):
        periodic = summary[summary["label"] == f"{traj}_periodic"]
        if periodic.empty:
            continue
        for rule in [1, 2, 3]:
            hetc_label = f"{traj}_hetc_r{rule}"
            hetc = summary[summary["label"] == hetc_label]
            if hetc.empty:
                continue

            p_pkts = periodic["packets"].values
            h_pkts = hetc["packets"].values
            if len(p_pkts) >= 3 and len(h_pkts) >= 3:
                try:
                    stat, p_val = sp_stats.mannwhitneyu(p_pkts, h_pkts, alternative="two-sided")
                    reduction = (1 - h_pkts.mean() / p_pkts.mean()) * 100
                    print(f"\n  {traj} | Rule {rule}:")
                    print(f"    Pkt reduction : {reduction:.1f}%")
                    print(f"    Mann-Whitney U: stat={stat:.1f}, p={p_val:.4f}")
                    e_rms_p = periodic["rms_error_m"].mean()
                    e_rms_h = hetc["rms_error_m"].mean()
                    print(f"    RMS error     : periodic={e_rms_p:.4f}m  hetc={e_rms_h:.4f}m")
                except Exception as e:
                    print(f"  {traj} | Rule {rule}: insufficient data ({e})")


# ─────────────────────────────────────────────────────────────────
# Plotting
# ─────────────────────────────────────────────────────────────────
def plot_trajectory_comparison(groups: dict):
    """XY plot: reference vs actual for periodic and HETC."""
    FIG_DIR.mkdir(exist_ok=True)

    # Find trajectory types
    trajectories = set()
    for label in groups:
        traj = label.split("_")[0]
        trajectories.add(traj)

    for traj in sorted(trajectories):
        fig, axes = plt.subplots(1, 2, figsize=(10, 4.5))
        fig.suptitle(f"Trajectory Tracking — {traj.capitalize()}", fontweight="bold")

        for ax_i, (suffix, title) in enumerate([
            ("periodic", "Periodic Baseline"),
            ("hetc_r1", "HETC Rule 1"),
        ]):
            ax = axes[ax_i]
            label = f"{traj}_{suffix}"
            if label not in groups:
                ax.set_title(f"{title} — no data")
                continue

            df = groups[label][0]  # first run
            ax.plot(df["x_ref"], df["y_ref"], "k--", lw=1.5, alpha=0.5, label="Reference")
            ax.plot(df["x"], df["y"], lw=1.2, label="Actual")
            ax.set_xlabel("X [m]")
            ax.set_ylabel("Y [m]")
            ax.set_title(title)
            ax.legend(fontsize=8)
            ax.set_aspect("equal")
            ax.grid(True, alpha=0.3)

        fig.tight_layout()
        fig.savefig(FIG_DIR / f"traj_{traj}.png")
        print(f"  Saved figures/traj_{traj}.png")
    plt.close("all")


def plot_error_timeline(groups: dict):
    """Position error norm over time."""
    FIG_DIR.mkdir(exist_ok=True)

    trajectories = set()
    for label in groups:
        trajectories.add(label.split("_")[0])

    for traj in sorted(trajectories):
        fig, ax = plt.subplots(figsize=(8, 3.5))
        for label, dfs in groups.items():
            if not label.startswith(traj):
                continue
            df = dfs[0]
            err = np.sqrt(
                (df["x_ref"] - df["x"])**2 +
                (df["y_ref"] - df["y"])**2 +
                (df["z_ref"] - df["z"])**2
            )
            short = label.replace(f"{traj}_", "")
            ax.plot(df["t"], err, lw=1.0, label=short, alpha=0.8)

        ax.set_xlabel("Time [s]")
        ax.set_ylabel("||e_p|| [m]")
        ax.set_title(f"Position Error — {traj.capitalize()}")
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(FIG_DIR / f"error_{traj}.png")
        print(f"  Saved figures/error_{traj}.png")
    plt.close("all")


def plot_trigger_timeline(groups: dict):
    """Trigger event raster + histogram."""
    FIG_DIR.mkdir(exist_ok=True)

    trajectories = set()
    for label in groups:
        trajectories.add(label.split("_")[0])

    for traj in sorted(trajectories):
        fig, axes = plt.subplots(2, 1, figsize=(8, 5), sharex=True,
                                 gridspec_kw={"height_ratios": [1, 2]})
        labels_plotted = []
        for label, dfs in groups.items():
            if not label.startswith(traj):
                continue
            df = dfs[0]
            trig_t = df.loc[df["triggered"] == 1, "t"].values
            short = label.replace(f"{traj}_", "")
            idx = len(labels_plotted)
            axes[0].eventplot([trig_t], lineoffsets=idx, linewidths=0.5)
            axes[1].hist(trig_t, bins=int(df["t"].max()), alpha=0.5, label=short)
            labels_plotted.append(short)

        axes[0].set_yticks(range(len(labels_plotted)))
        axes[0].set_yticklabels(labels_plotted, fontsize=8)
        axes[0].set_title(f"Trigger Events — {traj.capitalize()}")
        axes[1].set_xlabel("Time [s]")
        axes[1].set_ylabel("Triggers / sec")
        axes[1].legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(FIG_DIR / f"triggers_{traj}.png")
        print(f"  Saved figures/triggers_{traj}.png")
    plt.close("all")


def plot_energy_comparison(summary: pd.DataFrame):
    """Bar chart of E_act and packets per config."""
    FIG_DIR.mkdir(exist_ok=True)
    agg = summary.groupby("label").agg(
        pkts_mean=("packets", "mean"),
        pkts_std=("packets", "std"),
        eact_mean=("e_act", "mean"),
        eact_std=("e_act", "std"),
        rms_mean=("rms_error_m", "mean"),
    ).reset_index()

    fig, axes = plt.subplots(1, 3, figsize=(14, 4.5))

    x = range(len(agg))
    labels = [l.replace("_", "\n") for l in agg["label"]]

    axes[0].bar(x, agg["pkts_mean"], yerr=agg["pkts_std"], capsize=3, color="#4C72B0")
    axes[0].set_ylabel("Packets")
    axes[0].set_title("Communication Load")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, fontsize=7)

    axes[1].bar(x, agg["eact_mean"], yerr=agg["eact_std"], capsize=3, color="#DD8452")
    axes[1].set_ylabel("E_act [arb. units]")
    axes[1].set_title("Actuation Energy")
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(labels, fontsize=7)

    axes[2].bar(x, agg["rms_mean"] * 100, color="#55A868")
    axes[2].set_ylabel("RMS Error [cm]")
    axes[2].set_title("Tracking Accuracy")
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(labels, fontsize=7)

    fig.suptitle("HETC vs Periodic — Aggregate Comparison", fontweight="bold")
    fig.tight_layout()
    fig.savefig(FIG_DIR / "comparison_bars.png")
    print(f"  Saved figures/comparison_bars.png")
    plt.close("all")


# ─────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="Analyse HETC experiment data.")
    parser.add_argument("--filter", type=str, default=None,
                        help="Filter CSVs by substring (e.g. 'circle')")
    args = parser.parse_args()

    print(f"Loading data from {DATA_DIR} …")
    groups = load_all(args.filter)
    if not groups:
        print("  No data files found. Run experiments first!")
        return

    print(f"  Found {sum(len(v) for v in groups.values())} flights across "
          f"{len(groups)} configurations.\n")

    summary = build_summary(groups)
    print_aggregate(summary)
    compare_periodic_vs_hetc(summary)

    print("\nGenerating figures …")
    plot_trajectory_comparison(groups)
    plot_error_timeline(groups)
    plot_trigger_timeline(groups)
    plot_energy_comparison(summary)

    # Save summary table
    summary_path = DATA_DIR / "summary.csv"
    summary.to_csv(summary_path, index=False)
    print(f"\n  OK Summary table -> {summary_path}")


if __name__ == "__main__":
    main()
