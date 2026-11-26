"""
Batch runner — randomised experiment matrix from config.py.

Shuffles all flights (fixed seed for reproducibility) to eliminate
battery-state bias.  Stops every 5 flights for battery swap.
On restart, asks which flight to resume from.

Usage
-----
    python run_batch.py              # start (or resume) the batch
    python run_batch.py --dry-run    # print the full randomised plan
    python run_batch.py --seed 42    # use a different random seed
"""

import argparse
import random
import time
import config as cfg
from run_experiment import run_flight

FLIGHTS_PER_BATTERY = 5


def build_flight_plan(matrix, runs, seed):
    """Return a randomised list of (flight_num, traj, ctrl, rule, label, run_id)."""
    all_flights = []
    for traj, ctrl, rule, label in matrix:
        for run_id in range(1, runs + 1):
            all_flights.append((traj, ctrl, rule, label, run_id))

    # Shuffle with fixed seed for reproducibility
    random.seed(seed)
    random.shuffle(all_flights)

    # Assign sequential flight numbers after shuffle
    plan = []
    for i, (traj, ctrl, rule, label, run_id) in enumerate(all_flights, 1):
        plan.append((i, traj, ctrl, rule, label, run_id))
    return plan


def print_plan(plan):
    """Pretty-print the full randomised flight plan."""
    print(f"\n  {'#':>3}  {'Config':<22}  {'Run':>3}  {'Battery':>7}")
    print(f"  {'---':3}  {'----------------------':22}  {'---':3}  {'-------':7}")
    for num, traj, ctrl, rule, label, run_id in plan:
        bat = (num - 1) // FLIGHTS_PER_BATTERY + 1
        marker = " <- swap" if num % FLIGHTS_PER_BATTERY == 0 else ""
        print(f"  {num:>3}  {label:<22}  {run_id:>3}  bat {bat}{marker}")


def ask_resume(total):
    """Ask the user which flight to start from."""
    print(f"\n  Total flights in batch: {total}")
    print(f"  Enter the flight number to START from.")
    print(f"  (1 = beginning, or the number shown after the last battery stop)\n")
    while True:
        try:
            ans = input("  Resume from flight #: ").strip()
            start = int(ans)
            if 1 <= start <= total:
                return start
            print(f"  Please enter a number between 1 and {total}.")
        except ValueError:
            print(f"  Please enter a number between 1 and {total}.")
        except (KeyboardInterrupt, EOFError):
            print("\n  Aborted.")
            raise SystemExit(0)


def main():
    parser = argparse.ArgumentParser(
        description="Run the full HETC experiment matrix (randomised order)."
    )
    parser.add_argument(
        "--runs", type=int, default=cfg.RUNS_PER_CONFIG,
        help="Number of runs per configuration",
    )
    parser.add_argument(
        "--dry-run", action="store_true",
        help="Print the experiment plan without executing",
    )
    parser.add_argument(
        "--seed", type=int, default=2025,
        help="Random seed for reproducible shuffle (default: 2025)",
    )
    parser.add_argument(
        "--uri", type=str, default=None,
        help=f"Crazyflie URI (default: {cfg.URI})",
    )
    args = parser.parse_args()

    if args.uri:
        cfg.URI = args.uri

    plan = build_flight_plan(cfg.EXPERIMENT_MATRIX, args.runs, args.seed)
    total = len(plan)

    print(f"\n{'='*60}")
    print(f"  HETC Experiment Batch (RANDOMISED)")
    print(f"  {len(cfg.EXPERIMENT_MATRIX)} configs × {args.runs} runs = {total} flights")
    print(f"  Random seed: {args.seed}")
    print(f"  Battery stop every {FLIGHTS_PER_BATTERY} flights")
    print(f"{'='*60}")

    # Show the full plan
    print_plan(plan)

    if args.dry_run:
        print(f"\n  [DRY RUN] — no flights executed.")
        return

    # Ask where to resume
    start_from = ask_resume(total)
    flights_this_battery = 0

    for flight_num, traj, ctrl, rule, label, run_id in plan:
        if flight_num < start_from:
            continue

        print(f"\n{'─'*60}")
        print(f"  Flight {flight_num}/{total}:  {label}  run {run_id}")
        print(f"{'─'*60}")

        try:
            run_flight(traj, ctrl, rule, run_id)
        except Exception as e:
            print(f"  ✗ FAILED: {e}")
            print(f"  Skipping to next experiment …")
            flights_this_battery += 1
            continue

        flights_this_battery += 1

        # Check if we've hit the battery limit
        if flights_this_battery >= FLIGHTS_PER_BATTERY and flight_num < total:
            next_flight = flight_num + 1
            print(f"\n{'='*60}")
            print(f"  ⚡ BATTERY STOP after {flights_this_battery} flights")
            print(f"  ✓ Completed up to flight #{flight_num}")
            print(f"")
            print(f"  Swap the battery, then restart with:")
            print(f"")
            print(f"      python run_batch.py --seed {args.seed}")
            print(f"")
            print(f"  When asked, resume from flight #{next_flight}")
            print(f"{'='*60}")
            return

        # Short pause between flights for drone to settle
        if flight_num < total:
            print(f"\n  Pausing 10s before next flight …")
            time.sleep(10)

    print(f"\n{'='*60}")
    print(f"  ✓ Batch complete!  All {total} flights done.")
    print(f"  Data saved in experiments/{cfg.DATA_DIR}/")
    print(f"{'='*60}")


if __name__ == "__main__":
    main()
