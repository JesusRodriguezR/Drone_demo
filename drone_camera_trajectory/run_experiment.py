"""
Crazyflie 2 Brushless — HETC Flight Experiment
===============================================
Runs a single flight: connects, arms brushless motors, takes off,
executes trajectory with either periodic or HETC triggering, lands,
and saves all data to CSV.

Note: Requires Crazyflie 2.x with brushless motor setup.  The firmware
      must be compiled with START_DISARMED.

Usage
-----
    python run_experiment.py --traj circle --ctrl hetc --rule 1 --run 1
    python run_experiment.py --traj hover  --ctrl periodic --run 1
"""

import argparse
import csv
import os
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger

import config as cfg
from hetc_trigger import HETCTrigger, HETCParams, PeriodicTrigger, Rule
from trajectories import TRAJECTORIES

# Initialise radio drivers once at import time
cflib.crtp.init_drivers()


# ─────────────────────────────────────────────────────────────────
# Thread-safe state container
# ─────────────────────────────────────────────────────────────────
class DroneState:
    """Accumulates the latest EKF estimates from the Crazyflie log."""

    def __init__(self):
        self.lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.vbat = 4.2
        self.m1 = 0
        self.m2 = 0
        self.m3 = 0
        self.m4 = 0
        self.updated = False

    def update_pose(self, ts, data, logconf):
        with self.lock:
            self.x = data["stateEstimate.x"]
            self.y = data["stateEstimate.y"]
            self.z = data["stateEstimate.z"]
            self.vx = data["stateEstimate.vx"]
            self.vy = data["stateEstimate.vy"]
            self.vz = data["stateEstimate.vz"]
            self.updated = True

    def update_power(self, ts, data, logconf):
        with self.lock:
            self.vbat = data["pm.vbat"]
            self.m1 = data["motor.m1"]
            self.m2 = data["motor.m2"]
            self.m3 = data["motor.m3"]
            self.m4 = data["motor.m4"]

    def snapshot(self):
        with self.lock:
            return {
                "x": self.x, "y": self.y, "z": self.z,
                "vx": self.vx, "vy": self.vy, "vz": self.vz,
                "vbat": self.vbat,
                "m1": self.m1, "m2": self.m2,
                "m3": self.m3, "m4": self.m4,
            }


# ─────────────────────────────────────────────────────────────────
# Logging setup
# ─────────────────────────────────────────────────────────────────
def setup_logging(scf: SyncCrazyflie, state: DroneState):
    """Configure onboard logging and start streaming."""
    # Pose + velocity
    lg_pose = LogConfig(name="pose", period_in_ms=cfg.LOG_PERIOD_MS)
    lg_pose.add_variable("stateEstimate.x", "float")
    lg_pose.add_variable("stateEstimate.y", "float")
    lg_pose.add_variable("stateEstimate.z", "float")
    lg_pose.add_variable("stateEstimate.vx", "float")
    lg_pose.add_variable("stateEstimate.vy", "float")
    lg_pose.add_variable("stateEstimate.vz", "float")
    scf.cf.log.add_config(lg_pose)
    lg_pose.data_received_cb.add_callback(state.update_pose)
    lg_pose.start()

    # Power + motors (uint16_t for brushless ESCs)
    lg_pwr = LogConfig(name="power", period_in_ms=cfg.LOG_PERIOD_MS)
    lg_pwr.add_variable("pm.vbat", "float")
    lg_pwr.add_variable("motor.m1", "uint16_t")
    lg_pwr.add_variable("motor.m2", "uint16_t")
    lg_pwr.add_variable("motor.m3", "uint16_t")
    lg_pwr.add_variable("motor.m4", "uint16_t")
    scf.cf.log.add_config(lg_pwr)
    lg_pwr.data_received_cb.add_callback(state.update_power)
    lg_pwr.start()

    return lg_pose, lg_pwr


# ─────────────────────────────────────────────────────────────────
# EKF helpers
# ─────────────────────────────────────────────────────────────────
def reset_estimator(scf: SyncCrazyflie):
    """Reset the Kalman filter and wait for the Flow deck to stabilise.

    For Flow-deck-only setups the Kalman filter does NOT converge in
    varPX/varPY (those need absolute positioning like Lighthouse).
    Instead we:
      1. Reset the estimator.
      2. Wait a fixed settle time for the ToF height to stabilise.
      3. Verify the Flow deck is alive by checking stateEstimate.z > 0.
    """
    cf = scf.cf

    cf.param.set_value("kalman.resetEstimation", "1")
    time.sleep(0.1)
    cf.param.set_value("kalman.resetEstimation", "0")

    print("  Waiting for estimator to stabilise …", end="", flush=True)
    time.sleep(3.0)

    # Quick sanity check: read the z estimate to confirm Flow deck is alive
    log_config = LogConfig(name="z_check", period_in_ms=100)
    log_config.add_variable("stateEstimate.z", "float")

    z_samples = []
    with SyncLogger(scf, log_config) as logger:
        for log_entry in logger:
            z_samples.append(log_entry[1]["stateEstimate.z"])
            if len(z_samples) >= 5:
                break

    z_mean = sum(z_samples) / len(z_samples)
    print(f" z={z_mean:.3f} m")

    if z_mean < 0.005:
        raise RuntimeError(
            "Flow deck sanity check failed (z ≈ 0 m).\n"
            "  → Is the Flow deck v2 attached and detected?\n"
            "  → Is the drone sitting on a surface (not held in air)?\n"
            "  → Check deck LEDs and cfclient console for errors."
        )
    print(f"  ✓ Flow deck OK (ground height ≈ {z_mean*100:.1f} cm)")


def arm_motors(scf: SyncCrazyflie):
    """Arm brushless motors on the Crazyflie 2 brushless.

    The brushless firmware starts disarmed. We request arming via the
    platform service (cflib 0.1.x) so the ESCs accept thrust commands.
    """
    cf = scf.cf
    # Clear any post-landing / tumble flags so supervisor allows re-arm
    print("  Clearing crash flags …", end="", flush=True)
    cf.platform.send_crash_recovery_request()
    time.sleep(0.5)
    print(" OK")

    print("  Arming brushless motors …", end="", flush=True)
    cf.platform.send_arming_request(True)
    time.sleep(1.0)  # wait for arming + ESC initialisation
    # Send a zero-thrust setpoint to unlock the commander
    cf.commander.send_setpoint(0, 0, 0, 0)
    time.sleep(0.1)
    print(" ARMED")


# ─────────────────────────────────────────────────────────────────
# Main flight routine
# ─────────────────────────────────────────────────────────────────
def run_flight(
    traj_name: str,
    ctrl_type: str,
    rule_num: int | None,
    run_id: int,
):
    """Execute one complete experiment flight."""

    traj_fn = TRAJECTORIES[traj_name]
    label = f"{traj_name}_{ctrl_type}" + (f"_r{rule_num}" if rule_num else "")

    # Build trigger
    if ctrl_type == "periodic":
        trigger = PeriodicTrigger(period=1.0 / cfg.CONTROL_RATE_HZ)
    else:
        trigger = HETCTrigger(Rule(rule_num), HETCParams())

    # Prepare data directory
    data_dir = Path(__file__).parent / cfg.DATA_DIR
    data_dir.mkdir(exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = data_dir / f"{label}_run{run_id}_{stamp}.csv"

    # ── Connect ──────────────────────────────────────────────────
    state = DroneState()
    rows: list[dict] = []

    print(f"\n{'='*60}")
    print(f"  Experiment : {label}  |  Run {run_id}")
    print(f"  Trajectory : {traj_name}  |  Duration : {cfg.FLIGHT_DURATION}s")
    print(f"{'='*60}")

    with SyncCrazyflie(cfg.URI, cf=Crazyflie(rw_cache="./cache")) as scf:
        reset_estimator(scf)        # must run before other log blocks
        lg_pose, lg_pwr = setup_logging(scf, state)
        arm_motors(scf)             # ← critical for brushless
        commander = scf.cf.commander

        packets = 0  # init here so it's defined even if interrupted early

        try:
            # ── Take-off ─────────────────────────────────────────
            print("  Taking off …")
            for _ in range(int(2.0 * cfg.CONTROL_RATE_HZ)):
                commander.send_position_setpoint(0, 0, cfg.FLIGHT_HEIGHT, 0)
                time.sleep(1.0 / cfg.CONTROL_RATE_HZ)

            # ── Settle at start position ─────────────────────────
            start_ref = traj_fn(0.0)
            print(f"  Settling at start ({start_ref[0]:.2f}, {start_ref[1]:.2f}) …")
            for _ in range(int(cfg.SETTLE_TIME * cfg.CONTROL_RATE_HZ)):
                commander.send_position_setpoint(
                    start_ref[0], start_ref[1], start_ref[2], start_ref[3]
                )
                time.sleep(1.0 / cfg.CONTROL_RATE_HZ)

            # ── Trajectory tracking with trigger ─────────────────
            print("  Tracking trajectory …")
            trigger.reset()
            dt = 1.0 / cfg.CONTROL_RATE_HZ
            hb_period = 1.0 / cfg.HEARTBEAT_RATE_HZ
            last_hb = 0.0
            last_sent_sp = start_ref.copy()
            packets = 0
            t0 = time.monotonic()

            while True:
                t_now = time.monotonic() - t0
                if t_now >= cfg.FLIGHT_DURATION:
                    break

                # Current reference
                ref = traj_fn(t_now)
                snap = state.snapshot()

                # Safety: battery check
                if snap["vbat"] < cfg.MIN_BATTERY_V:
                    print("  ⚠ LOW BATTERY — aborting!")
                    break

                pos = np.array([snap["x"], snap["y"], snap["z"]])
                vel = np.array([snap["vx"], snap["vy"], snap["vz"]])
                e_p = ref[:3] - pos
                e_v = -vel  # reference velocity ≈ 0 for simplicity

                # Trigger decision
                triggered = trigger.check(
                    t=t_now, setpoint=ref, e_p=e_p, e_v=e_v,
                    pos=pos, vel=vel, dt=dt,
                )

                if triggered:
                    commander.send_position_setpoint(
                        ref[0], ref[1], ref[2], ref[3]
                    )
                    last_sent_sp = ref.copy()
                    packets += 1
                    last_hb = t_now
                elif (t_now - last_hb) >= hb_period:
                    # Heartbeat: resend last setpoint (doesn't count as packet)
                    commander.send_position_setpoint(
                        last_sent_sp[0], last_sent_sp[1],
                        last_sent_sp[2], last_sent_sp[3],
                    )
                    last_hb = t_now

                # Log row
                rows.append({
                    "t": round(t_now, 4),
                    "x": snap["x"], "y": snap["y"], "z": snap["z"],
                    "vx": snap["vx"], "vy": snap["vy"], "vz": snap["vz"],
                    "x_ref": ref[0], "y_ref": ref[1], "z_ref": ref[2],
                    "yaw_ref": ref[3],
                    "triggered": int(triggered),
                    "packets_sent": packets,
                    "m1": snap["m1"], "m2": snap["m2"],
                    "m3": snap["m3"], "m4": snap["m4"],
                    "vbat": snap["vbat"],
                    "sp_x": last_sent_sp[0], "sp_y": last_sent_sp[1],
                    "sp_z": last_sent_sp[2],
                })

                # Maintain loop rate
                elapsed = time.monotonic() - t0 - t_now
                sleep_t = dt - elapsed
                if sleep_t > 0:
                    time.sleep(sleep_t)

            # ── Land ─────────────────────────────────────────────
            print("  Landing …")
            snap = state.snapshot()
            for h in np.linspace(snap["z"], 0.05, 30):
                commander.send_position_setpoint(snap["x"], snap["y"], h, 0)
                time.sleep(0.1)
            commander.send_stop_setpoint()
            time.sleep(0.5)
            # Disarm brushless motors after landing
            scf.cf.platform.send_arming_request(False)

        except KeyboardInterrupt:
            print("\n  ⚠ Interrupted — sending stop!")
            commander.send_stop_setpoint()
            scf.cf.platform.send_arming_request(False)

        finally:
            lg_pose.stop()
            lg_pwr.stop()

    # ── Save CSV ─────────────────────────────────────────────────
    if rows:
        fieldnames = list(rows[0].keys())
        with open(csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        print(f"\n  ✓ Saved {len(rows)} samples → {csv_path}")
    else:
        print("\n  ✗ No data recorded.")

    # Print summary
    stats = trigger.stats()
    duration = rows[-1]["t"] if rows else 0
    print(f"  Packets     : {packets}")
    print(f"  Duration    : {duration:.1f} s")
    print(f"  Mean IET    : {stats['mean_iet']*1000:.1f} ms")
    if ctrl_type == "periodic":
        baseline_pkts = int(duration * cfg.CONTROL_RATE_HZ)
        print(f"  (baseline rate would be {baseline_pkts} pkts)")
    else:
        baseline_pkts = int(duration * cfg.CONTROL_RATE_HZ)
        reduction = (1 - packets / max(baseline_pkts, 1)) * 100
        print(f"  Pkt reduction vs {cfg.CONTROL_RATE_HZ} Hz: {reduction:.1f}%")

    return csv_path


# ─────────────────────────────────────────────────────────────────
# CLI
# ─────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(
        description="Run a single HETC flight experiment on the Crazyflie."
    )
    parser.add_argument(
        "--traj", choices=list(TRAJECTORIES.keys()),
        default="hover", help="Trajectory name"
    )
    parser.add_argument(
        "--ctrl", choices=["periodic", "hetc"],
        default="periodic", help="Controller type"
    )
    parser.add_argument(
        "--rule", type=int, choices=[1, 2, 3], default=None,
        help="HETC adaptation rule (required if --ctrl hetc)"
    )
    parser.add_argument(
        "--run", type=int, default=1,
        help="Run number (for labelling repeated experiments)"
    )
    parser.add_argument(
        "--uri", type=str, default=None,
        help=f"Crazyflie URI (default: {cfg.URI})"
    )
    args = parser.parse_args()

    if args.ctrl == "hetc" and args.rule is None:
        parser.error("--rule is required when --ctrl is hetc")

    if args.uri:
        cfg.URI = args.uri

    run_flight(args.traj, args.ctrl, args.rule, args.run)


if __name__ == "__main__":
    main()
