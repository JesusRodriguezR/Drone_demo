"""
Experiment configuration for HETC Crazyflie 2 brushless validation.
All tuneable parameters in one place.

Platform: Crazyflie 2.x with brushless motors + Flow deck v2
"""

# ── Crazyflie radio ──────────────────────────────────────────────
URI = "radio://0/80/2M/E7E7E7E7E7"

# ── Flight parameters ────────────────────────────────────────────
FLIGHT_HEIGHT = 0.5        # metres — safe for optical-flow deck
CONTROL_RATE_HZ = 100      # main loop frequency
HEARTBEAT_RATE_HZ = 10     # resend last setpoint to avoid commander watchdog
FLIGHT_DURATION = 20.0     # seconds of trajectory tracking (keep ≤ 20 s for OF)
SETTLE_TIME = 3.0          # seconds to hover before trajectory starts

# ── Safety ───────────────────────────────────────────────────────
MIN_BATTERY_V = 3.0        # land immediately if battery drops below this
MAX_HEIGHT_M = 1.5         # absolute ceiling

# ── Logging ──────────────────────────────────────────────────────
LOG_PERIOD_MS = 10          # 100 Hz state logging from the Crazyflie

# ── Data directory ───────────────────────────────────────────────
DATA_DIR = "data4"          # folder under experiments/ for this batch

# ── Experiment matrix ────────────────────────────────────────────
# Each entry: (trajectory_name, controller_type, rule_number | None, label)
EXPERIMENT_MATRIX = [
    ("square",  "periodic", None, "square_periodic"),
    ("square",  "hetc",     1,    "square_hetc_r1"),
    ("square",  "hetc",     2,    "square_hetc_r2"),
    ("square",  "hetc",     3,    "square_hetc_r3"),
]

RUNS_PER_CONFIG = 5
