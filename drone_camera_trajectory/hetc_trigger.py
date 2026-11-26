"""
HETC Trigger Module
===================
Implements the Hybrid Event-Triggered Control framework from:
  "Energy-Aware Hybrid Event-Triggered Control for Micro-Drones"

Three adaptation rules for beta(t):
  Rule 1 – Integral control for rate regulation   (Eq. 8)
  Rule 2 – Derivative feedback                     (Eq. 9)
  Rule 3 – State-feedback for context-awareness    (Eq. 10)

No Crazyflie dependency — pure NumPy, usable in simulation or on HW.
"""

import numpy as np
from dataclasses import dataclass
from enum import IntEnum


class Rule(IntEnum):
    INTEGRAL = 1
    DERIVATIVE = 2
    STATE_FEEDBACK = 3


@dataclass
class HETCParams:
    """All tuneable knobs for the HETC trigger."""

    # ── Threshold structure  (Eq. 7) ─────────────────────────────
    alpha: float = 0.15         # position-error scaling
    gamma: float = 0.10         # velocity-error scaling

    # ── Time guard ───────────────────────────────────────────────
    T_max: float = 0.30         # max inter-event time [s]  (< 0.5 CF watchdog)

    # ── Common offset ────────────────────────────────────────────
    beta_0: float = 0.03        # nominal offset
    beta_min: float = 0.005     # clamp lower
    beta_max: float = 0.20      # clamp upper

    # ── Rule 1: Integral ─────────────────────────────────────────
    k_I: float = 0.005          # integral gain            (was 0.01)
    lam: float = 0.10           # leakage rate
    N_star: float = 30.0        # target trigger rate [Hz] (was 50)
    avg_window: float = 1.0     # sliding window for N_avg [s]

    # ── Rule 2: Derivative ───────────────────────────────────────
    k_D: float = 0.30           # derivative gain          (was 0.50)
    deriv_tau: float = 0.05     # first-order filter time constant [s]

    # ── Rule 3: State-feedback ───────────────────────────────────
    k_p: float = 0.01           # position magnitude scaling (was 0.02)
    k_v: float = 0.005          # velocity magnitude scaling (was 0.01)


class HETCTrigger:
    """
    Hybrid event- and time-triggered controller.

    Usage
    -----
    >>> trigger = HETCTrigger(Rule.INTEGRAL)
    >>> if trigger.check(t, setpoint, e_p, e_v, pos, vel, dt):
    ...     send_setpoint(setpoint)
    """

    def __init__(self, rule: Rule, params: HETCParams | None = None):
        self.rule = Rule(rule)
        self.p = params or HETCParams()
        self.reset()

    # ── public ───────────────────────────────────────────────────

    def reset(self):
        """Clear all internal state (call before each flight)."""
        self.beta = self.p.beta_0
        self.last_trigger_time = 0.0
        self.last_sent: np.ndarray | None = None
        self.count = 0
        self.times: list[float] = []
        # Rule 1
        self._recent_ts: list[float] = []
        # Rule 2
        self._prev_ep = 0.0
        self._filt_deriv = 0.0

    def check(
        self,
        t: float,
        setpoint: np.ndarray,
        e_p: np.ndarray,
        e_v: np.ndarray,
        pos: np.ndarray,
        vel: np.ndarray,
        dt: float,
    ) -> bool:
        """Return True when a new setpoint should be transmitted."""
        if self.last_sent is None:
            self._fire(t, setpoint)
            return True

        self._adapt_beta(t, e_p, pos, vel, dt)

        e_m = float(np.linalg.norm(setpoint - self.last_sent))
        sigma = (
            self.beta
            + self.p.alpha * float(np.linalg.norm(e_p))
            + self.p.gamma * float(np.linalg.norm(e_v))
        )

        event = e_m >= sigma
        guard = (t - self.last_trigger_time) >= self.p.T_max

        if event or guard:
            self._fire(t, setpoint)
            return True
        return False

    def stats(self) -> dict:
        """Return a summary dict of trigger statistics."""
        iet = np.diff(self.times) if len(self.times) > 1 else np.array([])
        return {
            "total_triggers": self.count,
            "mean_iet": float(np.mean(iet)) if len(iet) else 0.0,
            "std_iet": float(np.std(iet)) if len(iet) else 0.0,
            "min_iet": float(np.min(iet)) if len(iet) else 0.0,
            "max_iet": float(np.max(iet)) if len(iet) else 0.0,
        }

    # ── private ──────────────────────────────────────────────────

    def _fire(self, t: float, sp: np.ndarray):
        self.last_trigger_time = t
        self.last_sent = sp.copy()
        self.count += 1
        self.times.append(t)
        self._recent_ts.append(t)

    def _adapt_beta(self, t, e_p, pos, vel, dt):
        if self.rule == Rule.INTEGRAL:
            cutoff = t - self.p.avg_window
            self._recent_ts = [s for s in self._recent_ts if s > cutoff]
            N_avg = len(self._recent_ts) / max(self.p.avg_window, 1e-9)
            bdot = -self.p.k_I * (N_avg - self.p.N_star) - self.p.lam * (
                self.beta - self.p.beta_0
            )
            self.beta += bdot * dt

        elif self.rule == Rule.DERIVATIVE:
            ep_norm = float(np.linalg.norm(e_p))
            if dt > 0:
                raw = (ep_norm - self._prev_ep) / dt
                a = dt / (self.p.deriv_tau + dt)
                self._filt_deriv = a * raw + (1 - a) * self._filt_deriv
            self._prev_ep = ep_norm
            self.beta = self.p.beta_0 - self.p.k_D * self._filt_deriv

        elif self.rule == Rule.STATE_FEEDBACK:
            self.beta = (
                self.p.beta_0
                + self.p.k_p * float(np.linalg.norm(pos))
                + self.p.k_v * float(np.linalg.norm(vel))
            )

        self.beta = float(np.clip(self.beta, self.p.beta_min, self.p.beta_max))


# ── Periodic baseline ────────────────────────────────────────────

class PeriodicTrigger:
    """Fixed-rate baseline — triggers every *period* seconds."""

    def __init__(self, period: float = 0.01):
        self.period = period
        self.reset()

    def reset(self):
        self.last_trigger_time = -1.0
        self.count = 0
        self.times: list[float] = []

    def check(self, t: float, **_kw) -> bool:
        if t - self.last_trigger_time >= self.period:
            self.last_trigger_time = t
            self.count += 1
            self.times.append(t)
            return True
        return False

    def stats(self) -> dict:
        iet = np.diff(self.times) if len(self.times) > 1 else np.array([])
        return {
            "total_triggers": self.count,
            "mean_iet": float(np.mean(iet)) if len(iet) else 0.0,
            "std_iet": float(np.std(iet)) if len(iet) else 0.0,
            "min_iet": float(np.min(iet)) if len(iet) else 0.0,
            "max_iet": float(np.max(iet)) if len(iet) else 0.0,
        }
