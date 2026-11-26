"""
Trajectory generators for HETC experiments.
Each function takes (t) and returns (x, y, z, yaw).
All designed for optical-flow-friendly flight:
  - max radius / extent ~1 m
  - constant altitude
  - zero yaw (no rotation → minimal OF drift)
"""

import numpy as np


def hover(t: float, *, x=0.0, y=0.0, z=0.5, yaw=0.0):
    return np.array([x, y, z, yaw], dtype=np.float64)


def circle(t: float, *, radius=0.5, z=0.5, period=10.0, yaw=0.0):
    """Horizontal circle. One full revolution every *period* seconds."""
    w = 2.0 * np.pi / period
    return np.array([radius * np.cos(w * t),
                     radius * np.sin(w * t),
                     z, yaw], dtype=np.float64)


def lemniscate(t: float, *, a=0.5, z=0.5, period=15.0, yaw=0.0):
    """Figure-eight (lemniscate of Gerono)."""
    w = 2.0 * np.pi / period
    return np.array([a * np.cos(w * t),
                     a * np.sin(2.0 * w * t) / 2.0,
                     z, yaw], dtype=np.float64)


def square(t: float, *, side=0.8, z=0.5, period=10.0, yaw=0.0):
    """Piecewise-linear square path (4 equal-time segments)."""
    seg_t = period / 4.0
    phase = (t % period) / seg_t
    seg = int(phase) % 4
    frac = phase - int(phase)
    h = side / 2.0
    corners = [(h, h), (h, -h), (-h, -h), (-h, h)]
    x0, y0 = corners[seg]
    x1, y1 = corners[(seg + 1) % 4]
    return np.array([x0 + frac * (x1 - x0),
                     y0 + frac * (y1 - y0),
                     z, yaw], dtype=np.float64)


def l_path(t: float, *, length=0.8, z=0.5, period=15.0, yaw=0.0):
    """Piecewise-linear L-shaped path (two legs)."""
    half = period / 2.0
    phase = t % period
    if phase < half:
        frac = phase / half
        return np.array([frac * length, 0.0, z, yaw], dtype=np.float64)
    else:
        frac = (phase - half) / half
        return np.array([length, frac * length, z, yaw], dtype=np.float64)


# Registry for CLI lookup
TRAJECTORIES = {
    "hover": hover,
    "circle": circle,
    "lemniscate": lemniscate,
    "square": square,
    "l_path": l_path,
}
