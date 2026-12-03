"""Measured braking distance d_brake(v) and the R1 lead-time target (docs/SPEC.md, decision 39).

From results/phase-5/braking.txt: the X3 under Gazebo's velocity controller,
BRAKE setpoint sent at a steady cruise speed, distance to the farthest point
reached. The worst of 3 runs at each speed (all 3 were identical). Speeds are
the measured speed at the brake: the controller settles about 8 % below its
setpoint, so a 4.0 m/s config flies at 3.68 m/s.
"""

from __future__ import annotations

import numpy as np

LEAD_MARGIN_S = 0.3
SPEED_MPS = np.array([1.380, 1.840, 2.300, 2.761, 3.221, 3.683])
D_BRAKE_M = np.array([0.792, 1.213, 1.707, 2.273, 2.912, 3.624])


def d_brake_m(speed_mps: float) -> float:
    """Braking distance at speed_mps: linear between measured speeds. The
    measured distance grows faster than speed and slower than its square, so
    below the range it scales with speed and above it with speed squared:
    both err long."""
    if speed_mps <= 0:
        return 0.0
    if speed_mps < SPEED_MPS[0]:
        return float(D_BRAKE_M[0] * speed_mps / SPEED_MPS[0])
    if speed_mps > SPEED_MPS[-1]:
        return float(D_BRAKE_M[-1] * (speed_mps / SPEED_MPS[-1]) ** 2)
    return float(np.interp(speed_mps, SPEED_MPS, D_BRAKE_M))


def required_lead_s(speed_mps: float) -> float:
    """R1: d_brake(v) / v + 0.3 s."""
    return d_brake_m(speed_mps) / speed_mps + LEAD_MARGIN_S
