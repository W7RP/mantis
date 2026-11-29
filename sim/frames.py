"""Frame and format conversions between the simulator and the accelerator.

The only place where body FLU rates become camera optical rates
(docs/ARCHITECTURE.md): optical x right, y down, z forward.
"""

from __future__ import annotations

import numpy as np

Q4_12_SCALE = 2**12
Q4_12_MIN = -(2**15)
Q4_12_MAX = 2**15 - 1

# Rows give optical (wx, wy, wz) from body FLU (wx, wy, wz): wx = -wy_b, wy = -wz_b, wz = wx_b.
BODY_FLU_TO_OPTICAL = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], dtype=np.float64)


def body_flu_to_optical(w_body_flu: np.ndarray) -> np.ndarray:
    """Angular rates (N, 3) from the body FLU frame to the camera optical frame."""
    return np.asarray(w_body_flu, np.float64) @ BODY_FLU_TO_OPTICAL.T


def to_q4_12(radps: np.ndarray) -> np.ndarray:
    """Signed Q4.12 rad/s, rounded to nearest and saturated at about +-8 rad/s."""
    scaled = np.rint(np.asarray(radps, np.float64) * Q4_12_SCALE)
    return np.clip(scaled, Q4_12_MIN, Q4_12_MAX).astype(np.int16)
