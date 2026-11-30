"""Phase 2 dev recordings as detector input, plus the truth used only for scoring.

`load_dev` returns two separate objects: `Inputs`, which is all a detector may
see (what `mantis_top` receives), and `Truth`, which only scoring and the
result tables read.
Recordings of any config outside the dev set are refused.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sim.recording import NS_PER_US, REPO_ROOT, T_US_RANGE, contact_time_ns, load_run

RECORDINGS_DIR = REPO_ROOT / "sim" / "recordings"
DEV_CONFIG_DIR = "sim/scenarios/dev/"


@dataclass(frozen=True)
class Inputs:
    """Sensor stream of one run. Times are the 32-bit `t_us` clock, as the RTL sees them."""

    name: str
    t_us: np.ndarray
    x: np.ndarray
    y: np.ndarray
    pol: np.ndarray
    hb_t_us: np.ndarray
    gyro_t_us: np.ndarray
    gyro_q4_12: np.ndarray
    # Clock value at the run start, only for lining results up with Truth.
    # The RTL never receives it.
    t0_us: int

    @property
    def t_rel_us(self) -> np.ndarray:
        """Event times in microseconds since the run start, unwrapped."""
        return _rel(self.t_us, self.t0_us)

    @property
    def hb_rel_us(self) -> np.ndarray:
        return _rel(self.hb_t_us, self.t0_us)


@dataclass(frozen=True)
class Truth:
    """Ground truth for scoring. Times share the origin of `Inputs.t_rel_us`."""

    scene: str
    expected: str
    speed_mps: float
    contact_rel_us: int | None
    end_rel_us: int
    fault_rel_us: int | None
    dodge_side: str | None


def _rel(t_us: np.ndarray, t0_us: int) -> np.ndarray:
    # A run is far shorter than 2^32 us, so one modulo unwraps it.
    return (t_us.astype(np.int64) - t0_us) % T_US_RANGE


def dev_recordings() -> list[Path]:
    """Every recording made from a dev config, sorted by name."""
    return [
        meta.parent
        for meta in sorted(RECORDINGS_DIR.glob("*/meta.json"))
        if json.loads(meta.read_text())["config"].startswith(DEV_CONFIG_DIR)
    ]


def load_dev(path: Path) -> tuple[Inputs, Truth]:
    """Load one dev recording; raise if it was made from any other config set."""
    from sim.x3_size import X3_FOOTPRINT_RADIUS_M

    path = Path(path)
    config = json.loads((path / "meta.json").read_text())["config"]
    if not config.startswith(DEV_CONFIG_DIR):
        raise ValueError(f"{path}: {config} is not a dev config")
    rec, s, stream = load_run(path)
    ev = stream.events
    inputs = Inputs(
        name=path.name,
        t_us=ev["t_us"].copy(),
        x=ev["x"].astype(np.int64),
        y=ev["y"].astype(np.int64),
        pol=ev["pol"].astype(np.int64),
        hb_t_us=stream.heartbeat_t_us.copy(),
        gyro_t_us=stream.gyro_t_us.copy(),
        gyro_q4_12=stream.gyro_q4_12.copy(),
        t0_us=s.t_offset_us,
    )
    start, end = rec.run_window_ns
    contact = contact_time_ns(rec, s, X3_FOOTPRINT_RADIUS_M)
    truth = Truth(
        scene=s.scene,
        expected=s.expected(),
        speed_mps=s.speed_mps,
        contact_rel_us=None if contact is None else (contact - start) // NS_PER_US,
        end_rel_us=((end if contact is None else contact) - start) // NS_PER_US,
        fault_rel_us=None if s.fault is None else round(s.fault.at_s * 1e6),
        dodge_side=s.dodge_side,
    )
    return inputs, truth
