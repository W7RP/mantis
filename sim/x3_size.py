"""Measure the X3's footprint from its Fuel model and compare it with the 0.5 m allowance.

Reads the collision shapes of the cached model (Gazebo downloads it on first
use). Prints the half-width across the flight direction and the radius of the
smallest circle about base_link that holds every collision shape, which is the
footprint while the drone yaws.

Usage: python -m sim.x3_size [path/to/model.sdf]
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from sim.scenario_config import COLLISION_CLEARANCE_M

# From results/phase-2/x3_size.txt; contact means base_link is this close to an obstacle surface.
X3_FOOTPRINT_RADIUS_M = 0.356
DEFAULT_MODEL = Path.home() / ".gz/fuel/fuel.gazebosim.org/openrobotics/models/x3 uav/4/model.sdf"


def _pose_xy(element: ET.Element) -> tuple[float, float]:
    pose = element.find("pose")
    if pose is None or not (pose.text or "").strip():
        return 0.0, 0.0
    values = [float(v) for v in pose.text.split()]
    if any(abs(a) > 1e-9 for a in values[3:]):
        raise ValueError(f"rotated pose on {element.get('name')} is not handled")
    return values[0], values[1]


def collision_extents(model_sdf: Path) -> list[tuple[str, float, float, float]]:
    """(name, centre x, centre y, horizontal half-size) for every collision shape, in base_link."""
    root = ET.parse(model_sdf).getroot()
    shapes = []
    for link in root.iter("link"):
        lx, ly = _pose_xy(link)
        for col in link.findall("collision"):
            cx, cy = _pose_xy(col)
            geometry = col.find("geometry")
            box, cyl = geometry.find("box"), geometry.find("cylinder")
            if box is not None:
                sx, sy, _ = (float(v) for v in box.find("size").text.split())
                half = math.hypot(sx / 2, sy / 2)
                shapes.append((col.get("name"), lx + cx, ly + cy, half, sy / 2))
            elif cyl is not None:
                r = float(cyl.find("radius").text)
                shapes.append((col.get("name"), lx + cx, ly + cy, r, r))
            else:
                raise ValueError(f"collision {col.get('name')} has an unhandled shape")
    return shapes


def main(argv: list[str]) -> int:
    model = Path(argv[1]) if len(argv) > 1 else DEFAULT_MODEL
    shapes = collision_extents(model)
    half_width = 0.0
    radius = 0.0
    for name, x, y, corner, half_y in shapes:
        print(f"{name:34s} centre ({x:+.3f}, {y:+.3f}) m")
        half_width = max(half_width, abs(y) + half_y)
        radius = max(radius, math.hypot(x, y) + corner)
    print(f"half-width across the flight direction: {half_width:.3f} m")
    print(f"footprint radius about base_link (any heading): {radius:.3f} m")
    fits = radius < COLLISION_CLEARANCE_M
    print(f"collision allowance {COLLISION_CLEARANCE_M} m: {'fits' if fits else 'does NOT fit'}, margin {COLLISION_CLEARANCE_M - radius:+.3f} m")
    return 0 if fits else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
