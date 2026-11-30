"""Shared run loading and summary scoring for the sweep and the comparison."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

from model.dataset import Inputs, Truth, dev_recordings, load_dev
from model.float_model import Decisions, Features, FrontEnd, features
from model.score import RunScore, score_run

COLLISION_SCENES = ("S1", "S2", "S5")


@dataclass
class Run:
    inputs: Inputs
    truth: Truth
    features: Features


def load_runs(fe: FrontEnd) -> list[Run]:
    runs = []
    for path in dev_recordings():
        inputs, truth = load_dev(path)
        runs.append(Run(inputs, truth, features(inputs, fe)))
    return runs


@dataclass
class Summary:
    hits: dict[str, list[int]] = field(default_factory=dict)
    false_actions: int = 0
    runs_with_false: int = 0
    scored_min: float = 0.0
    side_ok: int = 0
    side_runs: int = 0
    scores: list[RunScore] = field(default_factory=list)

    @property
    def hits_required(self) -> int:
        """Hits on the scenes with a pass line (S6 is reported but has none)."""
        return sum(self.hits.get(s, [0, 0])[0] for s in COLLISION_SCENES)

    def hit_text(self, scene: str) -> str:
        h = self.hits.get(scene, [0, 0])
        return f"{h[0]}/{h[1]}"

    def key(self) -> tuple:
        """Sort key: no false actions first, then hits, then correct dodge sides."""
        return (self.false_actions == 0, self.hits_required, -self.false_actions, self.side_ok)


def summarise(runs: list[Run], decide: Callable[[Run], Decisions]) -> Summary:
    out = Summary()
    for r in runs:
        s = score_run(decide(r), r.features.hb_rel_us, r.truth)
        out.scores.append(s)
        out.false_actions += s.false_actions
        out.runs_with_false += s.false_actions > 0
        out.scored_min += s.scored_min
        if s.collision:
            h = out.hits.setdefault(r.truth.scene, [0, 0])
            h[0] += s.hit
            h[1] += 1
        if s.side_ok is not None:
            out.side_runs += 1
            out.side_ok += s.side_ok
    return out
