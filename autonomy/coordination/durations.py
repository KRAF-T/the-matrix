"""Action durations measured on matches, and their online correction.

``DurationTable`` holds figures fitted on logged matches by ``autonomy.coordination.calibrate`` (a fixed part and a speed per
kind of action).  ``DurationModel`` wraps it with a correction factor learned during the match from the durations
actually observed (exponential average, bounded), so that a robot that is slower than the table (wheel slip, a
crowded table, a failed grasp) shortens its own plan instead of discovering the deadline at 90 s.  Deterministic: the
same observations always give the same estimates.
"""
from __future__ import annotations

import json
import math
import statistics
from dataclasses import asdict, dataclass, field
from pathlib import Path

DEFAULT_TABLE = Path(__file__).with_name("measured_durations.json")


@dataclass
class ActionFit:
    fixed_s: float
    per_m_s: float          # seconds per metre of straight-line distance
    samples: int = 0


@dataclass
class DurationTable:
    """Seconds.  ``cycle``: from the previous release (or 0 for the first cycle) to this cycle's release, per kind.
    ``exit``: from the release to the robot being clear of the drop area.  ``return_``: RETURN start -> arrived."""
    cycle: dict = field(default_factory=lambda: {
        "stack": ActionFit(14.0, 9.0), "stone_first": ActionFit(20.0, 9.0), "stone_follow": ActionFit(21.0, 0.0)})
    exit_s: dict = field(default_factory=lambda: {"stack": 3.5, "stone_first": 3.5, "stone_follow": 4.0})
    return_: ActionFit = field(default_factory=lambda: ActionFit(3.0, 4.5))
    departure_s: float = 1.6
    source: str = "defaults (documented plan budgets)"

    @classmethod
    def load(cls, path=None):
        path = Path(path) if path else DEFAULT_TABLE
        if not path.exists():
            return cls()
        raw = json.loads(path.read_text())
        return cls(cycle={k: ActionFit(**v) for k, v in raw["cycle"].items()},
                   exit_s=dict(raw["exit_s"]), return_=ActionFit(**raw["return"]),
                   departure_s=float(raw["departure_s"]), source=raw.get("source", str(path)))

    def to_json(self):
        return {"cycle": {k: asdict(v) for k, v in self.cycle.items()}, "exit_s": self.exit_s,
                "return": asdict(self.return_), "departure_s": self.departure_s, "source": self.source}


@dataclass
class DurationConfig:
    table_path: str | None = None
    window: int = 3                       # the scale is the median of the last ``window`` observed/predicted ratios: one
                                          # slow cycle (a retried grasp, a stall) does not turn into lasting pessimism, two do
    min_scale: float = 0.8
    max_scale: float = 2.0
    safety: float = 1.0                    # planning margin on every estimate


class DurationModel:
    def __init__(self, config: DurationConfig | None = None, table: DurationTable | None = None):
        self.cfg = config or DurationConfig()
        self.table = table or DurationTable.load(self.cfg.table_path)
        self.scale = 1.0
        self.observations = 0
        self.ratios: list = []

    # -- estimates (seconds) -------------------------------------------------------------------------------------
    def _fit(self, fit: ActionFit, dist_m: float) -> float:
        return (fit.fixed_s + fit.per_m_s * dist_m) * self.scale * self.cfg.safety

    def cycle_s(self, kind: str, dist_m: float) -> float:
        """Previous release -> this release for an objective of ``kind`` starting ``dist_m`` away from its work site."""
        return self._fit(self.table.cycle[kind], dist_m)

    def exit_s(self, kind: str) -> float:
        return self.table.exit_s[kind] * self.scale * self.cfg.safety

    def return_s(self, dist_m: float) -> float:
        return self._fit(self.table.return_, dist_m)

    # -- online correction -----------------------------------------------------------------------------------------
    def observe(self, predicted_s: float, measured_s: float):
        """Learn from one finished action.  ``predicted_s`` is the *unscaled* table estimate."""
        if predicted_s <= 0 or not math.isfinite(measured_s):
            return self.scale
        ratio = max(self.cfg.min_scale, min(self.cfg.max_scale, measured_s / predicted_s))
        self.ratios.append(ratio)
        self.scale = max(self.cfg.min_scale, min(self.cfg.max_scale, statistics.median(self.ratios[-self.cfg.window:])))
        self.observations += 1
        return self.scale

    def unscaled_cycle_s(self, kind, dist_m):
        fit = self.table.cycle[kind]
        return fit.fixed_s + fit.per_m_s * dist_m
