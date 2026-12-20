"""Run-configuration loading shared by the runner and the match program."""
from __future__ import annotations

import json
from dataclasses import fields
from pathlib import Path


def _dataclass_from(cls, data):
    names = {f.name for f in fields(cls)}
    unknown = set(data or {}) - names
    if unknown:
        raise ValueError(f"unknown {cls.__name__} keys: {sorted(unknown)}")
    return cls(**(data or {}))


def load_run_config(path):
    path = Path(path)
    cfg = json.loads(path.read_text())
    base = cfg.pop("extends", None)
    if base:
        parent = load_run_config(path.parent / base)
        for key, value in cfg.items():
            if isinstance(value, dict) and isinstance(parent.get(key), dict):
                parent[key] = {**parent[key], **value}
            else:
                parent[key] = value
        return parent
    return cfg


def apply_bridge_limits(run_cfg):
    """Scale of the normalized bridge commands.  It must match the simulator's limits, so it is read from the
    same place: ``simulator.overrides.simulation.robot_max_speed_m_s`` / ``robot_max_turn_rad_s`` (defaults
    0.35 m/s and 1.6 rad/s, as in the simulator)."""
    from . import control
    sim = run_cfg.get("simulator", {}).get("overrides", {}).get("simulation", {})
    control.MAX_LINEAR_M_S = float(sim.get("robot_max_speed_m_s", 0.35))
    control.MAX_TURN_RAD_S = float(sim.get("robot_max_turn_rad_s", 1.6))
    return control.MAX_LINEAR_M_S, control.MAX_TURN_RAD_S


def strategy_factory_from(run_cfg):
    """Strategy factory selected by the run configuration (``"strategy_class": "full"`` or ``"stack"``, plus an
    optional ``"plan"``)."""
    kind = run_cfg.get("strategy_class")
    if kind in ("stack", "v2_range_stack", "v2_tfluna_stack"):
        from .stack_match import StackMatchStrategy, StackPlanConfig
        if kind == "v2_range_stack":
            from hardware_lab.v2_range_stack import V2RangeStackStrategy
            StackMatchStrategy = V2RangeStackStrategy
        elif kind == "v2_tfluna_stack":
            from hardware_lab.v2_tfluna_stack import V2TFLunaStackStrategy
            StackMatchStrategy = V2TFLunaStackStrategy
        plan = _dataclass_from(StackPlanConfig, run_cfg.get("plan"))
        return lambda strategy_config, log: StackMatchStrategy(strategy_config, log, plan)
    if kind != "full":
        return None
    from .full_match import FullMatchStrategy, PlanConfig
    plan = _dataclass_from(PlanConfig, run_cfg.get("plan"))
    return lambda strategy_config, log: FullMatchStrategy(strategy_config, log, plan)
