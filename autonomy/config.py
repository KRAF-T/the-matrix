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


def strategy_factory_from(run_cfg):
    """Strategy factory selected by the run configuration (``"strategy_class": "full"`` + optional ``"plan"``)."""
    strategy_class = run_cfg.get("strategy_class")
    if strategy_class not in ("full", "stack_experimental", "stack_staged_experimental", "stack_staged_v2_experimental", "stack_clear_experimental", "range_stack_experimental"):
        return None
    from .full_match import FullMatchStrategy, PlanConfig
    if strategy_class == "range_stack_experimental":
        from hardware_lab.range_stack_strategy import RangeStackStrategy
        selected = RangeStackStrategy
    elif strategy_class == "stack_clear_experimental":
        from hardware_lab.stack_clear_strategy import ClearStackStrategy
        selected = ClearStackStrategy
    elif strategy_class == "stack_staged_v2_experimental":
        from hardware_lab.stack_staged_v2_strategy import StagedStackV2Strategy
        selected = StagedStackV2Strategy
    elif strategy_class == "stack_staged_experimental":
        from hardware_lab.stack_staged_strategy import StagedStackStrategy
        selected = StagedStackStrategy
    elif strategy_class == "stack_experimental":
        from hardware_lab.stack_strategy import StackStrategy
        selected = StackStrategy
    else:
        selected = FullMatchStrategy
    plan = _dataclass_from(PlanConfig, run_cfg.get("plan"))
    return lambda strategy_config, log: selected(strategy_config, log, plan)
