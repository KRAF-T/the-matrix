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
