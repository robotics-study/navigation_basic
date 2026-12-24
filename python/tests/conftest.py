"""Shared test helpers: repo paths, small in-memory grids, temp configs."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import yaml

from navigation.core.params import ParamSet
from navigation.maps.occupancy_grid import OccupancyGrid2D

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_ROOT / "configs" / "global_planning"


def config(algo: str) -> ParamSet:
    return ParamSet.from_yaml(CONFIG_DIR / f"{algo}.yaml")


def open_grid(rows: int, cols: int, connectivity: int = 8, seed: int = 0) -> OccupancyGrid2D:
    pixels = np.full((rows, cols), 255, dtype=np.uint16)
    return OccupancyGrid2D(
        pixels=pixels,
        resolution=1.0,
        origin=(0.0, 0.0, 0.0),
        connectivity=connectivity,
        seed=seed,
    )


def grid_from(free_rows: list[str], connectivity: int = 8, seed: int = 0) -> OccupancyGrid2D:
    """Build a grid from ascii rows: '.' = free (255), '#' = occupied (0)."""
    pixels = np.array(
        [[255 if ch == "." else 0 for ch in row] for row in free_rows], dtype=np.uint16
    )
    return OccupancyGrid2D(
        pixels=pixels,
        resolution=1.0,
        origin=(0.0, 0.0, 0.0),
        connectivity=connectivity,
        seed=seed,
    )


def best_reported_cost(trace: str) -> float:
    """Length of the shortest path announced by any ``path_found`` event."""
    events = [json.loads(line) for line in trace.splitlines()]
    return min(
        sum(math.dist(a, b) for a, b in zip(e["path"], e["path"][1:], strict=False))
        for e in events
        if e["event"] == "path_found"
    )


def write_config(path: Path, algorithm: str, params: list[dict[str, object]]) -> Path:
    doc = {"algorithm": algorithm, "category": "global_planning", "params": params}
    path.write_text(yaml.safe_dump(doc), encoding="utf-8")
    return path
