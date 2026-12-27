"""tools/viz/replay.py: GIF animates (>1 frame) and snapshots are written.

Behavior-focused: we assert on the produced files, not matplotlib internals.
replay lives outside the package (tools/), so it is loaded by file path.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np
import pytest
from conftest import REPO_ROOT, grid_from
from PIL import Image

from navigation.maps.loader import load_map


def _load_replay() -> ModuleType:
    path = REPO_ROOT / "tools" / "viz" / "replay.py"
    spec = importlib.util.spec_from_file_location("replay", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    # Register before exec so the dataclass can resolve its own module (forward refs).
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


replay = _load_replay()


def _synthetic_events() -> list[dict[str, object]]:
    return [
        {"seq": 0, "event": "planning_started", "algorithm": "astar",
         "map": "maps/grid/open01.yaml", "params": {}},
        {"seq": 1, "event": "node_expanded", "state": [18, 1]},
        {"seq": 2, "event": "edge_added", "state": [17, 2], "parent": [18, 1]},
        {"seq": 3, "event": "node_expanded", "state": [17, 2]},
        {"seq": 4, "event": "edge_added", "state": [16, 3], "parent": [17, 2]},
        {"seq": 5, "event": "path_found", "path": [[18, 1], [17, 2], [16, 3]]},
        {"seq": 6, "event": "planning_finished", "success": True,
         "metrics": {"runtime_sec": 0.0, "path_cost": 2.8, "expanded_nodes": 2.0}},
    ]


def _scene() -> Any:
    # replay is loaded by file path (ModuleType), so its Scene class cannot be
    # referenced statically; Any is the correct type here.
    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    return replay.build_scene(_synthetic_events(), grid)


def _local_events(scenario_path: str | None = None) -> list[dict[str, object]]:
    """A minimal closed-loop local-planning trace: force_computed + histogram_updated
    + candidate_evaluated + robot_moved per tick, mirroring the simulator's tick order
    (compute_command's events, then the executed robot_moved)."""
    started: dict[str, object] = {
        "seq": 0, "event": "planning_started", "algorithm": "potential_fields",
        "map": "maps/grid/open01.yaml", "params": {},
    }
    if scenario_path is not None:
        started["scenario"] = scenario_path
    events: list[dict[str, object]] = [started]
    seq = 1
    x, y, theta = 0.75, 0.75, 0.3
    for _ in range(4):
        events.append({
            "seq": seq, "event": "force_computed", "state": [x, y, theta],
            "data": {"fx_att": 0.6, "fy_att": 0.1, "fx_rep": -0.1, "fy_rep": 0.0},
        })
        seq += 1
        events.append({
            "seq": seq, "event": "histogram_updated", "state": [x, y, theta],
            "bins": [0.1, 0.9, 0.2, 0.0], "data": {"threshold": 0.5},
        })
        seq += 1
        events.append({
            "seq": seq, "event": "candidate_evaluated", "state": [x + 0.2, y], "cost": 0.1,
        })
        seq += 1
        x += 0.2
        theta += 0.02
        events.append({
            "seq": seq, "event": "robot_moved", "state": [x, y, theta],
            "data": {"v": 0.5, "omega": 0.1},
        })
        seq += 1
    events.append({
        "seq": seq, "event": "planning_finished", "success": False,
        "metrics": {"time_to_goal": 0.0, "distance_traveled": 0.8, "steps": 4.0,
                    "collided": 0.0, "stalled": 1.0},
    })
    return events


def _dstar_like_events() -> list[dict[str, object]]:
    """Minimal D* Lite-shaped trace: 2-element cell robot_moved + obstacle_revealed,
    the one combination that must still trigger the sensed-obstacle background mode."""
    return [
        {"seq": 0, "event": "planning_started", "algorithm": "dstar_lite",
         "map": "maps/grid/open01.yaml", "params": {}},
        {"seq": 1, "event": "robot_moved", "state": [2, 2]},
        {"seq": 2, "event": "obstacle_revealed", "state": [2, 3]},
        {"seq": 3, "event": "robot_moved", "state": [1, 2]},
    ]


def test_build_scene_counts_ops_and_path() -> None:
    scene = _scene()
    assert scene.total_ops == 4  # 2 node_expanded + 2 edge_added
    assert len(scene.path) == 3
    assert scene.algorithm == "astar"


def test_gif_is_animated(tmp_path: Path) -> None:
    out = str(tmp_path / "replay.gif")
    frames = replay.save_gif(_scene(), out, fps=6, events_per_frame=1)
    assert frames > 1
    with Image.open(out) as im:
        assert getattr(im, "n_frames", 1) > 1


def test_snapshots_written_and_sortable(tmp_path: Path) -> None:
    out_dir = str(tmp_path / "snaps")
    paths = replay.save_snapshots(_scene(), out_dir, count=4)
    assert len(paths) == 5  # 4 mid-search + 1 final
    assert all(Path(p).stat().st_size > 0 for p in paths)
    assert [Path(p).name for p in paths] == [f"snapshot_{i:03d}.png" for i in range(5)]


def test_gif_frames_reveal_path_progressively() -> None:
    # Search frames draw no path; the epilogue reveals a growing prefix ending full.
    frames = replay._gif_frames(total=100, cutoffs=[50, 100], n_path_segments=10, fps=10)
    search = [f for f in frames if f[1] is False]
    assert search and all(f[2] is None for f in search)
    revealed = [f[2] for f in frames if f[1] is True and f[2] is not None]
    assert revealed[-1] == 10  # reveal reaches the full path
    assert any(0 < r < 10 for r in revealed)  # a partially-drawn path frame exists
    assert frames[-1] == (100, True, None)  # holds the completed path
    hold = [f for f in frames if f == (100, True, None)]
    assert len(hold) == 10 * replay._HOLD_SECONDS  # completion hold = fps * _HOLD_SECONDS


def test_expanded_marks_darken_with_search_time() -> None:
    # The synthetic scene expands node 0 first and node 2 last; the sequential
    # ramp must render the earlier expansion brighter than the later one.
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PathCollection

    fig, ax = plt.subplots()
    replay._draw(ax, _scene(), 4, show_path=False)  # cutoff = full search
    expanded = [
        c
        for c in ax.collections
        if isinstance(c, PathCollection) and np.asarray(c.get_offsets()).shape[0] == 2
    ]
    assert expanded, "expanded scatter not found"
    fc = expanded[0].get_facecolor()

    def luminance(rgba: object) -> float:
        r, g, b = rgba[0], rgba[1], rgba[2]  # type: ignore[index]
        return 0.2126 * r + 0.7152 * g + 0.0722 * b

    assert luminance(fc[0]) > luminance(fc[-1])  # earlier expansion is lighter
    plt.close(fig)


def test_path_gradient_draws_only_revealed_prefix() -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    path = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]  # 3 segments

    fig, ax = plt.subplots()
    replay._draw_path_gradient(ax, path, 2)  # reveal 2 of 3
    lines = [c for c in ax.collections if isinstance(c, LineCollection)]
    markers = [c for c in ax.collections if not isinstance(c, LineCollection)]
    assert lines and all(len(c.get_segments()) == 2 for c in lines)  # halo + gradient prefix
    assert len(markers) == 1  # start marker only; goal withheld until complete
    plt.close(fig)

    fig, ax = plt.subplots()
    replay._draw_path_gradient(ax, path, None)  # full path
    lines = [c for c in ax.collections if isinstance(c, LineCollection)]
    markers = [c for c in ax.collections if not isinstance(c, LineCollection)]
    assert all(len(c.get_segments()) == 3 for c in lines)
    assert len(markers) == 2  # start + goal
    plt.close(fig)


def test_build_scene_loads_local_planning_events() -> None:
    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    scene = replay.build_scene(_local_events(), grid)
    assert len(scene.robot) == 4
    assert len(scene.robot_headings) == 4
    assert len(scene.forces) == 4
    assert len(scene.histograms) == 4
    # candidate_evaluated collected: robot_moved is present in this trace (local).
    assert len(scene.candidates) == 4
    pos, f_att, f_rep = scene.forces[0]
    assert pos == pytest.approx((0.75, 0.75))
    assert f_att == pytest.approx((0.6, 0.1))
    assert f_rep == pytest.approx((-0.1, 0.0))
    _, bins, threshold = scene.histograms[0]
    assert bins == pytest.approx([0.1, 0.9, 0.2, 0.0])
    assert threshold == pytest.approx(0.5)


def test_candidate_evaluated_ignored_without_robot_moved() -> None:
    # Regression guard: global search's own candidate_evaluated events (e.g. A*'s
    # per-neighbor scoring) must stay excluded from Scene.candidates (local only).
    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    events = [*_synthetic_events(), {"seq": 7, "event": "candidate_evaluated",
                                      "state": [10, 10], "cost": 1.0}]
    scene = replay.build_scene(events, grid)
    assert scene.candidates == []


def test_build_scene_loads_scenario_reference_path_and_goal() -> None:
    scenario = str(REPO_ROOT / "maps" / "scenarios" / "open01_s2.yaml")
    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    scene = replay.build_scene(_local_events(scenario), grid)
    assert scene.goal == pytest.approx((9.0, 9.0))
    assert len(scene.reference_path) == 10
    assert scene.reference_path[0] == pytest.approx((1.0, 1.0))


def test_dynamic_background_ignores_robot_moved_alone() -> None:
    # Regression: local planners execute on a KNOWN map, so robot_moved with no
    # obstacle_revealed must render the ground-truth background, not D* Lite's
    # all-free known map. A map with an obstacle makes the two backgrounds distinguishable.
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    grid = grid_from(["....#", ".....", "....."])
    scene = replay.build_scene(_local_events(), grid)
    assert scene.robot and not scene.revealed

    fig, ax = plt.subplots()
    replay._draw(ax, scene, scene.total_ops, show_path=False)
    background = np.asarray(ax.images[0].get_array())
    np.testing.assert_array_equal(background, np.where(grid.free_mask(), 1.0, 0.0))
    plt.close(fig)


def test_dynamic_background_still_fogs_for_dstar_lite() -> None:
    # Regression: the fix must not disturb D* Lite's existing sensed-obstacle background mode, which
    # is driven by obstacle_revealed (present here alongside robot_moved).
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    grid = grid_from(["....#", ".....", "....."])
    scene = replay.build_scene(_dstar_like_events(), grid)
    assert scene.robot and scene.revealed

    fig, ax = plt.subplots()
    replay._draw(ax, scene, scene.total_ops, show_path=False)
    background = np.asarray(ax.images[0].get_array())
    np.testing.assert_array_equal(background, np.ones(grid.free_mask().shape))
    plt.close(fig)


def test_local_trace_gif_and_snapshots_render(tmp_path: Path) -> None:
    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    scene = replay.build_scene(_local_events(), grid)

    gif_out = str(tmp_path / "local.gif")
    frames = replay.save_gif(scene, gif_out, fps=6, events_per_frame=1)
    assert frames > 1
    with Image.open(gif_out) as im:
        assert getattr(im, "n_frames", 1) > 1

    snaps_dir = str(tmp_path / "snaps")
    paths = replay.save_snapshots(scene, snaps_dir, count=2)
    assert len(paths) == 3
    assert all(Path(p).stat().st_size > 0 for p in paths)


def _rollout_events() -> list[dict[str, object]]:
    """DWA-shaped local trace: per tick, candidate_evaluated events that carry a
    rollout polyline plus admissible/selected flags, then the executed robot_moved."""
    events: list[dict[str, object]] = [{
        "seq": 0, "event": "planning_started", "algorithm": "dwa",
        "map": "maps/grid/open01.yaml", "params": {},
    }]
    seq = 1
    x = 0.75
    for _ in range(2):
        for j, (admissible, selected) in enumerate([(1.0, 0.0), (0.0, 0.0), (1.0, 1.0)]):
            events.append({
                "seq": seq, "event": "candidate_evaluated",
                "state": [x + 0.4, 0.75 + 0.1 * j], "cost": 0.5,
                "data": {"v": 0.5, "omega": 0.1 * j,
                         "admissible": admissible, "selected": selected},
                "rollout": [[x + 0.1, 0.75], [x + 0.25, 0.75 + 0.05 * j],
                            [x + 0.4, 0.75 + 0.1 * j]],
            })
            seq += 1
        x += 0.2
        events.append({"seq": seq, "event": "robot_moved", "state": [x, 0.75, 0.0],
                       "data": {"v": 0.5, "omega": 0.0}})
        seq += 1
    events.append({"seq": seq, "event": "planning_finished", "success": False,
                   "metrics": {"steps": 2.0, "collided": 0.0, "stalled": 1.0}})
    return events


def test_build_scene_parses_rollouts_and_flags() -> None:
    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    scene = replay.build_scene(_rollout_events(), grid)
    assert len(scene.candidates) == 6
    assert scene.candidate_selected == [False, False, True] * 2
    assert scene.candidate_admissible == [True, False, True] * 2
    assert all(r is not None and len(r) == 3 for r in scene.candidate_rollouts)
    assert scene.candidate_rollouts[0][0] == pytest.approx((0.85, 0.75))
    # Traces without rollouts (Pure Pursuit / VFH) must keep rendering untouched:
    # rollout stays None and the marker keeps full (admissible) opacity.
    legacy = replay.build_scene(_local_events(), grid)
    assert legacy.candidate_rollouts == [None] * 4
    assert legacy.candidate_admissible == [True] * 4


def test_rollout_arcs_drawn_by_flag() -> None:
    # Last tick has three rollout candidates: one unselected admissible and one
    # rejected (same slate collection, rejected fainter) plus the selected arc
    # drawn as its own accent line.
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    scene = replay.build_scene(_rollout_events(), grid)
    fig, ax = plt.subplots()
    replay._draw(ax, scene, scene.total_ops, show_path=False)
    rollout_cols = [
        c for c in ax.collections
        if isinstance(c, LineCollection) and len(c.get_segments()) == 2
    ]
    assert len(rollout_cols) == 1  # both unselected arcs share one collection
    alphas = sorted(rgba[3] for rgba in rollout_cols[0].get_colors())
    assert alphas == pytest.approx(
        [replay._ROLLOUT_ALPHA_REJECTED, replay._ROLLOUT_ALPHA_ADMISSIBLE]
    )
    selected_lines = [ln for ln in ax.lines if ln.get_color() == replay._CANDIDATE_COLOR]
    assert len(selected_lines) == 1
    assert len(selected_lines[0].get_xdata()) == 3  # full rollout polyline
    plt.close(fig)


def _band_events(bands: list[list[list[float]]]) -> list[dict[str, object]]:
    """Minimal band-planner trace: one band_updated + robot_moved per tick."""
    events: list[dict[str, object]] = [
        {"seq": 0, "event": "planning_started", "algorithm": "elastic_bands",
         "map": "maps/grid/open01.yaml", "params": {}},
    ]
    seq = 1
    x = 0.75
    for band in bands:
        events.append({
            "seq": seq, "event": "band_updated", "band": band,
            "data": {"iterations": 5.0, "bubbles": float(len(band)), "broken": 0.0},
        })
        seq += 1
        x += 0.2
        events.append({
            "seq": seq, "event": "robot_moved", "state": [x, 0.75, 0.0],
            "data": {"v": 0.5, "omega": 0.0},
        })
        seq += 1
    return events


def test_build_scene_loads_band_events() -> None:
    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    first = [[0.75, 0.75, 0.4], [1.5, 0.9, 0.6], [2.4, 0.8, 0.5]]
    second = [[0.95, 0.75, 0.4], [1.7, 0.9, 0.6]]
    scene = replay.build_scene(_band_events([first, second]), grid)
    assert scene.bands == [first, second]
    assert scene.band_orders == sorted(scene.band_orders)  # replayable prefix-cut


def test_band_overlay_draws_latest_tick_only() -> None:
    # Elastic Bands shape: one translucent clearance disc per bubble, and only
    # the band of the newest tick at or before the cutoff should be visible.
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    first = [[0.75, 0.75, 0.4], [1.5, 0.9, 0.6], [2.4, 0.8, 0.5]]
    second = [[0.95, 0.75, 0.4], [1.7, 0.9, 0.6]]
    scene = replay.build_scene(_band_events([first, second]), grid)

    def band_discs(cutoff: int) -> list[Circle]:
        fig, ax = plt.subplots()
        replay._draw(ax, scene, cutoff, show_path=False)
        discs = [p for p in ax.patches if isinstance(p, Circle)]
        plt.close(fig)
        return discs

    assert len(band_discs(scene.total_ops)) == len(second)  # latest band only
    assert len(band_discs(scene.band_orders[0])) == len(first)  # before tick 2


def test_teb_band_segment_width_encodes_dt() -> None:
    # TEB shape: each segment's linewidth grows with its ΔT (thicker = slower);
    # entry 0's dt is a placeholder, so segment i uses entry i+1's dt.
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    grid = load_map(REPO_ROOT / "maps" / "grid" / "open01.yaml")
    band = [[0.75, 0.75, 0.0, 0.0], [1.5, 0.9, 0.1, 0.2], [2.4, 0.8, 0.2, 0.4]]
    scene = replay.build_scene(_band_events([band]), grid)
    fig, ax = plt.subplots()
    replay._draw(ax, scene, scene.total_ops, show_path=False)
    widths = sorted(
        ln.get_linewidth()
        for ln in ax.lines
        if ln.get_color() == replay._BAND_COLOR and len(ln.get_xdata()) == 2
    )
    assert widths == pytest.approx([0.8 + 3.0 * (0.2 / 0.4), 0.8 + 3.0 * (0.4 / 0.4)])
    plt.close(fig)
