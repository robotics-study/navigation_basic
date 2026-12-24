#!/usr/bin/env python3
"""Export web-site data assets: grid maps as JSON + demo traces as gzip JSONL.

The docs SPA (document/) replays real demo traces. Benchmark-budget traces can be
huge (GB for sampling planners), so this tool generates traces with the demo's
default (small) budgets and gzips them for static serving.

The scenario defaults to `<map>_s1` (single-robot). The velocity-obstacle family
(VO/RVO/ORCA) runs multi-body scenarios named after the scenario itself
(`--scenario velocity/head_on`); --maps still names the grid map exported as JSON.

Usage:
    python tools/web_export/export_web_assets.py --algos astar --maps maze01,open01
    python tools/web_export/export_web_assets.py --algos vo,rvo,orca \
        --maps open_arena --scenario velocity/head_on
"""

from __future__ import annotations

import argparse
import gzip
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
DATA_DIR = REPO / "document" / "public" / "data"
# 웹 재생 상한 — 이보다 큰 trace 는 커밋하지 않는다 (재생 불가 크기 방지 가드).
MAX_EVENTS = 200_000


def read_pgm(path: Path) -> tuple[int, int, list[int]]:
    """Minimal PGM reader (P2/P5)."""
    data = path.read_bytes()
    if data[:2] == b"P2":
        tokens = []
        for line in data.decode("ascii").splitlines():
            line = line.split("#", 1)[0]
            tokens.extend(line.split())
        width, height, _maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
        pixels = [int(t) for t in tokens[4:4 + width * height]]
        return width, height, pixels
    if data[:2] == b"P5":
        # 헤더 3개 정수(width height maxval)를 공백 단위로 읽고 나머지가 래스터다.
        idx = 2
        values: list[int] = []
        while len(values) < 3:
            while idx < len(data) and data[idx:idx + 1].isspace():
                idx += 1
            if data[idx:idx + 1] == b"#":
                while data[idx:idx + 1] != b"\n":
                    idx += 1
                continue
            start = idx
            while idx < len(data) and not data[idx:idx + 1].isspace():
                idx += 1
            values.append(int(data[start:idx]))
        idx += 1  # 헤더 종료 공백 1바이트
        width, height, _maxval = values
        return width, height, list(data[idx:idx + width * height])
    raise ValueError(f"unsupported PGM format: {path}")


def export_map(name: str) -> None:
    map_yaml = REPO / "maps" / "grid" / f"{name}.yaml"
    meta = yaml.safe_load(map_yaml.read_text())
    image = map_yaml.parent / meta["image"]
    width, height, pixels = read_pgm(image)
    # ROS 스타일: 0(black)=occupied, 255(white)=free. 중간값은 임계 128 로 나눈다.
    rows = [
        "".join("#" if pixels[r * width + c] < 128 else "." for c in range(width))
        for r in range(height)
    ]
    out = DATA_DIR / "maps" / f"{name}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    origin = meta.get("origin", [0.0, 0.0, 0.0])
    out.write_text(
        '{\n'
        f'  "name": "{name}",\n'
        f'  "width": {width},\n'
        f'  "height": {height},\n'
        f'  "resolution": {meta["resolution"]},\n'
        f'  "origin": [{origin[0]}, {origin[1]}],\n'
        '  "rows": [\n    '
        + ",\n    ".join(f'"{row}"' for row in rows)
        + "\n  ]\n}\n"
    )
    print(f"map: {out.relative_to(REPO)} ({width}x{height})")


def params_file(algo: str, overrides: dict[str, str], tmp: Path) -> Path:
    """Config yaml 경로 — override 가 있으면 default 를 바꾼 사본을 tmp 에 만든다.

    벤치마크 기본 예산(예: PRM num_samples=1500)은 웹 재생 파일로는 수 MB 라,
    웹 자산은 더 작은 예산으로 다시 굴린다. 파라미터는 trace 의
    planning_started 에 기록되므로 재생/parity 는 그대로 성립한다.

    두 config 카테고리를 순서대로 찾는다 — 알고리즘 파일명은 카테고리 간에
    충돌하지 않는다(bench 와 같은 규칙).
    """
    src = REPO / "configs" / "global_planning" / f"{algo}.yaml"
    if not src.exists():
        src = REPO / "configs" / "local_planning" / f"{algo}.yaml"
    if not overrides:
        return src
    doc = yaml.safe_load(src.read_text())
    for p in doc["params"]:
        if p["name"] in overrides:
            raw = overrides[p["name"]]
            p["default"] = int(raw) if p["type"] == "int" else float(raw)
    out = tmp / f"{algo}.yaml"
    out.write_text(yaml.safe_dump(doc, sort_keys=False, allow_unicode=True))
    return out


def run_demo(algo: str, map_name: str, scenario: Path, impl: str, trace_path: Path,
             params_path: Path) -> bool:
    common = [
        "--map", str(REPO / "maps" / "grid" / f"{map_name}.yaml"),
        "--scenario", str(scenario),
        "--params", str(params_path),
        "--trace", str(trace_path),
    ]
    if impl == "py":
        cmd = [sys.executable, str(REPO / "python" / "demos" / f"demo_{algo}.py"), *common]
        env = {"PYTHONPATH": str(REPO / "python")}
    else:
        binary = REPO / "cpp" / "build" / "demos" / f"demo_{algo}"
        if not binary.exists():
            print(f"skip: {binary.relative_to(REPO)} not built", file=sys.stderr)
            return False
        cmd = [str(binary), *common]
        env = {}
    subprocess.run(cmd, check=True, cwd=REPO, env={**os.environ, **env},
                   stdout=subprocess.DEVNULL)
    return True


def export_traces(algo: str, map_name: str, scenario: Path,
                  overrides: dict[str, str]) -> None:
    # C++/Python 데모는 동일 이벤트 열을 방출하므로 웹 자산은 py 한 벌만 만든다.
    for impl in ("py",):
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp) / "trace.jsonl"
            params_path = params_file(algo, overrides, Path(tmp))
            if not run_demo(algo, map_name, scenario, impl, trace, params_path):
                continue
            events = sum(1 for _ in trace.open())
            if events > MAX_EVENTS:
                raise SystemExit(
                    f"{algo}/{map_name}/{impl}: {events} events > {MAX_EVENTS} — "
                    "reduce the demo budget before exporting for the web"
                )
            out = DATA_DIR / "traces" / algo / f"{map_name}.{impl}.jsonl.gz"
            out.parent.mkdir(parents=True, exist_ok=True)
            # mtime=0 으로 고정해 같은 입력이면 같은 바이트가 나오게 한다 (git diff 안정).
            # planning_started 에 찍힌 맵의 절대 경로는 실행한 사람의 디렉터리라 상대 경로로 바꾼다.
            local_prefix = f"{REPO}/".encode()
            with trace.open("rb") as src, gzip.GzipFile(out, "wb", mtime=0) as dst:
                dst.writelines(line.replace(local_prefix, b"") for line in src)
            print(f"trace: {out.relative_to(REPO)} ({events} events)")


def main() -> None:
    parser = argparse.ArgumentParser(description="export web data assets for document/")
    parser.add_argument(
        "--algos", default="", help="comma-separated algorithm slugs (empty: maps only)"
    )
    parser.add_argument("--maps", required=True, help="comma-separated grid map names")
    parser.add_argument("--scenario", default="",
                        help="scenario name under maps/scenarios/ (default: <map>_s1 per map). "
                        "Velocity-obstacle (multi-body) scenarios are named after the scenario itself, e.g. velocity/head_on.")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                        help="param default override for the demo run (repeatable)")
    args = parser.parse_args()
    algos = [a for a in args.algos.split(",") if a]
    overrides = dict(kv.split("=", 1) for kv in args.set)
    for map_name in args.maps.split(","):
        export_map(map_name)
        scenario = REPO / "maps" / "scenarios" / f"{args.scenario or f'{map_name}_s1'}.yaml"
        for algo in algos:
            export_traces(algo, map_name, scenario, overrides)


if __name__ == "__main__":
    main()
