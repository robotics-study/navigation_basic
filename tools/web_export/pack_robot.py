"""Pack the open meshes of the Clearpath Husky into document/public/robots/husky.bin.

    python tools/web_export/pack_robot.py <directory with the files below and the LICENSE>

The meshes come from husky_description in https://github.com/husky/husky (branch noetic-devel,
BSD-3-Clause) and the placement of the parts from its URDF. The site loads the packed file,
which is about a fiftieth of the size of the originals. Needs numpy, and
fast-simplification when a mesh has more than a few hundred triangles.
"""

from __future__ import annotations

import json
import re
import struct
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
# Share of the triangles that is kept, and the count below which a mesh stays as it is.
KEEP, SMALL = 0.2, 900


@dataclass(frozen=True)
class Part:
    mesh: str
    color: tuple[float, float, float]
    at: tuple[float, float, float] = (0.0, 0.0, 0.0)  # in the frame of its body
    # Axes of the body along which the mesh's own x, y and z point.
    axes: tuple[str, str, str] = ("x", "y", "z")
    turn: bool = False  # by 180 degrees around the vertical, for a part used at both ends


@dataclass(frozen=True)
class Vehicle:
    name: str
    license: str
    height: float  # of the body frame above the floor
    parts: tuple[Part, ...]
    wheel: Part
    wheels: tuple[tuple[float, float, float], ...]  # centres in the frame of the body


DARK, BLACK, YELLOW = (0.13, 0.13, 0.14), (0.07, 0.07, 0.07), (0.95, 0.72, 0.02)
VEHICLE = Vehicle(
    name="husky",
    license="clearpath_husky",
    height=0.1452,
    parts=(
        Part("base_link.stl", DARK),
        Part("top_chassis.stl", YELLOW),
        Part("user_rail.stl", BLACK, (0.272, 0.0, 0.245)),
        Part("bumper.dae", BLACK, (0.48, 0.0, 0.091)),
        Part("bumper.dae", BLACK, (-0.48, 0.0, 0.091), turn=True),
        Part("hokuyo_ust10.stl", BLACK, (0.35, 0.0, 0.2514)),
    ),
    wheel=Part("wheel.stl", BLACK),
    wheels=tuple((x, y, 0.03282) for x in (0.256, -0.256) for y in (0.2775, -0.2775)),
)


def read_stl(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Binary STL: an 80-byte header, the count, then 50 bytes per triangle."""
    layout = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("unused", "<u2")])
    corners = np.frombuffer(path.read_bytes(), layout, offset=84)["corners"]
    return corners.reshape(-1, 3).copy(), np.arange(len(corners) * 3).reshape(-1, 3)


def read_dae(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Collada with one mesh whose node has no transform of its own."""
    root = ET.fromstring(re.sub(r'\sxmlns="[^"]+"', "", path.read_text(), count=1))
    mesh = root.find(".//mesh")
    assert mesh is not None
    link = mesh.find("vertices/input[@semantic='POSITION']")
    assert link is not None
    numbers = mesh.find(f"source[@id='{link.attrib['source'][1:]}']/float_array")
    assert numbers is not None and numbers.text
    faces = []
    for group in mesh.findall("triangles"):
        stride = 1 + max(int(i.attrib["offset"]) for i in group.findall("input"))
        entries = group.find("p")
        assert entries is not None and entries.text
        faces.append(np.array(entries.text.split(), int)[::stride].reshape(-1, 3))
    return np.array(numbers.text.split(), np.float32).reshape(-1, 3), np.concatenate(faces)


def weld(verts: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Merge equal positions; simplification stops at seams otherwise."""
    unique, index = np.unique(np.round(verts, 5), axis=0, return_inverse=True)
    faces = index.reshape(-1)[faces]
    a, b, c = faces.T
    return unique.astype(np.float32), faces[(a != b) & (b != c) & (a != c)].astype(np.int32)


def turned(verts: np.ndarray, axes: tuple[str, str, str]) -> np.ndarray:
    out = np.zeros_like(verts)
    for column, axis in enumerate(axes):
        out[:, "xyz".index(axis[-1])] = -verts[:, column] if axis[0] == "-" else verts[:, column]
    return out


def simplified(verts: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if len(faces) <= SMALL:
        return verts, faces
    # Only packing needs this library, so the tests run without it.
    import fast_simplification

    out: tuple[np.ndarray, np.ndarray] = fast_simplification.simplify(
        verts, faces, 1 - max(KEEP, SMALL / len(faces))
    )
    return out


def pack(source: Path, vehicle: Vehicle) -> bytes:
    """The format of robotModel.ts: header length, JSON header, quantized meshes."""
    meshes: dict[str, dict[str, object]] = {}
    geoms, blob = [], b""
    bodies = [(0, p) for p in vehicle.parts]
    bodies += [(k + 1, vehicle.wheel) for k in range(len(vehicle.wheels))]
    for body, part in bodies:
        geoms.append({
            "body": body + 1, "mesh": part.mesh, "color": part.color, "pos": part.at,
            "quat": [0, 0, 0, 1] if part.turn else [1, 0, 0, 0],
        })
        if part.mesh in meshes:
            continue
        path = source / part.mesh
        verts, faces = simplified(*weld(*(read_dae if path.suffix == ".dae" else read_stl)(path)))
        verts = turned(verts, part.axes)
        low, size = verts.min(0), float((verts.max(0) - verts.min(0)).max())
        meshes[part.mesh] = {
            "offset": len(blob), "vertices": len(verts), "triangles": len(faces),
            "low": low.round(6).tolist(), "size": round(size, 6),
        }
        blob += np.round((verts - low) / size * 65535).astype("<u2").tobytes()
        blob += np.asarray(faces).astype("<u2").tobytes()
    rest = [[0.0, 0.0, vehicle.height]]
    rest += [[x, y, round(z + vehicle.height, 6)] for x, y, z in vehicle.wheels]
    names = ["body", *(f"wheel{k}" for k in range(len(vehicle.wheels)))]
    header = json.dumps({"bodies": names, "rest": rest, "geoms": geoms, "meshes": meshes}).encode()
    header += b" " * (-len(header) % 4)
    return struct.pack("<I", len(header)) + header + blob


def main(argv: list[str]) -> None:
    source = Path(argv[0])
    out = ROOT / "document" / "public" / "robots" / f"{VEHICLE.name}.bin"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(pack(source, VEHICLE))
    terms = ROOT / "third_party" / VEHICLE.license / "LICENSE"
    terms.parent.mkdir(parents=True, exist_ok=True)
    terms.write_bytes((source / "LICENSE").read_bytes())
    print(out.name, out.stat().st_size // 1024, "KB")


if __name__ == "__main__":
    main(sys.argv[1:])
