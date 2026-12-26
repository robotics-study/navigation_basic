"""tools/web_export/pack_robot.py: mesh readers and the packed format the site loads."""

import importlib.util
import json
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location(
    "pack_robot", ROOT / "tools" / "web_export" / "pack_robot.py"
)
assert _spec is not None and _spec.loader is not None
pack_robot = importlib.util.module_from_spec(_spec)
sys.modules["pack_robot"] = pack_robot
_spec.loader.exec_module(pack_robot)

CORNERS = np.array([[0, 0, 0], [2, 0, 0], [0, 1, 0], [0, 0, 0.5]], np.float32)
FACES = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]])

DAE = """<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema"><library_geometries><geometry><mesh>
<source id="p"><float_array id="pa" count="12">{points}</float_array></source>
<vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
<triangles count="4"><input semantic="VERTEX" source="#v" offset="0"/>
<input semantic="NORMAL" source="#n" offset="1"/><p>{indices}</p></triangles>
</mesh></geometry></library_geometries></COLLADA>"""


def write_stl(path: Path) -> None:
    layout = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("unused", "<u2")])
    rows = np.zeros(len(FACES), layout)
    rows["corners"] = CORNERS[FACES]
    path.write_bytes(b" " * 80 + struct.pack("<I", len(FACES)) + rows.tobytes())


def write_dae(path: Path) -> None:
    indices = " ".join(f"{i} 0" for i in FACES.reshape(-1))
    path.write_text(DAE.format(points=" ".join(map(str, CORNERS.reshape(-1))), indices=indices))


def unpack(data: bytes) -> tuple[dict, dict[str, tuple[np.ndarray, np.ndarray]]]:
    (size,) = struct.unpack_from("<I", data)
    header, blob = json.loads(data[4:4 + size]), data[4 + size:]
    meshes = {}
    for name, m in header["meshes"].items():
        verts = np.frombuffer(blob, "<u2", m["vertices"] * 3, m["offset"]).reshape(-1, 3)
        faces = np.frombuffer(blob, "<u2", m["triangles"] * 3, m["offset"] + m["vertices"] * 6)
        meshes[name] = verts / 65535 * m["size"] + m["low"], faces.reshape(-1, 3)
    return header, meshes


def test_stl_and_dae_give_the_same_solid(tmp_path: Path) -> None:
    write_stl(tmp_path / "a.stl")
    write_dae(tmp_path / "a.dae")
    for read, name in ((pack_robot.read_stl, "a.stl"), (pack_robot.read_dae, "a.dae")):
        verts, faces = pack_robot.weld(*read(tmp_path / name))
        assert len(verts) == 4
        assert sorted(map(sorted, verts[faces].sum(1).tolist())) == sorted(
            map(sorted, CORNERS[FACES].sum(1).tolist())
        )


def test_weld_drops_triangles_without_area() -> None:
    doubled = np.vstack([CORNERS, CORNERS[:1]])
    verts, faces = pack_robot.weld(doubled, np.array([[0, 1, 2], [0, 4, 1]]))
    assert len(verts) == 4 and len(faces) == 1


def test_pack_places_parts_and_shares_meshes(tmp_path: Path) -> None:
    write_stl(tmp_path / "body.stl")
    write_dae(tmp_path / "wheel.dae")
    grey = (0.5, 0.5, 0.5)
    vehicle = pack_robot.Vehicle(
        name="toy", license="toy", height=0.1,
        parts=(pack_robot.Part("body.stl", grey, axes=("y", "z", "x")),
               pack_robot.Part("body.stl", grey, (1.0, 0.0, 0.0), turn=True)),
        wheel=pack_robot.Part("wheel.dae", grey, axes=("x", "z", "-y")),
        wheels=((0.3, 0.2, 0.05), (-0.3, 0.2, 0.05)),
    )
    header, meshes = unpack(pack_robot.pack(tmp_path, vehicle))
    assert header["bodies"] == ["body", "wheel0", "wheel1"]
    assert header["rest"][1] == pytest.approx([0.3, 0.2, 0.15])
    assert [g["body"] for g in header["geoms"]] == [1, 1, 2, 3]
    assert header["geoms"][1]["quat"] == [0, 0, 0, 1]
    assert set(meshes) == {"body.stl", "wheel.dae"}
    # The long edge of the solid lies on x, and the axes above send x to y and to x.
    assert np.ptp(meshes["body.stl"][0], axis=0) == pytest.approx([0.5, 2.0, 1.0], abs=1e-4)
    assert np.ptp(meshes["wheel.dae"][0], axis=0) == pytest.approx([2.0, 0.5, 1.0], abs=1e-4)


def test_large_meshes_lose_triangles(monkeypatch: pytest.MonkeyPatch) -> None:
    asked = []

    class Library:
        @staticmethod
        def simplify(
            verts: np.ndarray, faces: np.ndarray, share: float
        ) -> tuple[np.ndarray, np.ndarray]:
            asked.append(share)
            return verts, faces[:900]

    monkeypatch.setitem(sys.modules, "fast_simplification", Library)
    assert len(pack_robot.simplified(CORNERS, np.zeros((10000, 3), int))[1]) == 900
    assert asked == [pytest.approx(0.8)]


def test_main_writes_the_model_and_its_license(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    source, root = tmp_path / "source", tmp_path / "root"
    source.mkdir()
    (source / "LICENSE").write_text("terms")
    vehicle = pack_robot.VEHICLE
    for part in (*vehicle.parts, vehicle.wheel):
        (write_dae if part.mesh.endswith(".dae") else write_stl)(source / part.mesh)
    monkeypatch.setattr(pack_robot, "ROOT", root)
    pack_robot.main([str(source)])
    header, _ = unpack((root / "document/public/robots" / f"{vehicle.name}.bin").read_bytes())
    assert len(header["rest"]) == 5
    assert (root / "third_party" / vehicle.license / "LICENSE").read_text() == "terms"


def test_published_model_stands_on_the_floor() -> None:
    packed = ROOT / "document/public/robots" / f"{pack_robot.VEHICLE.name}.bin"
    header, meshes = unpack(packed.read_bytes())
    for geom in header["geoms"][-4:]:
        lowest = meshes[geom["mesh"]][0][:, 2].min() + header["rest"][geom["body"] - 1][2]
        assert lowest == pytest.approx(0.0, abs=0.01)
