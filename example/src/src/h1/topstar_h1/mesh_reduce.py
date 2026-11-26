"""Shrink binary STL meshes that MuJoCo refuses (it decodes at most 200000 faces).

H1 v2's `base_link.STL` has 249196. The MuJoCo viewer uses it for looks only
(`backends.mujoco.build_v2_model(visual=True)` has contacts off), so a vertex-clustering
decimation is enough: snap vertices to a grid, merge, drop the triangles that collapse.
A copy of h1_palletize's sim/mesh_reduce.py (topstar_ros2 does not depend on h1_palletize).

    path = mujoco_safe_stl("/.../base_link.STL")   # the original if it is small enough

Reduced copies are cached in ~/.cache/topstar_h1/meshes (TOPSTAR_MESH_CACHE overrides),
keyed by the source's content hash, so a re-export is picked up.
"""
from __future__ import annotations

import hashlib
import os
import struct

import numpy as np

MUJOCO_MAX_FACES = 200000
_REC = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])


def face_count(path: str) -> int:
    with open(path, "rb") as fh:
        head = fh.read(84)
    return struct.unpack("<I", head[80:84])[0]


def read_stl(path: str) -> np.ndarray:
    """Triangles (n, 3, 3) of a binary STL."""
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0]
    return np.frombuffer(data, dtype=_REC, count=n, offset=84)["v"].astype(np.float64)


def write_stl(path: str, tris: np.ndarray) -> None:
    rec = np.zeros(len(tris), dtype=_REC)
    rec["v"] = tris
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    rec["n"] = nrm / np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    tmp = path + ".tmp"
    with open(tmp, "wb") as fh:
        fh.write(b"topstar_h1 mesh_reduce".ljust(80, b" "))
        fh.write(struct.pack("<I", len(tris)))
        fh.write(rec.tobytes())
    os.replace(tmp, path)


def cluster(tris: np.ndarray, cell: float) -> np.ndarray:
    """Vertex clustering on a `cell`-metre grid; each cluster moves to its mean."""
    v = tris.reshape(-1, 3)
    keys = np.floor(v / cell).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    sums = np.zeros((inv.max() + 1, 3))
    np.add.at(sums, inv, v)
    rep = sums / np.bincount(inv)[:, None]
    f = inv.reshape(-1, 3)
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    first = np.unique(np.sort(f, axis=1), axis=0, return_index=True)[1]
    return rep[f[np.sort(first)]]                          # duplicates dropped, winding kept


def reduce_to(tris: np.ndarray, max_faces: int, cell: float = 0.001) -> tuple[np.ndarray, float]:
    """Smallest grid (from `cell`, growing x1.25) whose result fits `max_faces`."""
    while True:
        out = cluster(tris, cell)
        if len(out) <= max_faces:
            return out, cell
        cell *= 1.25


def mujoco_safe_stl(path: str, max_faces: int = MUJOCO_MAX_FACES - 10000) -> str:
    """`path` if MuJoCo can read it, else a cached reduced copy."""
    if face_count(path) <= MUJOCO_MAX_FACES:
        return path
    digest = hashlib.sha256(open(path, "rb").read()).hexdigest()[:16]
    cache = os.path.expanduser(os.environ.get("TOPSTAR_MESH_CACHE", "~/.cache/topstar_h1/meshes"))
    os.makedirs(cache, exist_ok=True)
    out = os.path.join(cache, f"{os.path.splitext(os.path.basename(path))[0]}_{digest}_{max_faces}.stl")
    if not os.path.isfile(out):
        tris, _ = reduce_to(read_stl(path), max_faces)
        write_stl(out, tris)
    return out
