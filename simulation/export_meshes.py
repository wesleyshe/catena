"""Export one STL per rigid body from '../hardware/cad/V8.2 module and engines.3dm' into meshes/.

The file holds one V8.2 module (and its shell drawn again 80 mm above and below it), the two plasma engines stacked on
either side, and outdated parts (layer "dummy (outdated)", skipped). The chain repeats the module every pitch along +Z.
Each STL is in a module frame: module centre (yaw/pitch axis intersection) at the origin, joints at zero, chain along
+Z, metres. Bodies:
  base_first     module 1: shell + bracket + data board + yaw servo + pitch servo (its yaw servo turns the bottom engine)
  base_mid       modules 2-11: the same
  base_last      module 12 without its pitch servo (used until the top engine replaces module 12)
  arm            the C-handle (pivot bosses, side plates, hub, screws), pivots about +X at the module centre
  engine_bottom  the bottom engine, in module 1's frame (it sits on m1's yaw spline, below m1)
  engine_top     the top engine, in the frame of module 12's place (80 mm past m11's centre)
Layers (confirmed by Wesley, 2026-11-29): V8.2::shell (the middle copy), V8.2::servos, V8.2::databoard and the
V8.2::3D print piece holding the servos make the base; the other V8.2::3D print pieces and V8.2::screws the arm.
V8.2::guide's circles share the module centre. The pitch servo's parts are the servo parts centred within 6.1 mm of the
pitch axis's height; the yaw servo's sit below. PLA, Copper, Aluminum and Core::Lateral Attachments are the engines:
below the module, the bottom one; above, the top one.
Usage: .venv/bin/python export_meshes.py
"""
import hashlib
import os
import numpy as np
import rhino3dm as r3
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(HERE), "hardware", "cad", "V8.2 module and engines.3dm")  # never modified
OUT = os.path.join(HERE, "meshes")
STAMP = os.path.join(OUT, "SOURCE.txt")  # which CAD file the meshes came from; verify.py checks it still matches
SHELL_LAYER, SERVO_LAYER, BOARD_LAYER = "V8.2::shell", "V8.2::servos", "V8.2::databoard"
PRINT_LAYER, SCREW_LAYER, GUIDE_LAYER = "V8.2::3D print", "V8.2::screws", "V8.2::guide"
ENGINE_LAYERS = ("PLA", "Copper", "Aluminum", "Core::Lateral Attachments")
BRACKET_Z = (-22.9, 3.05)                # mm from the centre: the 3D-printed piece holding the servos (base)
PITCH_SERVO_Z = 6.1                      # mm: servo parts centred this close to the pitch axis are the pitch servo's
MAX_TRIS = 20000                         # per body; shells are kept at full resolution


def fingerprint(path):
    """SHA-256 of a file: tells whether the CAD has changed since the meshes were exported."""
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def render_mesh(g):
    """Stored render mesh of a Brep/Extrusion/Mesh as a trimesh (mm), or None for curves/points."""
    if isinstance(g, r3.Brep):
        ms = [f.GetMesh(r3.MeshType.Render) for f in g.Faces]
    elif isinstance(g, r3.Extrusion):
        ms = [g.GetMesh(r3.MeshType.Render)]
    elif isinstance(g, r3.Mesh):
        ms = [g]
    else:
        return None
    parts = []
    for mm in ms:
        v = np.array([[p.X, p.Y, p.Z] for p in (mm.Vertices[i] for i in range(len(mm.Vertices)))])
        f = []
        for i in range(len(mm.Faces)):
            a, b, c, d = mm.Faces[i]
            f.append([a, b, c])
            if c != d:
                f.append([a, c, d])
        parts.append(trimesh.Trimesh(v, f, process=False))
    return trimesh.util.concatenate(parts)


def centre(model):
    """The module centre (mm): the common centre of the V8.2::guide circles (r 37 and 40)."""
    cs = np.array([[o.Geometry.Arc.Center.X, o.Geometry.Arc.Center.Y, o.Geometry.Arc.Center.Z] for o in model.Objects
                   if model.Layers[o.Attributes.LayerIndex].FullPath == GUIDE_LAYER])
    assert len(cs) and np.abs(cs - cs[0]).max() < 0.01, f"the guide circles don't share a centre: {cs.round(3)}"
    return cs[0]


def part_of(layer, t):
    """'arm', 'pitch_servo', 'base' or None (not part of the module) for an object, from its layer and where its mesh
    sits (t is already in the module frame, mm)."""
    mid = t.bounds.mean(0)
    if layer == SHELL_LAYER:
        return "base" if np.abs(mid).max() < 1 else None  # the copies 80 mm away are the neighbours' shells
    if layer == SERVO_LAYER:
        return "pitch_servo" if abs(mid[2]) <= PITCH_SERVO_Z else "base"
    if layer == BOARD_LAYER:
        return "base"
    if layer == PRINT_LAYER:
        lo, hi = t.bounds[:, 2]
        return "base" if abs(lo - BRACKET_Z[0]) < 0.5 and abs(hi - BRACKET_Z[1]) < 0.5 else "arm"
    if layer == SCREW_LAYER:
        return "arm"
    return None


def cluster(t, cell):
    """Vertex-clustering decimation: snap vertices to a grid of `cell` mm (error < one cell)."""
    key = np.floor(t.vertices / cell).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    v = np.zeros((inv.max() + 1, 3))
    np.add.at(v, inv, t.vertices)
    v /= np.bincount(inv)[:, None]
    f = inv[t.faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    _, idx = np.unique(np.sort(f, 1), axis=0, return_index=True)
    return trimesh.Trimesh(v, f[np.sort(idx)], process=False)


def decimate(parts):
    """Cluster every non-shell part on the finest grid that keeps the body under MAX_TRIS."""
    keep = [p for p in parts if p.metadata["keep"]]
    rest = [p for p in parts if not p.metadata["keep"]]
    budget = MAX_TRIS - sum(len(p.faces) for p in keep)
    lo, hi = 0.05, 5.0
    for _ in range(25):  # bisect on the grid size (mm)
        cell = (lo + hi) / 2
        lo, hi = (lo, cell) if sum(len(cluster(p, cell).faces) for p in rest) <= budget else (cell, hi)
    print(f"  clustered on a {hi:.2f} mm grid")
    return trimesh.util.concatenate(keep + [cluster(p, hi) for p in rest])


def main():
    model = r3.File3dm.Read(SRC)
    c0 = centre(model)
    print(f"module centre in the file: {c0.round(3)} mm")
    parts, engines, shells = {"base": [], "pitch_servo": [], "arm": []}, {"engine_bottom": [], "engine_top": []}, []
    for o in model.Objects:
        t = render_mesh(o.Geometry)
        if t is None:
            continue
        layer = model.Layers[o.Attributes.LayerIndex].FullPath
        t.apply_translation(-c0)
        t.merge_vertices()
        t.metadata["keep"] = layer == SHELL_LAYER
        if layer == SHELL_LAYER:
            shells.append(t.bounds.mean(0)[2])
        if layer in ENGINE_LAYERS:
            engines["engine_bottom" if t.bounds.mean(0)[2] < 0 else "engine_top"].append(t)
            continue
        kind = part_of(layer, t)
        if kind:
            parts[kind].append(t)
    pitch = min(abs(z) for z in shells if abs(z) > 1)  # the neighbours' shells: the module pitch in this file
    print(f"module pitch in the file: {pitch:.2f} mm")
    for name, p in {**parts, **engines}.items():
        print(f"{name:13}: {len(p):3d} objects, {sum(len(t.faces) for t in p):6d} tris")
    for t in engines["engine_bottom"]:
        t.apply_translation((0, 0, pitch))       # module 1's frame: its centre is one pitch below the file's module
    for t in engines["engine_top"]:
        t.apply_translation((0, 0, -2 * pitch))  # module 12's place: one pitch past module 11 (one above the file's)

    os.makedirs(OUT, exist_ok=True)
    full = parts["base"] + parts["pitch_servo"]
    pick = {"base_first": full, "base_mid": full, "base_last": parts["base"], "arm": parts["arm"], **engines}
    for fname, body in pick.items():
        n0 = sum(len(p.faces) for p in body)
        t = decimate(body) if n0 > MAX_TRIS else trimesh.util.concatenate(body)
        t.apply_scale(0.001)  # mm -> m
        t.export(f"{OUT}/{fname}.stl")
        lo, hi = t.bounds * 1000
        print(f"{fname:13} {n0:6d} -> {len(t.faces):5d} tris  bounds mm {lo.round(1)} .. {hi.round(1)}")
    with open(STAMP, "w") as f:
        f.write(f"{os.path.basename(SRC)}\n{fingerprint(SRC)}\n")


if __name__ == "__main__":
    main()
