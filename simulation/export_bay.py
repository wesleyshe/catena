"""Export our bay on the A310 from '../hardware/cad/a310 bay.3dm' into meshes/bay.json (what collides) and meshes/bay/
(what it looks like), for make_bay.py.

The cabin frame (metres): x across the cabin (towards the starboard wall), y forward along it, z up; the origin is the
middle of the bay (along and across) on top of its extra padding. From the bay model (mm; x aft from the front of the
test area, y starboard from the centreline, z up from the stud tops): x = (y - 1533.5), y = -(x - 4000), z = z - 66.
What collides (bay.json "geoms": name, kind, type, pos, quat, size, face):
  padding  the floor padding and the bay's extra padding: boxes (they're boxes in the CAD)
  floor    the floor under them: a box
  net      the aisle net and the two end nets: 150 mm boxes on the far side of each net's plane, over its outline
  post     the two corner posts: cylinders
  wall     the starboard wall and ceiling: a 30 mm box behind each flat face that faces the cabin (the CAD's 1 m pieces
           aren't convex, and MuJoCo would collide with their convex hull)
The seat tracks only show. "face" is the axis (in the geom's frame) of the face toward the cabin.
Usage: .venv/bin/python export_bay.py
"""
import json
import math
import os

import numpy as np
import rhino3dm as r3
import trimesh

from export_meshes import fingerprint, render_mesh

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(HERE), "hardware", "cad", "a310 bay.3dm")  # never modified
OUT = os.path.join(HERE, "meshes", "bay")
JSON = os.path.join(HERE, "meshes", "bay.json")
STAMP = os.path.join(OUT, "SOURCE.txt")
CENTRE = np.array([4000.0, 1533.5, 66.0])  # mm in the bay model: the bay's middle, on top of its extra padding
HOLD = (0.0, 0.0, 1.1)     # m, cabin frame: where the crew member holds the chain (1.1 m above the extra padding)
NET_T, WALL_T = 0.150, 0.030  # m: the nets' collision depth, the wall panels' thickness
INSIDE = np.array([1000.0, 1000.0])  # mm, bay (y, z): a point in the cabin the wall's faces look towards
LOOKS = {"Floor": "0.55 0.55 0.55 1", "Tracks": "0.12 0.37 0.75 1", "Padding": "0.81 0.85 0.89 1",
         "Extra padding inside cage": "0.72 0.80 0.88 1", "Walls": "0.91 0.89 0.85 1", "Ceiling": "0.95 0.94 0.93 1",
         "Nets": "0.92 0.95 0.93 0.18", "Frame": "0.97 0.97 0.97 1"}


def to_cabin(p):
    """Points in the bay model (mm, rows) to the cabin frame (m)."""
    p = np.atleast_2d(p) - CENTRE
    return np.column_stack([p[:, 1], -p[:, 0], p[:, 2]]) / 1000


def box(name, kind, lo, hi, face):
    """An axis-aligned box in the cabin frame from its corners (m)."""
    lo, hi = np.minimum(lo, hi), np.maximum(lo, hi)
    return dict(name=name, kind=kind, type="box", pos=list((lo + hi) / 2), quat=[1, 0, 0, 0], size=list((hi - lo) / 2),
                face=face)


def quat(R):
    """Unit quaternion (w, x, y, z) of a rotation matrix."""
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if w > 1e-6:
        return [w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)]
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    q = [0.0] * 4
    q[i + 1] = math.sqrt(max(0.0, 1 + R[i, i] - R[j, j] - R[k, k])) / 2
    q[0] = (R[k, j] - R[j, k]) / (4 * q[i + 1])
    q[j + 1] = (R[j, i] + R[i, j]) / (4 * q[i + 1])
    q[k + 1] = (R[k, i] + R[i, k]) / (4 * q[i + 1])
    return q


def wall_panels(brep, start):
    """One box behind each flat face of a wall piece that faces into the cabin (not the end caps)."""
    out = []
    for f in brep.Faces:
        if not f.IsPlanar():
            continue
        dom_u, dom_v = f.Domain(0), f.Domain(1)
        u, v = (dom_u.T0 + dom_u.T1) / 2, (dom_v.T0 + dom_v.T1) / 2
        n = np.array([f.NormalAt(u, v).X, f.NormalAt(u, v).Y, f.NormalAt(u, v).Z]) * (-1 if f.OrientationIsReversed else 1)
        if abs(n[0]) > math.sin(math.radians(6)):
            continue  # an end cap
        mesh = f.GetMesh(r3.MeshType.Render)
        pts = np.array([[p.X, p.Y, p.Z] for p in (mesh.Vertices[i] for i in range(len(mesh.Vertices)))])
        mid = pts.mean(0)
        if (INSIDE - mid[1:]) @ n[1:] <= 0:
            continue  # it faces out of the cabin
        c = to_cabin(pts)
        w = np.array([n[1], -n[0], n[2]])  # the face's normal in the cabin frame (into the cabin)
        a = np.array([0.0, 1.0, 0.0])      # along the cabin
        b = np.cross(w, a)                 # across the face
        R = np.column_stack([a, b, w])
        lo, hi = (c @ R).min(0), (c @ R).max(0)
        half = [(hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2, WALL_T / 2]
        centre = R @ np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2] - WALL_T / 2])
        out.append(dict(name=f"bay_wall_{start + len(out):02d}", kind="wall", type="box", pos=list(centre),
                        quat=quat(R), size=half, face=[0, 0, 1]))
    return out


def main():
    model = r3.File3dm.Read(SRC)
    geoms, looks = [], {}
    for o in model.Objects:
        layer = model.Layers[o.Attributes.LayerIndex].FullPath.split("::")[-1]
        t = render_mesh(o.Geometry)
        if t is None:
            continue  # curves
        looks.setdefault(layer, []).append(trimesh.Trimesh(to_cabin(t.vertices), t.faces, process=False))
        lo, hi = to_cabin(t.vertices).min(0), to_cabin(t.vertices).max(0)
        x0 = int(round(t.vertices[:, 0].min()))
        if layer in ("Padding", "Extra padding inside cage"):
            geoms.append(box(f"bay_{'pad' if layer == 'Padding' else 'mat'}_x{x0}", "padding", lo, hi, [0, 0, 1]))
        elif layer == "Floor":
            geoms.append(box("bay_floor", "floor", lo, hi, [0, 0, 1]))
        elif layer == "Frame":
            r, mid = (hi[0] - lo[0]) / 2, (lo + hi) / 2
            name = "bay_post_fwd" if mid[1] > 0 else "bay_post_aft"
            geoms.append(dict(name=name, kind="post", type="cylinder", pos=list(mid), quat=[1, 0, 0, 0],
                              size=[r, (hi[2] - lo[2]) / 2], face=[1, 0, 0]))
        elif layer == "Nets":
            span = hi - lo
            if span[0] < 1e-3:  # in a plane across... of constant x: the aisle net (across = cabin x)
                geoms.append(box("bay_net_aisle", "net", [lo[0] - NET_T, lo[1], lo[2]], [lo[0], hi[1], hi[2]], [1, 0, 0]))
            else:  # constant cabin y: an end net, its far side is outside the bay
                fwd = lo[1] > 0
                y0, y1 = (lo[1], lo[1] + NET_T) if fwd else (lo[1] - NET_T, lo[1])
                geoms.append(box(f"bay_net_{'fwd' if fwd else 'aft'}", "net", [lo[0], y0, lo[2]], [hi[0], y1, hi[2]],
                                 [0, -1, 0] if fwd else [0, 1, 0]))
        elif layer in ("Walls", "Ceiling"):
            if lo[1] < 0.5 and hi[1] > -0.5:  # only the wall pieces over the bay need to collide
                geoms += wall_panels(o.Geometry, sum(g["kind"] == "wall" for g in geoms))
    os.makedirs(OUT, exist_ok=True)
    visuals = []
    for layer, parts in looks.items():
        fname = layer.lower().replace(" ", "_") + ".stl"
        trimesh.util.concatenate(parts).export(os.path.join(OUT, fname))
        visuals.append(dict(mesh=f"bay/{fname}", rgba=LOOKS.get(layer, "0.8 0.8 0.8 1")))
    data = dict(source=[os.path.basename(SRC), fingerprint(SRC)], hold=list(HOLD), geoms=geoms, visuals=visuals)
    with open(JSON, "w") as f:
        json.dump(data, f, indent=1)
    with open(STAMP, "w") as f:
        f.write(f"{os.path.basename(SRC)}\n{fingerprint(SRC)}\n")
    kinds = {}
    for g in geoms:
        kinds[g["kind"]] = kinds.get(g["kind"], 0) + 1
    print(f"wrote {JSON}: {len(geoms)} collision parts {kinds}; {len(visuals)} looks in {OUT}")


if __name__ == "__main__":
    main()
