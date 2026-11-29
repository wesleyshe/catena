"""Our bay on the A310, in the model: the cabin body that turns with the plane, carrying the bay's padding, nets, posts,
wall and ceiling (from meshes/bay.json, written by export_bay.py from ../hardware/cad/a310 bay.3dm) and a camera.
make_chain.build() calls cabin() for a run with a flight. Stdlib only, like make_chain.py.

The cabin frame: x across the cabin (towards the starboard wall), y forward along it, z up; its origin is the bay's
middle on top of its extra padding. The cabin body sits at HOLD (where the crew member holds the chain), which is also
the hinge (cabin_pitch, about x) that flight.py turns with the plane's pitch.
"""
import json
import math
import os
import xml.etree.ElementTree as ET

from spec import FLIGHT, v

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "meshes", "bay.json")) as _f:
    BAY = json.load(_f)
HOLD = tuple(BAY["hold"])  # m, cabin frame: where the chain is held, 1.1 m above the extra padding
GEOMS = BAY["geoms"]       # what collides: name, kind (padding, floor, net, post, wall), type, pos, quat, size, face
PAD_IMPEDANCE = (0.9, 0.95, 0.001)  # the padding's solimp: firm once touched
NET_IMPEDANCE, NET_DAMPING = 0.05, 0.3  # the nets: a weak contact (so gravity isn't cancelled) with a spring and a
                                        # damping ratio; nets bounce, hence the low damping


def net_contact(sag_mm):
    """The net's contact: the spring of a net that sags sag_mm under a module at 1 g, so a landing sinks in as far as it
    would on that net. MuJoCo scales a direct stiffness and damping (negative solref) by the impedance, hence the
    (1 - d)."""
    k = (1 - NET_IMPEDANCE) * 9.81 / (sag_mm / 1000)
    return dict(solref=v(-k, -2 * NET_DAMPING * math.sqrt(k)), solimp=v(NET_IMPEDANCE, NET_IMPEDANCE, 0.001))


def pad_contact(sink_mm, damping):
    """The padding's contact: a spring that lets one module sink sink_mm at 1 g, and a damping ratio (0.6 gives a
    bounce of about e = 0.25, measured by a drop test in MuJoCo, 2026-11-29)."""
    k = 9.81 / (sink_mm / 1000)
    return dict(solref=v(-k, -2 * damping * math.sqrt(k)), solimp=v(*PAD_IMPEDANCE))


def rotation(q):
    """3x3 rotation (rows) of a unit quaternion (w, x, y, z)."""
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def assets(asset):
    """The bay's meshes, for the look."""
    for k, vis in enumerate(BAY["visuals"]):
        ET.SubElement(asset, "mesh", name=f"bay_look{k}", file=vis["mesh"])


def cabin(rolling, looks=True):
    """The cabin body, at HOLD: 10 t, on hinge cabin_pitch about x, with the bay's collision parts (massless: the cabin is
    moved, never pushed), its look (looks=False leaves it out, and needs no mesh assets) and a camera."""
    body = ET.Element("body", name="cabin", pos=v(*HOLD))
    ET.SubElement(body, "inertial", pos="0 0 0", mass="1e4", diaginertia="1e4 1e4 1e4")
    ET.SubElement(body, "joint", name="cabin_pitch", type="hinge", axis="1 0 0", damping="0", armature="0", frictionloss="0")
    contact = {"padding": dict(condim="6", friction=v(1, 0.005, rolling),
                               **pad_contact(FLIGHT["padding_sink_mm"], FLIGHT["padding_damping"])),
               "net": dict(condim="6", friction=v(1, 0.005, rolling), **net_contact(FLIGHT["net_sag_mm"]))}
    for g in GEOMS:
        pos = [p - h for p, h in zip(g["pos"], HOLD)]
        ET.SubElement(body, "geom", name=g["name"], type=g["type"], pos=v(*pos), quat=v(*g["quat"]), size=v(*g["size"]),
                      rgba="0.5 0.5 0.5 0", group="3", mass="0", **contact.get(g["kind"], {}))
    if looks:
        for k, vis in enumerate(BAY["visuals"]):
            ET.SubElement(body, "geom", name=f"bay_look{k}", type="mesh", mesh=f"bay_look{k}", rgba=vis["rgba"],
                          pos=v(*(-h for h in HOLD)), contype="0", conaffinity="0", mass="0", group="1")
    eye = (-0.9, -1.6, 0.4)  # a camera on the cabin, in the aisle aft of the bay, looking at where the chain is held
    back = [c / math.sqrt(sum(e * e for e in eye)) for c in eye]
    right = [-back[1], back[0], 0]
    right = [c / math.hypot(*right) for c in right]
    up = [back[1] * right[2] - back[2] * right[1], back[2] * right[0] - back[0] * right[2], back[0] * right[1] - back[1] * right[0]]
    ET.SubElement(body, "camera", name="cabin", pos=v(*eye), xyaxes=v(*right, *up), fovy="70")
    return body


def cabin_xml(looks=False):
    """The cabin body as XML text (for checks that build a small model around it)."""
    return ET.tostring(cabin(0.0, looks), encoding="unicode")
