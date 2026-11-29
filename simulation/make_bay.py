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
CREW_RGBA = "0.85 0.70 0.55 0.15"     # the crew member: see-through, so the chain stays the focus (Wesley, 2026-11-29)
CREW_X = -0.55                        # m, across the cabin: where they stand, inside the bay on the chain's aisle side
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


# The crew member's two poses, cabin frame (m, from the extra padding's top; y from the middle of the held modules;
# "-" and "+" are their two sides). Lying (Wesley's top-view sketch, 2026-11-29): flat on their back on the mat beside
# the chain, along the bay with the head forward, level with the upper hand; one arm reaches across to the chain by the
# head, the other down to it at the waist; one leg straight, the other bent with its knee out towards the chain. The
# bay is 2 m long, so the chain lies CHAIN_REST_Y forward of its middle for them to fit. Standing at CREW_X, holding it
# in the middle of the bay. Each arm is an upper arm and a forearm, bent at the elbow towards ELBOW.
CHAIN_REST_Y = 0.40  # m: the held modules' middle, forward of the bay's middle, while the chain lies on the mat
MAT_Y = (min(g["pos"][1] - g["size"][1] for g in GEOMS if g["name"].startswith("bay_mat")),  # m: the extra padding
         max(g["pos"][1] + g["size"][1] for g in GEOMS if g["name"].startswith("bay_mat")))  # along the bay (end nets)
CLEAR = 0.02         # m: what's lying on the mat (the chain, the crew member) stays this far from the end nets
LIE = {"foot-": (-0.72, -1.20, 0.06), "knee-": (-0.66, -0.84, 0.06), "hip-": (-0.58, -0.46, 0.06),
       "foot+": (-0.55, -0.90, 0.06), "knee+": (-0.20, -0.74, 0.06), "hip+": (-0.44, -0.46, 0.06),
       "pelvis": (-0.50, -0.44, 0.12), "waist": (-0.56, -0.20, 0.14), "neck": (-0.50, 0.05, 0.14),
       "head": (-0.50, 0.20, 0.11), "shoulder-": (-0.32, 0.03, 0.12), "shoulder+": (-0.64, 0.03, 0.26)}
STAND = {"foot-": (CREW_X, -0.11, 0.06), "foot+": (CREW_X, 0.11, 0.06), "knee-": (CREW_X, -0.11, 0.46),
         "knee+": (CREW_X, 0.11, 0.46), "hip-": (CREW_X, -0.11, 0.86), "hip+": (CREW_X, 0.11, 0.86),
         "pelvis": (CREW_X, 0.0, 0.95), "waist": (CREW_X, 0.0, 1.17), "neck": (CREW_X, 0.0, 1.40),
         "head": (CREW_X, 0.0, 1.63), "shoulder-": (CREW_X, -0.20, 1.42), "shoulder+": (CREW_X, 0.20, 1.42)}
ELBOW = dict(lie=(0.0, -0.6, 1.0), stand=(-0.3, 0.0, -1.0))  # lying: towards the feet and up; standing: down, back
UPPER_ARM, FOREARM = 0.32, 0.36  # m: shoulder to elbow, elbow to the hand's grip


def elbow(shoulder, hand, towards):
    """Where the elbow is: the arm's two segments reach from the shoulder to the hand, bent towards `towards` (or
    straight, stretched, when the hand is further than the arm is long)."""
    d = [h - s for s, h in zip(shoulder, hand)]
    D = math.sqrt(sum(x * x for x in d))
    u = [x / D for x in d]
    if D >= UPPER_ARM + FOREARM:
        return [s + x * D * UPPER_ARM / (UPPER_ARM + FOREARM) for s, x in zip(shoulder, u)]
    a = (UPPER_ARM ** 2 - FOREARM ** 2 + D * D) / (2 * D)
    b = math.sqrt(max(0.0, UPPER_ARM ** 2 - a * a))
    p = [t - sum(x * y for x, y in zip(towards, u)) * x for t, x in zip(towards, u)]  # `towards`, square to the arm
    n = math.sqrt(sum(x * x for x in p)) or 1.0
    return [s + a * x + b * y / n for s, x, y in zip(shoulder, u, p)]


def crew_segments(stand, hands):
    """The crew member's capsules [(from, to, radius)] (shins, thighs, waist, chest, then upper arm and forearm for each
    hand) and head (centre, radius), in the cabin frame from the extra padding's top. stand: 0 lying on the mat, 1
    standing, in between on the way up. hands: (x, y, z) of each held module's centre."""
    mid = sum(h[1] for h in hands) / len(hands)
    feet, head = min(p[1] for p in LIE.values()) - 0.06, LIE["head"][1] + 0.11  # the lying figure's reach along the bay
    lie = min(max(mid, MAT_Y[0] + CLEAR - feet), MAT_Y[1] - CLEAR - head)  # lying, they stay on the mat (arms reach)
    point = lambda k: tuple(a + stand * (b - a) + ((1 - stand) * lie + stand * mid if i == 1 else 0)
                            for i, (a, b) in enumerate(zip(LIE[k], STAND[k])))
    towards = [a + stand * (b - a) for a, b in zip(ELBOW["lie"], ELBOW["stand"])]
    legs = [(point(a + side), point(b + side), 0.06) for a, b in (("foot", "knee"), ("knee", "hip")) for side in "-+"]
    body = [(point("pelvis"), point("waist"), 0.12), (point("waist"), point("neck"), 0.14)]
    arms = []
    for x, y, z in hands:
        shoulder, grip = point("shoulder+" if y > mid else "shoulder-"), (x - 0.05, y, z)
        e = elbow(shoulder, grip, towards)
        arms += [(shoulder, e, 0.045), (e, grip, 0.04)]
    return legs + body + arms, (point("head"), 0.11)


def capsule(a, b):
    """A capsule from a to b as MuJoCo keeps it: its centre, its quaternion (its z along a -> b), its half-length."""
    d = [q - p for p, q in zip(a, b)]
    length = math.sqrt(sum(x * x for x in d))
    u = [x / length for x in d]
    q = (1 + u[2], -u[1], u[0], 0.0) if u[2] > -1 + 1e-9 else (0.0, 1.0, 0.0, 0.0)
    n = math.sqrt(sum(x * x for x in q))
    return [(p + r) / 2 for p, r in zip(a, b)], [x / n for x in q], length / 2


def crew(body, hands):
    """The crew member: a see-through picture (no mass, touches nothing), standing on the extra padding beside the chain
    held in the middle of the bay, on its aisle side. hands: (x, y, z) of each held module, cabin frame. flight.py poses
    them at run time (lying on the mat by the chain, standing up with it) and fades them out once they let go.
    Positions here are in the cabin body's frame (from HOLD)."""
    look = dict(rgba=CREW_RGBA, contype="0", conaffinity="0", mass="0", group="1")
    rel = lambda p: [x - h for x, h in zip(p, HOLD)]
    parts, (head, r) = crew_segments(1.0, hands)
    for k, (a, b, radius) in enumerate(parts):
        ET.SubElement(body, "geom", name=f"crew{k}", type="capsule", fromto=v(*rel(a), *rel(b)), size=v(radius), **look)
    ET.SubElement(body, "geom", name="crew_head", type="sphere", pos=v(*rel(head)), size=v(r), **look)


def cabin(rolling, looks=True, hands=()):
    """The cabin body, at HOLD: 10 t, on hinge cabin_pitch about x, with the bay's collision parts (massless: the cabin is
    moved, never pushed), its look (looks=False leaves it out, and needs no mesh assets), the crew member holding the
    modules at hands ((x, y, z) of each, cabin frame), and a camera."""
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
    if looks and hands:
        crew(body, hands)
    eye = (-2.4, -1.2, 0.5)  # a camera on the cabin, standing in the aisle aft of the bay, looking at where the chain is held
    back = [c / math.sqrt(sum(e * e for e in eye)) for c in eye]
    right = [-back[1], back[0], 0]
    right = [c / math.hypot(*right) for c in right]
    up = [back[1] * right[2] - back[2] * right[1], back[2] * right[0] - back[0] * right[2], back[0] * right[1] - back[1] * right[0]]
    ET.SubElement(body, "camera", name="cabin", pos=v(*eye), xyaxes=v(*right, *up), fovy="70")
    return body


def cabin_xml(looks=False):
    """The cabin body as XML text (for checks that build a small model around it)."""
    return ET.tostring(cabin(0.0, looks), encoding="unicode")
