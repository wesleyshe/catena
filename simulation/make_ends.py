"""The plasma engines at the chain's two ends, in the model (make_chain.build() calls these). Stdlib only, like
make_chain.py.

  bottom engine  body ee1, a child of m1 at m1's centre on hinge m1_yaw (about -Z, so + turns the m12 side +, like every
                 yaw): it has no servo of its own, m1's yaw servo turns it. Mesh engine_bottom (in m1's frame).
  top engine     body m12, one pitch past m11 on hinge m12_yaw, its own servo. Mesh engine_top. build() makes it as the
                 chain's last body; top() gives its geoms.
Each has a collision box over its body (its hull; the CAD is 79.4 mm square), a nozzle site at its flat end, and a site
actuator that pushes along the chain into it (the exhaust goes out of the end): ee1_n0 and ee12_n0, throttle 0-1,
thrust_N each at full throttle (spec.toml [engine]).
"""
import xml.etree.ElementTree as ET

from spec import MASS, SPEC, v

ENGINE_RGBA = "0.62 0.62 0.70 1"
NOZZLE_RGBA = ("0.35 0.25 0.10 1", "0.55 0.75 1 1")  # off, firing (ends.py swaps them)
HALF_W = 0.0397                   # m: half the engines' width (CAD: 79.4 mm square)
BOTTOM = (-0.1612, -0.0316)       # m, along m1's z: the bottom engine from its flat end to where it meets m1 (CAD)
TOP = (-0.0381, 0.0809)           # m, along m12's z: the top engine from where it meets m11's hub to its flat end (CAD)


def hull(body, name, span, mass):
    """The engine's collision box over span (along its body's z) and its mass, and its nozzle at the flat end."""
    lo, hi = span
    ET.SubElement(body, "geom", {"class": "collision", "type": "box", "name": f"{name}_hull", "mass": v(mass),
                                 "size": v(HALF_W, HALF_W, (hi - lo) / 2), "pos": v(0, 0, (lo + hi) / 2),
                                 "shellinertia": "false"})


def nozzle(body, name, z, out):
    """The nozzle site at the flat end (z), its z axis along the exhaust (out: +1 or -1)."""
    ET.SubElement(body, "site", name=f"{name}_nozzle", type="sphere", size="0.012", rgba=NOZZLE_RGBA[0],
                  pos=v(0, 0, z), zaxis=v(0, 0, out))


def bottom(m1, yaw_limits):
    """The bottom engine on m1 (body element m1). Returns its body."""
    ee = ET.SubElement(m1, "body", name="ee1")
    ET.SubElement(ee, "joint", dict(name="m1_yaw", axis="0 0 -1", **yaw_limits))
    ET.SubElement(ee, "geom", {"class": "visual", "mesh": "engine_bottom", "rgba": ENGINE_RGBA, "name": "ee1_visual"})
    hull(ee, "ee1", BOTTOM, MASS["engine_bottom_g"] / 1000)
    nozzle(ee, "ee1", BOTTOM[0], -1)
    return ee


def top(m12):
    """The top engine's geoms and nozzle on body m12 (build() made the body and its hinge m12_yaw)."""
    ET.SubElement(m12, "geom", {"class": "visual", "mesh": "engine_top", "rgba": ENGINE_RGBA, "name": "m12_visual"})
    hull(m12, "m12", TOP, MASS["engine_top_g"] / 1000)
    nozzle(m12, "ee12", TOP[1], 1)


def actuators(act, thrust_n=None):
    """The two engines' actuators, after the joint servos: each pushes against its nozzle's exhaust."""
    gain = SPEC["engine"]["thrust_N"] if thrust_n is None else thrust_n
    for name in ("ee1", "ee12"):
        ET.SubElement(act, "general", name=f"{name}_n0", site=f"{name}_nozzle", gear="0 0 -1 0 0 0", ctrlrange="0 1",
                      gainprm=v(gain), biastype="none", dyntype="none", forcelimited="false")
