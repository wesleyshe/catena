"""Generate chain.xml: a MuJoCo model of the self-folding chain (V8.2 modules, hardware/spec.toml).

Usage:  .venv/bin/python make_chain.py [--air] [--bay] [-o chain.xml]

Without a flight, the chain floats in zero gravity with nothing around it (verify.py's physics checks and headless runs
of a sequence use this). With a flight (a setup's [flight]), it's in the bay on the plane, held by the crew member.

Kinematics (measured from 'V8.2 module and engines.3dm', see ../hardware/AGENTS.md). Per module i:
  m{i}      base: shell + bracket + data board + servos. Module 1 has the free joint.
  m{i}_arm  the C-handle, joint m{i}_pitch about +X through the module centre.
  m{i+1}    next base, one pitch above, joint m{i+1}_yaw about +Z (its yaw horn is bolted to the hub).
The ends are the plasma engines (make_ends.py): the bottom one (ee1) on module 1's yaw servo m1_yaw, the top one
(m12) on its own yaw servo m12_yaw, with no pitch servo or arm. So the 12 bodies m1-m12 and ee1 have 23 joints.
The bay (make_bay.py): our bay on the A310, on one body, "cabin", that turns with the plane; the chain starts held in
its middle (flight.py runs the parabola).
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import make_bay
import make_ends
from spec import FLIGHT, HW, MASS, SERVO, SPEC, v

HERE = os.path.dirname(os.path.abspath(__file__))
WEIGHED = [g / 1000 for g in MASS.get("module_g", [])]  # whole modules (base + arm, kg), once they've been weighed

# original14 is the chain in the spec (the name is from the 14 cm original): the V8.2 SCS0009 build since 2026-11-29.
# Its servo, pitch and masses come from the spec; its gearbox numbers (armature, kv) and timestep are the sim's
# estimates for the SCS0009. The meshes, R_SHELL and the mass boxes are the CAD module's.
PRESETS = {
    "original14": dict(servo=SERVO["model"], torque=SERVO["stall_torque_Nm"], speed=SERVO["no_load_speed_rad_s"],
                       pitch=HW["pitch_mm"] / 1000, timestep=0.0005, base_mass=MASS["base_g"] / 1000,
                       arm_mass=MASS["arm_g"] / 1000, module_masses=WEIGHED,
                       shell_frac=0.42, armature=0.0002, kv=0.15),  # shell: 38 g of the base's 90 g (7 cm CAD, PLA)
}
# torque: stall torque (N·m); speed: no-load speed (rad/s); pitch: module centre-to-centre (m).
# base_mass: a module without its arm (kg); the engines' masses are make_ends.py's (from the spec).
# shell_frac: share of the base mass in the shell (hollow sphere); the rest sits on the core box.
# armature: the motor's inertia as felt at the joint through the gearbox (kg m^2, estimate; the AX-12A's was 0.002).
# kv: servo braking as the joint nears its target (N m s/rad). Without it the chain rings like a spring after a move;
#   these values make a 60 deg step settle in about 0.5 s with ~1 deg overshoot. Raise kv for stiffer, slower stops.
# timestep: RK4 keeps the free-floating COM still (<0.01 mm in 12 s of random motion; implicitfast drifts ~100 mm),
#   but it is only stable for timestep < ~2.8 * (I_twist + armature) / (4 * (damping + kv)), I_twist = one base's
#   inertia about the chain axis. Lighter modules or more kv need a smaller timestep; run verify.py after changes.

PITCH_RANGE = SPEC["joints"]["pitch_range_deg"]  # deg, from the spec: the hub hits the end of the shell slot
YAW_RANGE = SPEC["joints"]["yaw_range_deg"]      # deg, from the spec: servo range (no slip ring: cable twist limits it)
HAND_SOLREF = "0.002 1"  # the crew member's hands (welds): stiff. MuJoCo scales a weld's stiffness by what it holds, and
                         # one module's inertia is small, so the default (0.02) let the drooping ends twist the held
                         # modules 90 mm out of place at 1.8 g (the old anchors' clamp needed the same)
KP_SATURATE = 10        # deg of position error at which the actuator reaches stall torque
SERVO_LAG = 0.005       # s, first-order lag on servo targets; smooths 10 ms command steps so RK4 stays accurate
GEAR_FRICTION = 0.07    # Coulomb friction in every joint, as a fraction of stall torque (plastic gearbox, estimate)
CHAIN_ROLL = 0          # deg about the chain's long axis; 0 = pitch axes vertical, so pitch folds lie flat on the floor
ROLLING_RESISTANCE = 0.03  # floor rolling-resistance coefficient (torque = this x shell radius x normal force).
                           # Chosen so a dropped chain settles in ~10 s; below ~0.01 the off-centre modules keep rocking.

R_SHELL = HW["shell_diameter_mm"] / 2000             # shell outer radius (m), from the spec
CAD_PITCH = HW["pitch_mm"] / 1000                    # m: the pitch of the CAD module the meshes and boxes come from
N_MODULES = HW["modules"]                            # default chain length, from the spec
CORE_BOX = ((-0.001825, -0.002545, -0.01425), (0.018425, 0.01933, 0.0203))  # both servos, bracket, data board: centre,
                                                                            # half-size (V8.2 CAD mesh bounds, 2026-11-29)
ARM_BOX = ((0, 0, 0.02165), (0.031857, 0.005, 0.02665))                     # the C-handle and its screws (V8.2 CAD)
BASE_RGBA, ARM_RGBA = "0.78 0.78 0.80 1", "0.20 0.45 0.95 1"
# The bay's numbers are at the top of make_bay.py (its shape in meshes/bay.json).


def build(air=False, flight=None, thrust_N=None):
    """air: cabin air drag on the shells. thrust_N: each engine's push at full throttle (None: spec.toml [engine]). flight: a setup's [flight]
    puts the chain in the bay (its extra padding's top at z = 0), straight along the cabin with the middle of m3 and m9 at
    make_bay.HOLD, rolled roll_deg about its length (90: the pitch axes across the cabin, along the plane's pitch axis).
    Without a flight it floats in zero gravity with nothing around it."""
    p, n = PRESETS["original14"], N_MODULES
    s = p["pitch"] / CAD_PITCH                   # geometric scale of the meshes, the shell and the mass boxes (1)
    kp = p["torque"] / math.radians(KP_SATURATE)
    damping = p["torque"] / p["speed"]           # servo slows to its no-load speed at stall torque
    span = ((n - 1) * p["pitch"] - make_ends.BOTTOM[0] + make_ends.TOP[1]) / p["pitch"]  # engine tip to tip, in pitches
    height = span * p["pitch"] / 2 + 2 * R_SHELL * s  # float height: clear of where a floor would be
    start_y = -(n - 1) * p["pitch"] / 2      # m1 along world y: the 12 modules centred on y = 0
    if flight:  # in the bay: the two held modules either side of where it's held
        height, start_y = make_bay.HOLD[2], -(sum(flight.get("hands", (3, 9))) / 2 - 1) * p["pitch"]
    roll = math.radians(CHAIN_ROLL + (flight.get("roll_deg", 0.0) if flight else 0.0))  # in the bay it can roll
    weighed = p.get("module_masses") or []
    if weighed and len(weighed) != n - 1:
        print(f"note: spec.toml lists {len(weighed)} module weights for {n - 1} modules (m1-m11); using base_g instead")
        weighed = []

    root = ET.Element("mujoco", model=f"chain_v8_{n}")
    ET.SubElement(root, "compiler", angle="radian", meshdir="meshes", autolimits="true")
    # MuJoCo's ellipsoid fluid model on each shell. For a spinning chain it gives about twice the spin loss of a simple
    # hand estimate (quadratic drag, Cd ~0.45), so read it as an upper bound.
    fluid = dict(density=v(FLIGHT["cabin_air_kg_m3"]), viscosity=v(1.8e-5)) if air else {}
    ET.SubElement(root, "option", gravity="0 0 0", timestep=v(p["timestep"]), integrator="RK4", **fluid)
    center = v(0, 0, height)
    extent = 3.0 if flight else span * p["pitch"]  # the viewer frames the whole chain, or the bay
    ET.SubElement(root, "statistic", center=center, extent=v(extent))
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth="1600", offheight="1200", azimuth="0", elevation="-25")  # viewer starts side-on
    ET.SubElement(vis, "headlight", ambient="0.4 0.4 0.4", diffuse="0.6 0.6 0.6")

    default = ET.SubElement(root, "default")
    ET.SubElement(default, "joint", damping=v(damping), armature=v(p["armature"]), frictionloss=v(GEAR_FRICTION * p["torque"]))
    # the motor also has to overcome the gear friction, so the net torque at the output at stall is the rated stall torque
    reach = p["torque"] * (1 + GEAR_FRICTION)
    ET.SubElement(default, "position", kp=v(kp), kv=v(p["kv"]), forcerange=v(-reach, reach), timeconst=v(SERVO_LAG))
    in_air = dict(fluidshape="ellipsoid") if air else {}                        # only the shells meet the air
    sheltered = dict(fluidshape="ellipsoid", fluidcoef="0 0 0 0 0") if air else {}  # boxes inside the shells
    for cls, attrs in {"visual": dict(type="mesh", contype="0", conaffinity="0", group="2", mass="0"),
                       "collision": dict(type="sphere", size=v(R_SHELL * s), group="3", shellinertia="true", rgba="1 0.5 0 0.3",
                                         **in_air),
                       "mass": dict(type="box", contype="0", conaffinity="0", group="4", rgba="1 0 0 0.3", **sheltered)}.items():
        ET.SubElement(ET.SubElement(default, "default", {"class": cls}), "geom", attrs)

    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker", rgb1="0.25 0.26 0.28", rgb2="0.32 0.33 0.35",
                  width="512", height="512")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="5 5", texuniform="true", reflectance="0.1")
    for name in ("base_first", "base_mid", "arm", "engine_bottom", "engine_top"):
        ET.SubElement(asset, "mesh", name=name, file=f"{name}.stl", scale=v(s, s, s), inertia="shell")
    if flight:
        make_bay.assets(asset)

    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", directional="true", pos="0 0 3", dir="0 0 -1", diffuse="0.5 0.5 0.5")
    rolling = ROLLING_RESISTANCE * R_SHELL * s  # the floor's and the net's rolling friction
    if flight:  # the cabin joins the world after the chain, so m1 stays body 1
        cabin = make_bay.cabin(rolling, hands=[(0.0, start_y + (k - 1) * p["pitch"], make_bay.HOLD[2])
                                                for k in flight.get("hands", (3, 9))])
    imu = min(SPEC["imu"]["module"], n)
    parent = world
    yaw_limits = dict(range=v(-math.radians(YAW_RANGE), math.radians(YAW_RANGE)))
    for i in range(1, n + 1):
        base_mass = weighed[i - 1] - p["arm_mass"] if weighed and i < n else p["base_mass"]  # a weighed module has its arm
        if i == 1:  # module frame: x = pitch axis, z = along the chain -> world +Y, rolled by CHAIN_ROLL
            body = ET.SubElement(parent, "body", name="m1", pos=v(0, start_y, height),
                                 xyaxes=v(math.sin(roll), 0, math.cos(roll), math.cos(roll), 0, -math.sin(roll)))
            ET.SubElement(body, "freejoint", name="root")
            first = body
        else:
            body = ET.SubElement(parent, "body", name=f"m{i}", pos=v(0, 0, p["pitch"]))
            ET.SubElement(body, "joint", dict(name=f"m{i}_yaw", axis="0 0 1", **yaw_limits))
        if i == n:  # the top engine: its own yaw servo (m12_yaw), no pitch servo, no arm
            make_ends.top(body)
            break
        mesh = "base_first" if i == 1 else "base_mid"
        ET.SubElement(body, "geom", {"class": "visual", "mesh": mesh, "rgba": BASE_RGBA, "name": f"m{i}_visual"})
        ET.SubElement(body, "geom", {"class": "collision", "name": f"m{i}_sphere", "mass": v(base_mass * p["shell_frac"])})
        ET.SubElement(body, "geom", {"class": "mass", "pos": v(*(c * s for c in CORE_BOX[0])),
                                     "size": v(*(h * s for h in CORE_BOX[1])), "mass": v(base_mass * (1 - p["shell_frac"]))})
        if i == imu:
            ET.SubElement(body, "site", name="imu", size=v(0.01 * s))  # at the module centre, axes = the module frame
        arm = ET.SubElement(body, "body", name=f"m{i}_arm")
        r = math.radians(PITCH_RANGE)
        ET.SubElement(arm, "joint", name=f"m{i}_pitch", axis="1 0 0", range=v(-r, r))
        ET.SubElement(arm, "geom", {"class": "visual", "mesh": "arm", "rgba": ARM_RGBA, "name": f"m{i}_arm_visual"})
        ET.SubElement(arm, "geom", {"class": "mass", "pos": v(*(c * s for c in ARM_BOX[0])),
                                    "size": v(*(h * s for h in ARM_BOX[1])), "mass": v(p["arm_mass"])})
        parent = arm

    make_ends.bottom(first, yaw_limits)  # last of m1's children, so the chain's body ids don't move (m1 stays body 1)
    if flight:
        world.append(cabin)  # after the chain, so m1 stays body 1

    # actuators in CSV order: m1_yaw (the bottom engine), m1_pitch, ..., m12_yaw (the top engine; it has no pitch), then
    # the two engines' thrust
    act = ET.SubElement(root, "actuator")
    for i in range(1, n + 1):
        for j, lim in ((f"m{i}_yaw", YAW_RANGE), (f"m{i}_pitch", PITCH_RANGE)):
            if j != f"m{n}_pitch":
                ET.SubElement(act, "position", name=j, joint=j, ctrlrange=v(-math.radians(lim), math.radians(lim)))
    make_ends.actuators(act, thrust_N)

    if flight:  # the crew member's hands: a weld from each held module to the cabin (flight.py sets and frees them)
        eq = ET.SubElement(root, "equality")
        for k in flight.get("hands", (3, 9)):
            ET.SubElement(eq, "weld", name=f"hand_m{k}", body1=f"m{k}", body2="cabin", solref=HAND_SOLREF)

    contact = ET.SubElement(root, "contact")   # neighbours stay one pitch apart, never touch: skip them
    for i in range(1, n):
        ET.SubElement(contact, "exclude", body1=f"m{i}", body2=f"m{i + 1}")

    sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "subtreecom", name="com", body="m1")
    ET.SubElement(sensor, "subtreelinvel", name="com_vel", body="m1")
    ET.SubElement(sensor, "subtreeangmom", name="angmom", body="m1")
    ET.SubElement(sensor, "framequat", name="imu_quat", objtype="site", objname="imu")  # what the flight IMU will report:
    ET.SubElement(sensor, "gyro", name="imu_gyro", site="imu")                          # attitude, and rate in its own frame

    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--air", action="store_true", help="cabin air drag on the shells")
    ap.add_argument("--bay", action="store_true", help="in the bay on the plane (meshes/bay.json)")
    ap.add_argument("-o", "--out", default=os.path.join(HERE, "chain.xml"))
    a = ap.parse_args()
    with open(a.out, "w") as f:
        f.write(build(a.air, flight={"roll_deg": 0.0} if a.bay else None) + "\n")
    p = PRESETS["original14"]
    print(f"wrote {a.out}: {N_MODULES} modules ({p['servo']}, {p['torque']} N·m, {p['pitch'] * 100:g} cm pitch)")
