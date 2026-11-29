"""Sections 6 and 10: the flight options (IMU, weighed modules, air drag, the bay) and a parabola in the bay."""
import contextlib
import copy
import io
import math
import os

import mujoco
import numpy as np

import setup_file
from flight import Parabola
import make_bay
from make_chain import PRESETS
from sequence import LOG_DT, read_sequence
from session import Session
from spec import FLIGHT, MASS
from checks.common import CHECK_SETUPS, check, load, HERE


def check_flight():
    print("6. flight options: IMU output, weighed modules, air drag, the bay")
    m, d = load()
    s = Session(m, d)
    s.spin(10, "x")
    while d.time < 2 - 1e-9:
        s.advance()
    rate = math.degrees(np.linalg.norm(d.sensor("imu_gyro").data))
    check(abs(rate - 10) < 0.05 and abs(s.imu_turn() - 20) < 0.2,
          f"IMU: spinning at 10 deg/s for 2 s, its gyro reads {rate:.2f} deg/s and it has turned {s.imu_turn():.2f} deg")
    saved = PRESETS["original14"]["module_masses"]
    PRESETS["original14"]["module_masses"] = [0.25] * 11  # borrowed for this check only
    try:
        m, _ = load()
    finally:
        PRESETS["original14"]["module_masses"] = saved
    want = 11 * 0.25 + (MASS["engine_bottom_g"] + MASS["engine_top_g"]) / 1000
    check(abs(sum(m.body_mass) - want) < 1e-6, f"11 weighed modules of 250 g and the two engines make a "
          f"{sum(m.body_mass):.3f} kg chain ({want:.3f})")
    after = []
    for air in (False, True):
        m, d = load(air=air)
        s = Session(m, d)
        s.spin(20, "z")
        while d.time < 10 - 1e-9:
            s.advance()
        after.append(s.spin_rate())
    check(abs(after[0] - 20) < 0.01 and 15 < after[1] < 19.8,
          f"air drag: spinning at 20 deg/s, after 10 s it's {after[1]:.2f} deg/s with cabin air, {after[0]:.2f} without")
    flight = setup_file.FLIGHT_DEFAULTS
    m, d = load(flight=flight)
    s, hit = Session(m, d), None
    start = d.ncon
    s.hands_on(False)  # nothing holding it
    m.opt.gravity[:] = (0, 0, -0.0981)
    while hit is None and d.time < 8:
        s.advance()
        hit = d.time if d.ncon else None
    fall = make_bay.HOLD[2] - m.geom("m1_sphere").size[0]
    want = math.sqrt(2 * fall / 0.0981)
    check(not start and hit is not None and abs(hit - want) < 0.2,
          f"the bay: nothing touches the chain held in the middle; with 0.01 g left over and nothing holding it, it reaches "
          f"the extra padding after {f'{hit:.2f} s' if hit else 'never'} (falling {fall:.2f} m: {want:.2f} s)")
    worst = []
    for target in ("bay_net_aisle", "bay_net_fwd", "bay_net_aft", "bay_mat_x3000", "bay_wall_08"):
        past, far = fire_at(target, 3.0)
        worst.append(f"{target} {past * 1000:.0f} of {far * 1000:.0f} mm")
        if past >= far:
            check(False, f"a shell fired at 3 m/s gets through {target}: {past * 1000:.0f} mm past its face, it's "
                  f"{far * 1000:.0f} mm deep")
    check(all(float(w.split()[1]) < float(w.split()[3]) for w in worst),
          f"a shell fired at 3 m/s into each net, the cage padding and a wall panel stays on the cabin side: "
          f"sinks {', '.join(worst)}")


def crew_extent(s, geoms=None):
    """The crew member's figure (or these of its geoms), cabin frame from the extra padding's top: its lowest corner and
    its highest (m)."""
    R, c, pts = s.bay_frame(), s.d.xpos[s.cabin], []
    for g in geoms or s.crew + [s.crew_head]:
        p, r, z = s.d.geom_xpos[g], s.m.geom_size[g, 0], s.d.geom_xmat[g].reshape(3, 3)[:, 2]
        for end in ([p] if g == s.crew_head else [p - s.m.geom_size[g, 1] * z, p + s.m.geom_size[g, 1] * z]):
            q = R.T @ (end - c) + make_bay.HOLD
            pts += [q - r, q + r]
    return np.min(pts, axis=0), np.max(pts, axis=0)


def lying(s):
    """Flat on their back on the extra padding beside the chain, inside the bay's nets (Wesley's top-view sketch): the
    body along the bay, the legs flat on the mat with one knee out towards the chain, nothing in the mat."""
    mats = [g for g in make_bay.GEOMS if g["name"].startswith("bay_mat")]
    x0 = min(g["pos"][0] - g["size"][0] for g in mats)
    y0, y1 = min(g["pos"][1] - g["size"][1] for g in mats), max(g["pos"][1] + g["size"][1] for g in mats)
    lo, hi = crew_extent(s)
    waist, chest = s.crew[4], s.crew[5]  # shins, thighs, then the waist and the chest
    body = crew_extent(s, [waist, chest, s.crew_head])
    legs = crew_extent(s, s.crew[:4])
    along = min(abs((s.bay_frame().T @ s.d.geom_xmat[g].reshape(3, 3)[:, 2])[1]) for g in (waist, chest))
    middle = (body[0][0] + body[1][0]) / 2
    return (lo[2] > -0.002 and lo[0] >= x0 and lo[1] >= y0 and hi[1] <= y1 and body[1][2] < 0.3 and legs[1][2] < 0.15
            and legs[1][0] > middle + 0.2 and along > 0.95)


def fire_at(target, speed):
    """A lone shell (Ø80, one module's mass) fired straight at a bay part from 0.3 m off its cabin-side face: how far it
    gets past that face at most, and how deep the part is."""
    g = next(x for x in make_bay.GEOMS if x["name"] == target)
    R, w = make_bay.rotation(g["quat"]), np.array(g["size"])
    inward = R @ np.array(g["face"])          # the part's face normal, pointing out of the part toward the cabin
    centre = np.array(g["pos"]) + inward * w @ np.abs(g["face"])  # the middle of that face
    r = load()[0].geom("m1_sphere").size[0]
    start = centre + inward * (0.3 + r)
    xml = (f'<mujoco><option timestep="0.0005" integrator="RK4" gravity="0 0 0"/><worldbody>'
           f'{make_bay.cabin_xml(looks=False)}<body pos="{start[0]} {start[1]} {start[2]}"><freejoint/>'
           f'<geom type="sphere" size="{r}" mass="0.096"/></body></worldbody></mujoco>')
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qvel[-6:-3] = -inward * speed
    past = 0.0
    while d.time < 1.0:
        mujoco.mj_step(m, d, nstep=10)
        past = max(past, (centre - d.qpos[-7:-4]) @ inward + r)  # how far the shell's leading side is past the face
    return past, 2 * (w @ np.abs(g["face"]))


def flown(setup, until=None, watch=None):
    """Fly the setup's parabola headless; watch(s, phase, T) after each step. Stops at the end, or at T >= until."""
    m, d = load(**setup_file.build_args(setup))
    s = Session(m, d, None, setup)
    s.fly(setup["sequence"], setup["move_s"], setup["hold_s"])
    with contextlib.redirect_stdout(io.StringIO()):
        while s.fly_t is not None:
            phase, g, T, theta = s.parabola.at(s.fly_t)
            s.advance()
            if watch:
                watch(s, phase, T)
            if until is not None and T >= until:
                break
    return s


def check_flight_parabola():
    print("10. a parabola in the bay (checks/setups/1a_turn.toml, pull-up and pull-out shortened to 7 s, no jitter)")
    setup = setup_file.load(os.path.join(CHECK_SETUPS, "1a_turn.toml"))
    setup["flight"].update(pullup_s=7.0, pullout_s=7.0, jitter=False)
    seen = dict(held=0.0, force=0.0, top=0.0, plane=None, after=None, limp=0.0, out=False, start=None, droop=0.0,
                rest=0.0, lo=np.full(3, np.inf), hi=np.full(3, -np.inf), middle=None, stand=None, faded=None, seen_at=None)
    held = lambda s: [s.bay_frame().T @ (s.d.xpos[s.m.eq_obj1id[e]] - s.d.xpos[s.cabin]) for e in s.hands]
    head = lambda s: (s.bay_frame().T @ (s.d.geom_xpos[s.m.geom("crew_head").id] - s.d.xpos[s.cabin]))[2] + make_bay.HOLD[2]
    alpha = lambda s: float(s.m.geom_rgba[s.m.geom("crew_head").id, 3])
    f = setup["flight"]

    def watch(s, phase, T):
        if seen["start"] is None:
            seen["start"] = held(s)
        if T < 0:  # on the padding with the crew member, as the plane pitches up
            seen["held"] = max(seen["held"], max(np.linalg.norm(a - b) for a, b in zip(held(s), seen["start"])))
            seen["rest"] = max(seen["rest"], s.gap)
            lo, hi = crew_extent(s)
            seen["lo"], seen["hi"] = np.minimum(seen["lo"], lo), np.maximum(seen["hi"], hi)
            seen["lying"] = seen.get("lying", True) and lying(s)
            q = np.array([s.d.qpos[s.m.jnt_qposadr[s.m.actuator_trnid[a, 0]]] for a in range(s.nj)])
            seen["droop"] = max(seen["droop"], math.degrees(float(np.abs(q - s.row0).max())))
            seen["top"] = max(seen["top"], s.parabola.pitch(s.fly_t))
            if phase == "pull-up":
                seen["force"] = max(seen["force"], s.hand_force())
        if seen["middle"] is None and T >= f["lift_s"]:  # stood up, the chain in the middle of the bay
            seen["middle"], seen["stand"] = np.linalg.norm(np.mean(held(s), axis=0)), head(s)
        if seen["plane"] is None and s.released is not None:
            seen["plane"] = math.degrees(s.parabola.pitch(s.fly_t) - s.parabola.pitch(s.fly_t - LOG_DT)) / LOG_DT
            seen["carried"] = np.cross((math.radians(seen["plane"]), 0, 0), s.d.subtree_com[1] - s.d.xpos[s.cabin])
            seen["seen_at"] = alpha(s)
        if seen["faded"] is None and s.released is not None and T >= s.released + f["fade_s"]:
            seen["faded"] = alpha(s)
        if seen["after"] is None and s.released is not None and T >= f["release_s"] + 2:
            seen["after"] = np.linalg.norm(s.d.sensor("com_vel").data - seen["carried"])
        if phase == "pull-out":
            seen["out"] = True
            seen["limp"] = max(seen["limp"], float(np.abs(s.d.actuator_force[:s.nj]).max()))
    s = flown(setup, watch=watch)
    lo, hi = seen["lo"], seen["hi"]
    check(seen["rest"] < 0.01 and seen["held"] < 0.001 and seen["force"] > 0.1 and seen["lying"],
          f"on the padding with the crew member through 1 g and 1.8 g as the plane pitches up to "
          f"{math.degrees(seen['top']):.0f} deg: at most {seen['rest'] * 1000:.1f} mm above it, the hands (on "
          f"m{' and m'.join(map(str, f['hands']))}) keep it within {seen['held'] * 1000:.1f} mm of its place, pulling up to "
          f"{seen['force']:.2f} N; the crew member lies flat on their back on the mat beside it, along the bay, one knee out "
          f"towards it "
          f"(x {lo[0]:.2f} to {hi[0]:.2f} m, y {lo[1]:.2f} to {hi[1]:.2f} m, up to {hi[2]:.2f} m high)")
    check(seen["middle"] is not None and seen["middle"] < 0.005 and abs(seen["stand"] - 1.63) < 0.02,
          f"at zero g the crew member stands up (head at {seen['stand']:.2f} m) and brings it to the middle of the bay in "
          f"{f['lift_s']:g} s: the held modules' middle {seen['middle'] * 1000:.1f} mm from where it's let go")
    print(f"  info  ... and the servos keep the start shape to within {seen['droop']:.1f} deg at 1.8 g (the ends carry the engines)")
    check(s.released is not None and abs(s.released - f["release_s"]) <= LOG_DT + 1e-9 and abs(s.release_spin - seen["plane"]) < 0.3
          and seen["after"] < 0.001,
          f"let go in the middle at T+{s.released:.2f} s: it leaves turning with the plane ({s.release_spin:+.2f} deg/s, "
          f"the plane {seen['plane']:+.2f}) and moving with the cabin where it was held: 2 s later {seen['after'] * 1000:.2f} mm/s off that")
    check(seen["out"] and seen["limp"] == 0.0, f"limp in the pull-out: the joint servos' largest torque from its start to the "
          f"end is {seen['limp']:.3g} N m")
    mat = 2 * next(g for g in make_bay.GEOMS if g["name"] == "bay_mat_x3000")["size"][2]
    check(s.landing is not None and s.dip < mat, f"it lands: {s.flight_result()}; it sinks {s.dip * 1000:.0f} mm into the "
          f"{mat * 1000:.0f} mm padding")
    land22 = s.landing_T
    check(abs(seen["seen_at"] - float(make_bay.CREW_RGBA.split()[3])) < 1e-6 and seen["faded"] == 0.0,  # rgba is float32
          f"then the crew member fades out: see-through ({seen['seen_at']:g}) as they let go, gone {f['fade_s']:g} s later")
    s.reset()
    check(alpha(s) == seen["seen_at"] and lying(s) and s.gap < 0.01,
          f"Reset: back on the padding ({s.gap * 1000:.1f} mm above it) with the crew member lying beside it")
    bad = []
    for pair in ([1, 2], [3, 4], [5, 6], [10, 11], [1, 11], [3, 9]):  # where it's held moves where it lies
        held = copy.deepcopy(setup)
        held["flight"]["hands"] = pair
        sh = Session(*load(**setup_file.build_args(held)), None, held)
        others = [g for g in sh.bay if g not in sh.padding]
        clear, part = sh.bay_gap(others)
        if clear < 0.01 or not lying(sh):
            bad.append(f"hands {pair}: {clear * 1000:.0f} mm from {part}" + ("" if lying(sh) else ", crew member off the mat"))
    check(not bad, "held by any two modules, the chain lies on the padding clear of the nets, posts and wall, the crew "
          "member beside it on the mat" + (f" (not: {'; '.join(bad)})" if bad else ""))
    ends = lambda g: [s.d.geom_xpos[g] + k * s.m.geom_size[g, 1] * s.d.geom_xmat[g].reshape(3, 3)[:, 2] for k in (-1, 1)]
    arms = [(ends(u), ends(f)) for u, f in zip(s.crew[6::2], s.crew[7::2])]  # each arm: upper arm, forearm
    body = [ends(s.crew[4]), ends(s.crew[5])]  # the waist, then the chest
    joined = [min(np.linalg.norm(p - q) for p in u for q in f) for u, f in arms]
    lengths = [(np.linalg.norm(u[1] - u[0]), np.linalg.norm(f[1] - f[0])) for u, f in arms]
    check(len(s.crew) == 6 + 2 * len(s.hands) and max(joined) < 1e-6 and min(np.linalg.norm(p - q) for p in body[0] for q in body[1]) < 1e-6
          and all(abs(a - make_bay.UPPER_ARM) < 1e-6 and abs(b - make_bay.FOREARM) < 1e-6 for a, b in lengths),
          f"the crew member's body bends at the waist (a waist and a chest) and their arms at the elbow: an upper arm "
          f"({make_bay.UPPER_ARM:g} m) and a forearm ({make_bay.FOREARM:g} m) each, joined")

    short = copy.deepcopy(setup)
    short["flight"]["zero_g_s"] = 10.0
    seen10 = dict(limp_playing=False)

    def watch10(s, phase, T):
        if phase == "pull-out" and s.keys is not None and s.playing and s.seq_t < s.duration():
            seen10["limp_playing"] = seen10["limp_playing"] or float(np.abs(s.d.actuator_force[:s.nj]).max()) == 0.0
    s10 = flown(short, watch=watch10)
    k = s10.parabola.knots
    zero = next(k[i + 1][0] - k[i][0] for i in range(len(k) - 1) if k[i + 1][2] == s10.parabola.free)
    check(abs(zero - 10.0) < 1e-9 and s10.landing is not None and abs((land22 - s10.landing_T) - 12.0) < 1.0,
          f"settings change the run: with zero_g_s = 10 the zero-g phase lasts {zero:.1f} s and it lands "
          f"{land22 - s10.landing_T:.1f} s earlier than with 22 s")
    check(seen10["limp_playing"], "a sequence still playing when the pull-out begins: the servos go limp anyway")
    long = copy.deepcopy(setup)
    s19 = flown(long, until=-5.0)
    left = long["flight"]["zero_g_s"] - long["flight"]["start_s"]  # what's left of zero g once the sequence starts
    rows = len(read_sequence(long["sequence"], s19.m))
    s19.play(long["sequence"], (left + long["flight"]["zero_g_s"]) / 2 / (rows - 1), 0.0)  # between the two
    warned = "longer" in s19.readouts()["sequence"]
    check(warned and s19.duration() < long["flight"]["zero_g_s"],
          f"a {s19.duration():.1f} s sequence starting at T+{long['flight']['start_s']:g} s runs past the end of zero g "
          f"({long['flight']['zero_g_s']:g} s), and the readout says so: {s19.readouts()['sequence']}")
    settled = copy.deepcopy(setup)
    settled["flight"]["level_g"] = 0.05  # it drifts down to the padding long before the pull-out
    s5 = flown(settled)
    check("already on" in s5.flight_result() and "at 0.0 m/s" not in s5.flight_result(),
          f"resting on the padding when the pull-out begins isn't a landing: {s5.flight_result()}")

    folded = copy.deepcopy(setup)
    folded["start_pose"] = [0.0 if j % 2 == 0 else (110.0 if (j // 2) % 2 == 0 else -110.0) for j in range(24)]
    folded["start_pose"][23] = 0.0  # m12_pitch has no servo
    s3 = flown(folded, until=-0.0)
    bad = not np.all(np.isfinite(s3.d.qpos)) or any(w.number for w in s3.d.warning)
    check(not bad, "a tightly folded start shape (every pitch ±110°) held through the pull-up at 1.8 g: no NaN, no MuJoCo warning")

    p = Parabola({**setup_file.FLIGHT_DEFAULTS, "pullup_s": 7.0, "pullout_s": 7.0, "jitter": False, "level_g": 0.38})
    check(abs(-p.at(p.t0 + 5)[1][2] - 0.38) < 1e-9 and abs(math.degrees(p.top) - math.degrees(math.atan(0.62))) < 1e-9,
          f"a Mars parabola holds 0.38 g and pitches over less: nose up {math.degrees(p.top):.1f} deg (zero g: "
          f"{setup_file.FLIGHT_DEFAULTS['pitch_deg']:g} deg)")
    m, d = load()
    s = Session(m, d)
    s.spin(-0.5, "x")
    s.play(os.path.join(os.path.dirname(HERE), "sequences", "reorient_loop.csv"), 1.0, 0.25)
    while s.seq_t < s.duration() - 1e-9:
        s.advance()
    check(abs(s.turned + 29.7) < 0.5, f"why: a free chain let go spinning 0.5 deg/s about the across axis turns "
          f"{s.turned:+.1f} deg, not -39.1 (folding turns that spin into roll about its length), and its IMU turns "
          f"{s.imu_turn():.0f} deg")
