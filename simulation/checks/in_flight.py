"""Sections 6 and 10: the flight options (IMU, weighed modules, air drag, the box) and a parabola in the flight box."""
import contextlib
import io
import math
import os

import mujoco
import numpy as np

import setup_file
from flight import Parabola as Play_parabola
import make_bay
from make_chain import PRESETS
from sequence import LOG_DT
from session import Session
from spec import FLIGHT, MASS
from checks.common import CHECK_SETUPS, check, load, HERE


def check_flight():
    print("6. flight options: IMU output, weighed modules, air drag, the flight box")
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


def check_flight_parabola():
    print("10. a parabola in the bay (checks/setups/1a_turn.toml, 1.8 g phases shortened to 7 s)")
    setup = setup_file.load(os.path.join(CHECK_SETUPS, "1a_turn.toml"))
    m, d = load(**setup_file.build_args(setup))
    s = Session(m, d, None, setup)
    s.fly(setup["sequence"], setup["move_s"], setup["hold_s"], hyper_s=7)
    with contextlib.redirect_stdout(io.StringIO()):
        while s.fly_t is not None:
            s.advance()
    check(s.landing is not None, f"the turn setup flies the whole parabola in the bay and lands: {s.flight_result()}")
    print("  info  hold and release: Task 5")
    p = Play_parabola(7, False, 1, 0.38)
    check(abs(-p.at(p.t0 + 5)[1][2] - 0.38) < 1e-9 and abs(math.degrees(p.top) - math.degrees(math.atan(0.62))) < 1e-9,
          f"a Mars parabola holds 0.38 g and pitches over less: nose up {math.degrees(p.top):.1f} deg (zero g: "
          f"{FLIGHT['pitch_deg']} deg)")
    m, d = load()
    s = Session(m, d)
    s.spin(-0.5, "x")
    s.play(os.path.join(os.path.dirname(HERE), "sequences", "reorient_loop.csv"), 1.0, 0.25)
    while s.seq_t < s.duration() - 1e-9:
        s.advance()
    check(abs(s.turned + 29.7) < 0.5, f"why: a free chain let go spinning 0.5 deg/s about the across axis turns "
          f"{s.turned:+.1f} deg, not -39.1 (folding turns that spin into roll about its length), and its IMU turns "
          f"{s.imu_turn():.0f} deg")
