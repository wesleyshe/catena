"""Section 8: the plasma engines, the bottom one on m1's yaw servo (body ee1), the top one on its own servo (body m12)."""
import math

import mujoco
import numpy as np

from sequence import joint_servos
from session import Session
from spec import MASS, SPEC
from checks.common import check, load, random_motion, rot


def check_engines():
    print("8. the plasma engines: the bottom one on m1's yaw servo, the top one on its own servo (m12_yaw)")
    m, d = load()
    bodies = {m.body(b).name for b in range(m.nbody)}
    geoms = {m.geom(g).name for g in range(m.ngeom)}
    check({"ee1", "m12"} <= bodies and {"ee1_hull", "m12_hull"} <= geoms and m.nu == 25 and m.njnt == 24
          and joint_servos(m) == 23 and m.body("m1").id == 1,
          f"both engines fitted: bodies ee1 and m12 with hulls ee1_hull and m12_hull; {m.njnt - 1} hinges, "
          f"{joint_servos(m)} joint servos + 2 engines = {m.nu} actuators; m1 is body 1")
    want = {**{f"m{i}": MASS["base_g"] / 1000 for i in range(1, 12)}, **{f"m{i}_arm": MASS["arm_g"] / 1000 for i in range(1, 12)},
            "ee1": MASS["engine_bottom_g"] / 1000, "m12": MASS["engine_top_g"] / 1000}
    off = [b for b, kg in want.items() if abs(m.body(b).mass[0] - kg) > 1e-6]
    check(not off, f"masses from the spec: modules {MASS['base_g']} g + arms {MASS['arm_g']} g, engines "
          f"{MASS['engine_bottom_g']} and {MASS['engine_top_g']} g: {sum(m.body_mass):.3f} kg in all"
          + (f" (wrong: {', '.join(off)})" if off else ""))

    mujoco.mj_forward(m, d)
    R1 = d.xmat[1].reshape(3, 3).copy()
    d.qpos[m.jnt_qposadr[m.joint("m1_yaw").id]] = math.radians(30)
    mujoco.mj_kinematics(m, d)
    turn = R1.T @ d.xmat[m.body("ee1").id].reshape(3, 3)
    check(np.allclose(turn, rot((0, 0, 1), math.radians(-30))),
          "m1_yaw +30 deg turns the bottom engine -30 deg about m1's z (so the m12 side turns +, like every yaw)")

    m, d = load()
    drift, L, gross, stable = random_motion(m, d, 12.0, 90, 1.5)
    check(stable and drift < 1e-4 and L < 1e-4 * gross, f"zero g with both engines, 12 s of random motion including "
          f"m1_yaw: COM moved {drift * 1000:.4f} mm, |L| max {L:.1e} vs {gross:.2f} kg m^2/s ({L / gross:.0e})")

    thrust, M = SPEC["engine"]["thrust_N"], sum(load()[0].body_mass)
    for ends, label in ((("ee1",), "the bottom engine alone"), (("ee1", "ee12"), "both engines")):
        m, d = load()
        s = Session(m, d)
        for e in ends:
            s.engine(e, 1.0)
        while d.time < 2 - 1e-9:
            s.advance()
        v, spin = np.linalg.norm(d.sensor("com_vel").data), np.degrees(np.linalg.norm(
            np.linalg.solve(s.inertia(), d.sensor("angmom").data)))
        if len(ends) == 1:
            want_v = thrust * 2 / M
            check(abs(v - want_v) < 0.01 * want_v and s.engines["ee1"].thrust() > 0,
                  f"{label} at full throttle ({thrust:g} N) for 2 s from rest: the chain moves at {v * 1000:.3f} mm/s "
                  f"(F/m gives {want_v * 1000:.3f}), its nozzle lit")
        else:
            check(v < 1e-6 and spin < 0.01, f"{label} at full throttle push along the chain into each other: COM "
                  f"{v * 1e6:.3f} um/s, spin {spin:.4f} deg/s")
