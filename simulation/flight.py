"""The flight: one parabola of the Novespace A310 (Parabola: the g and the plane's pitch over time, every duration a
setup's [flight] setting, the defaults in the spec's [flight]), and Session's methods for the run in the bay (Flight):
the chain in its start shape lying on the padding with the crew member lying beside it through the pull-up; at zero g
they stand up, bring it to the middle of the bay and let go, then fade out; the cabin turning with the plane, the gap
to the bay, the servos going limp in the pull-out, the landing, and what the readouts and the viewer's big text say.
"""
import math

import mujoco
import numpy as np

import make_bay
from sequence import LOG_DT
from spec import FLIGHT

AXES = dict(x=(1, 0, 0), y=(0, 1, 0), z=(0, 0, 1))  # world axes: x across the start pose, y along it, z vertical
TOUCH = 0.001       # m: the chain this close to a bay part (padding, net, post, wall) touches it
REST = 0.002        # m: at a reset the chain is lowered onto the padding until it's this far above it


def pitch_matrix(theta):
    """The cabin's turn by the plane's pitch: about x (across the cabin), nose (+y) up for theta > 0."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def hermite(u, a, b, ra, rb, span):
    """From a to b as u goes 0 -> 1, leaving at rate ra and arriving at rate rb (per second, over span seconds)."""
    return ((2 * u ** 3 - 3 * u ** 2 + 1) * a + (u ** 3 - 2 * u ** 2 + u) * span * ra + (-2 * u ** 3 + 3 * u ** 2) * b
            + (u ** 3 - u ** 2) * span * rb)


class Parabola:
    """The g the cabin feels through one parabola, from a setup's [flight] f: level flight at 1 g (level_s), the pull-up
    to hyper_g (pullup_s, its ramps ramp_up_s and ramp_down_s included), zero g (zero_g_s) with its leftover jitter (the
    spec's jitter_g, the same every take for one seed), the pull-out (pullout_s), level again. at(t) gives the phase,
    the g vector (the cabin's frame, in g: x across the cabin, y along it towards the nose, z up), T (the time since
    zero g began, s) and the plane's pitch (rad). In zero g the plane flies a free-fall arc, nose up pitch_deg to nose
    down pitch_deg, so its pitch is atan(tan(pitch_deg) (1 - 2T / zero_g_s)); the pull-up and pull-out join that
    smoothly to level. level_g flies a Moon (0.16) or Mars (0.38) parabola instead: the same length, a flatter arc (it
    falls at (1 - level) g, so tan of the nose-up is (1 - level) tan(pitch_deg)); 1 is level flight between the two."""

    def __init__(self, f):
        g, up, down, level = f["hyper_g"], f["ramp_up_s"], f["ramp_down_s"], f["level_g"]
        self.free, self.zero_s = ("zero g" if level == 0 else f"{level:g} g"), f["zero_g_s"]  # the phase it runs in
        steps = [("level", f["level_s"], 1), ("pull-up", up, g), ("pull-up", f["pullup_s"] - up - down, g),
                 (f"into {self.free}", down, level), (self.free, self.zero_s, level), ("pull-out", down, g),
                 ("pull-out", f["pullout_s"] - up - down, g), ("pull-out", up, 1), ("level", f["level_s"], 1)]
        self.knots, t = [(0.0, 1.0, "level")], 0.0
        for name, secs, g_end in steps:
            t += secs
            self.knots.append((t, g_end, name))
        self.t0, self.end = self.knots[4][0], t  # zero g begins; the flight ends
        self.top = math.atan((1 - level) * math.tan(math.radians(f["pitch_deg"])))
        self.rate = -math.sin(2 * self.top) / self.zero_s  # the arc's pitch rate as zero g begins and ends
        rng, self.waves = np.random.default_rng(f["seed"]), []  # per axis, three slow waves (2-8 s) adding up to jitter_g
        for a in FLIGHT["jitter_g"] if f["jitter"] else (0, 0, 0):
            c = rng.uniform(0.3, 1, 3)
            self.waves.append([(a * ci / c.sum(), rng.uniform(2, 8), rng.uniform(0, 2 * math.pi)) for ci in c])

    def at(self, t):
        k = next((k for k in range(1, len(self.knots)) if t < self.knots[k][0]), len(self.knots) - 1)
        (t1, g1, _), (t2, g2, name) = self.knots[k - 1], self.knots[k]
        u = min(1.0, max(0.0, (t - t1) / (t2 - t1))) if t2 > t1 else 1.0
        g = g1 + (0.5 - 0.5 * math.cos(math.pi * u)) * (g2 - g1)
        T = t - self.t0  # the jitter runs on T, so every take (whatever its 1.8 g phases) gets the same
        jitter = [sum(c * math.sin(2 * math.pi * T / period + phase) for c, period, phase in axis) for axis in self.waves]
        on = name == self.free
        return name, np.array([jitter[0] * on, jitter[1] * on, -g + jitter[2] * on]), T, self.pitch(t)

    def pitch(self, t):
        up, z, out = self.knots[1][0], self.knots[5][0], self.knots[8][0]  # pull-up starts, zero g ends, level again
        if t <= up or t >= out:
            return 0.0
        if t < self.t0:
            return hermite((t - up) / (self.t0 - up), 0.0, self.top, 0.0, self.rate, self.t0 - up)
        if t <= z:
            return math.atan(math.tan(self.top) * (1 - 2 * (t - self.t0) / self.zero_s))
        return hermite((t - z) / (out - z), -self.top, 0.0, self.rate, 0.0, out - z)


class Flight:
    """Session's methods for the run in the bay, kept in this file to keep session.py short: Session inherits them, so
    self is the Session. They use its model and data (m, d), what it found in the model (cabin, cabin_q, cabin_v, bay,
    hands, shells), the setup's [flight] (flight) and its chain (spin, inertia, play, keys, gap)."""

    def bay_com(self):
        """The chain's centre of mass in the cabin's frame (from where it's held)."""
        return self.bay_frame().T @ (self.d.subtree_com[1] - self.d.xpos[self.cabin])

    def bay_frame(self):
        """The cabin's orientation (world from cabin)."""
        return self.d.xmat[self.cabin].reshape(3, 3)

    def hands_on(self, on):
        """The crew member's hands: hold the chain where it is now or let go. Each weld holds its module's centre where
        it is in the cabin (its anchor, in the cabin's frame; the module's own point is its centre, relpose position 0)
        and its turn relative to the cabin. A weld's point is where it holds best: at the cabin's origin, 1.1 m away,
        a small turn of the module would show there as a shift, and the held modules drifted 3 mm at 1 g."""
        mujoco.mj_forward(self.m, self.d)
        for e in self.hands:
            if on:
                b1, b2 = self.m.eq_obj1id[e], self.m.eq_obj2id[e]
                rel, inv = np.zeros(4), np.zeros(4)
                mujoco.mju_negQuat(inv, self.d.xquat[b1])
                mujoco.mju_mulQuat(rel, inv, self.d.xquat[b2])
                self.m.eq_data[e, 0:3] = self.d.xmat[b2].reshape(3, 3).T @ (self.d.xpos[b1] - self.d.xpos[b2])
                self.m.eq_data[e, 3:6] = 0
                self.m.eq_data[e, 6:10] = rel
            self.d.eq_active[e] = on

    def rest_on_padding(self):
        """Lay the chain on the extra padding (the cabin level, as at a reset): moved along the bay so its held modules'
        middle is make_bay.CHAIN_REST_Y forward of the bay's middle, unless that would bring an end of the chain within
        make_bay.CLEAR of an end net (held near one end, it lies further aft), and lowered until it's REST above the
        padding."""
        root = self.m.jnt_qposadr[self.m.joint("root").id]
        mujoco.mj_forward(self.m, self.d)
        shift = make_bay.CHAIN_REST_Y - np.mean([self.d.xpos[self.m.eq_obj1id[e]][1] for e in self.hands])
        reach = [abs(self.d.geom_xmat[g].reshape(3, 3)) @ self.m.geom_aabb[g][3:] for g in self.shells]  # half-extents
        aft = min(self.d.geom_xpos[g][1] - r[1] for g, r in zip(self.shells, reach))
        fwd = max(self.d.geom_xpos[g][1] + r[1] for g, r in zip(self.shells, reach))
        y0, y1 = make_bay.MAT_Y
        self.d.qpos[root + 1] += min(max(shift, y0 + make_bay.CLEAR - aft), y1 - make_bay.CLEAR - fwd)
        mujoco.mj_forward(self.m, self.d)
        fromto = np.zeros(6)
        gap = min(mujoco.mj_geomDistance(self.m, self.d, c, p, 3.0, fromto) for c in self.shells for p in self.padding)
        self.d.qpos[root + 2] -= gap - REST
        mujoco.mj_forward(self.m, self.d)

    def crew_pose(self, stand):
        """The crew member's figure: lying on the mat (stand 0) to standing (1), hands on the held modules where they are now."""
        if not self.crew:
            return
        R, c = self.bay_frame(), self.d.xpos[self.cabin]
        hands = [R.T @ (self.d.xpos[self.m.eq_obj1id[e]] - c) + make_bay.HOLD for e in self.hands]
        parts, (head, _) = make_bay.crew_segments(stand, hands)
        for g, (a, b, _) in zip(self.crew, parts):
            pos, quat, half = make_bay.capsule(a, b)
            self.m.geom_pos[g], self.m.geom_quat[g], self.m.geom_size[g, 1] = np.subtract(pos, make_bay.HOLD), quat, half
        self.m.geom_pos[self.crew_head] = np.subtract(head, make_bay.HOLD)
        self.stand = stand

    def crew_seen(self, share):
        """How visible the crew member is: 1 as built (see-through), 0 gone."""
        if self.crew:
            self.m.geom_rgba[self.crew + [self.crew_head], 3] = self.crew_alpha * share

    def lifting(self, T):
        """At zero g, the crew member stands up and brings the chain to the middle of the bay over lift_s: each hand's weld
        target moves up, smoothly, until the held modules' middle is at HOLD (the cabin body's origin)."""
        if self.lift is None:  # starting: where each hand holds now (cabin frame), and how far the chain has to go
            at = {e: self.m.eq_data[e, 0:3].copy() for e in self.hands}
            self.lift = at, -np.mean(list(at.values()), axis=0)
        at, way = self.lift
        up = 0.5 - 0.5 * math.cos(math.pi * min(1.0, T / self.lift_s))
        for e in self.hands:
            self.m.eq_data[e, 0:3] = at[e] + up * way
        self.crew_pose(up)

    def hand_force(self):
        """The hands' largest pull on the chain (N)."""
        rows = (self.d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY) & np.isin(self.d.efc_id, self.hands)
        if not rows.any():
            return 0.0
        return float(max(np.linalg.norm(self.d.efc_force[rows & (self.d.efc_id == e)][:3]) for e in self.hands
                         if (rows & (self.d.efc_id == e)).any()))

    def limp(self, on):
        """Torque off (the servos give nothing, only the gearbox friction stays) or back on."""
        a = slice(0, self.nj)
        if on:
            self.m.actuator_gainprm[a, 0] = 0
            self.m.actuator_biasprm[a, 1:3] = 0
        else:
            self.m.actuator_gainprm[a, 0] = self.servo_gain
            self.m.actuator_biasprm[a, 1:3] = self.servo_bias
        self.limped = on

    def bay_gap(self, parts=None):
        """The nearest the chain is to the bay (its padding, nets, posts, wall; or just these parts), in m, and which
        part that is."""
        best, fromto = (1.0, ""), np.zeros(6)
        for c in self.shells:
            for b in self.bay if parts is None else parts:
                dist = mujoco.mj_geomDistance(self.m, self.d, c, b, best[0], fromto)
                if dist < best[0]:
                    best = (dist, self.m.geom(b).name)
        return best

    def fly(self, path="", move=3.0, hold=1.0, manual=False, spin=None, **timing):
        """Fly one parabola from here (Reset first for a fresh take): on the padding in its start shape, held, through
        level flight and the pull-up; at zero g brought to the middle of the bay over lift_s and let go release_s after
        zero g is reached (with the setup's spin at release added to what it keeps
        from the plane), the sequence from start_s after zero g, limp in the pull-out, onto the padding. timing: any of
        the setup's [flight] keys, for this flight only; spin: [x, y, z] deg/s at release (default: the setup's).
        manual: no sequence, and it's held until let_go()."""
        if not self.flight:
            raise ValueError("this model isn't in the bay: give the setup a [flight] table and Rebuild")
        f = {**self.flight, **timing}
        self.parabola = Parabola(f)
        self.release_s, self.start_s, self.pending = f["release_s"], f["start_s"], (path, move, hold)
        self.lift_s, self.fade_s, self.lift = f["lift_s"], f["fade_s"], None
        self.extra_spin = list(spin) if spin is not None else list(self.setup["spin_deg_s"]) if self.setup else [0.0] * 3
        if manual:
            self.release_s, self.pending = math.inf, None
        self.fly_t, self.released, self.touch, self.gap_min, self.landing, self.dip = 0.0, None, None, 1.0, None, 0.0
        self.fell, self.flown, self.release_spin, self.manual, self.clear = 0.0, True, 0.0, manual, False
        self.landed_on, self.landing_T, self.settled, self.out_T = "", None, None, None
        self.limp(False)
        self.hands_on(True)

    def end_flight(self, keep_g=False):
        """Stop flying: the hands let go, the servos come back on and, unless the parabola ended by itself (level flight,
        1 g), gravity goes back to zero. Reset and Stop call it too."""
        if self.hands:
            self.hands_on(False)
        if getattr(self, "limped", False):
            self.limp(False)
        if self.flight and not keep_g:
            self.m.opt.gravity[:] = 0
        self.fly_t, self.flown = None, False

    def flying(self):
        """Before each step: the parabola's g, letting go, starting the sequence, limp in the pull-out."""
        phase, g, T, theta = self.parabola.at(self.fly_t)
        R = pitch_matrix(theta)
        self.m.opt.gravity[:] = 9.81 * R @ g  # the g in the cabin, turned with it into the world (which doesn't turn)
        if self.cabin >= 0:  # the cabin's angle and rate, so what rests on it moves with it
            self.d.qpos[self.cabin_q] = theta
            self.d.qvel[self.cabin_v] = (self.parabola.pitch(self.fly_t + 0.005) - self.parabola.pitch(self.fly_t - 0.005)) / 0.01
        if self.released is None and T >= 0 and self.hands:
            self.lifting(T)
        if self.released is None and T >= self.release_s:
            self.let_go()
        if self.released is not None and self.crew:  # once let go, the crew member fades out
            self.crew_seen(max(0.0, 1 - (T - self.released) / self.fade_s) if self.fade_s > 0 else 0.0)
        if self.pending and T >= self.start_s:
            if self.pending[0]:
                self.play(*self.pending)
            self.pending = None
        if phase == "pull-out" and not self.limped:
            self.limp(True)
        self.fly_t += LOG_DT
        return phase, T

    def let_go(self):
        """The hands let go (now, or at T+release_s), and any extra spin at release is added."""
        if self.fly_t is None or self.released is not None:
            return
        self.hands_on(False)
        self.released = self.parabola.at(self.fly_t)[2]
        mujoco.mj_forward(self.m, self.d)
        self.release_spin = math.degrees(np.linalg.solve(self.inertia(), self.d.sensor("angmom").data)[0])  # about x
        for axis, rate in zip("xyz", self.extra_spin):
            if rate:
                now = math.degrees(np.linalg.solve(self.inertia(), self.d.sensor("angmom").data) @ AXES[axis])
                self.spin(now + rate, axis)

    def flown_through(self, phase, T):
        """After each step: the gap to the bay while free in zero g, then the landing in the pull-out."""
        free = self.released is not None  # nothing holds it
        self.clear = self.clear or (free and self.gap > 10 * TOUCH)  # touches count once it's been clear of everything
        if phase == self.parabola.free and self.clear:
            self.gap_min = min(self.gap_min, self.gap)
            if self.touch is None and self.gap < TOUCH:
                self.touch = (T, self.bay_gap()[1])
        if phase == "pull-out":  # in the cabin's frame: the speed towards the floor, then the first touch of the padding
            R, c = self.bay_frame(), self.d.xpos[self.cabin]
            if self.landing is None and self.settled is None:
                v = self.d.sensor("com_vel").data - np.cross((self.d.qvel[self.cabin_v], 0, 0), self.d.subtree_com[1] - c)
                self.fell = max(self.fell, -float((R.T @ v)[2]))
                gap, part = self.bay_gap(self.padding)
                if gap < TOUCH and self.out_T is None:  # lying there already as the pull-out began: no landing
                    self.settled = part
                elif gap < TOUCH:
                    self.landing, self.landed_on, self.landing_T = self.fell, part, T
            self.out_T = T if self.out_T is None else self.out_T
            low = min((R.T @ (self.d.geom_xpos[g] - c))[2] - self.m.geom_size[g][0] for g in self.shells)
            self.dip = max(self.dip, -self.m.body_pos[self.cabin][2] - low)  # how far below the extra padding's top
        if self.fly_t >= self.parabola.end:
            self.end_flight(keep_g=True)
            self.flown = True
            print(f"flight done: {self.summary()}")

    def flight_result(self):
        free = (f"let go at T+{self.released:.1f} s spinning {self.release_spin:+.1f} deg/s with the plane, "
                if self.released is not None else "never let go, ")
        touch = f"first touched the {self.touch[1]} at T+{self.touch[0]:.1f} s" if self.touch else "touched nothing in zero g"
        land = (f"already on the {self.settled} as the pull-out began" if self.settled else
                f"landed on {self.landed_on} at {self.landing:.1f} m/s" if self.landing is not None else "hasn't landed")
        return f"{free}nearest the bay {max(0.0, self.gap_min) * 1000:.0f} mm, {touch}; {land}"

    def flight_readouts(self):
        if not self.bay:
            return {}
        out = {"bay gap": f"{max(0.0, self.gap) * 1000:.0f} mm"}
        if self.fly_t is not None:
            phase, g, T, theta = self.parabola.at(self.fly_t)
            rate = math.degrees(self.parabola.pitch(self.fly_t + 0.05) - self.parabola.pitch(self.fly_t - 0.05)) / 0.1
            out["plane"] = f"pitch {math.degrees(theta):+.0f} deg, turning {rate:+.1f} deg/s"
            out["flight"] = f"{phase}, {-g[2]:.2f} g, T{T:+.1f} s" + (
                f" ({self.parabola.free} in {-T:.1f} s)" if T < 0 else
                f" ({self.parabola.zero_s - T:.1f} s of {self.parabola.free} left)" if phase == self.parabola.free else "")
            out["hands"] = (f"holding m{' and m'.join(str(self.m.body(self.m.eq_obj1id[e]).name[1:]) for e in self.hands)}, "
                            f"pulling up to {self.hand_force():.2f} N" if self.released is None
                            else f"let go at T+{self.released:.1f} s") + (", servos limp" if self.limped else "")
            if self.manual:
                out["by hand"] = ("held until you click Let go (zero g from T+0)" if self.released is None
                                  else "Play runs the sequence now, or drive it with the keys" if self.keys is None
                                  else f"playing {self.seq_name}")
            out["bay gap"] += f", least {max(0.0, self.gap_min) * 1000:.0f} mm since let go" if self.released is not None else ""
        elif self.flown:
            out["flight"] = "done: " + self.flight_result()
        else:
            out["flight"] = "not flying (Play flies the parabola)" if self.flight else "no flight timeline in this setup"
        return out

    def banner(self):
        """The big line at the top of the viewer while flying: the g, and T during zero g."""
        if self.fly_t is None:
            return ""
        phase, g, T, _ = self.parabola.at(self.fly_t)
        hint = "  Let go when ready" if self.manual and self.released is None else \
               "  Play: the sequence" if self.manual and self.keys is None else ""
        if T < 0:  # counting down to zero g through the level flight and the pull-up
            return f"{-g[2]:.1f} g  {phase}  -  {self.parabola.free} in {math.ceil(-T)}" + (" (by hand)" if self.manual else "")
        return f"{self.parabola.free}  T+{T:.0f}{hint}" if phase == self.parabola.free else f"{-g[2]:.1f} g  {phase}"
