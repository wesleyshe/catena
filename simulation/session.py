"""The run: Session holds one model's state as it's driven (the start pose, playing a sequence, spin and turn, the
bay, the commands from the control window, the readouts) and Logger writes its log. play.py (headless or the
viewer) and verify.py drive a Session; the control window drives it through the viewer.
"""
import csv
import math
import os
import time

import mujoco
import numpy as np

import make_bay
from ends import Engine
from flight import AXES, Flight
from make_chain import CHAIN_ROLL, build
from sequence import LOG_DT, angles_row, joint_servos, modules, read_ee, read_sequence, target
from spec import FLIGHT

HERE = os.path.dirname(os.path.abspath(__file__))
ZERO_G_S = FLIGHT["zero_g_s"]                      # seconds of zero g per parabola, unless a setup says otherwise


def stamp():
    return time.strftime("%Y%m%d_%H%M%S")


def load_model(**build_args):
    """make_chain.build()'s model, compiled, finding the meshes from any folder."""
    return mujoco.MjModel.from_xml_string(build(**build_args).replace('meshdir="meshes"', f'meshdir="{HERE}/meshes"'))


class Logger:
    """Writes time, chain COM, total angular momentum about the COM, max |actuator torque|, contacts, and what the
    flight IMU will report: its module's attitude (quaternion, world frame) and rotation rate (rad/s, its own frame)."""

    def __init__(self, path, nj, extra=()):
        self.path, self.nj = path, nj  # nj: joint servos, the first nj actuators. extra: more columns, at the end
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["time", "com_x", "com_y", "com_z", "L_x", "L_y", "L_z", "L_norm", "max_torque", "contacts",
                         "imu_qw", "imu_qx", "imu_qy", "imu_qz", "imu_wx", "imu_wy", "imu_wz", *extra])

    def __call__(self, data, extra=()):
        com, L = data.sensor("com").data, data.sensor("angmom").data
        self.w.writerow([f"{data.time:.3f}", *(f"{x:.7g}" for x in com), *(f"{x:.4g}" for x in L),
                         f"{np.linalg.norm(L):.4g}", f"{np.abs(data.actuator_force[:self.nj]).max():.4g}", data.ncon,
                         *(f"{x:.6g}" for x in data.sensor("imu_quat").data),
                         *(f"{x:.4g}" for x in data.sensor("imu_gyro").data), *extra])

    def close(self):
        self.f.close()


class Session(Flight):
    """Simulation state shared by the keyboard, the control window and the main loop."""

    def __init__(self, model, data, log_path=None, setup=None):
        self.m, self.d = model, data
        self.keys, self.seq_name, self.move, self.hold = None, "", 3.0, 1.0
        self.seq_t, self.playing, self.speed = 0.0, False, 1.0
        self.playback = 1.0  # the viewer shows this many seconds of simulation per second; the physics doesn't change
        self.running = True  # False freezes the physics (time, motion, sequence clock, log)
        self.nj = joint_servos(model)  # sequences drive these; other actuators (end effectors) come after them
        self.mid = model.body(f"m{max(1, modules(model) // 2)}").id  # middle module (m6 of 12): its heading = "turned"
        cabin = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "cabin")  # the bay turns with the plane
        self.cabin = cabin  # its body; play drives its hinge, cabin_pitch, with the plane's pitch
        if cabin >= 0:
            self.cabin_q, self.cabin_v = model.jnt_qposadr[model.joint("cabin_pitch").id], model.jnt_dofadr[model.joint("cabin_pitch").id]
        self.static = {0, cabin} - {-1}  # bodies that are fixed things: the world, and the cabin with the bay on it
        self.fixed = [g for g in range(model.ngeom) if model.geom_bodyid[g] in self.static]  # the bay's padding, nets, posts and wall
        self.bay = [g for g in self.fixed if model.geom(g).name.startswith("bay_") and model.geom_contype[g]]  # it collides
        self.shells = [g for g in range(model.ngeom) if model.geom(g).name.endswith(("_sphere", "_hull"))]  # the chain's
        self.engines = {e: Engine(model, data, e) for e in ("ee1", "ee12")}  # the bottom and top engines
        self.hands = [e for e in range(model.neq) if model.equality(e).name.startswith("hand_")]  # the crew member's
        self.padding = [g for g in self.bay if model.geom(g).name in {x["name"] for x in make_bay.GEOMS if x["kind"] == "padding"}]
        self.crew = [g for g in range(model.ngeom) if model.geom(g).name.startswith("crew") and model.geom(g).name != "crew_head"]
        self.crew_head = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "crew_head")  # their figure (none: no looks)
        self.crew_alpha = float(model.geom_rgba[self.crew_head, 3]) if self.crew else 0.0
        self.stand, self.lift = 1.0, None  # how far up the crew member is (0 lying on the mat, 1 standing); the lift at zero g
        self.servo_gain = model.actuator_gainprm[:self.nj, 0].copy()   # the servos as built: limp() zeroes these and
        self.servo_bias = model.actuator_biasprm[:self.nj, 1:3].copy()  # gives them back
        self.limped = False
        self.setup, self.row0, self.ee_cols, self.ee_row = None, None, {}, None
        self.flight, self.fly_t = None, None  # the setup's [flight], and the time into a parabola while flying
        self.turn_axis = self.pitch_axis(0.0)  # what turned is about: the pitch axes as the chain starts
        self.log = Logger(log_path, self.nj, self.log_names()) if log_path else None
        self.use_setup(setup) if setup else self.reset()

    def log_names(self):
        """The log's columns after the standard ones: each engine's thrust, then the flight's if the bay is there."""
        return [f"{e}_thrust_N" for e in self.engines] + (["g_x", "g_y", "g_z", "bay_gap_mm", "hold_N"] if self.bay else [])

    def log_columns(self):
        engines = [f"{e.thrust():.4g}" for e in self.engines.values()]
        flight = [*(f"{x / 9.81:.4g}" for x in self.m.opt.gravity), f"{self.gap * 1000:.1f}", f"{self.hand_force():.4g}"]
        return engines + (flight if self.bay else [])

    def use_setup(self, setup):
        """Start from this setup from now on (and on Reset pose): the chain in its sequence's first row."""
        self.setup, self.flight = setup, setup["flight"] or None
        self.turn_axis = self.pitch_axis(self.flight["roll_deg"] if self.flight else 0.0)
        self.row0 = (angles_row(setup["start_pose"], self.m) if setup.get("start_pose") else
                     read_sequence(setup["sequence"], self.m)[0] if setup["sequence"] else np.zeros(self.nj))
        self.reset()

    def place(self):
        """The setup's start pose: joints (and servo targets) at the sequence's first row."""
        m, d = self.m, self.d
        for a in range(self.nj):
            d.qpos[m.jnt_qposadr[m.actuator_trnid[a, 0]]] = d.ctrl[a] = self.row0[a]
            if m.actuator_actadr[a] >= 0:
                d.act[m.actuator_actadr[a]] = self.row0[a]
        mujoco.mj_forward(m, d)

    def engine(self, name, throttle):
        """Set one engine's throttle (0-1): "ee1" the bottom engine, "ee12" the top one."""
        self.engines[name].throttle(throttle)

    def engines_off(self):
        for e in self.engines.values():
            e.off()

    def reset(self):
        """Back to the start pose (the setup's, or floating straight), at rest; stops any sequence."""
        mujoco.mj_resetData(self.m, self.d)
        self.engines_off()
        if self.setup:
            self.place()
        self.end_flight()
        if self.flight and self.hands:  # back at the start: on the padding, the crew member lying by it, as
            self.rest_on_padding()     # between parabolas
            self.hands_on(True)
            self.crew_pose(0.0)
            self.crew_seen(1.0)
        mujoco.mj_forward(self.m, self.d)
        self.gap = self.bay_gap()[0]
        self.keys, self.playing = None, False
        self.com0, self.q0 = self.d.subtree_com[1].copy(), self.d.sensor("imu_quat").data.copy()
        self.com0_bay = self.bay_com() if self.cabin >= 0 else self.com0  # the start, in the bay's frame
        self.turned, self.heading_was, self.done = 0.0, self.heading(), False
        self.turned_space, self.space_was = 0.0, self.heading(in_bay=False)
        if self.log:
            self.log(self.d, self.log_columns())

    def inertia(self):
        """Whole chain's inertia tensor about its centre of mass, world frame (the chain: m1 and everything on it)."""
        d, m, c, I = self.d, self.m, self.d.subtree_com[1], np.zeros((3, 3))
        for b in (b for b in range(1, m.nbody) if m.body_rootid[b] == 1):
            R, r = d.ximat[b].reshape(3, 3), d.xipos[b] - c
            I += R @ np.diag(m.body_inertia[b]) @ R.T + m.body_mass[b] * (r @ r * np.eye(3) - np.outer(r, r))
        return I

    def spin_rate(self):
        """Whole-chain spin about the vertical (deg/s): angular momentum / inertia, i.e. the rate if the shape froze."""
        return math.degrees(np.linalg.solve(self.inertia(), self.d.sensor("angmom").data)[2])

    def spin(self, rate, axis="z"):
        """Set the whole chain's spin about world axis x, y or z (through its centre of mass) to `rate` deg/s, keeping
        its shape, its joint motions and its spin about the other two axes. axis="all" sets all three (rate 0 = Stop
        spin). A push from outside: it changes the angular momentum. Also models leftover spin when the chain is let go."""
        d = self.d
        for a in ("x", "y", "z") if axis == "all" else (axis,):
            mujoco.mj_forward(self.m, d)
            n = np.array(AXES[a], float)
            dw = n * (math.radians(rate) - n @ np.linalg.solve(self.inertia(), d.sensor("angmom").data))
            d.qvel[:3] += np.cross(dw, d.xpos[1] - d.subtree_com[1])  # add a rigid rotation about the centre of mass
            d.qvel[3:6] += d.xmat[1].reshape(3, 3).T @ dw
        mujoco.mj_forward(self.m, d)

    def imu_turn(self):
        """How far the IMU's module has turned since the last reset, in 3D (deg), as the flight IMU will see it."""
        return math.degrees(2 * math.acos(min(1.0, abs(float(self.q0 @ self.d.sensor("imu_quat").data)))))

    @staticmethod
    def pitch_axis(roll_deg):
        """The chain's pitch axes at the start, rolled roll_deg about its length (world x for 90, z for 0)."""
        r = math.radians(CHAIN_ROLL + roll_deg)
        return np.array((math.sin(r), 0.0, math.cos(r)))

    def heading(self, in_bay=True):
        """Compass direction (rad) the middle module points along the chain, seen from above; None if near vertical.
        In the bay it's about the chain's starting pitch axis instead (the vertical unless it's rolled), in the
        bay's frame (what the cabin's video sees) or, with in_bay=False, in space (what the IMU sees)."""
        z = self.d.xmat[self.mid].reshape(3, 3)[:, 2]
        if self.cabin < 0:
            return math.atan2(z[1], z[0]) if np.hypot(z[0], z[1]) > 0.2 else None
        if in_bay:
            z = self.bay_frame().T @ z
        e1 = np.cross((0.0, 1.0, 0.0), self.turn_axis)
        e1 /= np.linalg.norm(e1)
        p1, p2 = z @ e1, z @ np.cross(self.turn_axis, e1)
        return math.atan2(p2, p1) if math.hypot(p1, p2) > 0.2 else None

    def track_turn(self):
        h = self.heading()
        if h is not None and self.heading_was is not None:
            self.turned += math.degrees((h - self.heading_was + math.pi) % (2 * math.pi) - math.pi)
        self.heading_was = h
        if self.cabin >= 0:
            h = self.heading(in_bay=False)
            if h is not None and self.space_was is not None:
                self.turned_space += math.degrees((h - self.space_was + math.pi) % (2 * math.pi) - math.pi)
            self.space_was = h

    def play(self, path, move=3.0, hold=1.0):
        self.keys, self.move, self.hold = read_sequence(path, self.m), move, hold
        self.ee_cols, self.ee_row, self.done = read_ee(path, self.m), None, False
        self.seq_name, self.seq_t, self.playing = os.path.basename(path), 0.0, True

    def zero_g_left(self):
        """Seconds of zero g a sequence has: from when it starts (start_s after zero g is reached) to the end of zero g;
        the spec's zero g without a flight."""
        return self.flight["zero_g_s"] - self.flight["start_s"] if self.flight else ZERO_G_S

    def duration(self):
        return (len(self.keys) - 1) * (self.move + self.hold) + self.hold

    def advance(self):
        """Simulate LOG_DT seconds. Sequence targets update once per LOG_DT, like commands on a servo bus."""
        flight = self.flying() if self.fly_t is not None else None
        if self.cabin >= 0 and flight is None:
            self.d.qvel[self.cabin_v] = 0  # not flying: the bay stays put
        if self.keys is not None and self.playing:
            self.d.ctrl[:self.nj] = target(self.keys, self.seq_t, self.move, self.hold)
            row = min(int(self.seq_t // (self.move + self.hold)), len(self.keys) - 1)  # whose hold has begun
            if row != self.ee_row:  # the sequence's engine columns, from each row's hold
                self.ee_row = row
                for column, values in self.ee_cols.items():
                    self.engine(column[:-3], values[row])
            self.seq_t += LOG_DT * self.speed
        mujoco.mj_step(self.m, self.d, nstep=max(1, round(LOG_DT / self.m.opt.timestep)))
        mujoco.mj_forward(self.m, self.d)  # sensors for the current state (mj_step leaves them one step behind)
        self.track_turn()
        if self.bay:
            self.gap = self.bay_gap()[0]
        if flight:
            self.flown_through(*flight)
        if self.log:
            self.log(self.d, self.log_columns())

    def set_log(self, on):
        if self.log:
            self.log.close()
            self.log = None
        if on:
            self.log = Logger(os.path.join(HERE, "logs", f"run_{stamp()}.csv"), self.nj, self.log_names())
            self.log(self.d, self.log_columns())

    def command(self, c):
        """Apply one command from the control window, e.g. {"cmd": "play", "file": ".../sequences/fold_sequence.csv"}."""
        cmd = c["cmd"]
        if cmd == "play":
            self.play(c["file"], c.get("move", 3.0), c.get("hold", 1.0))
        elif cmd == "pause":
            self.playing = False
            self.engines_off()  # the timetable stops, and with it the engines
        elif cmd == "resume":
            self.playing, self.ee_row = self.keys is not None, None  # the current row's engine values again
        elif cmd == "restart":
            self.seq_t, self.playing, self.ee_row = 0.0, self.keys is not None, None
        elif cmd == "fly":
            timing = {k: c[k] for k in c if k not in ("cmd", "file", "move", "hold", "manual", "spin")}  # its numbers
            self.fly(c.get("file", ""), c.get("move", 3.0), c.get("hold", 1.0), c.get("manual", False), c.get("spin"), **timing)
        elif cmd == "release":
            self.let_go()
        elif cmd == "stop":
            self.keys, self.playing = None, False
            self.engines_off()
            if self.fly_t is not None:
                self.end_flight()
        elif cmd == "speed":
            self.speed = float(c["value"])
        elif cmd == "playback":
            self.playback = min(16.0, max(0.1, float(c["value"])))
        elif cmd == "physics":
            self.running = bool(c["run"])
        elif cmd == "reset":
            self.reset()
        elif cmd == "log":
            self.set_log(c["on"])
        elif cmd == "engine":
            self.engine(c["end"], float(c["throttle"]))

    def summary(self):
        """One line on how the run went, printed when a headless run ends."""
        drift = np.linalg.norm(self.d.subtree_com[1] - self.com0) * 1000
        line = (f"turned {self.turned:+.1f} deg" + (f" in the bay, {self.turned_space:+.1f} deg in space" if self.cabin >= 0 else "")
                + f", IMU turn {self.imu_turn():.1f} deg, spin {self.spin_rate():+.1f} deg/s, COM moved {drift:.3f} mm")
        if getattr(self, "parabola", None) and self.flown:
            line += f"; {self.flight_result()}"
        return line

    def readouts(self):
        d, L = self.d, np.linalg.norm(self.d.sensor("angmom").data)
        seq = "none"
        if self.keys is not None:
            done = min(100, 100 * self.seq_t / self.duration())
            seq = f"{self.seq_name} {done:.0f}% ({'playing' if self.playing and done < 100 else 'paused' if not self.playing else 'done'})"
            secs = self.duration() / self.speed
            seq += f", {secs:.1f} s" + ("" if secs <= self.zero_g_left() else
                                        f": longer than the {self.zero_g_left():g} s of zero g it has")
            if done >= 100 and not self.done:
                self.done = True
                print(f"{self.seq_name} done: {self.summary()}")
        return {"time": f"{d.time:.1f} s", "physics": "running" if self.running else "PAUSED", "sequence": seq,
                "gravity": f"{-self.m.opt.gravity[2]:g} m/s^2",
                "spin": f"{self.spin_rate():+.1f} deg/s", "turned": f"{self.turned:+.1f} deg",
                "IMU turn": f"{self.imu_turn():.1f} deg",
                "COM drift": f"{np.linalg.norm(d.subtree_com[1] - self.com0) * 1000:.3f} mm",
                "|L|": f"{L:.1e} kg m^2/s", "max torque": f"{np.abs(d.actuator_force[:self.nj]).max():.2f} N m",
                "contacts": str(d.ncon), "log": os.path.relpath(self.log.path, HERE) if self.log else "off",
                **({"turned, space": f"{self.turned_space:+.1f} deg (turned is in the bay)"} if self.cabin >= 0 else {}),
                "engines": ", ".join(f"{k} {e.thrust() * 1000:.1f} mN" for k, e in self.engines.items()),
                **self.flight_readouts()}
