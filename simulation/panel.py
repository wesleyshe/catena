"""Control window for the chain sim: buttons instead of shell commands.

Double-click 'Chain Sim.command' in Finder, or run: .venv/bin/python panel.py
It lays its settings over the loaded setup, writes that to panel_setup.toml, opens the MuJoCo viewer (play.py --setup,
under mjpython) next to it, and sends the viewer commands over a local socket. The viewer sends live readouts back,
shown here (the viewer itself shows only the status line: the countdown, the g and the phase).
"""
import copy
import glob
import os
import subprocess
import textwrap
import tkinter as tk
from tkinter import filedialog, simpledialog, ttk

import setup_file
from setup_file import ENGINE_DEFAULTS, FLIGHT_DEFAULTS, SEQ_DIR, SETUP_DIR
from viewer_link import ViewerLink

HERE = os.path.dirname(os.path.abspath(__file__))
PANEL_SETUP = os.path.join(HERE, "panel_setup.toml")  # what the open viewer was built from (git-ignored)
STARTS = ["the sequence's first row", "straight", "the loaded setup's"]  # the shape the crew member holds it in
TIMINGS = (("level_s", "Level s", 0, 30, 1), ("pullup_s", "Pull-up s", 2, 60, 1), ("zero_g_s", "Zero g s", 1, 60, 1),
           ("pullout_s", "Pull-out s", 2, 60, 1), ("ramp_up_s", "1↔1.8 g ramp s", 0.5, 10, 0.5),
           ("ramp_down_s", "1.8↔0 g ramp s", 0.5, 10, 0.5), ("hyper_g", "Pull-up g", 1, 3, 0.1),
           ("pitch_deg", "Nose-up °", 0, 60, 1), ("level_g", "g in zero g", 0, 1, 0.01),
           ("lift_s", "Stand up s", 0.1, 10, 0.1), ("release_s", "Let go at T+ s", 0, 20, 0.1),
           ("start_s", "Sequence at T+ s", 0, 20, 0.1), ("fade_s", "Fade out s", 0, 10, 0.1),
           ("roll_deg", "Roll °", -180, 180, 15))  # the [flight] numbers with a field: key, label, low, high, step
COUNTDOWN_S = 5  # the Countdown s box starts here: Play and Restart show T-5 ... T-1 in the viewer first
FIRST_SEQ = "fold_sequence.csv"  # picked when the window opens: it plays on the bare chain


def spinbox(parent, var, lo, hi, step, width=6, **kw):
    return ttk.Spinbox(parent, from_=lo, to=hi, increment=step, textvariable=var, width=width, **kw)


def readout_text(info, width=80):
    """The viewer's readouts as the window shows them: one per line, the values lined up, long ones wrapped."""
    pad = max(map(len, info)) + 2
    return "\n".join(textwrap.fill(str(v), width, initial_indent=f"{k:<{pad}}", subsequent_indent=" " * pad)
                     for k, v in info.items())


class Panel:
    def __init__(self, root):
        self.root = root
        root.title("Chain Sim")
        root.attributes("-topmost", True)  # stay visible next to the viewer
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.link, self.sim_running = ViewerLink(), True
        self.loaded = setup_file.new()  # the last setup loaded: it keeps whatever has no field here
        self.played = False  # a take has run since the viewer opened or Reset pose: the next Play starts from the start
        self.manual = False  # a parabola started by hand is flying: Play plays the sequence now (poll keeps this up to date)

        self.seq, self.move, self.hold = tk.StringVar(), tk.DoubleVar(value=3.0), tk.DoubleVar(value=1.0)
        self.speed, self.playback = tk.DoubleVar(value=1.0), tk.DoubleVar(value=1.0)
        self.start_shape = tk.StringVar(value=STARTS[0])
        self.countdown = tk.IntVar(value=COUNTDOWN_S)  # not saved in setups: it stays put while you switch setups
        self.logging, self.status = tk.BooleanVar(), tk.StringVar(value="starting the viewer...")
        self.air, self.jitter, self.seed = tk.BooleanVar(), tk.BooleanVar(value=True), tk.IntVar(value=1)
        self.flight_vars = {k: tk.DoubleVar(value=FLIGHT_DEFAULTS[k]) for k, *_ in TIMINGS}
        self.hands = [tk.IntVar(value=k) for k in FLIGHT_DEFAULTS["hands"]]
        self.spin = [tk.DoubleVar() for _ in range(3)]  # the spin at release, deg/s about x, y, z
        self.engine_throttle = {e: tk.DoubleVar(value=1.0) for e in ("ee1", "ee12")}
        self.cabin_cam = tk.BooleanVar(value=True)  # the viewer watches from the cabin, turning with the plane
        self.setup_name, self.about, self.about_text = tk.StringVar(), tk.StringVar(), ""
        self.seq_about = tk.StringVar()  # what the picked sequence does, and which setups use it

        left, right = ttk.Frame(root), ttk.Frame(root)
        left.grid(row=0, column=0, sticky="n")
        right.grid(row=0, column=1, sticky="n")

        self.section_setup(left)
        self.section_sequence(left)
        self.section_engines(left)
        self.section_flight(right)
        self.section_record(right)
        self.section_readouts(right)

        self.open_viewer()
        self.poll()

    def frame(self, title, side):
        """One section of the window: a titled box in the left or right column."""
        f = ttk.LabelFrame(side, text=title, padding=6)
        f.pack(fill="x", padx=8, pady=4)
        return f

    def section_setup(self, side):
        """Setup: pick a whole run from setups/, Load it into every field below, or Save as a new one."""
        f = self.frame("Setup (a whole run, from setups/)", side)
        self.setup_box = ttk.Combobox(f, textvariable=self.setup_name, values=self.setups(), state="readonly", width=24,
                                      postcommand=lambda: self.setup_box.configure(values=self.setups()))
        self.setup_box.grid(row=0, column=0, sticky="we")
        self.setup_box.bind("<<ComboboxSelected>>", lambda e: self.show_about())
        ttk.Button(f, text="Load", command=self.load_setup).grid(row=0, column=1, padx=(6, 0))
        ttk.Button(f, text="Save as...", command=self.save_setup).grid(row=0, column=2, padx=(6, 0))
        ttk.Label(f, textvariable=self.about, wraplength=430, justify="left").grid(row=1, column=0, columnspan=3, sticky="w")
        f.columnconfigure(0, weight=1)
        self.about.set("Pick a setup and click Load (it fills everything below), then Play.")

    def section_sequence(self, side):
        """Sequence: the zero-g fold sequence, the shape it's held in, its timing, and the countdown."""
        f = self.frame("Sequence (what it does in zero g)", side)
        self.seq_box = ttk.Combobox(f, textvariable=self.seq, values=self.sequences(), width=28,
                                    postcommand=lambda: self.seq_box.configure(values=self.sequences()))
        self.seq.trace_add("write", lambda *a: self.show_seq_about())
        self.seq.set(FIRST_SEQ if FIRST_SEQ in self.sequences() else next(iter(self.sequences()), ""))
        self.seq_box.grid(row=0, column=0, columnspan=4, sticky="we")
        ttk.Button(f, text="Browse...", command=self.browse).grid(row=0, column=4, sticky="we")
        ttk.Label(f, textvariable=self.seq_about, wraplength=430, justify="left").grid(row=1, column=0, columnspan=5, sticky="w")
        shape = ttk.Frame(f)
        shape.grid(row=2, column=0, columnspan=5, sticky="w", pady=(4, 0))
        ttk.Label(shape, text="Held in the shape of").pack(side="left", padx=(0, 4))
        ttk.Combobox(shape, textvariable=self.start_shape, values=STARTS, state="readonly", width=22).pack(side="left")
        timing = ttk.Frame(f)
        timing.grid(row=3, column=0, columnspan=5, sticky="w", pady=4)
        for label, var, lo, hi, step, cmd in (("Move s", self.move, 0.2, 20, 0.5, None), ("Hold s", self.hold, 0, 20, 0.5, None),
                                              ("Speed x", self.speed, 0.1, 10, 0.25, self.send_speed),
                                              ("Playback x", self.playback, 0.25, 8, 0.25, self.send_playback)):
            ttk.Label(timing, text=label).pack(side="left", padx=(0, 4))
            spinbox(timing, var, lo, hi, step, 5, command=cmd).pack(side="left", padx=(0, 10))
        count = ttk.Frame(f)
        count.grid(row=4, column=0, columnspan=5, sticky="w")
        ttk.Label(count, text="Countdown s").pack(side="left", padx=(0, 4))
        spinbox(count, self.countdown, 0, 60, 1, 5).pack(side="left", padx=(0, 10))
        ttk.Label(count, text="T-5 ... T-1 in the viewer before Play (0: none)", foreground="gray40").pack(side="left")
        ttk.Label(f, text="Speed x makes the moves faster (the physics changes); Playback x only shows the simulation "
                          "faster than real time. The shape and the hands need Rebuild.", wraplength=430,
                  foreground="gray40").grid(row=5, column=0, columnspan=5, sticky="w")

    def section_engines(self, side):
        """Engines: fire either plasma engine now, at a throttle."""
        f = self.frame("Engines (push along the chain, into it)", side)
        for row, (end, name) in enumerate((("ee1", "Bottom engine (on m1)"), ("ee12", "Top engine (m12)"))):
            ttk.Label(f, text=name, width=22).grid(row=row, column=0, sticky="w")
            ttk.Label(f, text="throttle").grid(row=row, column=1)
            spinbox(f, self.engine_throttle[end], 0, 1, 0.1, 4).grid(row=row, column=2, padx=4)
            ttk.Button(f, text="Fire", width=5, command=lambda e=end: self.fire(e)).grid(row=row, column=3)
            ttk.Button(f, text="Off", width=5, command=lambda e=end: self.send("engine", end=e, throttle=0.0)).grid(row=row, column=4)

    def section_flight(self, side):
        """Flight: every number of the parabola, how it's held and let go, Play, by hand, and the camera."""
        f = self.frame("Flight: one parabola on the A310, in our bay", side)
        grid = ttk.Frame(f)
        grid.grid(row=0, column=0, sticky="w")
        for k, (key, label, lo, hi, step) in enumerate(TIMINGS):
            r, c = divmod(k, 3)
            ttk.Label(grid, text=label).grid(row=r, column=2 * c, sticky="e", padx=(6 if c else 0, 2))
            spinbox(grid, self.flight_vars[key], lo, hi, step, 5).grid(row=r, column=2 * c + 1, sticky="w")
        more = ttk.Frame(f)
        more.grid(row=1, column=0, sticky="w", pady=(4, 0))
        ttk.Checkbutton(more, text="g-jitter, seed", variable=self.jitter).pack(side="left")
        spinbox(more, self.seed, 1, 999, 1, 4).pack(side="left", padx=(2, 10))
        ttk.Label(more, text="Hands hold m").pack(side="left")
        spinbox(more, self.hands[0], 1, 11, 1, 3).pack(side="left")
        ttk.Label(more, text="and m").pack(side="left")
        spinbox(more, self.hands[1], 1, 11, 1, 3).pack(side="left")
        ttk.Checkbutton(more, text="Air drag", variable=self.air).pack(side="left", padx=(10, 0))
        spin = ttk.Frame(f)
        spin.grid(row=2, column=0, sticky="w", pady=(4, 0))
        ttk.Label(spin, text="Spin at release, deg/s about x").pack(side="left")
        for k, axis in enumerate("xyz"):
            if k:
                ttk.Label(spin, text=axis).pack(side="left", padx=(4, 0))
            spinbox(spin, self.spin[k], -30, 30, 0.5, 5).pack(side="left", padx=(2, 0))
        go = ttk.Frame(f)
        go.grid(row=3, column=0, sticky="we", pady=(6, 0))
        for label, cmd in (("▶  Play", self.play), ("Pause", lambda: self.send("pause")), ("Resume", lambda: self.send("resume")),
                           ("Stop", lambda: self.send("stop")), ("Reset pose", self.reset_pose)):
            ttk.Button(go, text=label, command=cmd).pack(side="left", fill="x", expand=True)
        hand = ttk.Frame(f)
        hand.grid(row=4, column=0, sticky="we", pady=(4, 0))
        ttk.Button(hand, text="✈  Start the parabola (by hand)", command=lambda: self.fly(manual=True)).pack(side="left", fill="x", expand=True)
        ttk.Button(hand, text="✋  Let go now", command=lambda: self.send("release")).pack(side="left", fill="x", expand=True)
        self.physics_btn = ttk.Button(hand, text="⏸  Pause physics", command=lambda: self.send("physics", run=not self.sim_running))
        self.physics_btn.pack(side="left", fill="x", expand=True)
        ttk.Checkbutton(f, text="Camera turns with the plane (untick: watch the cabin pitch from outside)",
                        variable=self.cabin_cam, command=self.send_camera).grid(row=5, column=0, sticky="w", pady=(4, 0))
        ttk.Button(f, text="Rebuild + open viewer  (applies the shape, hands, roll and air drag)",
                   command=self.open_viewer).grid(row=6, column=0, sticky="we", pady=(4, 0))
        ttk.Label(f, text="Play flies the whole parabola: on the padding in its shape, the crew member lying beside it, "
                          "through level flight and the pull-up; at zero g (T+0) they stand up with it, let go in the "
                          "middle of the bay at T+, and fade out; the sequence, limp in the pull-out, onto the padding. By "
                          "hand: Start the parabola, Let go when you like, then Play the sequence. The numbers apply at "
                          "Play.", wraplength=470, foreground="gray40").grid(row=7, column=0, sticky="w", pady=(4, 0))

    def section_record(self, side):
        """Record: the log, a screenshot, and this folder in Finder."""
        f = self.frame("Record", side)
        ttk.Checkbutton(f, text="Log to logs/", variable=self.logging, command=lambda: self.send("log", on=self.logging.get())).grid(row=0, column=0)
        ttk.Button(f, text="Screenshot", command=lambda: self.send("screenshot")).grid(row=0, column=1, padx=6)
        ttk.Button(f, text="Open folder", command=lambda: subprocess.run(["open", HERE])).grid(row=0, column=2)

    def section_readouts(self, side):
        """Readouts: what the viewer reports, 5 times a second."""
        f = self.frame("Readouts", side)
        ttk.Label(f, textvariable=self.status, font=("Menlo", 11), justify="left").pack(anchor="w")

    def sequences(self):
        return sorted(os.path.basename(p) for p in glob.glob(os.path.join(SEQ_DIR, "*.csv")))

    def setups(self):
        return sorted(os.path.splitext(os.path.basename(p))[0] for p in glob.glob(os.path.join(SETUP_DIR, "*.toml")))

    def show_about(self, note=""):
        """The picked setup's line on what it shows, and what's in it (its flight and how it starts)."""
        path = os.path.join(SETUP_DIR, self.setup_name.get() + ".toml")
        self.about_text = setup_file.about(path) if os.path.exists(path) else ""
        try:
            inside = "In it: " + setup_file.summary(setup_file.load(path))
        except (OSError, ValueError) as e:
            inside = f"Can't load it: {e}"
        self.about.set("\n".join(x for x in (self.about_text or "(no line saying what it shows)", inside, note) if x))

    def show_seq_about(self):
        """The picked sequence's first line, and the setups that use it."""
        path = os.path.join(SEQ_DIR, self.seq.get())
        if not self.seq.get() or not os.path.isfile(path):
            self.seq_about.set("")
            return
        used = setup_file.users(path)
        self.seq_about.set("\n".join(x for x in (setup_file.about(path), f"Used by setups: {', '.join(used)} (Load one for "
                                                  "its flight)" if used else "No setup uses it.") if x))

    def current(self):
        """The loaded setup with every field of this window laid over it."""
        s, seq = copy.deepcopy(self.loaded), self.seq.get()
        shape = self.start_shape.get()
        s.update(sequence=os.path.join(SEQ_DIR, seq) if seq else "", move_s=float(self.move.get()),
                 hold_s=float(self.hold.get()), speed=float(self.speed.get()), playback=float(self.playback.get()),
                 spin_deg_s=[float(v.get()) for v in self.spin], air=self.air.get(),
                 start_pose=[] if shape == STARTS[0] else [0.0] * 24 if shape == STARTS[1] else s["start_pose"],
                 flight={**FLIGHT_DEFAULTS, **s["flight"], **self.flight_fields()})
        return s

    def flight_fields(self):
        """The Flight section's fields, as a setup's [flight] entries."""
        f = {k: float(v.get()) for k, v in self.flight_vars.items()}
        return dict(f, jitter=self.jitter.get(), seed=int(self.seed.get()), hands=sorted(int(v.get()) for v in self.hands))

    def load_setup(self):
        """Fill every field from the picked setup, then rebuild and open the viewer. False if it couldn't."""
        if not self.setup_name.get():
            self.about.set("Pick a setup first.")
            return False
        try:
            s = setup_file.load(os.path.join(SETUP_DIR, self.setup_name.get() + ".toml"))
        except (OSError, ValueError) as e:  # a TOML syntax error is a ValueError too
            self.about.set(f"Can't load it: {e}")
            return False
        self.loaded, f = s, s["flight"]
        self.air.set(s["air"]), self.jitter.set(f["jitter"]), self.seed.set(f["seed"])
        for k, var in self.flight_vars.items():
            var.set(f[k])
        for var, k in zip(self.hands, f["hands"]):
            var.set(k)
        for var, x in zip(self.spin, s["spin_deg_s"]):
            var.set(x)
        self.start_shape.set(STARTS[2] if s["start_pose"] else STARTS[0])
        seq = s["sequence"]
        self.seq.set(os.path.basename(seq) if os.path.dirname(seq) == SEQ_DIR else seq)
        self.move.set(s["move_s"]), self.hold.set(s["hold_s"]), self.speed.set(s["speed"]), self.playback.set(s["playback"])
        self.show_about()
        return self.open_viewer()

    def save_setup(self):
        """Save every field (and whatever the loaded setup had that has no field) as a setup file."""
        path = filedialog.asksaveasfilename(initialdir=SETUP_DIR, defaultextension=".toml", filetypes=[("Setup", "*.toml")])
        if not path:
            return
        about = simpledialog.askstring("Save setup", "One line on what this run shows:", initialvalue=self.about_text,
                                       parent=self.root)
        if about is None:
            return
        try:
            setup_file.save(path, self.current(), about)
            setup_file.load(path)  # say so now if Load would refuse the file
        except (tk.TclError, ValueError, OSError) as e:  # e.g. a number box holding something that isn't a number
            self.about.set(f"Saved, but Load would refuse it: {e}" if os.path.exists(path) else f"Can't save it: {e}")
            return
        if os.path.dirname(os.path.abspath(path)) == SETUP_DIR:
            self.setup_name.set(os.path.splitext(os.path.basename(path))[0])
            self.show_about()
        else:
            self.about.set(f"Saved {path} (outside setups/, so it isn't in the list)")

    def browse(self):
        path = filedialog.askopenfilename(initialdir=SEQ_DIR, filetypes=[("CSV", "*.csv")])
        if path:
            self.seq.set(path)

    def open_viewer(self):
        """Write the current settings to panel_setup.toml and (re)start the viewer from it."""
        try:
            setup_file.save(PANEL_SETUP, self.current(), "What the control window last opened the viewer with.")
            setup_file.load(PANEL_SETUP)  # say so now if the viewer would refuse it
        except (tk.TclError, ValueError, OSError) as e:
            self.about.set(f"Can't open the viewer with these settings: {e}")
            return False
        self.logging.set(False)
        self.played, self.manual = False, False
        self.link.open(PANEL_SETUP)
        self.status.set("starting the viewer...")
        return True

    def send(self, cmd, **args):
        if not self.link.send(cmd, **args):
            self.status.set("viewer not connected: click 'Rebuild + open viewer'")

    def play(self, fresh=False):
        """Fly the parabola (every take from the start, so every take is the same). By hand, mid-parabola: play the
        sequence now, from where it is."""
        if not self.manual:
            return self.fly()
        path = self.seq.get()
        if not path:
            self.status.set("pick a fold sequence first")
            return
        self.start_take(countdown=False)  # mid-flight: no countdown, which would hold the physics
        self.send("play", file=os.path.join(SEQ_DIR, path), move=self.move.get(), hold=self.hold.get())  # abs path stays

    def fly(self, manual=False):
        """Fly one parabola: a fresh start (held by the crew member), the countdown, then the viewer runs it all, with
        this window's numbers. By hand (manual): no sequence, and it's held until Let go."""
        try:
            f = self.flight_fields()
            spin = [float(v.get()) for v in self.spin]
            setup_file.read_flight("the Flight section", f, setup_file.N_MODULES)  # the same rules as a setup file
        except (ValueError, tk.TclError) as e:  # a box holding something that isn't a number, or a timeline that can't fly
            self.status.set(f"check the Flight numbers: {e}")
            return
        self.manual = manual
        self.send("reset")
        self.played = True
        self.start_take()
        seq = self.seq.get()
        timing = {k: v for k, v in f.items() if k not in ("hands", "roll_deg")}  # those two are the model's: Rebuild
        self.send("fly", file=os.path.join(SEQ_DIR, seq) if seq and not manual else "", move=self.move.get(),
                  hold=self.hold.get(), manual=manual, spin=spin, **timing)

    def fire(self, end):
        """Fire one engine now at its throttle (Off stops it; Stop and Pause stop both)."""
        try:
            self.send("engine", end=end, throttle=float(self.engine_throttle[end].get()))
        except tk.TclError:
            self.status.set("the throttle box needs a number from 0 to 1")

    def start_take(self, countdown=True):
        """How every take starts: the speed, the playback rate, then the countdown (unless Countdown s is 0), during
        which the viewer holds the commands that follow and the physics."""
        self.send("speed", value=self.speed.get())
        self.send_playback()
        try:
            count = self.countdown.get()
        except tk.TclError:  # the box is empty or being typed into
            count = COUNTDOWN_S
        if count > 0 and countdown:
            self.send("countdown", s=count)

    def reset_pose(self):
        self.send("reset")
        self.played, self.manual = False, False

    def send_camera(self):
        self.send("camera", cabin=self.cabin_cam.get())

    def send_speed(self):
        self.send("speed", value=self.speed.get())

    def send_playback(self):
        try:
            self.send("playback", value=float(self.playback.get()))
        except tk.TclError:  # the box is being typed into
            pass

    def poll(self):
        """Every 100 ms: accept the viewer's connection, read its readouts, notice if it was closed."""
        connected, info, closed = self.link.poll()
        if connected:
            self.send_playback()
            self.send_camera()
        if info:
            self.status.set(readout_text(info))
            # by hand while the viewer says so: it has a "by hand" line only while a parabola started by hand is flying,
            # so not during its countdown (which reads "not flying") and not once it's over or stopped
            self.manual = "by hand" in info
            self.sim_running = info["physics"] == "running"  # also follows the Space key in the viewer
            self.physics_btn.configure(text="⏸  Pause physics" if self.sim_running else "▶  Resume physics")
        if closed:
            self.status.set("viewer closed: click 'Rebuild + open viewer'")
        self.root.after(100, self.poll)

    def quit(self):
        self.link.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    Panel(root)
    root.mainloop()
