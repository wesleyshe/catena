"""Control window for the chain sim: buttons instead of shell commands.

Double-click 'Chain Sim.command' in Finder, or run: .venv/bin/python panel.py
It lays its settings over the loaded setup, writes that to panel_setup.toml, opens the MuJoCo viewer (play.py --setup,
under mjpython) next to it, and sends the viewer commands over a local socket. The viewer sends live readouts back,
shown here and drawn in the viewer.
"""
import copy
import glob
import os
import subprocess
import tkinter as tk
from tkinter import filedialog, simpledialog, ttk

import setup_file
from make_chain import N_MODULES
from setup_file import FLIGHT_DEFAULTS, SEQ_DIR, SETUP_DIR, default_strings
from viewer_link import ViewerLink

HERE = os.path.dirname(os.path.abspath(__file__))
PANEL_SETUP = os.path.join(HERE, "panel_setup.toml")  # what the open viewer was built from (git-ignored)
SPIN_AXES = ["vertical (z)", "along chain (y)", "across (x)"]  # the letter before ")" is what the viewer gets
COUNTDOWN_S = 5  # the Countdown s box starts here: Play and Restart show T-5 ... T-1 in the viewer first
FIRST_SEQ = "fold_sequence.csv"  # picked when the window opens: it plays on the bare chain


def spinbox(parent, var, lo, hi, step, width=6, **kw):
    return ttk.Spinbox(parent, from_=lo, to=hi, increment=step, textvariable=var, width=width, **kw)


class Panel:
    def __init__(self, root):
        self.root = root
        root.title("Chain Sim")
        root.attributes("-topmost", True)  # stay visible next to the viewer
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.link, self.sim_running = ViewerLink(), True
        self.loaded = setup_file.new()  # the last setup loaded: it keeps whatever has no field here
        self.played = False  # a take has run since the viewer opened or Reset pose: the next Play starts from the start
        self.loaded_flight = False  # the open viewer has the flight box: Play flies the parabola
        self.manual = False  # a parabola started by hand is flying: Play plays the sequence now (poll keeps this up to date)

        self.seq, self.move, self.hold = tk.StringVar(), tk.DoubleVar(value=3.0), tk.DoubleVar(value=1.0)
        self.speed, self.playback = tk.DoubleVar(value=1.0), tk.DoubleVar(value=1.0)
        self.countdown = tk.IntVar(value=COUNTDOWN_S)  # not saved in setups: it stays put while you switch setups
        self.logging, self.status = tk.BooleanVar(), tk.StringVar(value="starting the viewer...")
        self.spin_rate, self.spin_axis = tk.DoubleVar(value=20.0), tk.StringVar(value=SPIN_AXES[0])
        self.air = tk.BooleanVar()
        self.box_on, self.box_m = tk.BooleanVar(), [tk.DoubleVar(value=x) for x in FLIGHT_DEFAULTS["box_m"]]
        self.strings_text, self.jitter = tk.StringVar(value=" ".join(map(str, default_strings(N_MODULES)))), tk.BooleanVar(value=True)
        self.release, self.start = tk.DoubleVar(value=FLIGHT_DEFAULTS["release_s"]), tk.DoubleVar(value=FLIGHT_DEFAULTS["start_s"])
        self.hyper = tk.DoubleVar(value=FLIGHT_DEFAULTS["hyper_s"])
        self.cabin_cam = tk.BooleanVar(value=True)  # the viewer watches from the cabin, turning with the plane
        self.on_net = tk.BooleanVar()  # it starts lying on the net, no strings
        self.setup_name, self.about, self.about_text = tk.StringVar(), tk.StringVar(), ""
        self.seq_about = tk.StringVar()  # what the picked sequence does, and which setups it was written for
        self.spin_at_play = tk.BooleanVar()

        left, right = ttk.Frame(root), ttk.Frame(root)
        left.grid(row=0, column=0, sticky="n")
        right.grid(row=0, column=1, sticky="n")

        self.section_setup(left)
        self.section_model(left)
        self.section_sequence(left)
        self.section_world(left)
        self.section_spin(right)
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

    def section_model(self, side):
        """Model: air drag, and the Rebuild button, which applies it."""
        f = self.frame("Model", side)
        ttk.Checkbutton(f, text="Air drag (cabin air)", variable=self.air).grid(row=0, column=0, sticky="w")
        ttk.Button(side, text="Rebuild + open viewer  (applies Model)", command=self.open_viewer).pack(fill="x", padx=8, pady=(0, 4))

    def section_sequence(self, side):
        """Fold sequence: the CSV, its timing, Play / Pause / Resume / Restart / Stop, and the countdown."""
        f = self.frame("Fold sequence", side)
        self.seq_box = ttk.Combobox(f, textvariable=self.seq, values=self.sequences(), width=28,
                                    postcommand=lambda: self.seq_box.configure(values=self.sequences()))
        self.seq.trace_add("write", lambda *a: self.show_seq_about())
        self.seq.set(FIRST_SEQ if FIRST_SEQ in self.sequences() else next(iter(self.sequences()), ""))
        self.seq_box.grid(row=0, column=0, columnspan=4, sticky="we")
        ttk.Button(f, text="Browse...", command=self.browse).grid(row=0, column=4, sticky="we")
        ttk.Label(f, textvariable=self.seq_about, wraplength=430, justify="left").grid(row=1, column=0, columnspan=5, sticky="w")
        timing = ttk.Frame(f)
        timing.grid(row=2, column=0, columnspan=5, sticky="w", pady=4)
        for label, var, lo, hi, step, cmd in (("Move s", self.move, 0.2, 20, 0.5, None), ("Hold s", self.hold, 0, 20, 0.5, None),
                                              ("Speed x", self.speed, 0.1, 10, 0.25, self.send_speed),
                                              ("Playback x", self.playback, 0.25, 8, 0.25, self.send_playback)):
            ttk.Label(timing, text=label).pack(side="left", padx=(0, 4))
            spinbox(timing, var, lo, hi, step, 5, command=cmd).pack(side="left", padx=(0, 10))
        for col, (label, cmd) in enumerate((("Play", self.play), ("Pause", lambda: self.send("pause")),
                                            ("Resume", lambda: self.send("resume")), ("Restart", lambda: self.play(fresh=True)),
                                            ("Stop", lambda: self.send("stop")))):
            ttk.Button(f, text=label, command=cmd, width=7).grid(row=3, column=col, sticky="we")
            f.columnconfigure(col, weight=1)  # buttons share the width evenly
        count = ttk.Frame(f)
        count.grid(row=4, column=0, columnspan=5, sticky="w", pady=(4, 0))
        ttk.Label(count, text="Countdown s").pack(side="left", padx=(0, 4))
        spinbox(count, self.countdown, 0, 60, 1, 5).pack(side="left", padx=(0, 10))
        ttk.Label(count, text="T-5 ... T-1 in the viewer before Play and Restart (0: none)",
                  foreground="gray40").pack(side="left")
        ttk.Label(f, text="Speed x makes the moves faster (the physics changes); Playback x only shows the "
                          "simulation faster than real time.", wraplength=430, foreground="gray40").grid(row=5, column=0, columnspan=5, sticky="w")

    def section_world(self, side):
        """World: Reset pose and Pause physics."""
        f = self.frame("World", side)
        ttk.Button(f, text="Reset pose", command=self.reset_pose).grid(row=0, column=4, sticky="w")
        self.physics_btn = ttk.Button(f, text="⏸  Pause physics", command=lambda: self.send("physics", run=not self.sim_running))
        self.physics_btn.grid(row=1, column=0, columnspan=5, sticky="we", pady=(6, 0))
        f.columnconfigure(4, weight=1)

    def section_spin(self, side):
        """Spin: a spin through the centre of mass, now or when Play starts."""
        f = self.frame("Spin (through the centre of mass; also: leftover spin when it's let go)", side)
        spinbox(f, self.spin_rate, -360, 360, 0.5).grid(row=0, column=0)
        ttk.Label(f, text="deg/s about").grid(row=0, column=1, padx=(4, 4))
        ttk.Combobox(f, textvariable=self.spin_axis, values=SPIN_AXES, state="readonly", width=15).grid(row=0, column=2)
        ttk.Button(f, text="Spin", command=lambda: self.send("spin", rate=self.spin_rate.get(),
                                                             axis=self.axis())).grid(row=0, column=3, padx=(6, 0))
        ttk.Button(f, text="Stop spin", command=lambda: self.send("spin", rate=0.0, axis="all")).grid(row=0, column=4, padx=6)
        ttk.Checkbutton(f, text="Also spin like this when Play starts (the spin at release)",
                        variable=self.spin_at_play).grid(row=1, column=0, columnspan=5, sticky="w", pady=(4, 0))

    def section_flight(self, side):
        """Flight: the box, the strings, the parabola's timing, flying it by hand, and the camera."""
        f = self.frame("Flight: the box on the plane, and one parabola (Novespace A310)", side)
        box = ttk.Frame(f)
        box.grid(row=0, column=0, sticky="w")
        ttk.Checkbutton(box, text="In the flight box, m:", variable=self.box_on).pack(side="left")
        for label, var in zip(("along", "across", "high"), self.box_m):
            ttk.Label(box, text=label).pack(side="left", padx=(6, 2))
            spinbox(box, var, 0.3, 5, 0.1, 4).pack(side="left")
        held = ttk.Frame(f)
        held.grid(row=1, column=0, sticky="w", pady=(4, 0))
        ttk.Label(held, text="Strings hold modules").pack(side="left")
        ttk.Entry(held, textvariable=self.strings_text, width=11).pack(side="left", padx=4)
        ttk.Label(held, text="1.8 g phases, s").pack(side="left", padx=(6, 2))
        spinbox(held, self.hyper, 7, 60, 1, 4).pack(side="left")
        ttk.Checkbutton(held, text="g-jitter", variable=self.jitter).pack(side="left", padx=(8, 0))
        ttk.Checkbutton(held, text="or starts on the net", variable=self.on_net).pack(side="left", padx=(8, 0))
        times = ttk.Frame(f)
        times.grid(row=2, column=0, sticky="w", pady=(4, 0))
        ttk.Label(times, text="Let go at T+").pack(side="left")
        spinbox(times, self.release, 0, 20, 0.5, 4).pack(side="left")
        ttk.Label(times, text="s, sequence at T+").pack(side="left", padx=(4, 0))
        spinbox(times, self.start, 0, 20, 0.5, 4).pack(side="left")
        ttk.Label(times, text="s (T+0: zero g begins)").pack(side="left", padx=(4, 0))
        hand = ttk.Frame(f)
        hand.grid(row=3, column=0, sticky="we", pady=(6, 0))
        ttk.Button(hand, text="✈  Start the parabola (by hand)", command=lambda: self.fly(manual=True)).pack(side="left", fill="x", expand=True)
        ttk.Button(hand, text="✂  Let go of the strings", command=lambda: self.send("release")).pack(side="left", fill="x", expand=True)
        ttk.Checkbutton(f, text="Camera turns with the plane (untick: watch the box pitch from outside)", variable=self.cabin_cam,
                        command=self.send_camera).grid(row=4, column=0, sticky="w", pady=(4, 0))
        ttk.Label(f, text="In the box, Play flies the whole parabola by itself: 1 g, the 1.8 g pull-up (held by the strings, "
                          "the plane pitching up), zero g (let go, then the sequence), the pull-out onto the net. By hand: "
                          "Start the parabola, Let go when you like, then Play the sequence, or drive it with the keys. "
                          "The box and the strings need Rebuild; the times apply at Play.", wraplength=470,
                  foreground="gray40").grid(row=5, column=0, sticky="w", pady=(4, 0))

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
        """The picked setup's line on what it shows, and what's in it (its world, chain and end effectors)."""
        path = os.path.join(SETUP_DIR, self.setup_name.get() + ".toml")
        self.about_text = setup_file.about(path) if os.path.exists(path) else ""
        try:
            inside = "In it: " + setup_file.summary(setup_file.load(path))
        except (OSError, ValueError) as e:
            inside = f"Can't load it: {e}"
        self.about.set("\n".join(x for x in (self.about_text or "(no line saying what it shows)", inside, note) if x))

    def show_seq_about(self):
        """The picked sequence's first line, and the setups that use it: a sequence is only the moves, so one written
        for a setup (the pole climb's pole, the walk's suction cups) needs that setup loaded."""
        path = os.path.join(SEQ_DIR, self.seq.get())
        if not self.seq.get() or not os.path.isfile(path):
            self.seq_about.set("")
            return
        used = setup_file.users(path)
        self.seq_about.set("\n".join(x for x in (setup_file.about(path), f"Used by setups: {', '.join(used)} (Load one for "
                                                  "its flight)" if used else "No setup uses it.") if x))

    def axis(self):
        """The Spin box's axis, as the viewer takes it: the letter before ")" in the choice (x, y or z)."""
        return self.spin_axis.get()[-2]

    def spin_vector(self):
        """The spin a take gives at Play (in the flight box, as the strings let go), [x, y, z] deg/s: the Spin box's
        rate about its axis if "Also spin like this when Play starts" is ticked, else none."""
        spin = [0.0, 0.0, 0.0]
        if self.spin_at_play.get():
            spin["xyz".index(self.axis())] = float(self.spin_rate.get())
        return spin

    def current(self):
        """The loaded setup with every field of this window laid over it."""
        s, seq, spin = copy.deepcopy(self.loaded), self.seq.get(), self.spin_vector()
        s.update(sequence=os.path.join(SEQ_DIR, seq) if seq else "", move_s=float(self.move.get()),
                 hold_s=float(self.hold.get()), speed=float(self.speed.get()), playback=float(self.playback.get()),
                 spin_deg_s=spin, air=self.air.get(),
                 flight={**FLIGHT_DEFAULTS, **s["flight"], **self.flight_fields()} if self.box_on.get() else {})
        return s

    def flight_fields(self):
        """The Flight box's fields, as a setup's [flight] entries (raises ValueError on a string list it can't read)."""
        try:
            strings = sorted(int(x) for x in self.strings_text.get().replace(",", " ").split())
        except ValueError:
            raise ValueError(f"Strings hold modules: {self.strings_text.get()!r}: module numbers, e.g. 1 5 8 12") from None
        return dict(box_m=[float(v.get()) for v in self.box_m], strings=[] if self.on_net.get() else strings,
                    on_net=self.on_net.get(), release_s=float(self.release.get()),
                    start_s=float(self.start.get()), hyper_s=float(self.hyper.get()), jitter=self.jitter.get())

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
        self.loaded = s
        self.air.set(s["air"]), self.box_on.set(bool(s["flight"]))
        f = {**FLIGHT_DEFAULTS, "strings": default_strings(N_MODULES), **s["flight"]}
        for var, x in zip(self.box_m, f["box_m"]):
            var.set(x)
        self.strings_text.set(" ".join(map(str, f["strings"] or default_strings(N_MODULES)))), self.jitter.set(f["jitter"])
        self.on_net.set(f["on_net"])
        self.release.set(f["release_s"]), self.start.set(f["start_s"]), self.hyper.set(f["hyper_s"])
        seq = s["sequence"]
        self.seq.set(os.path.basename(seq) if os.path.dirname(seq) == SEQ_DIR else seq)
        self.move.set(s["move_s"]), self.hold.set(s["hold_s"]), self.speed.set(s["speed"]), self.playback.set(s["playback"])
        rate, axis, warning = setup_file.single_axis_spin(s["spin_deg_s"])
        self.spin_at_play.set(rate != 0)
        if rate:
            self.spin_rate.set(rate)
            self.spin_axis.set(next(a for a in SPIN_AXES if a[-2] == axis))
        self.show_about(warning)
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
            built = setup_file.load(PANEL_SETUP)
        except (tk.TclError, ValueError, OSError) as e:
            self.about.set(f"Can't open the viewer with these settings: {e}")
            return False
        self.logging.set(False)
        self.played, self.manual = False, False
        self.loaded_flight = bool(built["flight"])  # what the viewer was built with
        self.link.open(PANEL_SETUP)
        self.status.set("starting the viewer...")
        return True

    def send(self, cmd, **args):
        if not self.link.send(cmd, **args):
            self.status.set("viewer not connected: click 'Rebuild + open viewer'")

    def play(self, fresh=False):
        """Play the sequence (in the flight box: fly the parabola). A second take (or Restart) starts again from the start
        pose, so every take is the same."""
        if self.loaded_flight and not self.manual:
            return self.fly()
        path = self.seq.get()
        if not path:
            self.status.set("pick a fold sequence first")
            return
        if (fresh or self.played) and not self.manual:  # by hand, mid-parabola: play it now, from where it is
            self.send("reset")
        self.played = True
        self.start_take(countdown=not self.manual)  # by hand, mid-flight: no countdown, which would hold the physics
        if self.spin_at_play.get() and not self.manual:  # by hand, the spin comes with Let go instead
            self.send("spin", rate=self.spin_rate.get(), axis=self.axis())
        self.send("play", file=os.path.join(SEQ_DIR, path), move=self.move.get(), hold=self.hold.get())  # abs path stays

    def fly(self, manual=False):
        """Fly one parabola: a fresh start (held by the strings), the countdown, then the viewer runs it all. By hand
        (manual): no sequence, and the strings hold until Let go."""
        if not self.loaded_flight:
            self.status.set("the viewer has no flight box: tick 'In the flight box', then 'Rebuild + open viewer'")
            return
        try:
            f = self.flight_fields()
        except (ValueError, tk.TclError) as e:
            self.status.set(str(e))
            return
        self.manual = manual
        spin = self.spin_vector()  # in the box, the spin is added as the strings let go
        self.send("reset")
        self.played = True
        self.start_take()
        seq = self.seq.get()
        self.send("fly", file=os.path.join(SEQ_DIR, seq) if seq and not manual else "", move=self.move.get(),
                  hold=self.hold.get(), release=f["release_s"], start=f["start_s"], hyper=f["hyper_s"], jitter=f["jitter"],
                  spin=spin, manual=manual)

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
        if self.loaded_flight:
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
            self.status.set("\n".join(f"{k:<11}{v}" for k, v in info.items()))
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
