"""Sections 9 and 11: the countdown before a take, and the setup files (and what the control window may import)."""
import ast
import glob
import os
import sys
import tempfile

import mujoco
import numpy as np

import panel
import setup_file
from flight import Parabola
from sequence import read_sequence
from viewer import SELECT_RGBA, Commands, highlight, overlay
from checks.common import CHECK_SETUPS, FOLD_SEQ, HERE, check, load


def check_countdown():
    print("9. the countdown before a take: Play's commands wait for it, Stop calls it off")
    take = [{"cmd": "reset"}, {"cmd": "countdown", "s": 5}, {"cmd": "speed", "value": 1.0}, {"cmd": "fly"}]
    c = Commands()
    first, held, then = c.ready(take, 100.0), c.ready([], 104.9), c.ready([], 105.0)
    check([x["cmd"] for x in first] == ["reset"] and held == [] and c.left(102.0) == 3.0
          and [x["cmd"] for x in then] == ["speed", "fly"] and c.left(105.0) == 0,
          "reset runs at once; the take's speed and fly wait 5 s, then run together")
    c = Commands()
    c.ready(take, 0.0)
    off, later = c.ready([{"cmd": "stop"}], 2.0), c.ready([], 6.0)
    check([x["cmd"] for x in off] == ["stop"] and later == [] and c.left(2.0) == 0,
          "Stop during the countdown calls the take off: no flight")
    c = Commands()
    c.ready(take, 0.0)
    again = c.ready(take, 3.0)
    check([x["cmd"] for x in again] == ["reset"] and c.left(3.0) == 5 and [x["cmd"] for x in c.ready([], 8.0)] == ["speed", "fly"],
          "Play again during the countdown starts a fresh one, and flies once")
    info = {"time": "1.0 s", "turned, space": "+2.0 deg (turned is in the bay)", "flight": "pull-up, 1.80 g, T-12.0 s " * 6}
    title = "1.8 g  pull-up  -  zero g in 12"
    big = (mujoco.mjtFont.mjFONT_BIG, mujoco.mjtGridPos.mjGRID_TOP, title, "")
    with_window, alone = overlay(info, title, panel=True), overlay(info, title, panel=False)
    text = panel.readout_text(info).splitlines()
    check(with_window == [big] and big in alone and any(t[2] == "\n".join(info) for t in alone)
          and all(len(line) <= 80 for line in text) and text[1].index("+2.0") == text[0].index("1.0 s") and len(text) > 3,
          "with the control window open the sim screen shows only the status line (the countdown, the g and the phase); "
          "the readouts go to the window, keys aligned and long lines wrapped")
    m, _ = load(flight=setup_file.FLIGHT_DEFAULTS)
    looks = {i: m.geom(f"m{i}_visual").rgba.copy() for i in range(1, 13)}
    highlight(m, 3, looks)
    kept = all((m.geom(f"m{i}_visual").rgba == looks[i]).all() for i in range(1, 13) if i != 3)
    check(kept and tuple(m.geom("m3_visual").rgba) == tuple(np.float32(SELECT_RGBA)),
          "selecting a module with the keys colours it and leaves every other part its own colour (the top engine too)")
    check_window()


def check_window():
    """The control window, its link to the viewer replaced by a recorder (no viewer opens; its root stays hidden)."""
    try:
        import tkinter as tk
        root = tk.Tk()
    except Exception as e:  # no display (CI): the window can't be made here
        print(f"  info  the control window wasn't checked: no display ({type(e).__name__})")
        return
    root.withdraw()
    import panel
    sent = []

    class Recorder:
        opened = False

        def open(self, path):
            self.opened = True

        def close(self):
            pass

        def send(self, cmd, **args):
            sent.append({"cmd": cmd, **args})
            return True

        def poll(self):
            connected, self.opened = self.opened, False
            return connected, None, False
    panel.ViewerLink = Recorder
    p = panel.Panel(root)
    p.poll()
    widgets, todo = [], [root]
    while todo:
        w = todo.pop()
        widgets.append(w)
        todo += w.winfo_children()
    labels = {str(w.cget("text")) for w in widgets if "text" in w.keys()}
    gone = [t for t in ("Straighten", "Spin", "Stop spin", "Slip ring", "Gravity", "Hold", "In the flight box, m:") if t in labels
            or any(x.startswith(t) for x in labels if t in ("Rod", "Slip ring"))]
    timing = ("level_s", "pullup_s", "zero_g_s", "pullout_s", "ramp_up_s", "ramp_down_s", "hyper_g", "pitch_deg", "lift_s",
              "release_s", "start_s", "fade_s")
    missing = [k for k in timing if k not in p.flight_vars]
    check(not gone and not missing, "the control window is flight-only: no Straighten, Spin, Slip ring, Gravity, end-effector "
          "or box controls, and a field for every timing" + (f" (still there: {gone})" if gone else "")
          + (f" (no field: {missing})" if missing else ""))
    p.flight_vars["zero_g_s"].set(10.0)
    sent.clear()
    p.play()
    fly = [c for c in sent if c["cmd"] == "fly"]
    check(fly and fly[-1].get("zero_g_s") == 10.0, f"Zero g s set to 10 in the window: Play sends fly with zero_g_s = "
          f"{fly[-1].get('zero_g_s') if fly else 'no fly sent'}")
    p.flight_vars["pullup_s"].set(5.0)
    sent.clear()
    p.play()
    check(not [c for c in sent if c["cmd"] == "fly"] and "pullup_s" in p.status.get(),
          f"a pull-up shorter than its ramps in the window: Play doesn't fly, it says: {p.status.get()}")
    p.flight_vars["pullup_s"].set(23.0)
    sent.clear()
    p.engine_throttle["ee12"].set(0.5)
    p.fire("ee12")
    check({"cmd": "engine", "end": "ee12", "throttle": 0.5} in sent, f"Fire on the top engine sends {sent}")
    p.quit()


def check_setup_files():
    print("11. setup files: what they refuse, Save as then Load, every setup and sequence; the window's imports")
    with tempfile.TemporaryDirectory() as tmp:  # a sequence for the setups below to name
        seq = os.path.join(tmp, "twist.csv")
        with open(seq, "w") as f:
            f.write(",".join(f"m{i}_{j}" for i in range(1, 13) for j in ("yaw", "pitch")) + "\n20" + ",0" * 23 + "\n")

        def refused(text, *words):  # load() must refuse this setup with an error that names the problem
            path = os.path.join(tmp, "bad.toml")
            with open(path, "w") as f:
                f.write(text)
            try:
                setup_file.load(path)
            except ValueError as e:
                return all(w in str(e) for w in words)
            return False
        check(refused('sequence = "fold_sequence.csv"\ngraviy = 9.81\n', "graviy", "bad.toml")
              and refused('sequence = "nowhere.csv"\n', "nowhere.csv")
              and refused('speed = 0\n', "speed") and refused('move_s = 0\n', "move_s") and refused('hold_s = -1\n', "hold_s")
              and refused('speed = \n', "bad.toml") and refused('sequence = "."\n', "sequences"),
              "setup files: a misspelt key, a missing sequence, timings that can't play and bad TOML are refused, naming the problem")
        cant = (("[flight]\npullup_s = 5.0\n", "pullup_s"), ("[flight]\nzero_g_s = 0.0\n", "zero_g_s"),
                ("[flight]\nrelease_s = -1.0\n", "release_s"), ("[flight]\nrelease_s = 2.0\nstart_s = 1.0\n", "start_s"),
                ("[flight]\nlift_s = 3.0\nrelease_s = 2.0\n", "release_s"), ("[flight]\nlift_s = 0.0\n", "lift_s"),
                ("[flight]\nfade_s = -1.0\n", "fade_s"), ("[flight]\nstart_s = 30.0\n", "start_s"),
                ("[flight]\nseed = -1\n", "seed"),
                ("[flight]\nhands = [3, 3]\n", "hands"), ("[flight]\nhands = [0, 9]\n", "hands"),
                ("start_pose = [" + ", ".join(["0.0"] * 23) + "]\n", "start_pose"), ("[flight]\nlevel_g = 1.5\n", "level_g"))
        flew = [k for text, k in cant if not refused(text, k)]
        check(not flew, "setup files with a timeline that can't fly are refused, naming the key: a pull-up shorter than its "
              "ramps, no zero g, a release before zero g or before the chain is in the middle, no time to stand up, a negative fade, "
              "the sequence before the release or after zero g, a negative seed, one hand twice or off the chain, "
              "a start pose that isn't 24 angles, more than 1 g" + (f" (not refused: {', '.join(flew)})" if flew else ""))
        gone = ('preset = "feetech85"\n', 'modules = 6\n', 'slip_ring = true\n', 'gravity_m_s2 = 9.81\n',
                '[ee1]\ntype = "anchor"\n', '[ee12]\ntype = "thruster"\n', '[rod]\ndiameter_mm = 35.0\n',
                '[flight]\nbox_m = [2.0, 1.3, 1.9]\n', '[flight]\nstrings = [1, 12]\n', '[flight]\non_net = true\n',
                '[flight]\nhyper_s = 23.0\n')
        missed = [g.split("\n")[-2].split()[0] if g.startswith("[flight]") else g.split()[0] for g in gone
                  if not refused(g, "removed in the flight revamp")]
        check(not missed, "setup files from before the flight revamp: preset, modules, slip ring, gravity, end effectors "
              "the rod, the box, its strings, on_net and hyper_s are refused, saying they were removed" + (f" (not refused: {', '.join(missed)})" if missed else ""))
        path = os.path.join(tmp, "round.toml")
        mine = setup_file.new(sequence=seq, move_s=1.5, spin_deg_s=[0.0, 0.0, 0.5], air=True, engines={"thrust_N": 0.02},
                              start_pose=[10.0] * 24,
                              flight={k: (not x if isinstance(x, bool) else [2, 10] if k == "hands" else x + 1)
                                      for k, x in setup_file.FLIGHT_DEFAULTS.items()})  # every [flight] key changed
        m_eng, _ = load(**setup_file.build_args(mine))
        same_thrust = abs(m_eng.actuator("ee12_n0").gainprm[0] - 0.02) < 1e-12
        setup_file.save(path, mine, "a round trip")
        same = setup_file.load(path) == mine and setup_file.about(path) == "a round trip" and same_thrust
        ours = setup_file.new(sequence=os.path.join(HERE, "..", "sequences", "fold_sequence.csv"))
        setup_file.save(path, ours)
        written = open(path).read()
        same = same and setup_file.load(path)["sequence"] == FOLD_SEQ and written.startswith('sequence = "fold_sequence.csv"')
        check(same and written.count("\n") == 3, "Save as then Load gives back the same setup: timing, spin, air, the start pose, engine thrust (reaching the model), "
              "every [flight] key, "
              "and sequences in sequences/ or elsewhere; a file holds only sequence, timing and what isn't default")


    names, bad = sorted(glob.glob(os.path.join(setup_file.SETUP_DIR, "*.toml")) + glob.glob(os.path.join(CHECK_SETUPS, "*.toml"))), []
    for path in names:
        try:
            setup = setup_file.load(path)
            m, _ = load(**setup_file.build_args(setup))
            read_sequence(setup["sequence"], m)
            assert setup_file.about(path), "no line at the top saying what it shows"
            assert setup_file.summary(setup)
        except Exception as e:
            bad.append(f"{os.path.basename(path)}: {e}")
    check(names and not bad, f"all {len(names)} setups in setups/ and checks/setups/ load, build, read their sequence and "
          "say what they show"
          + (f": {'; '.join(bad)}" if bad else ""))
    csvs = sorted(glob.glob(os.path.join(setup_file.SEQ_DIR, "*.csv")))
    silent = [os.path.basename(p) for p in csvs if not setup_file.about(p)]
    check(not silent, f"all {len(csvs)} sequences say what they do in their first line"
          + (f"; no first line: {', '.join(silent)}" if silent else ""))

    side, bad = ("panel", "setup_file", "make_chain", "make_ends", "make_bay", "spec", "viewer_link"), []  # the control window and what it imports
    for name in side:
        for n in ast.walk(ast.parse(open(os.path.join(HERE, name + ".py")).read())):
            names = [a.name for a in n.names] if isinstance(n, ast.Import) else [n.module] if isinstance(n, ast.ImportFrom) else []
            bad += [f"{name}.py imports {x}" for x in names if x.split(".")[0] not in sys.stdlib_module_names | set(side)]
    mars = setup_file.new()
    mars["flight"]["level_g"] = 0.38
    line = setup_file.summary(mars)
    check("pull-up" in line and "0.38 g" in line and "lying on the padding" in line,
          f"a setup's summary keeps its timings for a Moon or Mars parabola too: {line}")
    check(not bad, "panel.py and the files it imports use only the stdlib (so the window runs without MuJoCo)"
          + (f": {', '.join(bad)}" if bad else ""))
