"""Sections 9 and 11: the countdown before a take, and the setup files (and what the control window may import)."""
import ast
import glob
import os
import sys
import tempfile

import setup_file
from flight import Parabola
from sequence import read_sequence
from viewer import Commands
from checks.common import CHECK_SETUPS, FOLD_SEQ, HERE, check, load


def check_countdown():
    print("9. the countdown before a take: Play's commands wait for it, Stop calls it off")
    take = [{"cmd": "reset"}, {"cmd": "countdown", "s": 5}, {"cmd": "spin", "rate": 10}, {"cmd": "play"}]
    c = Commands()
    first, held, then = c.ready(take, 100.0), c.ready([], 104.9), c.ready([], 105.0)
    check([x["cmd"] for x in first] == ["reset"] and held == [] and c.left(102.0) == 3.0
          and [x["cmd"] for x in then] == ["spin", "play"] and c.left(105.0) == 0,
          "reset runs at once; the spin and play wait 5 s, then run together")
    c = Commands()
    c.ready(take, 0.0)
    off, later = c.ready([{"cmd": "stop"}], 2.0), c.ready([], 6.0)
    check([x["cmd"] for x in off] == ["stop"] and later == [] and c.left(2.0) == 0,
          "Stop during the countdown calls the take off: no spin, no play")
    c = Commands()
    c.ready(take, 0.0)
    again = c.ready(take, 3.0)
    check([x["cmd"] for x in again] == ["reset"] and c.left(3.0) == 5 and [x["cmd"] for x in c.ready([], 8.0)] == ["spin", "play"],
          "Play again during the countdown starts a fresh one, and plays once")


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
        gone = ('preset = "feetech85"\n', 'modules = 6\n', 'slip_ring = true\n', 'gravity_m_s2 = 9.81\n',
                '[ee1]\ntype = "anchor"\n', '[ee12]\ntype = "thruster"\n', '[rod]\ndiameter_mm = 35.0\n')
        missed = [g.split()[0] for g in gone if not refused(g, "removed in the flight revamp")]
        check(not missed, "setup files from before the flight revamp: preset, modules, slip ring, gravity, end effectors "
              "and the rod are refused, saying they were removed" + (f" (not refused: {', '.join(missed)})" if missed else ""))
        path = os.path.join(tmp, "round.toml")
        mine = setup_file.new(sequence=seq, move_s=1.5, spin_deg_s=[0.0, 0.0, 0.5], air=True, engines={"thrust_N": 0.02},
                              flight={**setup_file.FLIGHT_DEFAULTS, "strings": [1, 8], "jitter": False})
        m_eng, _ = load(**setup_file.build_args(mine))
        same_thrust = abs(m_eng.actuator("ee12_n0").gainprm[0] - 0.02) < 1e-12
        setup_file.save(path, mine, "a round trip")
        same = setup_file.load(path) == mine and setup_file.about(path) == "a round trip" and same_thrust
        ours = setup_file.new(sequence=os.path.join(HERE, "..", "sequences", "fold_sequence.csv"))
        setup_file.save(path, ours)
        written = open(path).read()
        same = same and setup_file.load(path)["sequence"] == FOLD_SEQ and written.startswith('sequence = "fold_sequence.csv"')
        check(same and written.count("\n") == 3, "Save as then Load gives back the same setup: timing, spin, air, engine thrust (reaching the model), the flight, "
              "and sequences in sequences/ or elsewhere; a file holds only sequence, timing and what isn't default")

    one = setup_file.single_axis_spin
    two = one([0, 2, 0.5])
    check(one([0, 0, 0.5]) == (0.5, "z", "") and two[:2] == (2.0, "y") and "z" in two[2] and one([0, 0, 0]) == (0.0, "z", ""),
          "a setup's spin, for the control window's one-axis Spin box: the largest axis, with a warning if others are dropped")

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

    ramps = Parabola.UP_S + Parabola.DOWN_S
    check(setup_file.RAMPS_S == ramps, f"the shortest 1.8 g phase a setup may ask for ({setup_file.RAMPS_S:g} s) is the "
          f"parabola's two ramps ({Parabola.UP_S:g} + {Parabola.DOWN_S:g} s)")
    side, bad = ("panel", "setup_file", "make_chain", "make_ends", "make_box", "spec", "viewer_link"), []  # the control window and what it imports
    for name in side:
        for n in ast.walk(ast.parse(open(os.path.join(HERE, name + ".py")).read())):
            names = [a.name for a in n.names] if isinstance(n, ast.Import) else [n.module] if isinstance(n, ast.ImportFrom) else []
            bad += [f"{name}.py imports {x}" for x in names if x.split(".")[0] not in sys.stdlib_module_names | set(side)]
    check(not bad, "panel.py and the files it imports use only the stdlib (so the window runs without MuJoCo)"
          + (f": {', '.join(bad)}" if bad else ""))
