"""Setup files: how a run is set up (everything the sequence CSV doesn't say), so it can be saved, repeated and shared.

A setup is a TOML file in setups/, the same format as ../hardware/spec.toml. Its first line, a # comment, says what the
run shows; the control window displays it. The sequence CSV is only the moves: the flight and how it starts are here.
Keys from before the flight revamp (2026-11-29: preset, modules, slip_ring, gravity_m_s2, [ee1], [ee12], [rod]) are
refused, saying so. Every key is optional and defaults to DEFAULTS, and save() writes
only sequence, move_s, hold_s and what differs from DEFAULTS, so a setup file shows what's special about its run.
All the keys:

  # Turns with no push, let go in the bay at zero g.
  sequence = "reorient_loop.csv"   # in ../sequences/, or a path relative to it, or a full path
  move_s = 3.0                     # seconds to move between rows, and to hold each row
  hold_s = 1.0
  speed = 1.0                      # play the whole sequence this many times faster (faster motion: different physics)
  playback = 1.0                   # the viewer shows it this many times faster than real time (same physics)
  spin_deg_s = [0.0, 0.0, 0.5]     # spin about world x, y, z when the sequence starts: the leftover spin at release
  air = false                      # cabin air drag (the air density is in ../hardware/spec.toml)
  start_pose = [0.0, 30.0, ...]    # the shape it lies on the padding in and is let go in: 24 angles (deg) in the
                                   # sequence's column order (default: the sequence's first row; no sequence, straight)

  [engines]                        # the plasma engines at both ends (sequence columns ee1_n0, ee12_n0 fire them)
  thrust_N = 0.005                 # each one's push at full throttle (default: the spec's [engine] thrust_N)

  [flight]                         # the parabola; every setup flies one (each key defaults to the spec's [flight]):
  level_s = 3.0                    # level flight (1 g) before the pull-up and after the pull-out
  pullup_s = 23.0                  # the pull-up at hyper_g, ramps included
  zero_g_s = 22.0                  # zero g (or the level_g phase)
  pullout_s = 23.0                 # the pull-out at hyper_g, ramps included
  ramp_up_s = 3.0                  # 1 g <-> hyper_g
  ramp_down_s = 4.0                # hyper_g <-> zero g
  hyper_g = 1.8
  pitch_deg = 45.0                 # the plane's nose-up as zero g begins (nose-down as it ends)
  level_g = 0.0                    # the parabola's g: 0, a Moon (0.16) or Mars (0.38) parabola, 1 (level flight)
  jitter = true                    # the leftover g in zero g (the spec's jitter_g), the same every take for one seed
  seed = 1
  lift_s = 2.0                     # through the pull-up the chain lies on the padding, the crew member lying beside
                                   # it; at zero g they stand up and bring it to the middle of the bay in this long
  release_s = 2.5                  # they let go this long after zero g is reached (at or after lift_s)
  start_s = 3.0                    # the sequence starts this long after zero g is reached (at or after release_s)
  fade_s = 1.0                     # once they let go, the crew member fades out in this long, so the chain is the focus
  hands = [3, 9]                   # the two modules the crew member holds it by, in the middle of the bay
  roll_deg = 0.0                   # the chain rolled about its length: 0 = pitch axes vertical, 90 = across the cabin,
                                   # along the plane's pitch axis (so the plane's spin is about the folds' turn axis)

play.py --setup FILE runs one; the control window's Setup box loads and saves them. Stdlib only, like panel.py.
"""
import copy
import glob
import json
import math
import numbers
import os
import tomllib

from make_chain import N_MODULES
from spec import FLIGHT, REPO, SEQ_DIR, SETUP_DIR, SPEC  # sequences are at the repo root, shared with the robot software

DEFAULTS = dict(sequence="", move_s=3.0, hold_s=1.0, speed=1.0, playback=1.0, spin_deg_s=[0.0, 0.0, 0.0], air=False,
                start_pose=[], engines={}, flight={})
TABLES = ("engines", "flight")
REMOVED_FLIGHT = dict(box_m="the bay's size is the CAD's", strings="it's held by the crew member's hands",
                      on_net="it always starts held in the middle of the bay", hyper_s="it's pullup_s and pullout_s now")
ENGINE_DEFAULTS = dict(thrust_N=float(SPEC["engine"]["thrust_N"]))  # [engines]: each engine's push at full throttle
REMOVED = ("preset", "modules", "slip_ring", "gravity_m_s2", "ee1", f"ee{N_MODULES}", "rod")  # 2026-11-29: every run a flight
FLIGHT_DEFAULTS = dict(level_s=float(FLIGHT["level_s"]), pullup_s=float(FLIGHT["pullup_s"]), zero_g_s=float(FLIGHT["zero_g_s"]),
                       pullout_s=float(FLIGHT["pullout_s"]), ramp_up_s=float(FLIGHT["ramp_up_s"]),
                       ramp_down_s=float(FLIGHT["ramp_down_s"]), hyper_g=float(FLIGHT["hypergravity_g"]),
                       pitch_deg=float(FLIGHT["pitch_deg"]), level_g=0.0, jitter=True, seed=1, lift_s=2.0, release_s=2.5,
                       start_s=3.0, fade_s=1.0, hands=[3, 9], roll_deg=0.0)
ALWAYS = ("sequence", "move_s", "hold_s")  # save() writes these; the other keys only where they differ from DEFAULTS


def new(**changes):
    """A fresh setup dict: DEFAULTS (and the default flight) with these changes."""
    return {**copy.deepcopy(DEFAULTS), "flight": copy.deepcopy(FLIGHT_DEFAULTS), **copy.deepcopy(changes)}


def fits(val, default):
    """Is a value from the file the same kind as its default? (A whole number is fine where a decimal is expected.)"""
    number = lambda x: isinstance(x, (int, float)) and not isinstance(x, bool)
    if isinstance(default, bool):
        return isinstance(val, bool)
    if isinstance(default, list):
        return isinstance(val, list) and len(val) == 3 and all(map(number, val))
    if isinstance(default, float):
        return number(val)
    return isinstance(val, type(default)) and not isinstance(val, bool)


def value(name, key, val, default):
    if not fits(val, default):
        raise ValueError(f"{name}: {key} = {val!r}, expected something like {default!r}")
    return [float(x) for x in val] if isinstance(default, list) else type(default)(val)


def read_flight(name, val, n):
    """A setup's [flight], every key filled in from FLIGHT_DEFAULTS; refuses a timeline that can't fly."""
    if not isinstance(val, dict):
        raise ValueError(f"{name}: [flight] is a table: write [flight] and then its keys")
    for key in set(val) & set(REMOVED_FLIGHT):
        raise ValueError(f"{name}: [flight] {key!r} was removed in the flight revamp (2026-11-29): the box and its strings "
                         f"are gone and a crew member holds the chain ({REMOVED_FLIGHT[key]}); delete it from the file")
    if set(val) - set(FLIGHT_DEFAULTS):
        raise ValueError(f"{name}: [flight] keys are {', '.join(FLIGHT_DEFAULTS)}")
    out = {}
    for key, default in FLIGHT_DEFAULTS.items():
        if key == "hands":
            got = val.get("hands", default)
            if not (isinstance(got, list) and len(got) == 2 and all(isinstance(i, int) and not isinstance(i, bool)
                                                                    and 1 <= i < n for i in got) and got[0] != got[1]):
                raise ValueError(f"{name}: [flight] hands = {got!r}: two different module numbers, 1 to {n - 1}")
            out[key] = sorted(got)
        else:
            out[key] = value(name, f"[flight] {key}", val.get(key, default), default)
    ramps = out["ramp_up_s"] + out["ramp_down_s"]
    for key, ok, rule in (("ramp_up_s", out["ramp_up_s"] > 0, "more than 0"), ("ramp_down_s", out["ramp_down_s"] > 0, "more than 0"),
                          ("pullup_s", out["pullup_s"] >= ramps, f"at least its two ramps ({ramps:g} s)"),
                          ("pullout_s", out["pullout_s"] >= ramps, f"at least its two ramps ({ramps:g} s)"),
                          ("zero_g_s", out["zero_g_s"] > 0, "more than 0"), ("level_s", out["level_s"] >= 0, "0 or more"),
                          ("hyper_g", out["hyper_g"] >= 1, "1 or more"), ("pitch_deg", 0 <= out["pitch_deg"] < 90, "0 to 90"),
                          ("level_g", 0 <= out["level_g"] <= 1, "0 to 1"),
                          ("lift_s", out["lift_s"] > 0, "more than 0"),
                          ("release_s", out["lift_s"] <= out["release_s"] < out["zero_g_s"],
                           f"from lift_s ({out['lift_s']:g} s: the chain in the middle) to before zero g ends"),
                          ("fade_s", out["fade_s"] >= 0, "0 or more"),
                          ("start_s", out["release_s"] <= out["start_s"] < out["zero_g_s"],
                           f"from release_s ({out['release_s']:g} s) to before zero g ends"),
                          ("seed", out["seed"] >= 0, "0 or more")):
        if not ok:
            raise ValueError(f"{name}: [flight] {key} = {out[key]:g}: it must be {rule}")
    return out


def load(path):
    """The setup in `path` as a dict like DEFAULTS: flight is a dict ({} for none), and sequence is a full path or "".
    Raises ValueError, naming the file, for anything it doesn't understand."""
    name = os.path.basename(path)
    try:
        with open(path, "rb") as f:
            raw = tomllib.load(f)
    except tomllib.TOMLDecodeError as e:
        raise ValueError(f"{name}: {e}") from None
    setup, n = new(), N_MODULES
    setup["flight"] = read_flight(name, {}, n)  # every setup flies the parabola; its [flight] changes what it says
    for key, val in raw.items():
        if key in REMOVED or (key.startswith("ee") and key[2:].isdigit()):
            raise ValueError(f"{name}: {key!r} was removed in the flight revamp (2026-11-29): every run is a flight with the "
                             "V8.2 chain; delete it from the file")
        elif key == "flight":
            setup["flight"] = read_flight(name, val, n)
        elif key == "engines":
            if not isinstance(val, dict) or set(val) - set(ENGINE_DEFAULTS):
                raise ValueError(f"{name}: [engines] keys are {', '.join(ENGINE_DEFAULTS)}")
            setup["engines"] = {k: value(name, f"[engines] {k}", v, ENGINE_DEFAULTS[k]) for k, v in val.items()}
            if setup["engines"].get("thrust_N", 0) < 0:
                raise ValueError(f"{name}: [engines] thrust_N = {setup['engines']['thrust_N']:g}, it must be 0 or more")
        elif key == "start_pose":
            if not (isinstance(val, list) and len(val) == 2 * n and all(fits(x, 0.0) for x in val)):
                raise ValueError(f"{name}: start_pose = {val!r}: {2 * n} angles in degrees, in the sequence's column order")
            setup[key] = [float(x) for x in val]
        elif key in DEFAULTS and key not in TABLES:
            setup[key] = value(name, key, val, DEFAULTS[key])
        else:
            keys = ", ".join(k for k in DEFAULTS if k not in TABLES)
            raise ValueError(f"{name}: unknown key {key!r}. Setup keys: {keys}, and the tables [engines] and [flight]")
    for key, ok, rule in (("move_s", setup["move_s"] > 0, "more than 0"), ("hold_s", setup["hold_s"] >= 0, "0 or more"),
                          ("speed", setup["speed"] > 0, "more than 0"), ("playback", setup["playback"] > 0, "more than 0")):
        if not ok:
            raise ValueError(f"{name}: {key} = {setup[key]:g}, it must be {rule} for the sequence to play")
    if setup["sequence"]:
        setup["sequence"] = os.path.normpath(os.path.join(SEQ_DIR, os.path.expanduser(setup["sequence"])))
        if not os.path.isfile(setup["sequence"]):
            raise ValueError(f"{name}: the sequence {setup['sequence']} isn't a file (sequences are in {SEQ_DIR})")
    return setup


def about(path):
    """What the setup shows: its first line, if that's a # comment."""
    with open(path, encoding="utf-8") as f:
        line = f.readline().strip()
    return line.lstrip("#").strip() if line.startswith("#") else ""


def toml(x):
    """One TOML value. Only the kinds a setup holds; anything else is a mistake, so it raises."""
    if isinstance(x, bool):
        return "true" if x else "false"
    if isinstance(x, numbers.Integral):
        return str(int(x))
    if isinstance(x, numbers.Real):
        return repr(float(x))
    if isinstance(x, str):
        return json.dumps(x, ensure_ascii=False)
    if isinstance(x, (list, tuple)):
        return "[" + ", ".join(map(toml, x)) + "]"
    if isinstance(x, dict):
        return "{ " + ", ".join(f"{k} = {toml(v)}" for k, v in x.items()) + " }"
    raise TypeError(f"can't write {x!r} ({type(x).__name__}) to a setup file")


def save(path, setup, about=""):
    """Write `setup` (a dict like load's) as TOML, by hand because tomllib only reads: ALWAYS, then only the keys that
    differ from DEFAULTS (in [engines] and [flight] too). A sequence inside the repo is saved relative to sequences/, so the file
    works on any computer."""
    seq = setup["sequence"]
    if seq:
        seq = os.path.abspath(seq)
        if os.path.commonpath([seq, REPO]) == REPO:
            seq = os.path.relpath(seq, SEQ_DIR)
    lines = [f"# {' '.join(about.split())}"] if about.strip() else []
    lines += [f"{k} = {toml(seq if k == 'sequence' else setup[k])}" for k in DEFAULTS
              if k not in TABLES and (k in ALWAYS or setup[k] != DEFAULTS[k])]
    for table, defaults in (("engines", ENGINE_DEFAULTS), ("flight", FLIGHT_DEFAULTS)):
        changed = {k: x for k, x in setup[table].items() if x != defaults.get(k)}
        if changed:
            lines += ["", f"[{table}]"] + [f"{k} = {toml(x)}" for k, x in changed.items()]
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def summary(setup):
    """What's in a setup besides its moves, in one line: the flight and how it starts."""
    f = setup["flight"]
    parts = [(f"a {f['level_g']:g} g parabola" if f["level_g"] else "a parabola")
             + f" (pull-up {f['pullup_s']:g} s, zero g {f['zero_g_s']:g} s, pull-out {f['pullout_s']:g} s)"]
    parts.append("lying on the padding" + (" in its start pose" if setup["start_pose"] else "")
                 + f", held by m{f['hands'][0]} and m{f['hands'][1]}, let go in the middle of the bay at T+{f['release_s']:g} s")
    parts += ["air drag"] if setup["air"] else []
    parts += [f"rolled {f['roll_deg']:g} deg (pitch axes across the cabin at 90)"] if f["roll_deg"] else []
    if any(setup["spin_deg_s"]):
        parts.append("spinning " + ", ".join(f"{r:g}°/s about {a}" for a, r in zip("xyz", setup["spin_deg_s"]) if r)
                     + " from Play")
    return "; ".join(parts)


def users(sequence):
    """The setups in setups/ that play this sequence (a full path), by name."""
    names = []
    for path in sorted(glob.glob(os.path.join(SETUP_DIR, "*.toml"))):
        try:
            if load(path)["sequence"] == os.path.normpath(sequence):
                names.append(os.path.splitext(os.path.basename(path))[0])
        except ValueError:
            pass
    return names


def build_args(setup):
    """make_chain.build()'s keyword arguments for this setup."""
    return dict(air=setup["air"], flight=setup["flight"] or None, thrust_N=setup["engines"].get("thrust_N"))
