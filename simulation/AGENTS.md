# AGENTS.md: simulation

Read the root `AGENTS.md` first.

This folder is a MuJoCo model of the chain flying one parabola on the Novespace A310:
- Every run is a parabola in our bay on the plane. The chain lies on the padding through the pull-up, a crew member
  lets it go in the middle of the bay at zero g, and it lands on the padding in the pull-out.
- What differs between runs is the fold sequence it plays, the shape it starts in, and the timeline, every part of
  which is a setting.
- It's driven from the control window (`Chain Sim.command`), from setup files, or headless.
- It's used to predict what the chain will do in the flight experiments (`../experiments/`).

`GUIDE.md` is the user guide (for clicking), `README.md` the reference. This file is for agents: status, map,
contracts, decisions and open issues. History is in `LOG.md`.

## Status (2026-11-29)
- **Flight-only since the revamp** (`../docs/design/2026-11-29-flight-sim-revamp-design.md`). Everything that
  latched on (end effectors, the rod and pole climb, plates, walking), the floor and gravity options, the slip ring,
  the other presets and the old flight box are gone. They're kept on the local branch `sim/grabbing-archive`. The class
  demos are on branch `sim/demos-14cm`. Setup files that use removed keys are refused with a message saying so.
- **The chain is the V8.2 module** (`../hardware/cad/V8.2 module and engines.3dm`): eleven Ø80 mm modules at 80 mm
  pitch and a plasma engine at each end. The bottom engine is on m1's yaw servo, the top one on its own servo
  (`m12_yaw`). Masses are placeholders (`../hardware/spec.toml`).
- **The bay** is `../hardware/cad/a310 bay.3dm`: a 4 m slice of the test area with our 2 m bay, its nets, corner
  posts, padding and extra padding.
- **Internally consistent, not yet checked against the real chain.** `verify.py` passes all 11 sections. Results in
  `../experiments/findings.md` from before 2026-11-29 are for older chains (the 14 cm AX-12A or the 7 cm SCS0009).
- **Owner: Wesley.** Wesley double-clicks `Chain Sim.command` rather than using the shell, and uses the sim to answer
  the professor's physics questions (`../experiments/findings.md`).

## Setup and commands (from this folder)
```
uv venv --python 3.11 .venv && uv pip install --python .venv/bin/python -r requirements.txt   # once
.venv/bin/python verify.py                                   # all checks + renders/, ~2 min, opens no windows
.venv/bin/python verify.py 10                                # one section (or several: verify.py 9 10)
.venv/bin/python checks/same_as_before.py save DIR           # before a refactor; then: compare DIR
.venv/bin/python make_chain.py [--air] [--bay]               # writes chain.xml (--bay: in the bay, held)
.venv/bin/python play.py --seq ../sequences/fold_sequence.csv --headless                 # floating, logs/run_log.csv
.venv/bin/python play.py --setup checks/setups/1a_turn.toml --headless   # a whole parabola from a setup
.venv/bin/mjpython play.py --setup FILE                      # the viewer alone (macOS needs mjpython): built in the bay, no flight
.venv/bin/python panel.py                                    # control window + viewer (= double-click Chain Sim.command)
.venv/bin/python export_meshes.py                            # meshes/ from ../hardware/cad/V8.2 module and engines.3dm
.venv/bin/python export_bay.py                               # meshes/bay.json and meshes/bay/ from ../hardware/cad/a310 bay.3dm
.venv/bin/python inspect_3dm.py [FILE.3dm]                   # summary of a .3dm (default: the current CAD)
```
Default paths are relative to this folder, so the scripts also work when run from somewhere else.

## Folder map
| Path | What it is |
|---|---|
| **The model** (stdlib only) | |
| `make_chain.py` | `build(air, flight, thrust_N)` writes the model's XML: the chain, the engines (`make_ends`), and with a flight the bay (`make_bay`) and the hands' welds. `PRESETS["original14"]` and the chain's numbers are at the top: what people edit. Its command line writes `chain.xml`. |
| `make_ends.py` | The two plasma engines: `bottom(m1, ...)` (body `ee1` on hinge `m1_yaw`), `top(m12)`, their hulls and nozzle sites, `actuators()` (thrust `ee1_n0`, `ee12_n0`). |
| `make_bay.py` | The bay: `cabin()` (the cabin body, its collision parts from `meshes/bay.json`, its look, the crew member, a camera), the padding's and nets' contacts, `HOLD`, the crew member's poses (`LIE`, `STAND`, `crew_segments`, `elbow`, `capsule`), `CHAIN_REST_Y`, `MAT_Y` and `CLEAR`. |
| `spec.py` | Reads `../hardware/spec.toml` once (`SPEC`, `HW`, `SERVO`, `MASS`, `FLIGHT`); the folders (`SEQ_DIR`, `SETUP_DIR`); `v()`. |
| `setup_file.py` | Setup files: `load` (refuses unknown and removed keys), `read_flight` (refuses timelines that can't fly), `save` (`ALWAYS`, then only what differs from `DEFAULTS`), `about`, `summary`, `users`, `build_args`. |
| **The run** (MuJoCo) | |
| `play.py` | The command line only: headless, or the viewer. It re-exports `Session`, `Parabola`, `Commands`, `read_sequence`, `target`, `joint_servos`, `modules`, `LOG_DT`. |
| `session.py` | `Session` (state, start pose, sequence playback, spin and turn, engines, commands, log columns, readouts, summary), `Logger`, `load_model()`. |
| `flight.py` | `Parabola` (the g and the plane's pitch over time) and `Flight`, the run in the bay, which `Session` inherits: the chain on the padding, the hands, the stand-up and let-go, the crew member's pose and fade, limp in the pull-out, the landing, the flight readouts and banner. |
| `ends.py` | `Engine`, one plasma engine at run time: `throttle`, `off`, `thrust`; its nozzle glows while firing. |
| `sequence.py` | The fold-sequence format: `read_sequence`, `read_ee`, `target`, `angles_row`, `EE_COLUMN`; `LOG_DT`; how actuators line up with the CSV (`actuator`, `modules`, `joint_servos`). |
| `viewer.py` | The viewer window: `run_viewer` (the loop, keys, camera, the status line, readouts to the window), `overlay` (what it draws), `Commands` (the countdown queue), screenshots. |
| **The window** (stdlib only) | |
| `panel.py` | The Tk control window, a separate process that drives `play.py` over a localhost socket. One `section_*` method per box; `TIMINGS` lists the flight fields; `readout_text` lays out the readouts. |
| `viewer_link.py` | The window's link to the viewer: starts `play.py --setup FILE --panel PORT` under mjpython, sends commands, reads readouts. |
| `Chain Sim.command` | Finder double-click launcher for `panel.py`. A Terminal window stays open while it runs. |
| **Checks and tools** | |
| `verify.py`, `checks/` | `verify.py` runs the 11 sections in `checks/` (`model`, `physics`, `in_flight`, `engines`, `renders`, `controls`, helpers in `common`). `checks/same_as_before.py` (with `window_recorder.py`) is for refactors. |
| `export_meshes.py`, `export_bay.py`, `inspect_3dm.py` | 3dm → `meshes/` (one STL per rigid body, module frame, metres); the bay 3dm → `meshes/bay.json` (what collides) and `meshes/bay/` (its look); a 3dm's summary. |
| **Data and output** | |
| `setups/` | Setups saved from the control window (empty on `main`). `verify.py` checks each loads and builds. |
| `checks/setups/` | `1a_turn.toml`, the flight `verify.py` flies. |
| `meshes/` | `base_first.stl` (module 1), `base_mid.stl` (2–11), `arm.stl` (1–11), `engine_bottom.stl`, `engine_top.stl`; `bay.json` and `bay/*.stl`. Generated, but committed. `SOURCE.txt` and `bay/SOURCE.txt` record the CAD file and SHA-256 they came from. |
| Git-ignored | `chain.xml`; `panel_setup.toml` (**the window writes its settings, laid over the loaded setup, here every time it opens the viewer**, and starts `play.py --setup` with it); `renders/`; `logs/`; `screenshots/`; `.venv/`. |

Fold sequences live in `../sequences/` because the robot software shares them. The CAD is in `../hardware/cad/`.

**Staying on the latest hardware:** the real chain's numbers come from `../hardware/spec.toml` (`original14` *is* that
spec; don't copy them into code), and `verify.py` fails if `meshes/` or `meshes/bay/` weren't exported from the current
CAD. The meshes are visual only (the shells and hulls collide): stale ones give a wrong picture but the same physics.

## How the pieces connect
```
../hardware/cad/V8.2 module and engines.3dm --export_meshes.py--> meshes/*.stl --+
../hardware/cad/a310 bay.3dm --export_bay.py--> meshes/bay.json, meshes/bay/ ----+--make_chain.build()--> play.py
                                                                                     ^ JSON lines over 127.0.0.1
Chain Sim.command --> panel.py (Tk) -- writes panel_setup.toml, spawns `mjpython play.py --setup it --panel PORT` --+
setups/*.toml --setup_file.py--> build() args + run settings --> play.py --setup, or the window's fields (Load / Save as)
the model: spec.py --> make_ends.py, make_bay.py --> make_chain.build()  (stdlib only, so the window can import it)
the run:   sequence.py, ends.py, flight.py --> session.Session --> viewer.run_viewer, or play.py --headless
verify.py runs checks/, which build models with session.load_model() and drive session.Session headless.
```

## Working with Wesley
- **Clicking, not typing.** Wesley prefers clicking to typing commands.
- **Reopen after code changes.** After editing any of the `.py` files here, tell Wesley to close the Chain Sim window
  and double-click `Chain Sim.command` again: running processes keep the old code, and Rebuild isn't enough.
- **Done means verified:** run `verify.py` and do a real run before saying something is done.
- **Sketches:** Wesley sketches poses and layouts. Ask which view a sketch is (top, side) if it isn't marked.

## Contracts (other files rely on these; keep them through any refactor)
- **Regression suite.**
  - Run `.venv/bin/python verify.py` before and after. It must end with `ALL CHECKS PASSED`.
  - Key numbers: the centre of mass moves ≤ 0.005 mm in the random-motion test and |L| stays below 1e-7 of the summed
    body momenta; Spin 20 → 20.0 deg/s; an L fold → 31.7 deg/s; m11_pitch 90° from rest → −3.8°; the reorient loop
    turns −39.1° let go at rest, −29.7° let go spinning 0.5 deg/s (section 10's "why").
  - **Log columns:** `time, com_x/y/z, L_x/y/z, L_norm, max_torque, contacts, imu_qw/qx/qy/qz, imu_wx/wy/wz`, then
    `ee1_thrust_N, ee12_thrust_N`, then in the bay `g_x, g_y, g_z` (the g applied, in g), `bay_gap_mm` and `hold_N`
    (`Session.log_names`). Software and experiments read these, so add columns at the end rather than reordering.
  - For a pure refactor, the headless run (`play.py --seq ../sequences/fold_sequence.csv --headless --log FILE`) must
    give a byte-identical log before and after; `checks/same_as_before.py` checks that and every setup's log.
- **Names in the model** (`make_chain.build`):
  - Bodies `m{i}` and `m{i}_arm` (i = 1–11); `m1` is body id 1, with the free joint `root` (`Session` uses
    `d.xpos[1]`, `subtree_com[1]` and `qvel[:6]`).
  - The bottom engine is body `ee1`, a child of m1 on hinge `m1_yaw` (axis −Z, so + turns the m12 side +, like every
    yaw); the top engine is body `m12` on hinge `m12_yaw`; their hulls `ee1_hull`, `m12_hull`; nozzle sites
    `ee1_nozzle`, `ee12_nozzle`.
  - Joints and actuators `m{i}_yaw`, `m{i}_pitch`: 23 joint servos in the CSV's column order minus `m12_pitch`, then
    the engines' thrust `ee1_n0`, `ee12_n0` (push along −z of the nozzle). `sequence.joint_servos` counts the servos.
  - Geoms `m{i}_visual` (the viewer recolours them for keyboard selection) and `m{i}_sphere` (`verify.py` reads its
    radius). Sensors `com`, `com_vel`, `angmom` on body `m1`; `imu_quat`, `imu_gyro` on site `imu` (the spec's `[imu]`).
  - With a flight: body `cabin` after the chain (10 t, on hinge `cabin_pitch` about x), with massless collision geoms
    `bay_pad_x*`, `bay_mat_x*` (padding), `bay_floor`, `bay_net_aisle/fwd/aft`, `bay_post_fwd/aft`, `bay_wall_NN`;
    visual-only `bay_look{k}`, the crew member's capsules `crew{k}` (shins, thighs, waist, chest, then upper arm and
    forearm per hand) and `crew_head` (group 1, touch nothing); camera `cabin`. Welds `hand_m{k}` (body1 the module,
    body2 the cabin, `HAND_SOLREF`).
- **The run's API used elsewhere** (in `session.py`, `flight.py`; `play.py` re-exports it):
  - `Session(model, data, log_path, setup)`: with a setup, `reset()` (Reset pose) goes to its start pose; in the bay
    that's on the padding (`rest_on_padding`), held, the crew member lying beside it (`crew_pose(0)`, `crew_seen(1)`).
  - `Session.fly(path, move, hold, manual=False, spin=None, **timing)` (call `reset()` first; timing: any `[flight]`
    key for this flight only), `let_go()`, `fly_t` (None unless flying), `parabola` (`Parabola(f).at(t)` → phase, g in
    the cabin's frame, T, pitch; `.free` names the reduced-g phase), `released`, `release_spin`, `touch`, `gap_min`,
    `landing`, `landed_on`, `landing_T`, `dip`, `manual`, `flight_result()`, `flight_readouts()`, `banner()`;
    `hands_on(on)`, `hand_force()`, `limp(on)`, `bay_gap()`, `bay_frame()`, `bay_com()`, `lifting(T)`, `stand`.
  - Each step the session sets gravity to the pitch-turned g and the cabin hinge's angle and rate. `turned` is in the
    bay's frame about the chain's starting pitch axis (`turn_axis`), `turned_space` the same in space; `inertia()` sums
    the chain only. `engine(name, throttle)`, `engines_off()`; `Session.engines` maps `ee1`, `ee12` to `Engine`.
  - `Session.mid` is m6 (`turned` tracks its heading), `Session.nj` the joint-servo count (sequences write
    `ctrl[:nj]`), `Session.summary()` the headless run's last line.
- **The hands:** each weld's anchor is the held module's centre in the cabin's frame and its relpose position is 0, so
  it holds at the module (a point 1.1 m away let a small turn show as a 3 mm shift). `lifting` moves the anchors.
- **Window ↔ viewer protocol:**
  - The window is the socket server, on a port the OS picks. It passes `--panel PORT --log ""` to `play.py`.
  - Commands are JSON lines `{"cmd": ...}`: play {file, move, hold}, pause, resume, restart, stop, speed {value},
    playback {value}, physics {run}, reset, log {on}, screenshot, countdown {s}, fly {file, move, hold, manual, spin,
    and any `[flight]` timing}, release, engine {end, throttle}, camera {cabin}, quit. Play and Restart send reset,
    speed, playback, countdown, fly; during a flight started by hand, Play sends speed, playback, play.
    `viewer.Commands` holds what's sent after a countdown, and the viewer holds the physics, until it ends; pause,
    stop, reset or quit during it call the take off.
  - Readouts are JSON lines of display strings, 5 times a second. The window shows them (`readout_text`) and reads
    `info["physics"]` and `"by hand"`. With the window connected the viewer draws only the status line
    (`viewer.overlay`).
- **Keep `make_chain.py`, `setup_file.py` and `panel.py` stdlib-only**, and what they import: `make_ends.py`,
  `make_bay.py`, `spec.py`, `viewer_link.py`. `verify.py` section 11 checks it.
- **Setup files:** keys are `setup_file.DEFAULTS` plus tables `[engines]` (`ENGINE_DEFAULTS`) and `[flight]`
  (`FLIGHT_DEFAULTS`). A relative `sequence` is relative to `../sequences/`. New keys go in `DEFAULTS` (and
  `build_args` if `build()` needs them); `load` refuses anything else, and `REMOVED`/`REMOVED_FLIGHT` name the keys
  the revamp removed. The window keeps the loaded setup and lays its fields over it, so keys without a field survive
  Save as. `save` writes only `ALWAYS` and non-default keys.
  - **A sequence is only the moves.** Its first `#` line says what it does (the window shows it; `verify.py` checks it).
- **Paths:** everything resolves from the script folder (`HERE`); sequences from `../sequences/`; the exporters read
  `../hardware/cad/`; `spec.py` reads `../hardware/spec.toml` when imported. `Chain Sim.command` expects `panel.py` and
  `.venv/` next to it.
- **Coupled physics settings; change them together.**
  - The RK4 timestep, `armature`, `kv` and the masses: see "Physics choices" in `README.md` for the stability rule.
  - `SERVO_LAG` (5 ms) and `LOG_DT` (10 ms target updates).
  - `HAND_SOLREF` (0.002): MuJoCo scales a weld's stiffness by what it holds, so a softer one lets the chain sag
    90 mm at 1.8 g.
  - `mj_forward` after `mj_step`, before reading sensors.
- **`GUIDE.md` is the user guide, `README.md` the reference.** Keep GUIDE's steps and README's commands and tables in
  sync with the code, and check a GUIDE step in the real window before changing it.

## Open issues / next steps
1. **Placeholder parameters** (`../hardware/AGENTS.md` lists what to measure): the V8.2 module's and engines' masses,
   the engines' thrust, the IMU module. In `make_chain.py`: `armature`, `kv`, `GEAR_FRICTION` are tuned;
   `ROLLING_RESISTANCE = 0.03` is tuned for settling; `KP_SATURATE = 10°`.
2. **The servo model is tuned, not identified.** `kv` makes joints lag their targets; net turns barely depend on it,
   joint timing and peak torque do. Fix: bench step-response and speed-under-load tests, then fit them.
3. **The bay's position is a placeholder** (x 3–5 m in the test area) and its nets are springs, not cloth.
4. **The crew member is a picture, not a person.** Their hands are two stiff welds that move the chain along a smooth
   path to the middle; real hands shake, and a real release isn't clean. Not modelled yet: prediction ranges over
   release errors, the plane's measured attitude and acceleration record, its roll and yaw.
5. **`turned` and `spin` are about one axis** (the chain's starting pitch axis, in the bay's frame). For 3D, use
   `IMU turn` and the `imu_*` log columns.
6. **Rotor momentum isn't modelled.** `armature` adds the motors' inertia but not their spin momentum.
7. **Key-reset report (unresolved, 2026-10-17):** Fn + Left/Right "reset everything" in the viewer. Hypothesis: Space
   (our physics pause) also pauses MuJoCo's viewer, whose Left/Right then step through its history.
8. **Window placement.** The control window is always on top and covers part of the viewer's left panel.

## Physics choices and interface details
In `README.md`, at the end: why the servo model, masses, integrator, bay contacts, parabola and hands are built as they
are (read before changing any of them), and how `spin`, the readouts, timing, screenshots and keys work.

## Gotchas for agents
- **macOS viewer:** it needs `mjpython`. Tk can't run inside mjpython because both need the main thread; that's why
  the window is a separate process.
- **Don't touch other people's windows.** Check `ps` for `panel.py|play.py` first, and launch your own instance to test.
- **Screenshots (macOS):** the computer-use tools can capture the mjpython viewer (`org.mujoco.mjpython`) in the
  background; `screencapture` from the shell can't. Offscreen renders (`mujoco.Renderer`) need no permission.
- **Model changes at run time reach the viewer:** the crew member's pose and fade change `geom_pos/quat/size/rgba`, the
  nozzles `site_rgba`, the hands `eq_data`.
- **Scripted GUI tests can press real buttons:** find the `ttk.Button` by its text, call `.invoke()`, and run with
  `python -u`.
- **Clean up after experiments:** delete `MUJOCO_LOG.TXT` (written when a run goes unstable) and `__pycache__/`.

## Verification
`verify.py` has 11 sections, from compiling against the current CAD to a whole parabola in the bay and the setup files.
The sections are in `checks/`, one file per subject; `verify.py` runs them in order, and `verify.py 10` (or
`verify.py 9 10`) runs just those. Its flight (10) reads `checks/setups/1a_turn.toml`. Its docstring says what each
section checks, and the key numbers are under Contracts.
