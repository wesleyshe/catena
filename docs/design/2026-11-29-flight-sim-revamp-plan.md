# Flight-Sim Revamp Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or
> superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** turn `simulation/` into a flight-only sim. Every run is one A310 parabola in our bay. The chain is 11 V8.2
modules with a plasma engine at each end. A crew member holds it in the middle of the bay and lets go at zero g. It
plays Wesley's sequence, goes limp in the pull-out and lands on the padding. Everything that grabs things is moved to a
branch.

**Architecture:**
- Same pipeline as today:
  - CAD → `export_*.py` (rhino3dm) → committed files in `simulation/meshes/`;
  - `make_*.py` (stdlib) → MJCF;
  - `session.Session` (+ `flight.py`) drives the run;
  - `panel.py` drives the viewer over the socket.
- The flight box and strings are replaced by the bay and two hand welds. The end-effector system shrinks to the two
  engines. The setup format, the window and `verify.py` shrink to match.

**Tech Stack:** Python 3.11, MuJoCo (RK4), rhino3dm + trimesh (export only), Tk (window), tomllib.

**Spec:** `docs/design/2026-11-29-flight-sim-revamp-design.md` (approved by Wesley 2026-11-29). Read it first; this
plan argues from it.

## Global Constraints
- **Numbers live in `hardware/spec.toml`.** Code reads them through `simulation/spec.py`; never copy them into code.
- **Stdlib only:** `make_chain.py`, `setup_file.py`, `panel.py` and everything they import (`make_ends.py`,
  `make_bay.py`, `spec.py`, `viewer_link.py`). `checks/controls.py` already tests this.
- **CAD files:** never modify a `.3dm` in `hardware/cad/`. New designs go in as new files, and old ones move to
  `cad/archive/` with a date prefix.
- **Fold sequences keep exactly 24 joint columns** (`m1_yaw, m1_pitch, …, m12_yaw, m12_pitch`). The only optional
  columns left are `ee1_n0` and `ee12_n0` (engine throttle 0–1).
- **Names in the model:**
  - `m1`…`m11`: modules; `m{i}_arm`: their arms;
  - `m12`: the top engine; `ee1`: the bottom engine;
  - joints and actuators `m{i}_yaw` / `m{i}_pitch`;
  - `m1` stays body id 1, with the free joint;
  - the cabin's body is `cabin`, on hinge `cabin_pitch`.
- **Log columns:** `time, com_x/y/z, L_x/y/z, L_norm, max_torque, contacts, imu_qw/qx/qy/qz, imu_wx/wy/wz` stay first
  and in order.
- **Physics:**
  - integrator RK4;
  - `mj_forward` after `mj_step`, before reading sensors;
  - the timestep rule in the simulation README ("Physics choices") is re-checked once the masses change.
- **Done:** `simulation/.venv/bin/python verify.py` ends with `ALL CHECKS PASSED` after every task. Commit after each
  task on branch `sim/flight-revamp`.
- **Padding contact:** damping ratio 0.6 (bounce ratio e ≈ 0.25). Nets: `net_contact(net_sag_mm)`, as today.
- **Hold:** the hands hold m3 and m9. The hold is centred in the bay along and across, 1.1 m above the extra padding,
  with the chain lying along the cabin. Release defaults to 0 s after zero g begins, the sequence to 0.5 s.

## Review Focus
1. **A timeline that can't happen** (pull-up shorter than its two ramps, zero g of 0 s, a negative release time):
   `setup_file.load` refuses it and names the key. Test in Task 7.
2. **An old setup file** (`[ee1] type = "anchor"`, `[rod]`, `box_m`, `strings`, `preset`): refused with a message
   saying the key was removed in the flight revamp. Test in Task 7.
3. **A start shape that's tightly folded:** held for 2 s at 1.8 g with no NaN and no MuJoCo warning. Test in Task 5.
4. **A sequence still playing when the pull-out begins:** limp overrides it (joint-servo forces 0 from then on).
   Test in Task 5.
5. **A fast hit** (3 m/s into each net, into the padding and into a wall panel): no tunnelling; the chain stays on the
   cabin side of every bay part. Test in Task 4.

---

### Task 1: Branches, and the V8.2 chain from the new CAD

**Files:**
- Create: `hardware/cad/V8.2 module and engines.3dm` (a byte-for-byte copy of
  `/Users/wesleys/Downloads/CATENA_PLASMA ENGINE_Module.3dm`)
- Move: `hardware/cad/7cm module.3dm` → `hardware/cad/archive/2026-11-29 7cm module.3dm` (`git mv`)
- Modify:
  - `hardware/spec.toml` (`[chain]`, `[joints]`, `[mass]`, new `[engine]`)
  - `simulation/export_meshes.py` (`SRC`, layers, `centre()`, `part_of()`, the engine meshes)
  - `simulation/make_chain.py:74-75` (`CORE_BOX`, `ARM_BOX`)
- Regenerate: `simulation/meshes/*.stl`, `SOURCE.txt`
- Test: `simulation/checks/model.py` (sections 1, 2)

**Interfaces:**
- Produces:
  - `meshes/base_first.stl`, `base_mid.stl`, `arm.stl` (module frame, m);
  - `meshes/engine_bottom.stl`, in m1's module frame (origin at m1's centre). It spans 31.6–161.2 mm out along −z.
  - `meshes/engine_top.stl`, in the frame of m12's place (origin 80 mm along +z from m11's centre, axes as m11's
    module frame). It spans −38.1 to +80.9 mm along z.
  - `base_last.stl` is still made until Task 3, which turns m12 into the engine; Task 3 stops making it.
  - Spec keys:
    - `[chain] pitch_mm = 80`, `shell_diameter_mm = 80`, `modules = 12` (m1–m11, m12 the top engine);
    - `[joints] pitch_range_deg` (measured);
    - `[mass] engine_bottom_g = 150`, `engine_top_g = 160` (placeholders), `end_g` removed;
    - `[engine] thrust_N = 0.005` (placeholder).

- [ ] **Step 1: Make the two branches.**
  - `git branch sim/grabbing-archive main`: everything removed later lives here. Don't push without Wesley's OK.
  - `git switch -c sim/flight-revamp hw/a310-bay`: it needs the bay model.
  - Commit the design and this plan.
- [ ] **Step 2: Baseline.** `cd simulation && .venv/bin/python verify.py > /tmp/verify_before.txt`. Expected:
  `ALL CHECKS PASSED`. Keep the file: Task 8's log compares key numbers against it.
- [ ] **Step 3: Copy and archive the CAD.** Copy the Downloads file to `hardware/cad/V8.2 module and engines.3dm`
  unchanged (compare `shasum -a 256` of both). `git mv` the 7 cm file into `archive/`.
- [ ] **Step 4: Update the failing test first.** In `checks/model.py::check_axes`, change the arm-mesh expectation to
  the hub top at +48.3 mm (it was +38.3). Run `verify.py 1 2`. Expected: section 1 FAILs ("meshes/ came from 7cm
  module.3dm"), and the arm check FAILs.
- [ ] **Step 5: Point `export_meshes.py` at the new file.**
  - `SRC = …/"V8.2 module and engines.3dm"`.
  - **The centre:** `centre()` uses the common centre of the `V8.2::guide` arcs. All six share it; assert they agree
    to 0.01 mm.
  - **Layers:**
    - **base:** `V8.2::shell` (only the copy whose mesh centre is within 1 mm of the centre), `V8.2::servos`,
      `V8.2::databoard`, and the `V8.2::3D print` piece whose mesh bounds are z −22.9…+3.05 mm from the centre (the
      servo bracket);
    - **arm:** the other `V8.2::3D print` pieces and `V8.2::screws`;
    - **pitch_servo:** unchanged (`PITCH_SERVO_Z`);
    - skip `V8.2::guide` and `dummy (outdated)`.
  - **Engines:** the parts on `PLA`, `Copper`, `Aluminum` and `Core::Lateral Attachments` whose mesh centre is below
    the module centre form the bottom engine; the rest form the top engine.
    - In the file, the bottom engine's module centre is at z 161.17 and the top engine's at 321.17. Subtract
      (0, −2.21, 161.17) and (0, −2.21, 321.17 + 80), respectively.
    - Decimate each to `MAX_TRIS` and write `engine_bottom.stl` and `engine_top.stl`.
  - Run `.venv/bin/python export_meshes.py`. Expected: the bounds it prints match the Interfaces block to ±0.5 mm.
- [ ] **Step 6: Measure the pitch range** as for the 7 cm module: the first angle where the C-handle stem meets the end
  of the shell slot, and where shells two modules apart touch. Use the smaller, rounded down to 1°. Write it to
  `[joints] pitch_range_deg` with a comment saying how it was measured, and add it to `hardware/AGENTS.md`
  "Measurements".
- [ ] **Step 7: Update the spec.** Edit the keys in the Interfaces block, each with a comment giving the source
  (CAD 2026-11-29, or "placeholder until weighed").
- [ ] **Step 8: Mass boxes.** Set `CORE_BOX` from the bounds of the base parts without the shell, and `ARM_BOX` from
  the arm parts, both in metres in the module frame. Note the source in the comment.
- [ ] **Step 9: Run `verify.py`.** Expected:
  - sections 1–2 PASS;
  - any check whose expected key number depends on the module's size or mass (spin, the L-fold spin-up, the m11 step,
    the IMU, the flight turn) fails. For each, re-measure and update the expected value only, never the tolerance.
    Write old → new in `/tmp/rebaseline.txt` for Task 8. Then `verify.py` ends with ALL CHECKS PASSED.
  - If any section fails on stability (a MuJoCo warning, NaN), re-check the timestep rule and lower `timestep` in
    `PRESETS["original14"]` until it passes.
- [ ] **Step 10: Commit** `hardware/` and `simulation/meshes/`, `export_meshes.py`, `make_chain.py` and
  `checks/model.py`. Message: "V8.2 module from the plasma-engine CAD: meshes, spec, mass boxes".

### Task 2: Remove the grabbing features

**Files:**
- Delete:
  - `simulation/stall_sweep.py`, `pole_climb_design.py`, `power_check.py`;
  - `sequences/pole_climb.csv`, `inchworm_walk.csv`, `stand_out.csv`;
  - `simulation/checks/setups/4a_walk.toml`.
- Modify:
  - `make_chain.py`: `build()` loses `preset`, `n`, `slip_ring`, `gravity`, `ee1`, `ee_n`, `rod`; `PRESETS` keeps
    only `original14`; `PLATE`, `DECK_T`, `ROD_MM`, `SLIP_RING_TARGETS`, the world floor, the plate and the rod go.
  - `make_ends.py`, `ends.py`: every end effector goes, the old thruster included (Task 3 rewrites both files for
    the engines). Until then no ee1 is fitted, so `m1_yaw` has no actuator (22 actuators).
  - `session.py`: `place()` loses the attach and wrap branches; `wrap`, `grip`, `coil_axis` go.
  - `sequence.py`: `EE_COLUMN` → `r"(ee1|ee12)_(n0)$"`.
  - `setup_file.py`: the removed keys go (see Interfaces).
  - `checks/`: delete `check_end_effectors`, `check_anchors`, `check_suction`, `check_thrusters`, `check_pole_climb`
    and `check_gravity` (`checks/end_effectors.py` goes; Task 3 adds `checks/engines.py`).
  - `verify.py`: the `SECTIONS` list.
  - `checks/common.py`: `load(**opts)`.
- Test: `simulation/checks/controls.py` (setup files), `verify.py`

**Interfaces:**
- Produces:
  - `make_chain.build(air: bool = False, flight: dict | None = None) -> str`. `flight=None` is the plain zero-g float
    (no floor, gravity 0) used by checks and headless `play.py --seq`. Keep the 12-module chain for now.
  - `setup_file.DEFAULTS` keys: `sequence, move_s, hold_s, speed, playback, spin_deg_s, air, flight`.
  - `setup_file.build_args(setup) -> {"air": …, "flight": …}`.
  - `checks.common.load(**build_args) -> (model, data)`.
  - **Refusals:** `setup_file.load` refuses `preset, modules, slip_ring, gravity_m_s2, [ee1], [ee12], [rod]` with
    "`<key>` was removed in the flight revamp (2026-11-29): every run is a flight with the V8.2 chain".

- [ ] **Step 1: The failing test.** In `checks/controls.py::check_setup_files`, replace the refusals of removed
  features with: a setup containing `preset = "feetech85"` and one containing `[rod]` are each refused, and the
  message contains "removed in the flight revamp". Run `verify.py 16`. Expected: FAIL.
- [ ] **Step 2: Remove code and files** as listed in Files. `play.py`'s command line loses `--preset`, `-n`,
  `--slip-ring`, `--gravity`. Keep `--air`, `--seq`, `--setup`, `--headless`, `--speed`, `--spin`, `--log`, `--panel`.
- [ ] **Step 3: Renumber `SECTIONS`** to 10: compile, axes, momentum, contacts, spin, flight options, renders,
  countdown, flight parabola, setup files. Task 3 inserts engines as section 8, making 11. Update `verify.py`'s
  docstring.
- [ ] **Step 4: Renders.** In `checks/renders.py`, drop `gravity_drop.png`.
- [ ] **Step 5: Run `verify.py`.** Expected: ALL CHECKS PASSED. The flight box still flies `1a_turn` (now without
  `preset`).
- [ ] **Step 6: Commit.** Message: "Remove anchors, suction cups, the rod and pole, presets, slip ring and the 1 g
  floor (kept on sim/grabbing-archive)".

### Task 3: The plasma engines

**Files:**
- Modify:
  - `make_ends.py`: becomes the engines only;
  - `make_chain.py`: m12 is the top engine; ee1 is always fitted;
  - `ends.py`: `End` → `Engine`;
  - `session.py`: `ends` → `engines`; the log columns;
  - `sequence.py`: `read_ee` reads only `ee1_n0` / `ee12_n0`;
  - `setup_file.py`: new `[engines]` table.
- Test: `simulation/checks/end_effectors.py` → rename to `checks/engines.py`, with `check_engines()`.

**Interfaces:**
- Consumes: `engine_bottom.stl`, `engine_top.stl` and the spec keys from Task 1.
- Produces:
  - **Bottom engine:** body `ee1`, child of `m1` at m1's centre, on hinge `m1_yaw` (axis 0 0 −1, range ±yaw), mesh
    `engine_bottom`, mass `engine_bottom_g`.
    - Collision box `ee1_hull`: half-size (0.0397, 0.0397, 0.0648), centred 0.0964 m out along m1's −z.
    - Site `ee1_nozzle` at the flat end (161.2 mm out), z pointing along the chain.
  - **Top engine:** body `m12` in `m11_arm` at (0, 0, pitch), on hinge `m12_yaw`, mesh `engine_top`, mass
    `engine_top_g`.
    - Collision box `m12_hull`: half-size (0.0397, 0.0397, 0.0595), centred +0.0214 m.
    - Site `ee12_nozzle` at +0.0809, z pointing back along the chain.
  - **Actuators,** after the 23 joint servos: `ee1_n0`, `ee12_n0` (`general`, `gear` along the site's z, ctrl 0–1,
    force = ctrl × `thrust_N`).
  - **`Engine(model, data, name)`:** `.throttle(x: float)`, `.thrust() -> float` (N), `.off()`; the nozzle site glows
    while firing (today's `NOZZLE_RGBA`).
  - **`Session.engines`:** `{"ee1": Engine, "ee12": Engine}`; `Session.engine(name, throttle)`.
  - **Log:** after the standard columns, `ee1_thrust_N, ee12_thrust_N`.
  - **Setup:** `[engines] thrust_N` (default from the spec).
  - **Counts:** 24 joints (free + 23 hinges), 25 actuators (no cabin).

- [ ] **Step 1: The failing test,** `check_engines()` in `checks/engines.py`:
  - the model has bodies `ee1` and `m12` with geoms `ee1_hull` and `m12_hull`;
  - `m.nu == 25`, `m.njnt == 24`;
  - m1–m11 bodies are unchanged from Task 1's model (same masses);
  - turning `m1_yaw` +30° turns `ee1` −30° about m1's z (the m12 side turns +);
  - zero-g random motion with the engines on: the COM moves ≤ 0.005 mm and |L| < 1e-7 of the summed body momenta, as
    in section 3;
  - `ee1_n0` at throttle 1 for 2 s from rest: the chain's COM speed = 2·`thrust_N`/total mass (±1 %);
  - both engines at 1 together: the forces cancel (COM speed < 1e-6 m/s), and the chain spins about no axis by more
    than 0.01 deg/s.

  Run `verify.py 8`. Expected: FAIL (no `ee1_hull`).
- [ ] **Step 2: Build the engines** in `make_chain.build` and `make_ends.py` per the Interfaces block. Remove the
  old five-nozzle thruster and the `EE_TYPES` machinery.
- [ ] **Step 3: `Session` and `ends.py`:**
  - `Session.shells` becomes the collision geoms of chain bodies (names ending `_sphere` or `_hull`);
  - `place()` writes the start pose for the 23 joint servos only;
  - the engines stop on reset, stop and pause.
- [ ] **Step 4:** Run `verify.py`. Expected: ALL CHECKS PASSED, with section 8 = engines. Section 1's count check
  reads 13 bodies in the chain, 23 hinges, 25 actuators.
- [ ] **Step 5: Commit.** Message: "Plasma engines at both ends: bottom on m1_yaw, top on its own servo (m12_yaw)".

### Task 4: The bay in the model

**Files:**
- Create:
  - `simulation/export_bay.py` (rhino3dm, trimesh);
  - `simulation/make_bay.py` (stdlib);
  - `simulation/meshes/bay.json`, `meshes/bay/*.stl`, `meshes/bay/SOURCE.txt` (generated, committed).
- Delete: `simulation/make_box.py`
- Modify: `make_chain.py` (`flight` → the bay), `session.py` (`box` → `bay`), `flight.py` (`box_gap` → `bay_gap`)
- Test: `simulation/checks/in_flight.py::check_flight` (section 6), `checks/model.py::check_compile`

**Interfaces:**
- **`bay.json`:** `{"source": [file, sha256], "hold": [x, y, z], "geoms": [...]}`.
  - Each geom is `{"name", "kind": "padding"|"floor"|"net"|"post"|"wall", "type": "box"|"cylinder", "pos", "quat",
    "size"}`.
  - Positions are in the cabin frame, in metres: x across (= bay y), y forward (= −bay x), z up (= bay z). The origin
    is the bay's centre: x 4.0 m and y 1.5335 m in the bay model, z at the extra padding's top (bay z 0.066 m).
  - `"hold"` is (0, 0, 1.1).
- **Visual meshes:** `meshes/bay/<layer>.stl`, one per layer, same frame.
- **`make_bay.cabin(rolling: float) -> ET.Element`:** the body `cabin` (10 t, hinge `cabin_pitch` about x, pivot at
  the origin) holding:
  - collision geoms `bay_<name>`, with contacts by kind:
    - padding: `solref = -k, -2·0.6·√k`, k so one module sinks 5 mm at 1 g, `solimp 0.9 0.95 0.001`;
    - net: `make_box.net_contact` (move it into `make_bay.py`);
    - floor, post, wall: default;
  - visual geoms (group 1) from the STLs;
  - the crew member (Task 5);
  - camera `cabin`.
- **`make_chain.build(air, flight)`:** with `flight`, the chain's m1 is placed so the midpoint of the m3 and m9
  centres sits at `hold`, chain axis along cabin y.
- **`Session.bay`:** the collision geom ids. `Session.bay_gap() -> (metres, geom name)`.
- **Log:** the flight columns become `g_x, g_y, g_z, bay_gap_mm, hold_N` (`hold_N` added in Task 5; write 0 until
  then).

- [ ] **Step 1: The failing tests:**
  - **section 1:** `meshes/bay/SOURCE.txt` matches `hardware/cad/a310 bay.3dm`'s sha256;
  - **section 6:**
    - the bay compiles;
    - nothing touches at the start;
    - with 0.01 g down and no hold, the chain reaches the extra padding at √(2·fall/0.0981) s (±0.2 s);
    - **Review Focus 5:** a lone shell fired at 3 m/s straight into each `bay_net*`, the padding and the nearest
      wall panel never gets past the part's far face (largest overshoot printed).

  Run `verify.py 1 6`. Expected: FAIL.
- [ ] **Step 2: `export_bay.py`:**
  - read `hardware/cad/a310 bay.3dm` and convert frames as above;
  - **padding, floor, posts:** from each object's render-mesh bounds (they're axis-aligned boxes, the posts
    cylinders);
  - **nets:** a 150 mm box on the far side of each net's plane, spanning its outline's bounds;
  - **wall:** for each planar Brep face of the `Walls`/`Ceiling` pieces whose normal is within 6° of perpendicular to
    bay x and whose outward normal points toward (bay y 1.0, z 1.0 m), a box 30 mm thick, behind the face, over the
    face's rectangle;
  - skip the `Tracks` layer and curves (tracks are visual only);
  - write `bay.json`, the STLs and `SOURCE.txt`.
- [ ] **Step 3: `make_bay.py`** per the Interfaces block. Move `net_contact` in from `make_box.py`, then delete
  `make_box.py`.
- [ ] **Step 4: Section 10 for now.** Until Task 5 adds the hold, section 10 checks only that `1a_turn` flies the
  whole parabola in the bay (the chain floating from the start) and lands, and prints "hold and release: Task 5".
  Run `verify.py`. Expected: ALL CHECKS PASSED.
- [ ] **Step 5: Commit.** Message: "The bay replaces the flight box: exported from a310 bay.3dm".

### Task 5: The run: hold, let go, limp; every timing a setting

**Files:**
- Modify:
  - `flight.py`: `Parabola`, `FlightBox` → `Flight`;
  - `session.py`;
  - `make_bay.py`: the crew member;
  - `make_chain.py`: the hand welds;
  - `setup_file.py`: `[flight]` keys;
  - `hardware/spec.toml`: `[flight]` defaults.
- Recreate: `simulation/checks/setups/1a_turn.toml` (the bay version, `reorient_loop.csv`)
- Test: `simulation/checks/in_flight.py::check_flight_parabola` (section 10)

**Interfaces:**
- **Spec `[flight]`:**
  - adds `level_s = 3`, `ramp_up_s = 3`, `ramp_down_s = 4`, `pullout_s = 23`, `padding_damping = 0.6`,
    `padding_sink_mm = 5`;
  - renames `parabola_s` → `zero_g_s` and `hypergravity_s` → `pullup_s`; `hypergravity_g` stays;
  - removes `box_mm` and `net_height_mm`.
- **Setup `[flight]`** (always present; a setup without it flies the defaults): `level_s, ramp_up_s, ramp_down_s,
  pullup_s, zero_g_s, pullout_s, hyper_g, pitch_deg, level_g, jitter, seed, release_s (0.0), start_s (0.5),
  hands ([3, 9])`, plus top-level `start_pose` (24 floats; absent → the sequence's first row; no sequence → zeros).
- **`Parabola(f: dict)`:**
  - knots from `f`'s durations;
  - `.t0` = zero g begins, `.end`, `.free`, `.at(t) -> (phase, g, T, pitch)`, `.pitch(t)`;
  - jitter amplitudes stay `FLIGHT["jitter_g"]`;
  - the pull-up and pull-out last `pullup_s` and `pullout_s`, ramps included.
- **Welds:** `hand_m3`, `hand_m9` (equality weld, body1 `m{k}`, body2 `cabin`; one per module in `hands`).
  - **`Session.hands(on: bool)`:** with `on`, writes each weld's current relative pose into `eq_data` and activates
    it; with `off`, deactivates them. Not `hold`: `Session.hold` is already the sequence's hold time.
  - **`Session.hand_force() -> float`:** N, the larger weld force.
- **`Session.limp(on: bool)`:** with `on`, zeroes `actuator_gainprm[:,0]` and `actuator_biasprm[:,1:3]` for the 23
  joint servos; with `off`, restores them. Reset restores them.
- **`Session.fly(path="", move=3.0, hold=1.0, manual=False)`:** everything else comes from the setup's `[flight]`.
  - At `T >= release_s`: `let_go()` (`hands(False)`, plus `spin_deg_s`).
  - At `T >= start_s`: the sequence starts.
  - When the phase becomes `"pull-out"`: `limp(True)`.
- **`Session.flight_result()`:** "let go at T+…, nearest the bay … mm, first touched … at T+…; landed on the padding
  (or net) at … m/s".
- **Crew member:** visual capsules on `cabin` (alpha 0.15, group 1), standing on the extra padding beside the chain
  on its aisle side, with hands at the straight chain's m3 and m9.

- [ ] **Step 1: The failing tests,** in `check_flight_parabola` with the new `1a_turn` and `pullup_s = pullout_s = 7`:
  - **held:** within 5 mm of its place in the cabin through 1 g and 1.8 g as the plane pitches; `hand_force()` > 0.1 N
    at 1.8 g;
  - **let go:** at T+0.0 (no jitter), it leaves turning with the plane (release spin within 0.3 deg/s of the plane's
    rate); 2 s later it moves < 1 mm/s off the cabin's carried velocity;
  - **limp in the pull-out:** every joint servo's `actuator_force` is 0 from the pull-out's start to the end;
  - **lands:** `landing` is not None, and the lowest shell never goes below the padding's top by more than its sink
    plus 10 mm;
  - **settings:** with `zero_g_s = 10`, the zero-g phase lasts 10.0 s (`knots`), and the chain lands about 12 s
    earlier than with 22;
  - **Review Focus 4:** with a sequence longer than zero g, limp still starts at the pull-out;
  - **Review Focus 3:** `start_pose` folded (every pitch ±110°, alternating), held 2 s at 1.8 g: no NaN, no MuJoCo
    warning;
  - **Mars:** the Mars parabola check, ported.

  Run `verify.py 10`. Expected: FAIL.
- [ ] **Step 2:** Implement per the Interfaces block. Remove the strings, `on_net`, `tension()` and `box_*`. Keep
  `turned`, `turned_space`, `imu_turn` and `inertia()`.
- [ ] **Step 3:** Update `checks/setups/1a_turn.toml` and `setups/README.md` to the new keys.
- [ ] **Step 4:** Run `verify.py`. Expected: ALL CHECKS PASSED.
- [ ] **Step 5: Headless run:** `.venv/bin/python play.py --setup checks/setups/1a_turn.toml --headless`. Expected:
  the last line says it was let go at T+0.0, landed on the padding, with the turn. Then
  `--log /tmp/bay.csv`: the header ends with `ee1_thrust_N, ee12_thrust_N, g_x, g_y, g_z, bay_gap_mm, hold_N`.
- [ ] **Step 6: Commit.** Message: "Every run is a parabola in the bay: held mid-bay, let go at zero g, limp in the
  pull-out; every timing a setting".

### Task 6: The control window, flight-only

**Files:**
- Modify:
  - `simulation/panel.py`;
  - `viewer.py` (commands, keys);
  - `session.py::command`;
  - `viewer_link.py` (the fly arguments);
  - `checks/window_recorder.py` and `checks/same_as_before.py` (new buttons and build args).
- Test: `simulation/checks/controls.py` (sections 9, 11)

**Interfaces:**
- **Sections, top to bottom:**
  - **Setup:** picker, Load, Save as;
  - **Sequence:** picker, Browse, start shape (`first row` / `straight` / `from setup`), move, hold, speed, playback,
    countdown;
  - **Flight:** one spinbox per `[flight]` timing key in Task 5, `jitter` and `seed`, `level_g` (0 / Moon 0.16 /
    Mars 0.38 / custom), spin at release (x, y, z), Play, "Let go now", "camera turns with the plane";
  - **Engines:** throttle per engine (0–1), Fire / Off per engine;
  - **Record:** log, screenshot, open folder;
  - **Readouts.**
- **Protocol:**
  - adds `engine {end, throttle}`; `fly` carries the timings;
  - removes `grip`, `nozzle`, `gravity`, `straighten`, `spin`.
  - Everything else is unchanged: play, pause, resume, restart, stop, speed, playback, reset, log, screenshot,
    physics, countdown, fly, release, camera, quit.
- **Gone from the window:** preset, modules, slip ring, rod, end-effector types and their settings, the gravity box,
  Straighten, the spin buttons, box size, strings, "starts on the net".

- [ ] **Step 1: The failing tests:**
  - in `check_setup_files`: Save as then Load round-trips every `[flight]` key and `start_pose`;
  - a scripted window run (`window_recorder`) finds no button named Straighten, Rod or Slip ring;
  - changing the Zero g s field to 10 and pressing Play sends `fly` with `zero_g_s = 10`;
  - the countdown check (section 9) still passes.

  Run `verify.py 9 11`. Expected: FAIL.
- [ ] **Step 2:** Implement the sections and the protocol. Fields lay over the loaded setup and are saved through
  `setup_file.save` as today.
- [ ] **Step 3:** Run `verify.py`. Expected: ALL CHECKS PASSED. Run `checks/same_as_before.py snapshot /tmp/after
  --quick` and check it runs to the end.
- [ ] **Step 4: Commit.** Message: "Control window: flight-only sections; every timing a field".

### Task 7: Setup files refuse what can't fly

**Files:**
- Modify: `simulation/setup_file.py` (`read_flight`, `load`)
- Test: `simulation/checks/controls.py::check_setup_files` (section 11)

**Interfaces:**
- Consumes: Task 5's `[flight]` keys.
- Produces: `load` raises `ValueError` naming the file and the key in each case below.

- [ ] **Step 1: The failing test.** Each of these is refused with the key in the message:
  - `pullup_s = 5` (shorter than `ramp_up_s + ramp_down_s` = 7);
  - `zero_g_s = 0`;
  - `release_s = -1`;
  - `start_s` earlier than `release_s`;
  - `hands = [3, 3]`;
  - `hands = [0, 9]`;
  - `start_pose` with 23 numbers;
  - `level_g = 1.5`;
  - **Review Focus 2:** each removed key (`preset`, `[ee1]`, `[rod]`, `box_m`, `strings`, `on_net`) with "removed
    in the flight revamp".

  Run `verify.py 11`. Expected: FAIL on the first that isn't yet refused.
- [ ] **Step 2:** Add the rules to `read_flight` and `load`.
- [ ] **Step 3:** Run `verify.py`. Expected: ALL CHECKS PASSED.
- [ ] **Step 4: Commit.** Message: "Setup files refuse timelines that can't fly and keys removed in the revamp".

### Task 8: Docs, records, and the real window

**Files:**
- Modify:
  - `simulation/AGENTS.md` (status, map, contracts, open issues 9–10, verification), `README.md`, `GUIDE.md`;
  - `sequences/README.md` (format, tables);
  - root `AGENTS.md` (shared facts: V8.2 Ø80 mm and 80 mm apart, the engines as the ends, 23 joints);
  - `hardware/AGENTS.md` (Status, Files, Reading the CAD, Measurements, Kinematics);
  - `experiments/README.md` ("What the sim does now");
  - `experiments/findings.md`: mark results from the 7 cm chain, the box or removed setups. Don't delete them.
  - `LOG.md`, `hardware/LOG.md`, `simulation/LOG.md`.
- Test: `verify.py`; a real launch.

- [ ] **Step 1:** Write the docs. Root `LOG.md`:
  - **for software:** the columns are unchanged; the end-effector columns are now only `ee1_n0` / `ee12_n0`; the
    flight log columns are `bay_gap_mm`, `hold_N`.
  - **for experiments:** the findings marked; key numbers moved.
- [ ] **Step 2:** Compare the key numbers against `/tmp/verify_before.txt`, and write each moved number with its
  reason in `simulation/LOG.md`.
- [ ] **Step 3:** Run `verify.py`. Expected: ALL CHECKS PASSED. Delete `MUJOCO_LOG.TXT` and `__pycache__/` if they
  appeared.
- [ ] **Step 4: The real window.** Check `ps` for an open panel or play. Launch `.venv/bin/python panel.py`, load
  `checks/setups/1a_turn.toml` and press Play:
  - the viewer shows the bay, the see-through crew member, the hold, the release at zero g, the sequence, limp and
    the landing;
  - screenshot it (README "Interface details") and show Wesley.
- [ ] **Step 5: Commit.** Message: "Docs and logs for the flight-only sim". Ask Wesley before pushing either branch or
  opening the pull request.
