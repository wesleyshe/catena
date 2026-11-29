# The flight-sim revamp: every run a parabola in our bay, with the V8.2 chain and its plasma engines

**Date:** 2026-11-29 · Wesley (Claude Code)

**Status:** design, for Wesley's approval. No code has changed. A step-by-step plan follows once this is approved.

## Why
The experiment we're designing is folding and unfolding the chain in zero g on the A310. The sim should predict that
run as it will happen, following the team's per-parabola ConOps (Wesley, 2026-11-29): our chain in our bay on the
plane, held in the middle of the bay by a crew member in a shape Wesley sets, let go once zero g is reached, running
a sequence Wesley sets, then going limp and landing on the padding in the pull-out. Every timing is a setting he can
change. Everything built for grabbing things (a pole, a wall, walking on suction cups) is for
experiments we're no longer planning, and it makes the sim bigger and harder to change. (Wesley, 2026-11-29: "Every
simulation will start with the flight sequence, but the exact pattern unfolding, doing might be different … We will
just focus on unfolding/folding sequences".)

## Goals
1. **The chain is the latest design** (Wesley: "use the latest rhino file … everything inside is the latest"), from
   `CATENA_PLASMA ENGINE_Module.3dm`:
   - **11 V8.2 modules** (m1–m11): shell Ø80 mm, 80 mm centre to centre, each with a yaw and a pitch servo (SCS0009),
     laid out as in the 7 cm module.
   - **A plasma engine at each end, 13 bodies in all.** The **bottom engine** has no servo: m1's yaw servo turns it.
     The **top engine** has its own servo, which turns it about the chain's axis against m11's hub.
   - So the chain still has **23 joints**, and fold sequences keep their **24 columns** (`m1_yaw` turns the bottom
     engine, `m12_yaw` is the top engine's servo, `m12_pitch` stays 0).
2. **Every run is a flight in our bay** (`hardware/cad/a310 bay.3dm`):
   - The cabin turns with the plane's pitch and the g follows the parabola: level, the 1.8 g pull-up, zero g, the
     pull-out. This is today's `flight.Parabola`, with g-jitter and Moon/Mars levels as now.
   - **Each run follows one timeline** (section 5). Wesley: "It will always be someone letting go of the chain once
     zero g has been reached, and it will always start in the middle." The shape before the flight and the sequence in
     zero g are his to set.

     | Phase (each duration a setting) | Chain | Crew member |
     |---|---|---|
     | Level flight (1 g) | in the start shape, held in the middle of the bay | holds it |
     | Pull-up (1.8 g, ~20 s) | held, servos keeping the shape | holds it |
     | Zero g reached | let go, with the spin at release | lets go |
     | Zero g (~20 s) | runs the sequence from a set time after release; IMU and servo data logged | watches |
     | Pull-out (1.8 g) | goes limp (torque off), lands on the padding or a net | hands off |

   - **The crew member is drawn inside the bay beside the chain** (Wesley, 2026-11-29), see-through so the chain stays the focus (Wesley: "Low opacity to see
     the simulation and focus less on the person"). They're a picture only, with no physics.
   - **Every number in the timeline is a setting** Wesley can change in a setup and in the control window (Wesley:
     "make sure things are parameters that i could adjust (e.g. how long for zero g, how long for the pull up,
     etc)"). The defaults come from `spec.toml` `[flight]`.
   - **Padding:** bounce ratio e ≈ 0.25, damping ratio 0.6 (Wesley picked it from a drop test, 2026-11-29). It's a
     placeholder until someone drop-tests the real mats.
3. **The engines can fire** during a run. Each pushes along the chain's axis, out of its flat end (the copper and
   aluminium plates). One throttle column per engine.
4. **Everything that grabs things leaves `main`:**
   - anchors, suction cups, the old five-nozzle thrusters, the rod, the pole and the wrapped start, the wall and plate
     attach;
   - the acrylic flight box and its strings;
   - the sequences only those use (`pole_climb`, `inchworm_walk`, `stand_out`), and the grip columns.
5. **What everyone uses stays and works:** the control window, Load and Play, setups, sequences, the servo model, spin
   at release, air drag, the IMU, logging and `verify.py`.

## Non-goals
- Grabbing, walking, climbing, standing out from a wall (experiment B, and the stall test in A).
- The person's own physics: their body never touches anything.
- A cloth net (the nets stay spring contacts), and the plane's measured attitude and acceleration record.
- New experiments or findings. The revamp re-baselines the checks; it isn't a study.

## Anti-goals (a failure even if it runs)
- **Breaking the sequence format the robot software shares.** The 24 joint columns stay as they are.
- **Losing what's removed.** It goes to a branch first, as the class demos did (`sim/demos-14cm`).
- **A window missing something a flight run needs.** Everything that isn't about a flight goes (Wesley, 2026-11-29),
  but every timeline setting, the sequence and start shape, the engines, recording and readouts stay one click away.
- **Changing physics without saying so.** The key numbers in `verify.py` will move because the module changed. Each
  moved number is re-measured and stated, not just copied in.

## Constraints
- **Repo rules** (root `AGENTS.md`):
  - numbers live in `hardware/spec.toml`;
  - never modify a `.3dm` in `hardware/cad/`; a new design comes in through hardware's "Incorporating a new design";
  - shared facts change only with every area, logged in the root `LOG.md`.
- **Stdlib only:** `make_chain.py`, `setup_file.py`, `panel.py` and what they import must stay standard-library, so
  the bay and engine geometry reach them as files they can read, written by an export script that uses rhino3dm.
- **The RK4 timestep:** it is stable only below a limit set by the masses and the servo numbers (simulation README,
  "Physics choices"). New masses mean checking it again.
- **CI:** `verify.py` runs on every pull request.

## Approaches
1. **Rebuild today's sim in place, removed parts kept on a branch. (Picked.)** Strip the grabbing features, swap the
   box for the bay, swap the chain for V8.2 plus engines. Everything Wesley uses keeps working, and the removal can be
   undone. Cost: careful surgery across about a dozen files; 6 of `verify.py`'s 16 sections are about removed or
   changed features.
2. **A fresh flight-only sim beside it.** Smaller, cleaner code, but no control window, setups or checks until they
   are rebuilt, and the old sim would have to be retired to a branch anyway.

Wesley left the how to me. I recommended option 1, and that's the one this design follows.

## Design

### 1. The new chain comes in through hardware's process
- **Copy, archive:**
  - Copy the file into `hardware/cad/` as `V8.2 module and engines.3dm`, unchanged.
  - Archive `cad/7cm module.3dm` as `cad/archive/2026-11-29 7cm module.3dm`.
- **What the file holds** (measured 2026-11-29, render meshes, mm):
  - **The centre:** the `V8.2::guide` circles (r 37 and 40) share a centre at (0, −2.21, 241.17). That's the module
    centre, where the yaw and pitch axes cross; it replaces V6's axis lines.
  - **Servos:** the same layout as the 7 cm module. Pitch spline facing −X, its end at x = −15.85; yaw spline facing
    −Z, its end at z = −34.55.
  - **Shell:** Ø80 mm, not closed (the slot). It's drawn three times (at −80, 0 and +80 mm along Z); use the middle
    one. The C-handle's hub top is at +48.3 (it was +38.3 on the 7 cm module).
  - **Ignore** the `dummy (outdated)` layer: the old insides at the outer two positions.
- **Which parts move together** (the export groups them into the two rigid bodies). **Confirmed by Wesley,
  2026-11-29:**
  - **base:** `V8.2::shell` (middle copy), `V8.2::servos`, `V8.2::databoard`, and the `V8.2::3D print` bracket that
    holds the servos (the piece from z −22.9 to +3.05, render mesh);
  - **arm (C-handle):** the other `V8.2::3D print` pieces (the pivot bosses at x ±13…33, the two side plates and the
    hub), plus `V8.2::screws`.
- **The engines** (layers `PLA`, `Copper`, `Aluminum`, `Core::Lateral Attachments`), split by height:
  - **bottom engine:** 129.6 mm long, from −161.2 to −31.6 mm along Z relative to its module's centre. m1's yaw spline
    reaches 3 mm into it.
  - **top engine:** 119.0 mm long, from +41.9 to +160.9 mm relative to its module's centre. The module's hub reaches
    6.4 mm into it.
  - Both are 79.4 × 79.4 mm across. Each keeps its offset from its module, so with 11 modules 80 mm apart they sit at
    the two ends.
- **`spec.toml`:**
  - `pitch_mm` 80 and `shell_diameter_mm` 80;
  - the pitch range re-measured from the V8.2 slot (stem against the slot end, and shells two modules apart); yaw stays
    ±150°;
  - `modules` 12 stays, read as m1–m11 plus the top engine as m12;
  - new engine masses (placeholders until weighed), base and arm masses kept as placeholders.
- **Root `AGENTS.md` shared facts:** module size and spacing, and "the ends are the plasma engines". Logged in the root
  `LOG.md`, with a note to software that the columns don't change.

### 2. The meshes
- `export_meshes.py` points at the new file and groups by the layers above:
  - `base_mid.stl` and `arm.stl` from V8.2;
  - `base_first.stl` (m1, the same base);
  - `engine_bottom.stl` (in m1's yaw frame) and `engine_top.stl` (in m11's hub frame, turning on `m12_yaw`).
- Each is under 20k triangles, in metres, in the module frame. `SOURCE.txt` fingerprints the new file, and
  `verify.py` section 1 checks it as today.

### 3. The chain in the model (`make_chain.py`)
- **m1–m11** are full modules, as m1–m11 are today.
- **Top engine:** today's m12 base (a yaw servo, no pitch) becomes the top engine: body `m12`, joint and actuator
  `m12_yaw`, mesh `engine_top`, engine mass.
- **Bottom engine:** a fixed part of the chain, not an end-effector option: body `ee1` on hinge `m1_yaw`, as today's
  ee1 is (axis −Z, so + turns the m12 side +, like every yaw). This also closes simulation Open issue 10 (the
  servo-less module): the twist servo's mass sits in m1, where it is in the build.
- **Names stay** (`m{i}`, `m{i}_yaw/pitch`, `ee1`, `m12`), so the contracts, the log columns and the software's columns
  hold. The new parts are what's in those bodies.
- **Engine thrust:**
  - a site at each engine's flat end, pushing along the chain axis into the chain (exhaust out of the end);
  - one actuator per engine, after the joint servos;
  - sequence columns `ee1_n0` (bottom) and `ee12_n0` (top). These are today's names for the "out of the end along the
    chain" nozzle, so no new column names;
  - thrust per engine from `[engine] thrust_N` in the spec, a placeholder until we have the engine's figure.
- **Presets:** `original14` (the spec, now V8.2) stays. `feetech85`, `dyna7` and `feetech7` are what-ifs for designs
  we've dropped: removed, with a note in the log. The slip-ring option goes too (no slip ring was decided 2026-10-17).

### 4. The bay (replaces the flight box)
- **`export_bay.py` (rhino3dm)** reads `a310 bay.3dm` and writes `meshes/bay/*.stl` (the look) and `meshes/bay.json`
  (what collides). `verify.py` fingerprints it like the module.
- **What collides:**

  | Bay part | In the sim | Contact |
  |---|---|---|
  | floor padding, the extra cage padding | boxes (they're boxes in the CAD) | foam: damping ratio 0.6, stiff enough to sink 5 mm under one module at 1 g |
  | the floor under them | box | MuJoCo's default (rigid) |
  | the nets (aisle side, both ends) | soft boxes, 150 mm thick, on the far side of each net's plane | today's `net_contact` (20 mm sag, damping ratio 0.3) |
  | the corner posts | cylinders | rigid |
  | the starboard wall and ceiling | one thin box behind each flat face that faces the cabin, from the CAD's faces | rigid |
  | the seat tracks | look only | none |

  The wall's 1 m pieces aren't convex, so each one is cut into its flat faces. MuJoCo would otherwise collide with the
  convex hull and fill the cabin.
- **`make_bay.py` (stdlib)** builds the `cabin` body as `make_box.cabin` does today:
  - 10 t, on hinge `cabin_pitch` about x (across), driven every step by `flight.py`;
  - the pivot at the bay's centre;
  - the geoms from `bay.json`, the person, and a `cabin` camera.
- **Frames:** the bay is modelled with x aft, y starboard, z up from the stud tops, in mm. The cabin body's frame is
  x across (= bay y), y forward (= −bay x) and z up, in metres, about the bay's centre.

### 5. The run (replaces the strings)
- **The start shape** is Wesley's to set: a row of 24 joint angles in the setup (`start_pose`), or the sequence's
  first row when it's left out. Straight is just all zeros. (Wesley: "It doesn't have to be folded, it could be a
  straight line, then someone will move it to the starting position.") How the shape got there isn't simulated: the
  run starts with the chain already in it, held.
- **The hold:** the chain starts in the middle of the bay (centred along it and across it, about 1.1 m above the extra
  padding), lying along the cabin. Two welds from two modules to the cabin body (the crew member's hands) carry it
  through level flight, the pull-up and the plane's pitch, with the servos on and holding the start shape.
- **Let go:** at `release_s` after zero g is reached (default 0 s), the welds switch off and the setup's spin at
  release (`spin_deg_s`) is given to the chain. "Let go of the strings" becomes "Let go".
- **The sequence** starts `start_s` after zero g is reached (default 0.5 s after the release) and plays with the
  setup's move, hold and speed, as today.
- **Limp:** when the pull-out begins, torque goes off (no servo torque, only the gearbox friction), and the chain
  lands on the padding or a net. The landing is logged as today (the touch, the speed).
- **One parabola per run,** as today.
- **The crew member:** about 1.75 m tall, standing inside the bay beside the chain, on its aisle side (as people stand
  inside the netted bays in the in-flight photo), built from see-through capsules (alpha about 0.15, a visual group,
  no contacts, no mass), with their hands where the welds are. Inside the bay, they can reach the middle; from the
  aisle they couldn't (the middle is about 1 m in from the aisle net).
- **The timeline's settings** (setup `[flight]` and control-window fields; defaults from the spec): level flight
  before and after, pull-up duration, the 1 ↔ 1.8 g and 1.8 → 0 g ramps, zero-g duration, pull-out duration,
  hypergravity level (1.8 g), the plane's nose-up angle, g-jitter on/off and its seed, the reduced-g level (Moon,
  Mars), release time, sequence start, spin at release.
- **Removed:** the `on_net` start, the strings and the tether (Wesley's answer replaced the ConOps tether with a
  person letting go).

### 6. What leaves `main`
- **First, branch `sim/grabbing-archive` from `main` as it is**, so everything removed can come back.
- **Removed:**
  - **code:** anchor, suction and side-nozzle code (`make_ends.py` and `ends.py` shrink to the engines), `[rod]` and
    the wrap, the plate, `make_box.py`, the strings;
  - **scripts:** `stall_sweep.py`, `pole_climb_design.py`, and `power_check.py` (it's for the dropped STS3032 build
    and needs the strings);
  - **sequences:** the three in Goal 4;
  - **checks:** `checks/setups/4a_walk.toml`, and `verify.py` sections 10 (anchors), 11 (suction cups) and 13 (the
    pole);
  - **setup keys:** `[rod]`, end-effector types and settings, `box_m`, `strings`, `on_net`, `slip_ring`.
- **Rewritten:**
  - `verify.py` 9 (the ends: the engines fitted, the modules unchanged, the m1_yaw twist axis, zero-g momentum);
  - `verify.py` 12 (engines: a = F/m, the two engines' thrust axes);
  - `verify.py` 15 (a parabola in the bay: held through 1.8 g, let go cleanly, the turn survives the jitter, it lands
    on the padding or a net);
  - `checks/setups/1a_turn.toml`, re-made for the bay.
- **The control window keeps only what a flight run needs** (Wesley: "remove the other irrelevant UI elements"):
  - **Setup:** Load, Save as.
  - **Sequence:** the zero-g sequence, the start shape, move, hold, speed, playback, countdown.
  - **Flight:** every timeline setting in section 5, Play (the whole parabola), Let go (by hand), the camera that turns
    with the plane.
  - **Engines:** a throttle per engine and a fire button.
  - **Record** and **readouts**, as today.
  - **Gone:** preset, module count, slip ring, rod, end-effector types and their settings, the gravity box and the
    1 g floor, Straighten, the spin buttons (spin at release stays as a field), the box size, the strings and "starts on
    the net".

### 7. No 1 g bench
Every run is a flight, so the world floor and gravity slider go. 1 g and 1.8 g happen only as phases of the parabola.
(Proposed earlier as an option to keep; Wesley's "remove the other irrelevant UI elements" settles it.)

**Kept out of sight (my call):** the plain zero-g float with no plane and no cabin. It isn't in the window, but
`verify.py`'s physics checks (the centre of mass staying put, angular momentum staying zero), `play.py --seq --headless`
and software's "try a sequence first" step all use it, and it's the cleanest test of the fold physics on its own.

### 8. Docs and records
- Update simulation `AGENTS.md` (contracts, map, status), `README.md`, `GUIDE.md`, `sequences/README.md` (the
  format: no grip or side-nozzle columns), hardware `AGENTS.md`, root `AGENTS.md`, and `experiments/README.md`.
- In `experiments/findings.md`, mark the results measured on the old chain or in the box rather than deleting them.
- Log every area.

## Done means
- `verify.py` ends with ALL CHECKS PASSED. The moved key numbers are re-measured and stated in the log with why they
  moved.
- A setup flies headless in the bay through the timeline: held in its start shape in the middle of the bay through
  1.8 g, let go when zero g is reached, the sequence plays, limp in the pull-out, landing on the padding. The log has
  the flight columns, plus the engine columns when engines fire.
- Changing any timeline setting (zero-g length, pull-up length, …) in a setup or the window changes the run.
- Wesley opens Chain Sim, sees only the sections in section 6, loads a bay setup, presses Play, and sees the flight
  with the see-through crew member.

## Decided with Wesley
- The start shape, the sequence and every timing are his settings; a person always lets go at zero g, in the middle
  of the bay; no tether; no 1 g bench; only flight controls in the window; padding e ≈ 0.25; the V8.2 module ×11
  with the two engines; the crew member inside the bay; the V8.2 parts grouping.

## My calls (for Wesley to check while reading)
- Option 1 (rebuild in place, removed parts on branch `sim/grabbing-archive`).
- Names kept (`m12` is the top engine, `ee1` the bottom one) so the sequence columns and log columns don't change.
- The hands hold m3 and m9; release at 0 s and the sequence at 0.5 s after zero g is reached (all settings).
- The other presets and the slip ring removed; `power_check.py`, `stall_sweep.py` and `pole_climb_design.py` archived.
- The plain zero-g float kept out of sight for `verify.py` and headless runs.
- Engine thrust and masses are placeholders in the spec until we have real figures.
- `main` has nothing left that grabs, and `sim/grabbing-archive` has all of it.

## Left to the builder
How to split the work into steps and commits, file layout inside the rules above, capsule sizes for the person,
thickness of the wall's collision panels (thick enough that a module at 3 m/s can't tunnel through), and the
pitch-range measurement method (as for the 7 cm module: ray tests on the CAD).
