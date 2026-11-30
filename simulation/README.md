# Chain sim: CATENA on the A310

A MuJoCo model of CATENA, our version of the MIT Universal Self-Folding Chain Robot (Mutis et al., ACM SCF 2025),
flown the way it will fly: one parabola of the Novespace A310, in our bay on the plane. The chain is the V8.2 module
(Ø80 mm shell, 80 mm pitch): eleven modules with a plasma engine at each end. A crew member holds it through the
pull-up, lets go in zero g, and it plays a fold sequence until the pull-out drops it on the padding. You drive it from a
control window, and it logs how the chain's centre of mass and angular momentum behave.

Without a setup (verify.py's physics checks, `play.py --seq`), the chain floats in zero g with nothing around it.

**New to Chain Sim? Start with [GUIDE.md](GUIDE.md)**, a walk through the control window for clicking. This README is
the reference: commands, setups, the model, and the physics choices behind it.

## Setup (once)

Run all of the commands below from this `simulation/` folder (`cd simulation`). Setup needs
[uv](https://docs.astral.sh/uv/).

```bash
uv venv --python 3.11 .venv
```

```bash
uv pip install --python .venv/bin/python -r requirements.txt
```

On a Mac the MuJoCo viewer needs `mjpython`, which ships in `.venv/bin/`. Everything that doesn't open a window runs
with plain `.venv/bin/python`.

## Control window (no shell needed)

Double-click **`Chain Sim.command`** in Finder. A Terminal window opens and must stay open, because it runs the app.
The first time, macOS may ask whether Terminal can access the Desktop folder; allow it. Then the **Chain Sim**
control window and the MuJoCo viewer open side by side. Closing the control window also closes the viewer.

| Section | What it does |
|---|---|
| Setup | Pick a whole run from `setups/` (see [Setups](#setups-setups)); the lines under it say what the run shows and what's in it. **Load** fills in every field below and reopens the viewer; then press **Play**. **Save as...** saves the current settings as a new setup, with a line saying what it shows. |
| Sequence | Pick a CSV from `../sequences/` (or **Browse...**); the lines under it say what it does and which setups use it. **Held in the shape of**: the sequence's first row, straight, or the loaded setup's `start_pose` (needs Rebuild). **Move s**, **Hold s** and **Speed x** (the moves faster, so the physics changes) apply at Play; **Playback x** only shows the simulation faster than real time and applies at once. **Countdown s** (5): Play first shows T-5 … T-1 in the viewer with the physics held; 0 skips it. |
| Engines | **Bottom engine (on m1)** and **Top engine (m12)**: a throttle (0–1), **Fire** and **Off**, at once. Each pushes along the chain, into it, at up to `thrust_N` (0.005 N from the spec). Pause, Stop and Reset pose turn both off. |
| Flight | Every number of the parabola as a field: **Level s**, **Pull-up s**, **Zero g s**, **Pull-out s**, the two ramps, **Pull-up g**, **Nose-up °**, **g in zero g** (Moon 0.16, Mars 0.38), **Stand up s**, **Let go at T+ s**, **Sequence at T+ s**, **Fade out s**, **Roll °**; **g-jitter, seed**; **Hands hold m _ and m _**; **Air drag**; **Spin at release** (deg/s about x, y, z). The timings, jitter and spin apply at Play, after the same checks as a setup file; hands, roll, air drag and the start shape need **Rebuild + open viewer**. **▶ Play** flies the whole parabola (see [The flight](#the-flight)); **Pause** / **Resume** hold the sequence (the flight goes on); **Stop** ends the flight and the sequence; **Reset pose** puts the chain back on the padding with the crew member beside it. **By hand:** **✈ Start the parabola (by hand)** flies it with no sequence, held until **✋ Let go now**; **Play** then plays the sequence at once. **⏸ Pause physics** freezes everything. **Camera turns with the plane** (ticked) watches from the cabin; unticked, from outside, fixed in space. |
| Record | **Log to logs/** writes `logs/run_<date>_<time>.csv` while ticked. **Screenshot** saves the viewer's view to `screenshots/`. **Open folder** opens this folder in Finder. |
| Readouts | What the viewer reports, 5 times a second (see [Interface details](#interface-details)). The viewer itself draws only the status line at the top: the countdown, then the g, the phase and T. |

The viewer's own sliders and keys still work alongside it. The Terminal prints a one-line summary when a sequence
finishes and when a flight ends.

## How a run is put together

A run has two halves, kept in two files:

| Half | What it holds | Where |
|---|---|---|
| **Sequence**: the moves | Joint angles, one keyframe per row, plus optional engine columns `ee1_n0`, `ee12_n0` (throttle 0–1) | A CSV in `../sequences/`, shared with the robot software |
| **Setup**: everything else | The sequence and its timing, the shape it's held in, the spin at release, air drag, the engines' thrust, and the flight's `[flight]` timeline | A TOML file in `setups/` |

A setup file lists only what differs from the defaults, so what you see is what's special about that run. For example:

```toml
# The falling-cat turn, let go spinning 0.5 deg/s about the across axis.
sequence = "reorient_loop.csv"
move_s = 1.0
hold_s = 0.25
spin_deg_s = [0.5, 0.0, 0.0]

[flight]
pullup_s = 10.0
pullout_s = 10.0
```

Every key is described at the top of `setup_file.py`; the `[flight]` defaults (`FLIGHT_DEFAULTS`) come from `[flight]`
in `../hardware/spec.toml`. `load` refuses misspelt keys, missing sequences, timelines that can't fly (`read_flight`)
and keys from before the flight revamp of 2026-11-29 (`REMOVED`, `REMOVED_FLIGHT`), saying what's wrong.

### Make your own run
1. **The moves.** Write a CSV in `../sequences/` (the format is in `../sequences/README.md`), with a first `#` line
   saying what it does, or copy one that's there. Keep it inside zero g: with the defaults, the sequence starts at T+3 s
   and zero g ends at T+22 s.
2. **The setup.** In the control window, pick the sequence and the shape it's held in, set the Flight fields, click
   **Rebuild + open viewer** and **Play**. Then **Save as...** into `setups/` with a line saying what it shows.
3. **Check it headless:** `.venv/bin/python play.py --setup setups/NAME.toml --headless` flies it and prints how it went.
   `verify.py` checks that every setup in `setups/` loads and builds.

## Commands

| What | Command |
|---|---|
| Control window (same as double-clicking `Chain Sim.command`) | `.venv/bin/python panel.py` |
| Fly a setup's parabola headless and log (48 s of flight in ~11 s) | `.venv/bin/python play.py --setup checks/setups/1a_turn.toml --headless` |
| Play a sequence on the floating chain, no viewer, and log | `.venv/bin/python play.py --seq ../sequences/fold_sequence.csv --headless` |
| Viewer: the floating chain, sliders + keyboard | `.venv/bin/mjpython play.py` |
| Viewer: play a sequence on the floating chain | `.venv/bin/mjpython play.py --seq ../sequences/fold_sequence.csv` |
| Run all checks and renders (~100 s, opens no windows); `verify.py 10` runs one section | `.venv/bin/python verify.py` |
| Before and after a refactor: is everything the same? | `.venv/bin/python checks/same_as_before.py save DIR`, then `... compare DIR` |
| Re-export the module and engine STLs from the CAD | `.venv/bin/python export_meshes.py` |
| Re-export the bay from `../hardware/cad/a310 bay.3dm` | `.venv/bin/python export_bay.py` |
| Summarise a .3dm file (units, layers, objects, boxes) | `.venv/bin/python inspect_3dm.py "../hardware/cad/V8.2 module and engines.3dm"` |
| Write `chain.xml` (floating; `--bay` in the bay, `--air` with air drag) | `.venv/bin/python make_chain.py` |

`play.py` options: `--model FILE.xml` (without it, the model is built fresh from `../hardware/spec.toml`), `--seq
FILE`, `--move 3` (seconds between rows), `--hold 1` (seconds per row), `--log logs/run_log.csv` (`""` for none),
`--headless`, `--speed 4` (the sequence 4× faster), `--playback 2` (viewer only), `--spin X Y Z` (deg/s about world x,
y, z at the start; not in a flight), `--air`, and `--setup FILE`, which sets the model and all of these from a setup
file (flags you also give win). A headless run of a setup flies its whole parabola, as Play does, with the setup's
`spin_deg_s` added at release. It prints the setup's summary, then a line as the flight ends, e.g. (2026-11-29):

```
flight done: turned -13.4 deg in the bay, -13.4 deg in space, IMU turn 179.1 deg, spin -0.0 deg/s, COM moved 681.549 mm; let go at T+2.5 s spinning -3.3 deg/s with the plane, nearest the bay 0 mm, first touched the bay_net_aft at T+12.1 s; landed on bay_mat_x3000 at 2.9 m/s
```

A headless sequence without a setup ends with one line: how far it turned, the IMU turn, its spin and how far the
centre of mass moved. To fly a setup with a picture, use the control window: the viewer alone doesn't fly a parabola.

## Setups (`setups/`)

Setups you save from the control window go in `setups/`, and its Setup list shows them; it starts empty. `verify.py`
flies `checks/setups/1a_turn.toml` (the falling-cat turn). The class demos are on branch `sim/demos-14cm`, with the
chain and flight box they were made for; their setup files use keys this branch refuses. Their results stay in
`../experiments/findings.md`.

### Keyboard (viewer)

| Key | Action |
|---|---|
| PageUp / PageDown | select next / previous module (the selected one turns orange) |
| Up / Down | pitch of the selected module ±5° (module 12, the top engine, has none) |
| Right / Left | yaw of the selected module ±5° (module 1's turns the bottom engine) |
| Space | pause / resume the physics (the viewer's own Pause button is greyed out) |

The sliders in the viewer's **Control** panel work too. A playing sequence overrides keys and sliders, and in the
pull-out the servos are limp. If a key clashes with a viewer shortcut, change `KEYS` at the top of `viewer.py`.

## The bay

`make_bay.py` builds our bay on the A310 from `meshes/bay.json` (what collides) and `meshes/bay/*.stl` (what it looks
like), which `export_bay.py` writes from `../hardware/cad/a310 bay.3dm`. The cabin frame: x across the cabin (towards
the starboard wall), y forward along it, z up; the origin is the middle of the bay on top of the extra padding.

| Part | In `bay.json` | Size and place (from the CAD) |
|---|---|---|
| Extra padding (the mat) | `bay_mat_*`, kind `padding` | 70 mm thick, 2.17 m across × 2.0 m along; its top is z = 0 |
| Padding | `bay_pad_*`, kind `padding` | 36 mm, under the mat and beyond it, 4 m along |
| Floor | `bay_floor` | under the padding |
| Nets | `bay_net_aisle`, `bay_net_fwd`, `bay_net_aft` | the aisle side (x = −1.08 m) and both ends (y = ±1.0 m), up to 2.17 m |
| Corner posts | `bay_post_fwd`, `bay_post_aft` | Ø40 mm, at the aisle side's two corners |
| Starboard wall and ceiling | `bay_wall_00` … `27` | the wall about 1.1 m from the middle, the ceiling about 2.2 m up |

The chain lies along the cabin (y). Through the pull-up it lies on the mat with the middle of its two held modules (m3
and m9 by default) `make_bay.CHAIN_REST_Y` (0.40 m) forward of the bay's middle, so the crew member fits beside it in
the 2 m bay. It's let go at `make_bay.HOLD`: the middle of the bay, 1.1 m above the mat. Its pitch axes are vertical
(`roll_deg` 0, so folds lie flat), or across the cabin with `roll_deg` 90 (along the plane's pitch axis).

**The crew member** (`make_bay.crew`) is a see-through figure of capsules, with no mass, touching nothing: shins,
thighs, a waist and a chest, a head, and for each hand an upper arm (0.32 m) and a forearm (0.36 m), the elbow placed
from those two lengths. Through the pull-up they lie flat on their back on the mat beside the chain, along it, the head
forward and level with the upper hand: one arm reaches across to the chain by the head (m9), the other down to it at the
waist (m3); one leg is straight, the other bent with its knee out towards the chain (`LIE`). At zero g they stand up at
x = −0.55 m, on the aisle side (`STAND`). `flight.Flight.crew_pose` poses them from `make_bay.crew_segments` at a reset
and as they stand up, and `crew_seen` fades them out once they let go.

## The flight

`flight.Parabola` gives the g in the cabin and the plane's pitch at each moment, from the setup's `[flight]`. The
defaults (the spec's `[flight]`, from Novespace's ITF; the ramps are the sim's estimates):

| Phase | Default | What happens |
|---|---|---|
| Level | 3 s at 1 g | The chain lies on the mat in its start shape, the crew member lying beside it holding two modules |
| Pull-up | 23 s: a 3 s ramp to 1.8 g, 16 s at 1.8 g, a 4 s ramp to 0 g | The plane noses up to 45°; the hands keep the chain in place |
| Zero g, T+0 | 22 s | T counts from when zero g is reached. The crew member stands up and brings the chain to `HOLD` over `lift_s` (2 s) |
| T+`release_s` | 2.5 s | They let go; the setup's spin at release is added to what the chain keeps from the plane |
| T+`start_s` | 3 s | The sequence starts |
| T+`release_s` + `fade_s` | 1 s | The crew member has faded out |
| Pull-out | 23 s, the pull-up's ramps reversed | The joint servos go limp from its start, and the chain lands on the padding |
| Level | 3 s at 1 g | The flight ends: 74 s in all, plus the countdown |

`read_flight` refuses a timeline that can't fly: a pull-up or pull-out shorter than its two ramps, `release_s` outside
`lift_s` to the end of zero g, `start_s` before `release_s`. In zero g the leftover g (`jitter`) is three slow waves per
axis (2–8 s periods) adding up to at most the spec's `jitter_g` (±0.015, 0.015, 0.02 g), timed from T+0 with a fixed
`seed`, so every take is the same. It matters: `checks/setups/1a_turn` flown headless with jitter drifts into the aft
net at T+12.1 s (2026-11-29); verify's flight without jitter stays 354 mm clear. A Moon or Mars parabola sets `level_g`
(0.16, 0.38): it holds that g instead of zero and pitches over less.

## Files

| File | What it does |
|---|---|
| `../hardware/cad/V8.2 module and engines.3dm`, `a310 bay.3dm` | The CAD input (mm): one V8.2 module and the two engines; the bay on the A310. Never modified. |
| `export_meshes.py` | Writes `meshes/base_first.stl` (module 1), `base_mid.stl` (2–11), `arm.stl` (the C-handle), `engine_bottom.stl`, `engine_top.stl`, and `meshes/SOURCE.txt`. |
| `export_bay.py` | Writes `meshes/bay.json`, `meshes/bay/*.stl` and `meshes/bay/SOURCE.txt`. |
| `inspect_3dm.py` | Prints a .3dm's units, layers, objects, colours, types and tight mesh bounding boxes. |
| `../hardware/spec.toml`, `spec.py` | The real chain's and the flight's numbers, shared with the robot software; `spec.py` reads them once. |
| `make_chain.py` | Builds the model (`build(air, flight, thrust_N)`, or `chain.xml` from the command line): the chain, then the bay. `PRESETS["original14"]` and the sim's own constants are at the top. |
| `make_ends.py`, `make_bay.py` | The plasma engines' and the bay's parts of the model (with the crew member), each with its numbers at the top. |
| `flight.py` | `Parabola`, and `Flight`: Session's methods for the run in the bay (hands, lifting, limp, gap, landing, flight readouts, status line). |
| `session.py`, `ends.py`, `sequence.py` | `Session` (the start pose, playback, spin, commands, readouts, the log) and `Logger`; `Engine` (throttle, off, thrust); the fold-sequence format. |
| `play.py`, `viewer.py`, `viewer_link.py` | The command line (a run headless, or the viewer); the viewer window (keys, countdown, camera, status line); the control window's link to it. |
| `panel.py`, `Chain Sim.command` | The control window, and its Finder double-click launcher. |
| `setup_file.py`, `setups/` | Reads and writes setup files; `setups/` holds the runs you save, `checks/setups/` the one `verify.py` flies. |
| `verify.py`, `checks/` | Runs the 11 sections in `checks/` and writes PNGs to `renders/`. `checks/same_as_before.py` is for refactors. |
| Not in git | `chain.xml` (what `make_chain.py` last wrote), `panel_setup.toml` (what the control window last opened the viewer with), `logs/` (`run_log.csv` from the shell, `run_<date>_<time>.csv` from the window), `screenshots/`, `renders/`. |
| `GUIDE.md`; `AGENTS.md`, `LOG.md` | How to use the control window, for first-timers; notes for coding agents, and the history of changes. |

## The model in brief

- **Two rigid bodies per module.** The **base** `m{i}` is the shell, the bracket holding the servos, the data board and
  both servos. The **arm** `m{i}_arm` is the C-handle.
- **Pitch** `m{i}_pitch` is about +X through the module centre, between base i and arm i. **Yaw** `m{i+1}_yaw` is about
  +Z, between arm i and base i+1. With all joints at zero the chain is straight, 80 mm centre to centre.
- **The engines** (`make_ends.py`). The bottom engine, body `ee1`, sits on m1's yaw servo, so `m1_yaw` turns it (axis
  −Z, so + turns the m12 side +, like every yaw). The top engine sits in module 12's place, body `m12`, on its own
  servo `m12_yaw`, with no pitch servo or arm. That makes 23 hinges and 23 joint servos, then two thrust actuators,
  `ee1_n0` and `ee12_n0` (throttle 0–1, `thrust_N` each at full).
- **Masses** (spec, placeholders until weighed): 90 g per base, 6 g per arm, engines 150 g (bottom) and 160 g (top, with
  its servo): 1.366 kg in all. Once `module_g` lists the 11 weighed modules, they replace `base_g`.
- **In zero g a joint turns both sides, split by how hard each side is to turn** (moment of inertia, not mass alone).
  The relative angle is what you commanded, and the centre of mass doesn't move. One joint commanded to 60° on the
  floating chain (2026-11-29): m6_pitch −30.1° / +29.9°; m3_pitch −49.1° / +10.9°; m1_pitch −57.2° / +2.8° (the side
  before the joint, then after). So end joints mostly move the end.
- **Visuals vs physics.** Meshes are visual only. Each base collides as one Ø80 mm sphere and each engine as a box
  over its hull (79.4 mm square). Neighbours touch on this chain (pitch = shell diameter), so they're excluded from
  colliding. The servos are position actuators with the SCS0009's numbers (see Physics choices).

### Fold sequence CSVs (`../sequences/`)

The full format is in `../sequences/README.md`. Each row is one keyframe of 24 angles in degrees, in the order `m1_yaw,
m1_pitch, …, m12_yaw, m12_pitch`. A header row is optional, and lines starting with `#` are skipped. `m1_yaw` turns
the bottom engine and `m12_yaw` the top one; `m12_pitch` has no servo, and is ignored with a warning if it's not zero.
Engine columns `ee1_n0` and `ee12_n0` (header row needed) set each engine's throttle from the start of that row's hold.
Rows are eased between with a cosine profile over `move` seconds and held for `hold` seconds; targets update every
10 ms, like commands on a servo bus.

### Log files (`logs/`)

Columns: `time`, `com_x/y/z` (chain centre of mass, m), `L_x/y/z` and `L_norm` (total angular momentum about the
centre of mass, kg·m²/s), `max_torque` (largest |joint servo torque|, N·m), `contacts`, then what the flight IMU will
report: `imu_qw/qx/qy/qz` (its module's attitude, world frame) and `imu_wx/wy/wz` (its rate, rad/s, its own frame).
The IMU's module is `[imu]` in the spec. Then `ee1_thrust_N` and `ee12_thrust_N`, and in the bay `g_x`, `g_y`, `g_z`
(the g applied, world frame, in g), `bay_gap_mm` (the gap between the chain and the bay now, at most 1000) and `hold_N`
(the hands' largest pull) (`Session.log_names`). One row every 10 ms.

## How the meshes are made
- **The module** (`export_meshes.py`): its centre is the common centre of the `V8.2::guide` circles. `V8.2::shell` (the
  middle copy), `V8.2::servos`, `V8.2::databoard` and the 3D-printed piece holding the servos make the base; the other
  `V8.2::3D print` pieces and `V8.2::screws` the arm. The engine layers (PLA, Copper, Aluminum, Core::Lateral
  Attachments) below the module are the bottom engine, above it the top one. "dummy (outdated)" is skipped.
- **Decimation is vertex clustering, not quadric**, to under 20k triangles per body. Quadric decimation failed on the
  open, many-piece servo meshes and moved parts by up to 9.6 mm. Shells keep full resolution; the grid is found by
  bisection.
- **The bay** (`export_bay.py`): padding and the floor are boxes in the CAD and stay boxes. Each net becomes a 150 mm
  box behind its plane. The wall and ceiling become a 30 mm box behind each flat face that faces the cabin, because the
  CAD's 1 m pieces aren't convex and MuJoCo would collide with their hull. The seat tracks only show.

## Verified (`verify.py`)

Eleven sections (the docstring lists them). Key numbers from the run of 2026-11-29 (commit af07c5d):
- The meshes and the bay match the current CAD; the floating model has 23 hinges, 25 actuators, 1.366 kg. Every joint
  turns about the right axis (error 2e-16), and the next module's yaw spline sits 2.85 mm into the C-handle's hub.
- 12 s of smooth random motion: the centre of mass moves 0.0026 mm, |L| stays at 2e-8 of the summed body momenta. No
  contacts with the chain straight or during `fold_sequence.csv`.
- Spin 20 deg/s turns 40.2° in 2 s; an L fold spins it up to 31.7 deg/s; swinging m11_pitch 90° from rest turns the
  rest −3.8°. The IMU reads 10.00 deg/s and 20.00° after 2 s at 10 deg/s. Air drag slows 20 deg/s to 19.25 in 10 s.
- The bay: with 0.01 g and nothing holding it, the chain reaches the mat in the free-fall time (4.65 s). A shell fired
  at 3 m/s sinks 73 of 150 mm into each net, 33 of 70 mm into the mat and 19 of 30 mm into a wall panel.
- The engines: one at full throttle for 2 s moves the chain at 7.321 mm/s (F/m gives the same); both cancel.
- The countdown holds the take and Stop calls it off; the window has a field for every timing.
- A parabola (`checks/setups/1a_turn`, 7 s pull-up and pull-out, no jitter): the hands keep the chain within 0.0 mm
  through 1.8 g (pulling up to 12.12 N); it's brought to the middle and let go at T+2.51 s turning with the plane
  (−3.26 deg/s, the plane −3.27); limp in the pull-out (0 N·m); it lands on the mat at 2.2 m/s and sinks 30 mm. A Mars
  parabola noses up 31.8°. A free chain let go at 0.5 deg/s about the across axis turns −29.7°, not −39.1°.
- Setup files: mistakes, unflyable timelines and pre-revamp keys are refused; Save as then Load gives the same setup;
  the control window imports only the stdlib.
- **What it doesn't check:** anything against the real chain. These are consistency checks, not validation.

## Physics choices
Why the model is built the way it is. Read before changing any of these.
- **Mass:** each base's sphere carries `shell_frac` (0.42) of its mass with `shellinertia`; the rest sits on a core box
  (both servos, bracket, data board; `CORE_BOX`), and the arm has its own box (`ARM_BOX`). An engine's mass is a solid
  box over its hull.
- **Servo model** (`PRESETS` and the constants in `make_chain.py`):
  - `kp = stall / 10°` (`KP_SATURATE`); `forcerange = ±stall × (1 + GEAR_FRICTION)`, so the net torque at stall is the
    rated stall torque; damping = stall torque / no-load speed, so a saturated servo moves at its rated speed;
    `timeconst` = 5 ms lag on targets (`SERVO_LAG`).
  - Against wobble: `frictionloss` = 7% of stall (`GEAR_FRICTION`), `armature` 0.0002 kg·m² (the motor's inertia
    through the gearbox), and actuator `kv` 0.15, which brakes whenever the servo isn't saturated; the servo has no such
    braking of its own. **`armature` is what makes `kv` possible** at a 0.5 ms timestep; without it the light twist
    mode goes unstable. All three are internal, so momentum is conserved.
  - These are estimates, not fitted to a bench test. On the V8.2 chain a 60° step at m6 overshoots 3.4° and stays
    within 1° after 1.17 s (measured 2026-11-29). Raise `kv` for stiffer, slower stops, and check the timestep rule.
- **Integrator: RK4**, timestep 0.5 ms. implicitfast let the centre of mass wander about 100 mm in 12 s of random
  motion. RK4 is stable only for timestep < ~2.8·(I_twist + armature)/(4·(damping + kv)). Without the 5 ms lag, 10 ms
  target steps make conservation about 100× worse.
- **Ranges:** pitch ±119° (shells two modules apart touch at 120°), yaw ±150° (cable twist), from the spec.
- **The frame:** the world moves with the cabin but doesn't turn. The bay, the crew member and the cabin camera are one
  body, `cabin` (10 t, its geoms massless), on a hinge about x at `HOLD` (`cabin_pitch`). Every step `flight.py` sets
  that hinge to the plane's pitch and pitch rate, and gravity to the cabin's g turned the same way. So the chain feels
  the plane's rotation for itself: held, the hands turn it; let go, it keeps that rate and the speed of the point it was
  held at. It's a real body, not a mocap one, because MuJoCo gives a mocap body no velocity, so things resting on it
  slid as it turned. The cabin turns about `HOLD`, not the plane's centre of mass. `turned` is measured in the bay (what
  the video sees), about the chain's starting pitch axis; the IMU in space.
- **The bay's contacts** (`make_bay.py`; numbers in the spec's `[flight]`):
  - **Padding** (the mat and the padding): a direct spring meant to let one module sink `padding_sink_mm` (5 mm,
    placeholder) at 1 g, with damping ratio `padding_damping` 0.6, which bounces about e = 0.25 (a MuJoCo drop test,
    2026-11-29); `solimp` 0.9–0.95, firm once touched.
  - **Nets:** a weak contact (impedance 0.05, so gravity isn't cancelled) with a direct spring for a net that sags
    `net_sag_mm` (20 mm, placeholder) under a module at 1 g, damping ratio 0.3 (nets bounce). MuJoCo scales a direct
    stiffness by the impedance, hence the (1 − d) in `net_contact`.
  - Both have `condim 6` with rolling friction `ROLLING_RESISTANCE` (0.03) × the shell radius. Each module's centre
    of mass is off its shell's centre, so without it a chain lying there would rock or roll onto its heavy side.
  - The floor, posts and wall use MuJoCo's default contact.
- **The crew member's hands** are welds, `hand_m3` and `hand_m9`, from each held module to the cabin. `hands_on` sets
  each weld to the module's pose as it is, so taking hold moves nothing. A weld holds at the module's centre (its anchor
  is the module's position in the cabin's frame, the relative pose's position 0): with the point at the cabin's origin,
  1.1 m away, a small turn of the module showed up there as a shift, and the held modules drifted 3 mm at 1 g. They're
  stiff (`HAND_SOLREF` 0.002 s) because MuJoCo scales a weld's stiffness by the inertia it holds, and one module's is
  small: at the default 0.02 s the drooping ends twisted the held modules 90 mm out of place at 1.8 g. At a reset
  `rest_on_padding` lays the chain on the mat, `CHAIN_REST_Y` forward and 2 mm above it (`REST`), and it's held there.
  At zero g `lifting` moves both welds' anchors on a cosine over `lift_s`, until the held modules' middle is at `HOLD`;
  the figure is posed to follow.
- **At release** both hands let go together, and the setup's `spin_deg_s` is added (`Session.spin`) to what the chain
  keeps from the plane. By hand (`fly(manual=True)`), `let_go()` lets go on command.
- **Limp in the pull-out:** `limp(True)` zeroes the joint servos' gain and bias, so only the gearbox friction stays,
  as with the torque off. Stop, Reset and the end of a flight turn them back on.
- **The parabola:** cosine ramps between the levels. In zero g the plane flies a free-fall arc, nose up `pitch_deg` to
  nose down `pitch_deg`, so pitch = atan(tan(`pitch_deg`)(1 − 2T/`zero_g_s`)), turning fastest over the top; the pull-up
  and pull-out join that arc smoothly to level (cubic Hermite). A `level_g` parabola falls at (1 − level) g, so tan of
  its nose-up is (1 − level) tan(`pitch_deg`). The jitter isn't the plane's measured record (10 Hz from Novespace, ITF
  §3.10), which could replace it.
- **The engines' thrust** is a `<general>` site actuator per engine, pushing along the chain into it. The
  `<default><position>` that sets the servos' kp, kv, force limit and 5 ms filter applies to every actuator, so the
  engines set `biastype="none" dyntype="none"` and no force limit; otherwise they'd get the filter and act as a damper.
- **Air drag** is MuJoCo's ellipsoid fluid model on the shells only (the boxes inside get zero coefficients), with the
  spec's cabin air density. For a spinning chain it gives about twice the loss of a hand estimate: an upper bound.
- **Not modelled:** the plane's roll and yaw, its measured attitude and acceleration record, rotor momentum, and the
  real chain's servo response (nothing here is fitted to a bench test yet).

## Interface details
- `physics` freezes the whole sim through `Session.running`; `pause` only holds the fold sequence.
- **`spin`** adds a rigid rotation about the centre of mass to the free joint: root linear velocity += Δω × (p_root − c)
  and root angular velocity += Δω, with Δω along one world axis. That sets that axis's component of I⁻¹L to the rate,
  leaving the shape, the joint velocities and the other axes alone. It's an outside push, so it changes L. It's used
  for the spin at release, and `--spin` on a run without a flight.
- **Readouts** (`Session.readouts`, `Flight.flight_readouts`; GUIDE section 6 says what each line means): `spin` =
  (I⁻¹L)_z, the whole chain's rate about the vertical if its shape froze; `turned` = the heading change of m6's chain
  axis since the last reset, about the chain's starting pitch axis in the bay's frame (`turned, space`: in space);
  `IMU turn` = the 3D angle the IMU's module has turned. The `by hand` line is there only while flying by hand.
- **The status line** (`Flight.banner`, big at the top of the viewer): `T-5` … `T-1`, then
  `1.8 g  pull-up  -  zero g in 12`, `zero g  T+3`, `1.8 g  pull-out`; by hand it adds `Let go when ready`, then
  `Play: the sequence`. With the control window open the viewer draws only this; opened alone, also the readouts.
- **Countdown:** the viewer holds the commands sent after `countdown {s}` (Play's `fly`) and the physics until it ends,
  so the take starts exactly at T-0. Pause, Stop, Reset or quit during it call the take off.
- **Timing:** `Session` keeps a sequence clock separate from sim time (for speed and pause). Targets update and the log
  writes every 10 ms (`mj_step(nstep=…)`).
- **Cameras:** the cabin camera stands in the aisle aft of the bay, looking at `HOLD`, and turns with the plane. The
  outside view is a free camera fixed in space. Esc in the viewer frees the camera.
- **Screenshots** use an offscreen `mujoco.Renderer` with the viewer's camera.
- **Screen tools on macOS** can be granted the mjpython viewer (`org.mujoco.mjpython`), but only the first one running.
  The Tk panel can't be granted (a plain-python process has no app bundle). The workaround: copy the uv `python3.11`
  into a throwaway `X.app/Contents/MacOS/` with an Info.plist bundle id, `lsregister -f` it, run it with
  `PYTHONHOME=<uv base prefix>`, then delete it and `lsregister -u` it.
- **Viewer window (macOS):** it reopens at the size and place it last had, kept as `NSWindow Frame CATENA viewer` in
  `defaults read org.mujoco.mjpython`; `defaults delete` that key to forget it. Its UI size (Option → Font) is chosen
  when it opens, and MuJoCo's Python API can't change it, so it doesn't follow the window to another display. On a 1x
  monitor next to a Retina it opens at 150%; pick 100% there, or reopen the viewer on the display you'll use.
