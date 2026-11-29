# AGENTS.md: hardware

Read the root `AGENTS.md` first. This folder holds the physical design of the chain: CAD, measurements, kinematics and
BOM decisions. History is in `LOG.md`.

## Status (2026-11-29)
- The 12-module chain with AX-12A servos exists and has been published (Mutis et al., SCF 2025). Its CAD is archived.
- Per the proposal, flight still needs the soft damping membrane, an IMU and onboard data logging.
- **The build is the V8.2 module with a plasma engine at each end** (Wesley, 2026-11-29; CAD
  `cad/V8.2 module and engines.3dm`):
  - Shell Ø80 mm, modules 80 mm centre to centre.
  - **Eleven modules, m1–m11,** each with a yaw and a pitch servo (SCS0009 in the spec).
  - **Two plasma engines:** the bottom one (`ee1`) has no servo and sits on m1's yaw servo, so `m1_yaw` turns it; the
    top one takes module 12's place on its own yaw servo (`m12_yaw`). 13 bodies, 23 joints.
  - Masses and the engines' thrust are placeholders in `spec.toml`.
  - The pitch servo's horn faces −X (the AX-12A's faced +X), so for the same joint angle it turns the other way.
    Record it under the servo directions in `spec.toml` once they're measured.
- **Superseded:** the 7 cm SCS0009 module (2026-11-21 to 2026-11-29, archived) and the Ø85 mm STS3032 build (2026-10-22;
  `electronics.md` was worked out for it and needs redoing).
- Owner: (add your name)

## Files
| Path | What it is |
|---|---|
| `cad/V8.2 module and engines.3dm` | The current design (Rhino 8, mm): one V8.2 module (its shell drawn again 80 mm above and below), the bottom and top plasma engines stacked on either side, and old parts on layer `dummy (outdated)`. The source for every sim mesh: the chain repeats the module every 80 mm. **Never modify.** |
| `cad/a310 bay.3dm` | Our bay on the A310 ZERO-G (Rhino 8, mm), edited by hand: a 4 m slice of the test area (x 2–6 m from its front, centreline to the starboard wall) with the floor, its padding and seat tracks, the starboard wall and ceiling (in 1 m pieces), and a 2 m bay at x 3–5 m: nets on the aisle side and both ends, a Ø40 mm post at each aisle corner, and 70 mm of extra padding on the bay's floor. The cabin follows Novespace's ITF; the bay is our proposal. Numbers and sources: `../docs/design/2026-11-29-a310-test-area.html`. Frame: x aft from the front of the test area, y starboard, z up from the stud tops. The sim exports it with `simulation/export_bay.py`. |
| `cad/archive/` | Designs that have been replaced, kept for reference: the 14 cm AX-12A chain (`2026-11-21 complete chain.3dm`, `2026-11-21 Single module existing.3dm`) and the 7 cm module (`2026-11-29 7cm module.3dm`). |
| `electronics.md` | The STS3032 build's electronics (superseded, see Status): controller, servo IDs, the two power designs, parts lists, wiring rules. |
| `spec.toml` | The chain's numbers (module count, spacing, shell, ranges, servo, masses, the engines' thrust), plus the IMU's module and the flight (the A310 parabola's timeline and leftover g, the bay's padding and nets, cabin air). **The sim and the robot software read this file**, so it's the one place to change a number. |

- The CAD tools live in `simulation/`: `inspect_3dm.py` summarises a .3dm, `export_meshes.py` turns the module and
  engines into sim meshes, `export_bay.py` the bay. See `simulation/AGENTS.md`.

## Incorporating a new design
New designs usually arrive as a Rhino file that someone has already made, with a request to "incorporate it". Do this:
1. **Get the file into place.** It goes in `cad/`. If Rhino has it open, ask for it to be saved and closed before you
   move anything.
2. **Inspect and compare.** Run `simulation/inspect_3dm.py` on the new file, and compare it with the design it
   replaces. Report what changed, in mm.
3. **Ask before guessing.** If joint locations, the parts that move together, or the layer names that
   `export_meshes.py` groups by have changed, ask before going further.
4. **Archive the old design.** Move it to `cad/archive/`, prefixed with the date it was retired (e.g.
   `archive/2026-11-03 complete chain.3dm`). Never delete or edit it.
5. **Re-export the meshes.** Point `SRC` in `simulation/export_meshes.py` at the new file, then re-export `meshes/`.
6. **Update the numbers.** Update `spec.toml` and the measurements and kinematics below. If the inside of the module
   changed, also update the sim's mass boxes (`CORE_BOX`, `ARM_BOX` in `simulation/make_chain.py`).
7. **Verify.** Run `simulation/verify.py`, and do a real launch of the control window.
8. **Mark the findings.** Findings in `experiments/findings.md` were measured on the old design. Say so next to them,
   or re-run them.
9. **Log it.** Add entries to this `LOG.md` and `simulation/LOG.md`. If a shared fact changed (joint names, ranges,
   module count), also log it in the root `LOG.md`.

## Reading the CAD
- `V8.2 module and engines.3dm` holds one module, joints at zero, chain along +Z. Its centre, the common centre of the
  circles on `V8.2::guide` (r 37 and 40 mm), is at x = 0, y = −2.206, z = 241.172; `export_meshes.py` reads it from them.
- Layers (grouping confirmed by Wesley, 2026-11-29): the base is `V8.2::shell` (the middle copy), `V8.2::servos`,
  `V8.2::databoard` and the `V8.2::3D print` piece holding the servos (z −22.9…+3.05 mm from the centre); the arm is the
  other `V8.2::3D print` pieces and `V8.2::screws`. `PLA`, `Copper`, `Aluminum` and `Core::Lateral Attachments` are the
  engines: below the module the bottom one, above it the top one. `dummy (outdated)` is skipped.
- Every object has a stored render mesh, so Rhino isn't needed to read the file. rhino3dm's `GetBoundingBox()` is
  loose (it's built from control points), so measure with mesh bounds instead.

## Measurements
All in the module frame: the origin is where the yaw and pitch axes cross, which is the sphere centre. From the CAD
(mesh bounds, 2026-11-29).
- **Shell:** outer Ø80 mm, 3 mm wall. Neighbouring shells meet only on the chain axis, at the slot and the bottom
  opening.
- **Servos (SCS0009):** the pitch servo lies along X with its spline facing −X on the axis, its end at x = −15.85; the
  yaw servo's spline faces −Z on the axis, its end at z = −34.55.
- **Arm (C-handle):** pivots at x = ±20, hub top at +48.3 mm.
- **Pitch (module spacing): 80 mm.** The next module's yaw spline then sits 2.85 mm into the hub.
- **Pitch range:** shells two modules apart touch at 120.0° (their diameter equals the spacing); the C-handle's stem
  would meet the end of the shell slot at 120.9°. The spec keeps ±119°.
- **Engines:** 79.4 mm square. The bottom one runs from 161.2 to 31.6 mm below m1's centre; the top one from 38.1 mm
  below to 80.9 mm above module 12's place (80 mm past m11's centre).

## Kinematics (confirmed by Wesley, 2026-11-29)
- **Two rigid bodies per module:**
  - The base: shell, the printed piece holding the servos, the data board and both servos.
  - The arm: the C-handle (its printed pieces and screws).
- **Joints:**
  - `m{i}_pitch`: base i → arm i, about the module's +X axis through its centre.
  - `m{i+1}_yaw`: arm i → base i+1, about +Z. The hub takes the next module's yaw spline.
- **The ends:**
  - The bottom engine (`ee1`) has no servo; it sits on m1's yaw servo, so `m1_yaw` turns it.
  - The top engine takes module 12's place: `m12_yaw` (arm 11 → the engine) is its own servo; it has no pitch servo
    and no C-handle.
  - Where the controller and power go isn't drawn yet.

## Numbers the sim still guesses (please measure)
- **Masses** (in `spec.toml`):
  - 90 g per base and 6 g per arm, 150 g for the bottom engine and 160 g for the top one (placeholders).
  - Weigh each whole module in flight configuration, battery included, and list them in `module_g`; weigh one arm on
    its own for `arm_g`, and each engine.
  - It's where the weight sits that changes the predicted turn (a battery at the ends: 9%), not the total.
- **The engines' thrust** (`[engine] thrust_N`, 0.005 N placeholder).
- **Placeholders for the flight** (in `spec.toml`): which module carries the IMU (`[imu]`); the net's sag, the
  padding's sink and bounce, and the plane's pitch (`[flight]`).
- **Gearbox behaviour** (in `simulation/make_chain.py`): friction (7% of stall torque), motor inertia and braking are
  tuned estimates. There are no measured SCS0009 values.

## Miniaturisation (decided 2026-10-17)
- **Goals:**
  - No slip ring: wired, so yaw is limited by cable twist.
  - As small as possible.
  - A layout as close to the 14 cm module as possible: 2 servos per module, the yaw servo under the pitch servo, both
    axes through the sphere centre, and the same end modules.
- **The limit:** the yaw servo's far bottom corner sits at 65.1 mm against a 67.5 mm inner radius, leaving 2.4 mm.
- **Estimated smallest shells:** SCS0009 about 73 mm, STS3032 about 79 mm, XL330/XC330 about 96 mm.
  - So 5.5 cm modules can't fit two servos, and the 7 cm sim presets (`dyna7`, `feetech7`) are optimistic what-ifs.
  - These estimates come from reseller dimensions plus assumed shaft offsets. No STEP files were checked.
- **Outcome:** the STS3032 build at about 80 mm (2026-10-22), Ø85 mm from 2026-11-03; then the 7 cm SCS0009 module
  (2026-11-21), 3 mm under the 73 mm estimate above with no clearance left; then the Ø80 mm V8.2 module with the
  plasma engines (2026-11-29, `cad/V8.2 module and engines.3dm`).
- **Before sizing a mini module:**
  - Confirm the servo choice, and whether about 7.3–8 cm is acceptable.
  - Going smaller needs a layout change, so ask first.

## Checks
- There's no automated test in this folder.
- Report measurements with units and how you got them (calipers, CAD, scale).
- If geometry the sim uses changes, the sim meshes need re-exporting and `verify.py` re-running (see
  `simulation/AGENTS.md`). Log that in both areas.
