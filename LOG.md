# Log: repo-wide and shared folders

Newest first. This file covers root files, `sequences/`, `experiments/` and `docs/`. Each area has its own `LOG.md`.
The format is in the root `AGENTS.md`.

## 2026-11-29 · Wesley (Claude Code)
- **Shared facts changed: the chain is the V8.2 module with a plasma engine at each end** (root `AGENTS.md`): eleven
  modules m1–m11, Ø80 mm shells at 80 mm spacing; the bottom engine (`ee1`, no servo) on m1's yaw servo, the top one
  in module 12's place on its own servo `m12_yaw`; 23 joints. Details: `hardware/LOG.md`, `simulation/LOG.md`.
- **For software:** the 24 sequence columns don't change (`m1_yaw` turns the bottom engine, `m12_yaw` the top one,
  `m12_pitch` stays 0). The only end columns now are `ee1_n0` and `ee12_n0` (each engine's throttle, 0–1); grip and
  side-thruster columns are gone. The sim's log adds `ee1_thrust_N, ee12_thrust_N`, then in the bay `g_x, g_y, g_z,
  bay_gap_mm, hold_N` (was `box_gap_mm, string_N`). `spec.toml` has `[engine] thrust_N` and the engines' masses.
- **`sequences/`:** removed `pole_climb`, `inchworm_walk` and `stand_out` (they needed something to hold on to; kept
  on the local branch `sim/grabbing-archive`); `README.md` describes the flight every run now flies and the engine
  columns.
- **`experiments/`:** `README.md` says what the sim does now; `findings.md` says every finding was measured on an older
  chain (and the box ones in the old flight box), with the ones re-run on V8.2; `flight_space.md` notes the box is
  superseded by the bay.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED.

## 2026-11-29 · Wesley (Claude Code)
- **`docs/design/2026-11-29-a310-test-area.html`:** a draft mock-up of the A310 ZERO-G test area for the Rhino model,
  with a plan, a section, the stud detail, a bay of nets like the in-flight photo, a list of components and the open
  questions. It comes from ITF pages 7, 9 and 22 plus `experiments/flight_space.md`. Each number is marked as printed
  in the ITF, read off a figure, seen in the photo, or a placeholder. Nothing is modelled yet.
- **Checked:** rendered in Chrome and looked over each sheet. No sim or spec change.

## 2026-11-21 · Wesley (Claude Code)
- **Shared facts changed: the robot is the 7 cm SCS0009 build** (root `AGENTS.md`): spacing 70 mm, shell Ø70 mm,
  pitch ±119°, SCS0009 servos, and ee1 (a module with no servos, on m1's yaw servo) is part of the build, so it has 23
  joints. Joint names and the sequence columns don't change. Details: `hardware/LOG.md`, `simulation/LOG.md`.
- **For software:** `spec.toml` has the new numbers. The pitch servo's horn now faces −X, so it turns the other way
  from the AX-12A's for the same joint angle; record that with the servo directions once measured. In the build,
  `m1_yaw` is live (it turns ee1).
- **For experiments:** `findings.md` now says its results are for the 14 cm chain, with the two re-run so far.
  `sequences/README.md`: ranges ±119°.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED.

## 2026-11-21 · Wesley (Claude Code)
- **The class demos moved to branch `sim/demos-14cm`** (details in `simulation/LOG.md`). `sequences/`: removed the 8
  sequences only the demos used (`arm_reach`, `arm_let_go`, `thrust_straight/U/Z/L`, `walk_let_go`, `rod_crawl`);
  `stand_out`, `inchworm_walk` and `pole_climb` stay, since the stall sweep and `verify.py` use them. `sequences/README.md`,
  `experiments/README.md`, `flight_space.md` and `findings.md` say the setups are on that branch; no numbers changed.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED.

## 2026-11-07 · Wesley (Claude Code)
- `experiments/findings.md`: new section "Servo power": the STS3032 chain's current in every setup and the voltage its
  farthest servo gets, for a 6 V cable design and a 12 V design with a converter in each module
  (`simulation/power_check.py`).
- **For the software area:** the STS3032 build needs a Feetech (STS protocol) driver through one FE-URT-1, not Dynamixel
  Protocol 1.0 through the U2D2, with servo IDs in the sequence CSV's column order. See `hardware/electronics.md`,
  "IDs and bring-up". Nothing in `software/` changed.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED.

## 2026-11-03 · Wesley (Claude Code)
- `experiments/findings.md`, "The flight box": the setups now fly 10 s 1.8 g phases (Wesley, to wait less in the
  demos); the section's results stay those of the A310's 23 s, with what 10 s changes beside them (zero g mostly the
  same; 1b's lift-off and the clamps' pull-up loads differ). Details in `simulation/LOG.md`.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED.

## 2026-11-03 · Wesley (Claude Code)
- **The refactor of `simulation/` is built** (`docs/design/2026-11-03-refactor-plan.md`, with an "As built" section):
  same commands, same results byte for byte. `README.md` links the new `simulation/GUIDE.md`.
- `experiments/findings.md`, "The flight box": 6a touches the lid at T+19.5 s, near the end of zero g (it said it
  touched nothing; the code before the refactor gives T+19.5 s too, so the line was already out of date).
- **Checked:** `simulation/checks/same_as_before.py`: 48 of 48 the same at every phase; details in `simulation/LOG.md`.

## 2026-11-03 · Wesley (Claude Code)
- **Stale docs fixed** (the list in the refactor plan, section 6): `README.md`'s map rows for `simulation/` and `docs/`;
  `sequences/README.md` (4a walks on a deck over the net, not the lid); `experiments/README.md` (5b uses anchors, 5a has
  no end effectors). Hardware's and the sim's lines are in their own logs.
- `.gitignore`: Novespace's ITF and the example ESDP in `docs/` stay local; the repo is public and they aren't ours.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED.

## 2026-11-03 · Wesley (Claude Code)
- **`docs/design/2026-11-03-refactor-plan.md`:** a plan to split `simulation/` into files that each do one thing
  (`play.py`, `make_chain.py` and `verify.py` mainly), keeping every contract in `simulation/AGENTS.md`, in 13 small
  steps with checks. It also lists the stale lines found in the docs across the repo. A plan only: no code changed,
  waiting for Wesley's go-ahead.
- **Checked:** baseline on main (`69442e3`): `simulation/verify.py` ALL CHECKS PASSED; `fold_sequence.csv` and all 21
  setups flown headless, twice: byte-identical logs both times; `build()` XML for 47 models hashed.
- **Found while trying the guide's steps in the real window (by script):** with the default 5 s countdown, flying by
  hand (Start the parabola, Let go, then Play) doesn't play the sequence. Play starts a fresh automatic parabola instead,
  because the viewer's "not flying" readouts during the countdown make `panel.poll` clear its by-hand flag. With
  Countdown s at 0 it works (sequence playing at T+4.8 s). Not fixed: this session changes no code.

## 2026-11-03 · Wesley (Claude Code)
- `experiments/findings.md`, "The flight box": the free-float setups renamed (`1b_from_net` new, `1c_spin_*`, `1d_roll`,
  `1e_turn_across`) and a finding: started on the net, the chain gets far less clean free-float time than held by
  strings. `experiments/README.md` and `sequences/README.md` updated to the new names.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-11-03 · Wesley (Claude Code)
- **The class simulations fly:** `experiments/findings.md`, "The flight box", now has every setup's result on the flight
  (box, strings, parabola, the plane's pitch, the fall to the net). With its pitch axes across the cabin, the turn is
  predictable from the spin at release; vertical, the plane's spin spoils it. The 2.0 m box is tight for 20 s of free
  float with the leftover g. `experiments/README.md` and `flight_space.md` (the 300 mm buffer under the net, the walking
  deck, the door) updated; `sequences/README.md` says what each sequence needs in the box.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-11-03 · Wesley (Claude Code)
- `experiments/flight_space.md`: people can walk past (the box stays outside the first track, leaving a 0.9 m aisle
  against the 0.508 m needed); the default box is now 2.0 × 1.3 × 1.9 m, built on board from parts no wider than 1 m
  (the door is 1.06 × 1.80 m); the plane's pitch-over added to the g levels.
- `experiments/findings.md`, "The flight box", redone with the plane's pitch modelled: let go from the box, the chain
  keeps the plane's ~2.7°/s and the 30° turn comes out at −5°; the turn's sensitivity to spin about the across axis.
  `experiments/README.md`'s flight plan says so.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-11-03 · Wesley (Claude Code)
- **`experiments/flight_space.md`:** how big a box fits on the Novespace A310 (from `docs/ITF-2025-01-Interfaces-EN.pdf`).
  2.5 × 2.5 × 2.5 m doesn't; the largest on one side of the aisle is ~2.5 × 1.3 × 1.9 m (along, across, high), and a
  one-piece box through the door ~2.5 × 1.0 × 1.75 m. Also the g profile and leftover g the sim now uses.
- **`experiments/findings.md`: "The flight box":** strings hold the 8.5 cm chain through 1.8 g with the servos unloaded,
  but only angled ones hold it sideways; the turn survives the leftover g (−30.1°); the pull-out lands it at 2–3 m/s.
  `experiments/README.md` and `sequences/README.md` (a parabola is ~22 s now) updated to match.
- **For the hardware area:** `spec.toml` `[flight]` changed (details in `hardware/LOG.md`): the A310 numbers, and the box
  and net placeholders replacing the cage.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-11-03 · Wesley (Claude Code)
- **`sequences/README.md`** now splits the sequences into those that play on the bare chain and those written for a
  setup, with what each needs (e.g. `pole_climb.csv` needs the pole in setup `5a_pole_climb`). Every CSV's first `#`
  line is now a complete description, which the control window shows; only comments changed, no angles.
- Setups renamed to one pattern (`5a_pole_climb`, `5b_rod_crawl`, `6a_skater`, `4b_walk_let_go`), also in
  `experiments/findings.md`. The sequence format is unchanged, so nothing for the software area to do.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-10-29 · Wesley (Claude Code)
- **New sequence** `pole_climb.csv`: the bare chain wrapped around a pole climbs it, gripping by squeezing (setup
  `5_pole_climb`, demo button 5). `experiments/findings.md` gains the squeeze-grip numbers.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-10-29 · Wesley (Claude Code)
- **`experiments/findings.md`: "The class simulations".** The six clips' measured results; the stall length per
  gravity (3 / 4 / 6 / 12+ modules at Earth / Mars / Moon / zero g, experiment A's number); a suction cup is sized by
  tipping, not pull (~2.4 N·m: 80 mm, 60 N walks, 40 mm, 20 N peels); the side nozzles roll the chain a little because
  each module's centre of mass sits ~4.8 mm off its axis. `experiments/README.md` updated to match.

## 2026-10-29 · Wesley (Claude Code)
- **New sequence** `rod_crawl.csv`: an inchworm crawl along a rod with a clamp on each end (setup `5a_rod_crawl`).
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-10-29 · Wesley (Claude Code)
- **New sequences** for the thruster clips: `thrust_straight.csv`, `thrust_U.csv`, `thrust_Z.csv`, `thrust_L.csv`
  (fold, a brief burst of both end nozzles via `ee1_n0` / `ee12_n0`, coast).
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-10-29 · Wesley (Claude Code)
- **New sequences** for the suction-cup clips: `inchworm_walk.csv` (an inchworm walk, one foot always holding) and
  `walk_let_go.csv` (the same, letting go too early). They use the `ee1_grip` / `ee12_grip` columns.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-10-29 · Wesley (Claude Code)
- **Shared format: sequences can now carry end-effector columns** after the 24 joint columns: `ee{k}_grip` (1 hold,
  0 let go) and `ee{k}_n0` … `n4` (thruster throttle 0–1). They apply from the start of a row's hold. Documented in
  `sequences/README.md` and the root `AGENTS.md`. **Software needs to:** read them as end-effector commands once the
  real end effectors exist; until then, ignore columns starting with `ee`.
- **New sequences** for the anchored-arm clips: `arm_reach.csv`, `arm_let_go.csv`, `stand_out.csv`.
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-10-29 · Wesley (Claude Code)
- **Shared fact changed: `m1_yaw` can now be a real servo.** In the sim, an optional end-effector module past m1 sits
  on a twist servo, and that servo is `m1_yaw` (same sign as every yaw, ±150°): 23 joints with it fitted, 22 without.
  The sequence format is unchanged; existing sequences keep `m1_yaw` at 0 and still work.
  - Updated: root `AGENTS.md` (shared facts), `sequences/README.md`.
  - **Software needs to:** treat the `m1_yaw` column as a servo command when the chain has the ee1 end effector, and
    ignore it otherwise. End-effector command columns (grip, nozzles) come in a later phase.
- **Added the end-effector design and its phase 1 plan** in `docs/design/` (approved by Wesley 2026-10-29).
- **Checked:** `simulation/verify.py` ALL CHECKS PASSED; details in `simulation/LOG.md`.

## 2026-10-22 · Wesley (Claude Code)
- **Answered a team question in the sim:** one fold vs. loops of folds, in 3D.
  - One fold leaves no lasting turn (0.02°).
  - Pitch-only loops turn the chain about the vertical only (7.4° per loop).
  - A pitch fold plus a twist turns it about its long axis (31.8° per loop).
  - The CG stayed fixed (0.0000 mm) throughout.
  - Added to `experiments/findings.md`.
- **Added `sequences/roll_loop.csv`:** 2 pitch-plus-twist loops, about 64°. Fits one parabola at `--speed 2`.
- **`.gitignore` now ignores `.gstack/`.** The gstack browser keeps logs and a local access token there, which must
  never be pushed to this public repo.
- **Checked:** `roll_loop.csv` at three speeds: 0 contacts, peak servo torque at most 0.99 of 1.5 N·m, CG fixed.

## 2026-10-22 · Wesley (Claude Code)
- **The repo is now public** (Wesley's decision). It includes the course syllabus and the proposal, which names all 8
  team members.
- **Turned on automatic deletion of branches after their pull request is merged.**
- **Root `AGENTS.md`:** now says public, and has a new rule never to commit secrets, personal data or files that aren't
  the team's to share.

## 2026-10-22 · Wesley (Claude Code)
- **The repo is now public** (Wesley's decision). It includes the course syllabus and the proposal, which names all 8
  team members.
- **Turned on automatic deletion of branches after their pull request is merged.**
- **Root `AGENTS.md`:** now says public, and has a new rule never to commit secrets, personal data or files that aren't
  the team's to share.

## 2026-10-22 · Wesley (Claude Code)
- **Published as a private GitHub repo:** https://github.com/wesleyshe/catena.
- **Squash-merge only.**
- **New `verify` check** (`.github/workflows/verify.yml`): runs `simulation/verify.py` on Ubuntu, with software OpenGL
  for the renders, on every pull request and on pushes to main.

## 2026-10-22 · Wesley (Claude Code)
- **Outside physics review of the sim,** plus sim runs of flight conditions. Results are in `experiments/findings.md`
  under "Is the sim good enough for flight?":
  - The core is sound.
  - Spin at release dominates: 1°/s cancels a 30° turn.
  - Battery placement shifts the turn by 9%.
  - Air drag shifts it by 5%.
  - The servo settings shift it by 4% or less.
- **Corrected findings that claimed too much:** they're predictions, the turn depends on speed once the servos lag, and
  the −0.15° per cycle is real.
- **`experiments/README.md`:** experiment A now lists what the sim covers and what the flight plan must handle (IMU rate
  at release, stowing before the 1.8 g pull-out, about 20 s per parabola).
- **`sequences/README.md`:** timing for flight; `reorient_loop.csv` fits a parabola at `--speed 4`.

## 2026-10-22 · Wesley (Claude Code)
- **Rehearsed a day of team work** with hardware, 2 × software and simulation members opening pull requests into
  main. GitHub's merge button was simulated as ignoring merge drivers.
- **Before:** 3 of 4 pull requests hit conflicts, all from:
  - `LOG.md` entries
  - neighbouring status lines in the root `AGENTS.md`
  - render PNGs regenerated on different computers
- **Fixes:**
  - `.gitattributes` merges `LOG.md` with `merge=union` (local merges only).
  - `simulation/renders/` is no longer tracked; the README image moved to `docs/images/module.png`.
  - The root `AGENTS.md` has no status block.
  - Added "Working together (git)" to the root `AGENTS.md`.
- **After:** only 1 pull request needed a person: two software members editing the same line of
  `software/AGENTS.md`.
  - `LOG.md` conflicts on GitHub cleared with `git pull origin main`.
  - Hardware's mass change reached the software code and the sim on the next pull.
  - The stale-mesh check caught a new CAD file pushed without re-exported meshes.

## 2026-10-22 · Wesley (Claude Code)
- **Sync checks:** `hardware/spec.toml` now holds the chain's numbers, which the sim reads and the software should
  read. The sim refuses stale meshes (see `simulation/LOG.md`).
- Updated "Facts every area shares" and the cross-area table to point at the spec.
- Checked: `verify.py` ALL CHECKS PASSED; headless log byte-identical.

## 2026-10-22 · Wesley (Claude Code)
- Reorganised the flat `chain_sim` folder into `hardware/`, `software/`, `simulation/`, `sequences/`, `experiments/`
  and `docs/`, ready to share with the team on GitHub.
- Replaced the single `CLAUDE.md` with `AGENTS.md` files (root + one per area), so any coding agent can read them.
  - Claude Code reads `AGENTS.md` only when there's no `CLAUDE.md`, so don't add one back.
- Moved the professor's physics answers to `experiments/findings.md`.
- Added `experiments/README.md` (experiments A/B/C from the proposal) and `sequences/README.md` (the CSV format).
- Moved `proposal_grouping.png` to `docs/images/`.
- Added a "When a change crosses areas" table to `AGENTS.md`. Nothing syncs hardware → sim → software automatically
  yet, so that table is the safeguard.
- Checked:
  - `simulation/verify.py`: ALL CHECKS PASSED.
  - The headless `fold_sequence.csv` log is byte-identical to before the move.
