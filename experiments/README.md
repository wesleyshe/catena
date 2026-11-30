# Experiments

These are the microgravity experiments we're designing, and what the simulation can predict for each. They come from
`../docs/CATENA Proposal.docx`, which lists more than we expect to fly; scope will narrow during design. All three share
one chain and one set of electronics.

**Sequences vs experiments:**
- A **sequence** (`../sequences/`) is a scripted move: joint angles over time.
- An **experiment** is a question we'll answer in flight. It records:
  - the prediction
  - the procedure: which sequences, at which gravity levels
  - the success criteria
  - later, the flight data next to the prediction

Measured sim results so far are in `findings.md`.

## A. Folding
- **Questions:**
  - Does a chain longer than its 1 g stall length complete its fold in free fall? On the bench it stalls partway.
  - Fold completion vs chain length at 1.8 g, 1 g, 3/8 g, 1/6 g and 0 g, compared with the prediction
    N_max ~ g^(−1/2).
  - Orientation change per fold (from an onboard IMU and video), compared with a pre-flight multibody model.
- **Success, in tiers:**
  1. A chain that stalls on the ground completes its fold.
  2. Its orientation ends within tolerance of the prediction.
  3. Two fold orders reach the same shape at measurably different orientations.
- **What the sim does now:**
  - **Every run is a whole parabola in our bay** (`../simulation/AGENTS.md`): the chain lies on the padding in its
    start shape through the 1.8 g pull-up, a crew member stands up with it at zero g and lets it go in the middle of
    the bay, the sequence plays, and the pull-out drops it on the padding. Every timing is a setting.
  - Moon (0.16 g) and Mars (0.38 g) parabolas: `level_g` in a setup's `[flight]`.
  - Zero-g folds that conserve momentum (a numerical check: the centre of mass stays put to 0.005 mm).
  - The leftover g (jitter) and the plane's pitch rate at release: let go at T+2.5 s, the chain keeps the plane's
    −3.3°/s; extra spin at release is a setting.
  - The IMU's view: its module's 3D attitude and rotation rate in the log (`imu_*` columns) and the `IMU turn` readout.
  - Cabin air drag, and a flag when a sequence is longer than zero g.
  - The plasma engines' thrust at both ends (`ee1_n0`, `ee12_n0` columns, or the Engines box).
  - `reorient_loop.csv` turns the V8.2 chain −39.1° in 4 loops with zero angular momentum, about the vertical only
    (−29.7° let go spinning 0.5°/s). `roll_loop.csv` turns it about its long axis (measured on the 14 cm chain).
  - What moves that prediction, and by how much, is in `findings.md` under "Is the sim good enough for flight?"
    (measured on older chains).
- **Not in the sim yet:**
  - **Prediction ranges.** Repeated runs over release spin, masses and servo settings, so success tier 2 has a
    tolerance.
  - **The plane's measured attitude and acceleration record** in place of the smooth profile (the pitch-over, the
    1.8 g phases and the leftover g are in, above).
- **Flight plan must cover:**
  - Recording the IMU's rate at release. Even 1°/s cancels much of the turn, and a chain let go in the bay keeps the
    plane's pitch rate (−3.3°/s at T+2.5 s). Fly the turn with the pitch axes across the cabin, where that spin adds
    predictably (`findings.md`, "The flight box", measured on an older chain).
  - Stowing the chain before the 1.8 g pull-out. Two modules held out sideways already exceed the servo torque.
  - Sequences inside one parabola, about 20 s.

## B. Manipulation
- **Question:** with one end anchored, can the chain act as an arm?
  - Does it hold a commanded pose at all?
  - Tip repeatability and available tip force.
  - Reach to a target behind an obstruction.
- **Hardware:** this needs an anchored fixture, so it's a separate rig. A stands alone if only one flies.
- **What the sim does now:** nothing. The end effectors (anchors, suction cups, side thrusters) and the rod were
  removed on 2026-11-29 to focus on folding in flight; they're kept on the local branch `sim/grabbing-archive`.
- **Not in the sim yet:**
  - An anchored end, obstacles and a tip-force readout.

## C. Learned body representation
- **Question:**
  - The chain explores combinations of joint motions and records the whole-body response, building a library that
    links actions to consequences.
  - Then damage or alter it, and test whether it can identify the change and find a new strategy with the remaining
    modules.
- **What the sim could offer:** a fast headless runner (`play.py --headless`) to build a simulated library before
  flight. It can also stand in for damage by freezing a joint.
- **Not in the sim yet:** an exploration runner and a damage option.

## Adding an experiment
When an experiment gets concrete, give it a folder here (e.g. `A-folding/`) containing:
- a README with:
  - the question
  - the prediction, with the exact sim command that produced it
  - the procedure
  - the success criteria
  - later, the flight results
- the sequences it uses, placed in `../sequences/` and referenced by name

Log changes in the root `LOG.md`.
