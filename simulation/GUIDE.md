# Chain Sim: a guide for first-timers

Chain Sim is the simulation of CATENA, our folding chain: eleven V8.2 modules with a plasma engine at each end. It
flies the chain the way it will fly on the parabolic flight: in our bay on the Novespace A310, lying on the padding
with a crew member beside it through the 1.8 g pull-up, let go in the middle of the bay in zero g, and landing on the
padding in the pull-out. You drive it from a control window with buttons; a 3D viewer shows what happens.

This guide is for clicking. The only typing is the setup you do once. `README.md` has the details behind each part
(commands, the model, the physics choices).

## 1. Install it (once, about 5 minutes)
You need a Mac and a copy of the repo (https://github.com/wesleyshe/catena), for example cloned with GitHub Desktop.

1. **Install uv**, the tool that sets up Python for the sim. Follow https://docs.astral.sh/uv/ (on a Mac with
   Homebrew, `brew install uv` works).
2. **Open Terminal** and go to the `simulation` folder: type `cd ` (with a space), drag the `simulation` folder from
   Finder into the Terminal window, and press Return.
3. **Paste these two commands**, one at a time, pressing Return after each:
   ```bash
   uv venv --python 3.11 .venv
   ```
   ```bash
   uv pip install --python .venv/bin/python -r requirements.txt
   ```
4. **Optional check** (about 2 minutes): `.venv/bin/python verify.py` should end with `ALL CHECKS PASSED`.

That's the last typing. From now on, everything is a double-click or a button.

## 2. Open Chain Sim
Double-click **`Chain Sim.command`** in the `simulation` folder.

- A **Terminal window** opens first. Leave it open: it runs the app, and closing it closes Chain Sim. It also prints
  a one-line summary whenever a sequence finishes or a flight ends.
- The first time, macOS may ask whether Terminal may access the Desktop folder (if the repo is there). Click **Allow**.
  If macOS refuses to open the file at all, right-click it, choose **Open**, then **Open** again.
- Then two windows appear:
  - the **Chain Sim** control window, which stays on top of other windows;
  - the **viewer**, a 3D view of the bay with the chain in it, waiting for **Play**.

To quit, close the control window: the viewer closes with it.

## 3. What the viewer shows
- **The bay:** the pale padding on the floor and the bluer extra padding on top of it (the mat, 70 mm thick), nets on
  three sides (the aisle side and both ends), two white corner posts on the aisle side, and on the other side the
  cabin's starboard wall curving up into the ceiling.
- **The chain:** eleven grey modules with blue C-handles, and an engine at each end: the bottom one on module 1, the
  top one in module 12's place. An engine's nozzle glows light blue while it fires.
- **The crew member:** a see-through figure lying flat on their back on the mat beside the chain, along it, head
  forward, one arm reaching across to the chain by the head (m9) and the other down to it at the waist (m3). The chain
  lies a little forward of the bay's middle so they fit. At zero g they stand up, bring the chain to the middle of the
  bay, let go and fade out, so you can watch the chain on its own.
- **The big text at the top:** a countdown (`T-5` … `T-1`), then where the flight is (section 4).
- **One orange module** (module 2 at first): that's the one the keyboard moves (section 6).

The readouts (numbers on what the chain is doing) are in the control window, not the viewer.

## 4. Your first flight, step by step
1. **Pick a sequence.** In the **Sequence** box, pick a CSV from the list. `fold_sequence.csv` (picked when the window
   opens) folds into an L and a zig-zag in 17 s. The line under the list says what the sequence does.
2. **Pick the start shape.** **Held in the shape of**: the sequence's first row (usually what you want), straight, or
   the loaded setup's. Then click **Rebuild + open viewer**: the viewer restarts with the chain lying on the mat in that
   shape. (Do this after picking a different sequence too, so the chain starts in its first row.)
3. **Set the flight timings** in the **Flight** box, or leave the defaults, which are the A310's: **Level s** 3,
   **Pull-up s** 23, **Zero g s** 22, **Pull-out s** 23, the two ramps 3 and 4 s, **Pull-up g** 1.8, **Nose-up °** 45,
   **Stand up s** 2, **Let go at T+ s** 2.5, **Sequence at T+ s** 3, **Fade out s** 1. T counts from the moment zero g
   is reached. These apply at the next Play, with no Rebuild.
4. **Press ▶ Play.** The take starts from the beginning and runs by itself:

| After Play (defaults) | What happens | Big text |
|---|---|---|
| 0 to 5 s | The countdown; nothing moves. | `T-5` … `T-1` |
| 5 to 31 s | Level flight at 1 g (3 s), then the pull-up: up to 1.8 g as the plane noses up 45°. The chain lies on the mat and the crew member holds it. **This is the stretch where nothing seems to happen.** | `1.8 g  pull-up  -  zero g in 12` |
| T+0 | Zero g is reached. The crew member stands up and brings the chain to the middle of the bay (2 s). | `zero g  T+0` |
| T+2.5 | They let go, and fade out over 1 s. | `zero g  T+2` |
| T+3 | The sequence starts. | `zero g  T+3` |
| T+22 | Zero g ends. In the pull-out the servos go limp and the chain falls onto the padding. | `1.8 g  pull-out` |
| 76 to 79 s | Level flight at 1 g. Then the flight ends, and the **flight** readout says `done:` and how it went. | `1.0 g  level`, then none |

5. **Read how it went.** The **flight** line in the Readouts says when it let go and how fast it was spinning with the
   plane, how close it came to the bay, what it touched first in zero g, and where and how fast it landed. The
   Terminal prints the same line.
6. **Press Play again** for a fresh take. Every take with the same settings comes out the same, because the leftover
   g in zero g (g-jitter) follows its seed.

**Keep the sequence inside zero g.** It starts at T+3 and zero g ends at T+22, so it has about 19 s. Its length,
about rows × (Move s + Hold s), is in the **sequence** readout. A sequence still playing when the pull-out starts goes
limp with the servos.

**To wait less,** either:
- set **Playback x** to 2 or 3. It shows the whole flight faster without changing the physics, and applies at once. If
  your computer can't keep up, the **playback** readout says so (for example `x2 (reaching x0.9)`); or
- shorten **Pull-up s** and **Pull-out s** (7 s is the smallest: their two ramps) and **Level s** (down to 0). With
  those, zero g starts 7 s after the countdown. It changes what the plane does before zero g, so keep the A310's
  numbers for results.

## 5. The control window, section by section
Each box in the window is one section. Some settings act at once, some at the next **Play**, and some only after
**Rebuild + open viewer**, which restarts the viewer with them.

| Section | What it's for | When a change takes effect |
|---|---|---|
| **Setup** | Pick a whole run from the list, and **Load** it: it fills in every field below and reopens the viewer. The lines underneath say what the run shows and what's in it. **Save as...** saves the current settings as a new setup. The list is empty until you save one. | Load: at once |
| **Sequence** | The CSV and what it does; **Held in the shape of**; **Move s** (time between rows), **Hold s** (time on each row), **Speed x** (the moves faster: the physics changes), **Playback x** (shows it faster: the physics doesn't change); **Countdown s** (T-5 … T-1 before each Play; 0 skips it). | The CSV, Move, Hold, Speed: Play. The shape: Rebuild. Playback: at once |
| **Engines** | Fire either engine at a throttle from 0 to 1, or turn it **Off**. Each pushes along the chain, into it, at up to 0.005 N. **Pause**, **Stop** and **Reset pose** turn both off. | At once |
| **Flight** | Every timing of the parabola (section 4), **g in zero g** (0.16 for the Moon, 0.38 for Mars), **Roll °** (90 turns the folds' axis across the cabin), **g-jitter** and its **seed**, which two modules the **Hands** hold, **Air drag**, and the **Spin at release** (deg/s about x, across the cabin, and y and z, the cabin's along and up when level). Then **▶ Play**, **Pause** / **Resume** (the sequence; the flight goes on), **Stop** (ends the flight), **Reset pose** (back on the mat with the crew member, at rest), flying by hand (section 7), **⏸ Pause physics** (freezes everything so you can look around), the camera tick, and **Rebuild + open viewer**. | Timings, jitter, spin: Play. Hands, roll, air drag: Rebuild. The rest: at once |
| **Record** | **Log to logs/** writes a log while ticked; **Screenshot** saves the viewer's view; **Open folder** opens the `simulation` folder in Finder. | At once |
| **Readouts** | What the viewer reports, five times a second (section 6). | |

## 6. Watching: the camera, the keys, the readouts, logs and screenshots
**The camera.** With **Camera turns with the plane** ticked, you watch from the aisle just aft of the bay, turning
with the plane, so the bay looks still while the plane pitches. Untick it to watch from outside, fixed in space: you'll
see the whole bay tilt nose-up and nose-down.

**The mouse in the viewer:** drag with the left button to turn the view, with the right button to move it, and scroll to
zoom. If dragging does nothing, press **Esc** to free the camera first. **Tab** hides the viewer's left panel and
**Shift+Tab** its right one, for more room.

**The keyboard in the viewer** (when no sequence is playing): **PageUp** / **PageDown** choose a module (it turns
orange), **Up** / **Down** bend its pitch joint by 5°, **Right** / **Left** turn its yaw joint by 5° (module 1's turns
the bottom engine, module 12's the top one), and **Space** pauses or resumes the physics.

**The readouts,** in the control window:

| Line | What it means |
|---|---|
| time, physics | Simulated time, and whether the physics is running or paused |
| sequence | The CSV, how far through, and how long it is (flagged if it's longer than zero g); during the countdown, when it starts |
| gravity | The g the chain feels now, in m/s², along the vertical in space (it changes through the parabola) |
| spin | The whole chain's spin about the vertical, in deg/s |
| turned | How far the middle module (m6) has turned since the start, as the cabin's camera sees it |
| turned, space | The same, fixed in space |
| IMU turn | How far the IMU's module (m1 for now) has turned in 3D: what the real IMU will report |
| COM drift, \|L\|, max torque, contacts | How far the centre of mass has moved (in a flight it moves with the turning cabin), the angular momentum, the strongest servo's torque, and how many things touch |
| log | The log file, or off |
| engines | Each engine's push right now, in mN |
| bay gap | How close the chain is to the bay (padding, nets, posts, wall); after the let-go, also the closest since |
| plane | The plane's pitch and how fast it's turning |
| flight | The phase, the g, and T (with how long until zero g, or how much zero g is left); at the end, `done:` and how it went |
| hands | Which modules the crew member holds and how hard they pull, or when they let go; `servos limp` in the pull-out |
| by hand | When flying by hand: what to do next |
| playback | The Playback x setting, and what the computer actually reaches |

**Logs.** Tick **Log to logs/** before (or during) a run, and untick it when you're done. The log is
`simulation/logs/run_<date>_<time>.csv`, one row every 10 ms; the **log** readout shows its name. The columns are listed
in `README.md`, under "Log files".

**Screenshots.** **Screenshot** saves the viewer's 3D view (without the text) to
`simulation/screenshots/shot_<date>_<time>.png`. **Open folder** shows both folders in Finder.

## 7. Flying by hand
You decide when the crew member lets go and when the moves start.
1. Click **✈ Start the parabola (by hand)**. The countdown, level flight and pull-up run as before, and the big text
   adds `(by hand)`.
2. At zero g the crew member stands up and brings the chain to the middle, then keeps holding it. The big text says
   `zero g  T+0  Let go when ready`.
3. Once they're standing (after **Stand up s**), click **✋ Let go now**. (Clicking it before zero g drops the chain on
   the mat at 1.8 g.)
4. The big text now says `Play: the sequence`. Click **Play** and the sequence starts straight away, with no countdown.
   Or drive the chain yourself instead: the keys, or **Fire** the engines.

Let go and press Play early enough that the sequence still fits in the 22 s of zero g. The **by hand** line in the
readouts always says what to do next. **Stop** ends it; the next **Play** flies a fresh parabola by itself.

## 8. Make your own run
A run has two halves, in two files:

| Half | What's in it | Where it lives |
|---|---|---|
| **The sequence** | Only the moves: joint angles, one row per keyframe, plus optional columns that fire the engines | A CSV in `sequences/` |
| **The setup** | Everything else: the sequence and its timing, the shape it's held in, the spin at release, air drag, and every flight timing | A small text file in `simulation/setups/` |

**A new sequence:**
1. Copy a CSV in `sequences/` that's close to what you want, and give it a new name.
2. Open it in Numbers, Excel or a text editor. Each row is 24 angles in degrees, in the order `m1_yaw, m1_pitch, …,
   m12_yaw, m12_pitch`. Pitch goes to ±119°, yaw to ±150°. `m1_yaw` turns the bottom engine and `m12_yaw` the top
   one; `m12_pitch` is always 0. Columns named `ee1_n0` and `ee12_n0` (with a header row) fire the bottom and top
   engine, 0 to 1. The full format is in `sequences/README.md`.
3. Make the first line a `#` comment saying what it does: the control window shows that line.
4. For the flight, keep it to about 19 s (rows × (Move s + Hold s)).

**A new setup:**
1. Load the setup closest to what you want, or start from the window as it opens.
2. Change what you need: the sequence and its timing, the start shape, the Flight fields.
3. If you changed the shape, the hands, the roll or air drag, click **Rebuild + open viewer**. Then **Play**.
4. When you like it, click **Save as...**, give it a name in `setups/` like `turn_with_spin`, and type one line saying
   what it shows. It joins the Setup list.

A setup file only lists what differs from the defaults, so it's short. You can open it in a text editor too; every
setting is described at the top of `setup_file.py`.

## 9. When something goes wrong
- **Nothing happens for half a minute after I click Play.** That's the countdown, level flight and the 1.8 g pull-up:
  zero g starts 31 s after the click with the A310's timings. Watch the big text count down to zero g, or wait less
  (section 4): **Playback x** 2 or 3, or shorter **Pull-up s**, **Pull-out s** and **Level s**.
- **"check the Flight numbers: ..."** Play refused a timeline that can't fly, and the message names the setting by its
  setup-file name: `pullup_s` is **Pull-up s**, `release_s` is **Let go at T+ s**, `start_s` is **Sequence at T+ s**,
  and so on. For example, the pull-up must be at least its two ramps, the let-go must come after the stand-up and
  before zero g ends, and the sequence must start at or after the let-go.
- **"Can't load it: ..."** The setup file has a mistake, and the message names it (a misspelt key, a missing sequence,
  a number that can't play). A setup from before 2026-11-29, such as the class demos, is refused with "was removed in
  the flight revamp": those are for the old sim, on branch `sim/demos-14cm`.
- **The chain starts in the wrong shape.** The shape is set when the viewer opens. After picking another sequence or
  start shape, click **Rebuild + open viewer**.
- **I changed the code (or pulled new code) and nothing changed.** Close the control window and double-click
  `Chain Sim.command` again. Running windows keep the old code; Rebuild isn't enough.
- **"viewer not connected: click 'Rebuild + open viewer'"** The viewer was closed or is still starting. Click
  **Rebuild + open viewer**.
- **The viewer's text is too big or too small on another monitor.** The viewer picks its text size when it opens and
  keeps it when you drag it to another screen. In the viewer's left panel, choose a different size under
  **Option → Font**. Or drag the viewer to the screen you'll use, close Chain Sim and open it again: the viewer reopens
  where it was.
- **The control window covers the viewer.** It always stays on top. Drag it aside, or hide the viewer's left panel with
  **Tab**.
- **The keys don't move the chain.** A sequence is playing and overrides them (**Pause** it first), or it's the
  pull-out, when the servos are limp.
