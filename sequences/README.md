# Fold sequences

A fold sequence is a scripted move: a CSV of joint angles, one keyframe per row. The simulation plays these files, and
the robot software should read the same format, so one file runs in both.

**A sequence is only the moves.** Everything else about a run is in a *setup file* (`../simulation/setups/`): the
timing, the shape it starts in, the flight's timeline, the spin at release, the engines' thrust. In the control window,
picking a sequence shows which setups use it.

Every run in the sim flies one A310 parabola: the chain lies on the padding through the 1.8 g pull-up, a crew member
stands up with it at zero g and lets it go in the middle of the bay (at T+2.5 s by default), the sequence starts at
T+3 s, and the pull-out drops it on the padding. So a sequence has about 19 s of the 22 s of zero g (every one of these
times is a setting in the setup's `[flight]`). Sequences are angles, so they play on any module size.

The class demos (setups, and the sequences only they used) are on branch `sim/demos-14cm`, and the sequences that
needed something to hold on to (`stand_out`, `inchworm_walk`, `pole_climb`) on the local branch `sim/grabbing-archive`.
On `main`, `verify.py` flies `1a_turn` from `simulation/checks/setups/`.

| File | What it does | Setups that use it |
|---|---|---|
| `fold_sequence.csv` | Straight → L → straight → zig-zag → straight. `verify.py` uses it, so don't change it without re-running the checks. | `verify.py` |
| `reorient_loop.csv` | Turns the whole chain with no push: 4 shape loops that each end straight, keeping angular momentum at 0 (the "falling cat"). At default timing this takes 65 s; at move 1 s, hold 0.25 s it fits one parabola. The V8.2 chain with its engines turns −39.1° let go at rest (`verify.py` section 10). | `1a_turn` (`verify.py`) |
| `roll_loop.csv` | Rolls the whole chain about its own long axis with no push: 2 loops of an m4 pitch fold plus an m8 twist (a 3D "falling cat"), about 64° on the 14 cm chain (not re-run on V8.2). Default timing takes 33 s; `--speed 2` fits one parabola. Reverse the steps to roll the other way. | |

**Adding one:** put the CSV here and say what it does in its first `#` line (the control window shows that line). If
it needs a particular start shape or timeline, save a setup for it too (see `../simulation/README.md`). The control
window lists every `.csv` in this folder.

## Format
- **Angles:** each row is one keyframe of 24 angles in **degrees**, in the order
  `m1_yaw, m1_pitch, m2_yaw, m2_pitch, …, m12_yaw, m12_pitch`.
- **Header and comments:** a header row naming the columns is optional. Lines starting with `#` are skipped, so use
  them to say what the sequence does.
- **The ends are the plasma engines:**
  - `m1_yaw` turns the bottom engine on m1's yaw servo (±150°). Positive turns the m12 side the same way as every
    other yaw.
  - `m12_yaw` turns the top engine on its own servo.
  - `m12_pitch` has no servo: keep it at 0 (the sim warns if it isn't).
  - Sequences written before the engines leave `m1_yaw` at 0, so they still work.
- **Engine columns** (optional, after the 24 joint columns; the file must have a header row):
  - `ee1_n0` (the bottom engine) and `ee12_n0` (the top one): throttle 0–1. Each pushes along the chain, away from its
    nozzle at the chain's end.
  - A row's values apply from the start of that row's hold (when the joints have arrived) until the next row's hold.
    They don't ease. A missing column leaves that engine as it started.
  - The robot software should read the same columns as engine commands.
- **Ranges:** pitch ±119° and yaw ±150° (`hardware/spec.toml`). The sim clamps targets to these.
- **Playback:** the sim holds each row for `hold` seconds, then eases to the next over `move` seconds with a cosine
  profile. The defaults are `move` 3 s and `hold` 1 s, set by `--move` and `--hold` or in the control window. Targets
  update every 10 ms, like commands on a servo bus.
- **Speed:** `--speed 4` (or **Speed x** in the control window) plays the whole sequence 4× faster.
- **Flight sequences** must fit what's left of zero g after the sequence starts: `zero_g_s` (22 s) less `start_s`
  (3 s) in a setup's `[flight]`. The pull-out turns the servos off wherever the sequence has got to. Faster than about
  3 s per loop the servos can't keep up, and the result changes; see `../experiments/findings.md`.

## Try one
```bash
cd simulation
.venv/bin/python play.py --seq ../sequences/fold_sequence.csv --headless --log logs/fold.csv
```
Or double-click `simulation/Chain Sim.command`, pick the file under **Sequence**, and press **Play**.
