# Detector calibration (v_max / v_min for the 4 photodiodes)

Recalibrates `v_max` and `v_min` of A_H (Right), A_V (Bottom), B_H (Top), B_V (Left)
after the setup was repositioned. Channel numbers, gain and the old values are read
from `../config.py`; the scope is read exactly the way `cli.py` reads it
(`:MEASure:SOURce CHn` + `:MEASure:VAVG?`, DC coupling, same vertical scale), so the
new numbers are valid for the live polarimeter.

## Which setup? -> MPC320, if your source can go through fibre

| | MPC320 (`cal_mpc320.py`) | Hand-rotated QWP + HWP (`cal_manual.py`) |
|---|---|---|
| Time | about 2-4 min, unattended | 10-20+ min, you at the bench |
| Null accuracy | search converges to ~2 mV (noise-limited) | depends on your hand; nulls are only 0.1-1 % of full scale |
| Disturbs the alignment | no, nothing touched | yes: turning free-space plates can walk the beam on the detectors, right after you repositioned the setup |
| Can reach every SOP | yes, 3 paddles (QWP-HWP-QWP) reach any SOP even from a non-linear source | 2 plates reach every SOP only if the source is (nearly) linear |
| Repeatable / loggable | angles of every extreme are logged | only timestamps |
| Needs | source in single-mode fibre, MPC320 USB, `pyserial` | nothing extra |

Both save the same CSVs, so you can cross-check one against the other.

**Use the manual script if** the source is free-space only (no fibre path), or the wavelength is outside
the MPC320's specified range (its paddles then do not make a QWP/HWP/QWP and some extremes may be
unreachable; the script warns if v_max comes out low).

### What the MPC320 route requires
1. Source -> standard SMF (not PM fibre) -> MPC320 paddles -> fibre collimator -> polarimeter input.
   The collimated beam must enter the polarimeter in the same position, direction and power as in
   normal use: the calibration is of the polarimeter, so only its own input conditions matter.
2. Secure the fibre after the MPC320 (tape it down); moving it changes the SOP during the run.
3. Any free-space QWP/HWP still in the path: leave them untouched at any fixed angle.
4. Close Kinesis and the vendor PC-DSO software (they hold the COM / USB ports).
5. `pip install pyserial pyvisa`. First check the link: `python ../mpc320.py --move`
   (nudges paddle 1 by +10 deg and back).
6. Detector gain at `config.GAIN` (20), source warmed up and at normal power.
7. Run: `python cal_mpc320.py --timebase 1.0ms` (add `--port COM7` if auto-detect finds several).
   Do not touch the paddles by hand, ever.

### What the manual route requires
1. Same gain / warm-up / PC-DSO-closed checklist. Keep your hands off the table except for the two plate mounts.
2. Run: `python cal_manual.py --timebase 1.0ms`. Leave the plates still during the 10 s start-up check, press ENTER.
3. Watch the live table: for each detector it shows the best max and min so far and how long ago each last improved.
   - Rotate the HWP slowly through 180 deg: A_H / A_V swing between max and min.
   - Park the HWP where A_H is about A_V, then rotate the QWP through 180 deg: B_H / B_V swing.
   - Trim each null: creep both plates until that channel's `now` value bottoms out (its partner in the arm is
     then at max). Do this for all four nulls.
   - Press ENTER once all eight `improved ago` counters are past ~20 s.
4. A hand-found null is an upper bound. If a `v_min` is well above the old one, creep that channel down and re-run.

## How the fast search works (MPC320)
Every state visited is read on all four channels, so each visit updates all eight extremes.
1. Coarse scan: snake-ordered 4x4x4 grid of paddle angles (one paddle moves per step).
2. Refine: for each of the 8 extremes, coordinate search with parabolic interpolation, steps 12 / 4 / 1.5 / 0.5 deg.
   Nulls are refined first (sensitive) and their partner maximum then starts warm.
3. Confirm: revisit each extreme and average N settled readings (removes the low bias that "min of a noisy
   stream" gives). The CSV reports the confirmed mean; the best raw value is kept alongside.

Why reading is fast (both scripts): `Oscilloscope.write()` sleeps 0.25 s after every write, which made
a 4-channel read take over 1 s. During the run `scope.settle` is 0, `:MEASure:TIMer` is 20 ms
(default 200 ms), and the wait after a channel switch is 40 ms, giving ~0.2 s per 4-channel frame.
**Stale-read guard:** asking too soon after a source switch returns the previous channel's number, which would
silently corrupt the extremes. A start-up timing check compares fast vs slow reads and doubles the wait
if they disagree. (`--no-timing-check` skips it; not recommended.)

**`:MEASure:TIMer` lesson (real-bench finding):** the driver's `measure.timer` setter sends `20.0ms`, and this
firmware does not honour the unit suffix, so VAVG refreshed only every ~20 s and a whole search ran on frozen
readings. The scripts now send plain seconds (`0.02`, as `scope_control/basic_session.py` does), read the value
back, print it (`:MEASure:TIMer = 20 ms`), and refuse to run if the refresh is slower than 1 s.
`--measure-timer 0.2 --src-settle 0.3` is the slow-but-safe fallback. If you ever see readings that sit identical
for many frames and then jump, run `python diag_response.py static`.

**Vertical scale / clipping (real-bench finding):** the scope's ADC saturates at 127 codes = 5.08 divisions, and one
code is (V/div)/25. `cli.py` picks the scale with `max(0.2, v_max/4)` snapped to the NEAREST step, which gives
1 V/div for the B channels, so Top and Left clip at 5.08 V (their old v_max were 5.56 and 5.8). The calibration
scripts therefore use `--scale-rule headroom` (the smallest scale that cannot clip, 2 V/div for all four) and
print a warning where this differs from `cli.py`. The live polarimeter must use the same scale as the
calibration, so make the matching change in `cli._configure_once` (see the chat notes / below).

**Timing check and drift:** the stale-read check classifies instead of using a tight tolerance (a 5 mV tolerance
failed on a bench with ~10 mV/s fibre drift and inflated src_settle to 1.28 s, making a run 25x slower). src_settle
is capped at 0.32 s. Before moving, the script prints the polarisation drift it can see (a lower bound). Each
extreme is re-searched locally (`--polish`) right before it is confirmed so it follows drift. In simulation: null
error ~3 mV up to ~0.2 deg/s of real drift, ~30 mV at 0.4, unusable above ~0.6. Tape the fibre after the MPC320.

## Outputs (in this folder, or `--out-dir`)
- `detector_calibration_results.csv`: one row per detector per run, appended. Columns include `v_max`, `v_min`,
  `span`, best-seen values, confirm std-dev, the paddle angles of each extreme, the old values and % change.
- `raw_<runid>_mpc320.csv` / `raw_<runid>_manual.csv`: every frame read.
- The console prints a table, a CHECKS block (overflow/clipping, large change vs the old values, nulls inside
  the noise floor) and ready-to-paste `v_max=..., v_min=...` values for `config.py`. Nothing edits `config.py`
  for you. `v_dark_bg` / `v_dark_tr` are not remeasured; they do not affect s1/s3, only the extinction diagnostics.

## Dry run and self-test (no hardware)
- `python cal_mpc320.py --simulate`, `python cal_manual.py --simulate`
- `python test_simulated.py` compares both against a model bench with known true extremes (`sim_hardware.py`).

## Status / caveats
- Verified against the simulator only. `mpc320.py` states in its own docstring that it is untested on real
  hardware, so do the `--move` check and watch the first run.
- Move times in the simulator are assumptions (400 deg/s, 60 ms overhead); expect real runs to be
  somewhat slower than the simulated ~105 s.
- The vertical scale rule is copied from `cli.py` (`max(0.2, v_max/4)`). If the scope reports OVERFLOW at a
  maximum, the script says so; raise that channel's scale in both places.
- Slow scope timebase makes every move wait for the VAVG window to refill; use `--timebase 1.0ms`
  (restored afterwards; DC levels are unaffected).

## Start-up dark scan in main.py (session_dark.py)

Each time `main.py` runs, right after the scope connects, it offers a ~10 s scan of the beam-blocked
dark (`v_dark_bg`) of all four detectors. Press ENTER to scan (beam blocked, detectors uncapped) or `s`
to skip. The result is subtracted from **live readings only** (`calibration.normalise`); `v_max`,
`v_min`, `v_dark_bg`, `v_dark_tr` in `config.py` are never modified and the diagnostics still use them.
`SESSION_DARK_MODE = "delta"` (default) subtracts `session dark - config v_dark_bg`, because `v_min` /
`v_max` already contain the old dark; `"absolute"` subtracts the whole dark. Settings are in
`config.py` section 2b; every accepted scan is appended to `session_dark_log.csv`. Offline test:
`python test_session_dark.py`.

## linear_input.py -- exact H / V input with the MPC320, and a.b check

`python linear_input.py [--b-poles] [--park H|V] [--simulate]`. Finds the arm-A poles (A_H max = linear H,
A_H min = linear V) with the same search as `cal_mpc320.py`, parks the paddles at the chosen pole and prints
`a.b`, the cosine of the angle between the two analyser vectors (arm B split at an exact H/V input). A non-zero
`a.b` is what lets s1^2+s3^2 exceed 1 (`rho_max = sqrt(1+|a.b|)`). Resolution about +/-0.03-0.05 per estimate.

## hwp_sweep_log.py -- free-space HWP sweep, logs n / s1 / D, fits QWP alignment

`python hwp_sweep_log.py [--step 10] [--samples 8] [--dark-scan] [--tag "QWP at 44.5"]`. Prompts for each HWP
angle (0..90 deg), averages all four photodiodes, writes `hwp_sweep_<runid>.csv` (raw V, n, s1, D, s3) row by row
and appends the fit (`c0`, in-phase `p`, quadrature `q`, QWP error `delta`) to `hwp_sweep_fits.csv`.
