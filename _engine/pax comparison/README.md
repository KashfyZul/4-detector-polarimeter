# PAX1000 vs fiberbench polarimeter

Validates the fiberbench polarimeter (4 detectors + `main.py`) against a Thorlabs PAX1000, using the
MPC320 to drive the light through many polarisation states.

```
DFB --> MPC320 --> 50:50 --+--> fibre --> fiberbench (scope, s1 s3 only)
                           +--> fibre --> PAX1000    (full Stokes)
```

## Fact-check: "the SOP changes are identical, with a constant offset"

**Right in spirit, wrong in form.** After the splitter each path is a fixed, lossless, non-depolarising
fibre. On the Poincare sphere that is a **rotation**, not an additive offset:

    u_pax = R_pax s        v_fb = R_fb s        =>   v_fb = R u_pax       (R fixed)

| claim | verdict |
|---|---|
| The relation between the instruments is fixed and deterministic | **True**, while the fibres after the splitter are undisturbed |
| The *changes* are identical | **Partly.** The *angle between any two states* is identical (rotations preserve it). The changes in s1, s3, azimuth, ellipticity are **not** identical |
| The offset is constant | **Only as a rotation** (3 numbers). A constant additive offset in s1/s3 or in azimuth/ellipticity occurs only for special R (e.g. a pure azimuth shift = rotation about s3) |
| Both instruments see the same SOP up to that | Needs: DOP ~ 1 (DFB: yes), same wavelength, SOP static during each reading, splitter/connector PDL small, fibres taped |

The fiberbench measures only **s1 and s3** (`config.py`: "s2 is NOT measurable"), so a full 3-D rotation
fit is impossible. What is testable, and sharper, is that each measured component is a fixed linear
function of the PAX's full Stokes vector:

    s1_fb = alpha . u_pax        s3_fb = beta . u_pax        (alpha, beta: fixed vectors in the PAX frame)

A correct fiberbench gives **|alpha| = |beta| = 1** (gain), **intercept 0**, **residual = noise**, and
alpha/beta **constant in time**. `test_cmp_simulated.py` demonstrates the physics numerically
(`test_rotation_is_not_an_offset`).

Two limits worth knowing:
* A global **handedness flip** (sign of s3 or s1) between instruments cannot be detected this way: the unknown
  fibre rotation absorbs it. Use `validate.py` with a known circular state for that.
* The PAX1000 is a calibrated reference, not ground truth. Check its accuracy figure on the Thorlabs datasheet
  (I could not retrieve it; order of 0.25 deg is my recollection, **verify**). Splitter/connector PDL of
  0.1 dB can add up to ~0.7 deg.

## Procedure

Prepare: PAX warm-up 15 min with the DS15 supply; light -40..+3 dBm at the PAX; fiberbench at `config.GAIN`;
tape the fibres down **after the splitter**; close Kinesis, the PAX GUI and PC-DSO; never move paddles by hand.

| # | test | command | answers |
|---|---|---|---|
| 0 | dry run | `python cmp_acquire.py --simulate` | tools work on this PC |
| 1 | hold (baseline) | `python cmp_acquire.py --wavelength 1550 --mode hold --minutes 5` | noise floors; how fast the PAX/fibre wander |
| 2 | **sweep (the test)** | `python cmp_acquire.py --wavelength 1550 --steps 150` | gain, offset, residual, stability (~8 min) |
| 3 | drift of the "constant" | `python cmp_analyze.py <hold steps.csv> --fit-from <sweep>_summary.json` | how constant the relation really is |
| 4 | repeat after changes | rerun 2; or `python cmp_analyze.py <run> --calib current` | re-score old data with a new `config.py` calibration |

`--wavelength` is the true laser wavelength in nm (mandatory for the PAX). Add `--port COMx` / `--pax-resource ...`
if auto-detect finds several devices. The sweep offers the beam-blocked session dark scan like `main.py` does
(`--skip-dark` to skip). Ctrl+C stops and analyses what was recorded.

**Sweep design (even on the sphere).** The paddle angles -> SOP map depends on the fibres, so evenly spaced paddle
angles do not give evenly spaced SOPs. Before the sweep, `cmp_acquire.py` runs a **pre-scan**: the paddles visit
`--pool-factor` x `--steps` Halton paddle triples (default 3 x 150 = 450, about 7-8 min on hardware) and the PAX alone records
where each lands. A farthest-point (maximin) selection then keeps the `--steps` states most evenly spread over the sphere
(the anchor counts as already visited); only those get the full measurement. The predicted coverage of the old paddle-space
sweep and the new selection is printed before the sweep starts. `--pool-factor 1` skips the pre-scan (old behaviour).
Extra output: `cmp_<id>_pool.csv` (every pre-scan state, its PAX SOP, `in_sweep` flag). The pre-scan is PAX-only, so it
cannot misjudge the fiberbench, but the paddles repeat to only ~2 deg, so the realised coverage is checked afterwards by the
report's "sphere coverage" row.

Each step: move paddles, wait for the VAVG window, fiberbench block A, PAX scans, fiberbench block B.
The A/B pair brackets the PAX read, so in-step drift is measured and time-skew cancels. The sweep order is
shuffled (seeded) so slow drift is not correlated with position on the sphere; an anchor state is revisited
every 15 steps to measure repeatability.

## Outputs (`runs/`, one set per run)

| file | content |
|---|---|
| `cmp_<id>_steps.csv` | one row per step: paddle angles, PAX Stokes/DOP/power, raw fiberbench volts (A, B, std) |
| `cmp_<id>_pax_scans.csv`, `_fb_frames.csv` | every PAX scan / every scope frame |
| `cmp_<id>_meta.json` | instruments, PAX state, scope scales, **the fiberbench calibration in force**, sweep plan |
| `cmp_<id>_report.md`, `_summary.json`, `_fit.png` | analysis |
| `pax_vs_fb_results.csv` | one appended row per analysed (real) run, for trending |

Raw volts are logged so data survives recalibration, like `logger.py`.

## Reading the verdict

| metric | meaning | default limit |
|---|---|---|
| gain `\|alpha\|`, `\|beta\|` | fiberbench scale; 1 = exactly normalised | 1 +- 0.03 |
| zero offset | intercept of a separate fit | `\|c0\|` <= 0.02 |
| residual rms | s1/s3 units, 0.01 ~ 0.57 deg | <= 0.02 (~1.1 deg) |
| floor | what rms should be from noise alone | rms/floor ~ 1 = noise-limited |
| stability | axis movement between 4 time blocks, **beyond 3 sigma of the fit noise** | <= 2 deg |
| analyser axes orthogonal | `\|a.b\|` = `\|cos angle(alpha,beta)\|`; the **only** check that sees this, a perfect residual does not | <= 0.10 |
| usable steps | steps dropped (clipped detector, low DOP, errors) are reported, never silent | <= 10 % dropped |
| detector range | steps where a detector leaves its stored 0..1 range | <= 5 % |
| coverage | does the sweep fill the sphere | min eig >= 0.1, gap <= 50 deg |

PASS / MARGINAL (some WARN) / FAIL. The limits are my defaults, not a standard: change them with
`--gain-tol --offset-tol --rms-tol --stability-deg --ortho-tol --drop-frac --range-frac` to your accuracy goal.
A non-orthogonal pair means s3 contains s1 content: on a real bench expect this check to be the likeliest WARN;
compare the angle with `linear_input.py`'s a.b. The report also prints a diagnosis:

* **LINEAR error**, gain = 1 - offset: zero offset on one detector. Redo the dark scan, check stray light.
* **NON-LINEAR**: curvature left after allowing gain and offset: inconsistent v_max/v_min between the two
  detectors of an arm (see the per-detector normalised range table), PBS leakage / QWP error, PDL, port mapping.
* **NOT CONSTANT**: the fitted axis moved during the run: fibre drift after the splitter.
* The report also puts the original idea to the test: std of `s_fb - s_pax` next to the rotation-model residual.

## Status

Verified **in simulation only** (`python test_cmp_simulated.py`, 9 tests): the physics claim, axis recovery, a clean
bench passes, planted gain / offset / drift / non-orthogonal faults are flagged **and** correctly attributed,
dropped steps are reported, a noisy-but-stable bench is not called "drifting", hold-mode drift, and paddle retry
under lost MOVE_COMPLETED. An independent code review checked every call into `pax1000.py`, `mpc320.py` and
`cal_common.ScopeReader` against their real signatures; its findings are fixed. `pax1000.py` and `mpc320.py` state
that they are untested on real hardware; run `python ../mpc320.py --move` and `python ../pax1000.py` first.
The simulator's noise is lower than a real bench will give, so expect a larger floor and residual on hardware.
A transient scope/USB/serial error costs one step (5 in a row abort); a paddle that will not move aborts the run.
Whatever was recorded is always analysed.

Reuses `config.py`, `stokes.py`, `calibration.py`, `session_dark.py`, `pax1000.py`, `mpc320.py` and the scope
reader in `../detector calibration/cal_common.py`. Nothing outside this folder was modified.
