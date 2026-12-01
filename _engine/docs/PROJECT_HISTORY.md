# Project history: PAX1000 versus fiberbench polarimeter

Chronological record of what was asked, built, found and decided, written for whoever (human or assistant) continues the work.
Short context is in `../../CLAUDE.md`. Dates are 2026. Runs named `cmp_<date>_<time>` are in `pax comparison/runs/`; `verify_...` in `verify runs/`.

## 1. The question that started it (16 Nov)

Bench: DFB laser -> MPC320 -> 50:50 splitter -> {fiberbench (4 detectors, 4-channel scope, main.py), PAX1000}. The owner expected the two
instruments to show "identical SOP changes with a constant offset" and wanted to validate the fiberbench against the PAX.

**Fact-check result:** right in spirit, wrong in form. After the splitter each fibre is a fixed lossless rotation on the Poincare sphere,
not an additive offset. The angle between any two states is preserved; the individual s1, s3, azimuth, ellipticity are not equal. Because the
fiberbench measures only s1 and s3, a 3-D rotation fit is impossible; what is testable is s1_fb = alpha.u + c1, s3_fb = beta.u + c3 with
|alpha| = |beta| = 1, intercept 0, residual = noise, alpha/beta constant in time. A global handedness flip cannot be detected this way (the fitted
rotation absorbs it): only a known circular state (`validate.py`, key `v`) can.

## 2. Toolchain built (16-17 Nov)

- `pax comparison/cmp_acquire.py`: drives the MPC320 through states, reads PAX scans and fiberbench frames, logs `cmp_*_steps.csv`; modes sweep and hold
  (hold = paddles still, measures noise floor and wander); `--simulate` for a hardware-free dry run. `cmp_analyze.py` fits alpha, beta, offsets and writes
  a report with pass/fail checks. `cmp_common.py` has shared maths (Halton points, sphere-even selection, coverage, CSV helpers).
  `test_cmp_simulated.py` (13 tests) and `cmp_sim.py` / `detector calibration/sim_hardware.py` simulate the instruments.
- Test angles were originally Halton points in paddle space. They were revised to fill the **sphere** evenly: a PAX-only pre-scan of about 450 paddle
  states (`--pool-factor`, `--pool-scans`, `--pool-pause`) builds a pool, then farthest-point (maximin) selection picks the states. `--pool-factor 1` skips it.
- `pax_match.py`: fit, check, run (see CLAUDE.md section 3). Added the quadratic model on request ("the offset may not be linear across all values"). The reply
  to "is a constant offset added to s1 and s3, is it truly constant?" was: the offsets c1, c3 are fitted intercepts (averages), the dominant effect is the rotation
  and the quadratic terms roughly halve the cross-validated error.
- `pax_match_verify.py`: runs N MPC320 states (sphere-even or user-input: paddle angles, target Stokes or az/el), logs both mirror candidates against the PAX
  for s1, s2, s3, azimuth, ellipticity. Anchoring from the PAX is done ONCE at the first usable state (an earlier version anchored at every state, which makes the
  S2 side circular; the owner asked for once-only and it was changed).
- `QUICK_REFERENCE_pax_vs_fiberbench.md`: steps 0-7 re-validation procedure.
- `fiberbench_measured_specifications.docx`: the verify results laid out like the PAX1000 technical-data table.
- The verify CSV was extended with `closest_*` columns (closest candidate, the angle to the PAX, and the arc/chord length to where the fiberbench vector crosses the unit sphere); saved as
  `verify_20261117_171150_compare_with_arc.csv` (the original `_compare.csv` was locked by another program and left unchanged).
- `sphere_viewer.py` (PAX blue circles, fiberbench red diamonds, hover to see both, trace mode) and `sphere_viewer_error.py` (only PAX points coloured by the
  angle to the fiberbench vector; blue small, red large; trace mode).

## 3. Problems met, and how they were resolved

| problem | resolution |
|---|---|
| `<nm>` / `S1,S2,S3` typed literally in PowerShell | they are placeholders; PowerShell reserves `<`; type real values |
| COM4 "Access is denied" | another program (Kinesis or an old python) holds the MPC320 port; close it |
| `pax1000.py` demo crash `NoneType.__format__`, `MMISSING` | the PAX returned no valid data (motor/power fault); remedy suggested: diagnose, power-cycle DS15 then USB, check light |
| MPC320 `TransportError: no reply to MOT_REQ_USTATUSUPDATE` during the pre-scan | status requests after moves removed; added flush, re-probe, COM re-open recovery (`pad.recover()`) |
| `track` branch policy wrong for main.py's one-reading-per-ENTER use | `nearest` became the default; `f` flip and `s` re-seed commands added; residual wrong-side rate is the inherent S2 ambiguity |
| owner saw increasing mismatch with the PAX after the starting SOP | the owner traced it to comparing against the wrong S2 candidate: the mirror candidate matched some earlier PAX readings by coincidence. Compare the PAX's current value with both candidates |
| the pre-scan broke `test_bench_scenarios` (drift test) | tests force `--pool-factor 1` |
| original verify CSV locked (EPERM) | wrote `_compare_with_arc.csv` instead |
| stale paddle positions in `Paddles._move` | see section 4 |

## 4. The stale-position bug (found 18 Nov, fixed)

The recovery change stopped asking the controller for a status after each move and instead stored the position found in MOVE_COMPLETED. That message carries the
position **before** the move. Logged "actual" paddle angles were therefore one move behind (equal to the previous commanded value in about 99-100 % of states,
versus 0 % before the change), and a move could be skipped when a target equalled the position two moves earlier. Fix: take the commanded (snapped) value; ask the
controller only after a lost completion. Regression test added (a fake controller that reports pre-move positions; it fails on the old behaviour).
Affected: `cmp_20261117_152519` (one skipped move at step 145, which explains the 32 deg anchor-revisit outlier) and `verify_20261117_171150` (no skipped moves; wrong logged
angles only). `cmp_20261116_174056` predates the change and is clean. The fits are unaffected (PAX versus fiberbench pairs).

## 5. Results

- Fit `cmp_20261117_152519` -> `pax_match_cal.json` (numbers in CLAUDE.md section 4).
- Verify run `verify_20261117_171150` (40 states, quad): best-of-two median 0.50 deg, 95th percentile 4.02 deg, max 6.23 deg. The candidate actually shown was right for
  29 of 40 states (72 %), first wrong at state 21: S2 ambiguity, not calibration.
- **Trend/region analysis (18 Nov):** the error is largest for PAX vectors near the great circle perpendicular to g = (0.781, 0.551, -0.293) (az 17.6 deg, el -8.5 deg), the band |u.g| < 0.1
  (about 10 % of the sphere): median 3.97 deg, max 6.23 deg (5 states). Away from it (|u.g| >= 0.6): median 0.29 deg, max 0.61 deg. The error vector is almost parallel to g (the unmeasurable
  direction). Correlation error versus |u.g| r = -0.63. No dependence on move distance, move direction, SOP step or in-state drift; no strong octant dependence. A +0.41 correlation of error
  with state number is an artefact of visiting order. Hysteresis is not the cause: MPC320 hysteresis acts before the splitter, so it is common to both instruments.
- g defined: the unit vector perpendicular to both analyser axes, g = alpha x beta; the fiberbench is blind along g.
- **Timing (19-25 Nov):** PAX H512 scans 17 ms apart (59 Hz) in the logged runs; fiberbench about 165 ms per frame (VAVG polling). So the fiberbench as read today is about 10 x slower than the PAX, although the
  analogue chain (11 MHz detector bandwidth at its maximum, 100 MHz scope) allows far higher rates through waveform capture. Not implemented.

## 6. Packaging (30 Nov)

This package was assembled from the development folder: the scripts and data were copied unchanged into `_engine/` (the development folder was left untouched),
with `check_install.py`, three launchers and the documents added. The launcher runs `pax_match.py run --model quad` with `my_results/` as the working directory so the CSV
logs land there. Tests at build time: `pax_match.py --selftest` OK; an end-to-end run against a fake scope worked; the `.bat` files could not be executed in the Linux build
environment. `test_cmp_simulated.py` was run in the development folder before the copy (13/13 passed).

## 7. Decisions worth remembering

- The verdict uses the better of the two candidates so that it measures the calibration independently of the S2 side.
- Quadratic model is the shipped default in the launcher (lower cross-validated error); the linear model is the `pax_match.py run` default if run by hand.
- The polarimeter program was left unmodified; pax_match patches it at run time.
- Session dark scan: delta mode (only the change in zero since calibration is subtracted); `config.CH` is never modified.

## 8. Open items

See CLAUDE.md section 7 (fast waveform reader, `--pax-rate` option, hold mode without MPC320, error map figure, handedness validation, verifying the PAX accuracy figure and timestamp unit).
