# CLAUDE.md -- context for an AI assistant working in this package

Read this first. It is the hand-over from the sessions that built this package (built 2026-11-30). The deeper
chronology, with numbers, is in `_engine/docs/PROJECT_HISTORY.md`. The end-user manual is `USER_MANUAL.md`.
Everything marked UNVERIFIED below was not checked against hardware or a datasheet; do not present it as fact.

## 1. What this is

A four-detector (division-of-amplitude) **fiberbench polarimeter** that measures S0, s1 and s3 of a fibre-delivered
laser beam, plus the machinery that makes its numbers agree with a **Thorlabs PAX1000** reference polarimeter
("pax_match"). Users run it with `START_POLARIMETER.bat`, which calls `_engine/pax_match.py run --model quad`.

Bench:

```
DFB laser (1310 nm) -> MPC320 paddle controller -> 50:50 splitter -+-> fibre -> fiberbench (4 PDA20CS2 -> MP720681 scope, s1/s3/S0)
                                                                   +-> fibre -> PAX1000 (full Stokes)
fiberbench optics: NPBS -> arm A [PBS] (A_H Right CH1, A_V Bottom CH2);  arm B [QWP][PBS] (B_H Top CH3, B_V Left CH4)
```

- Detector gain setting for the calibration: `GAIN = 20` in `config.py`. Calibration is valid only there.
- Scope: Multicomp Pro MP720681, 100 MHz, USB/VISA, resource pinned in `config.py` (`SCOPE_RESOURCE`, serial 25480073).
- Detectors: PDA20CS2, 11 MHz bandwidth is the datasheet maximum (falls with gain; UNVERIFIED at this gain).

## 2. Package layout and rules

```
CLAUDE.md, USER_MANUAL.md, START_POLARIMETER.bat, CHECK_INSTALL.bat, CHECK_SCOPE_CONNECTION.bat
my_results/                 user logs (cwd of the launcher)
_engine/                    copy of the development folder, layout unchanged (scripts find each other by relative path)
  pax_match.py              THE entry point: main.py + PAX-frame correction (run | fit | check | --selftest)
  pax_match_cal.json        the calibration (linear + quadratic model, fitted 2026-11-17 from cmp_20261117_152519, 161 states)
  config.py                 bench constants (detector v_max/v_min/darks, scope connection, thresholds)
  main.py cli.py stokes.py calibration.py report.py sphere.py logger.py session_dark.py validate.py channel.py
                            the original polarimeter; pax_match monkey-patches cli.stokes / cli.report / cli.input, nothing is modified
  mp720681.py mpc320.py pax1000.py   instrument drivers (scope; paddles; PAX)
  pax comparison/           cmp_acquire.py (sweep), cmp_analyze.py, cmp_common.py, cmp_sim.py, test_cmp_simulated.py, README, runs/
  detector calibration/     detector v_max/v_min calibration scripts, README, logs
  pax_match_verify.py       verify pax_match against the PAX on N MPC320 states; output in verify runs/
  sphere_viewer.py, sphere_viewer_error.py   interactive sphere of a verify run (trace mode: t / n keys)
  check_install.py          used by CHECK_INSTALL.bat;  docs/  quick reference, measured-specification sheet, PROJECT_HISTORY
```

Rules for an assistant:

1. **Never edit the calibration numbers in `config.py` or `pax_match_cal.json` by hand.** `pax_match.run` warns when
   `config.py` differs from the config the fit used (`_cfg_mismatch`).
2. The calibration is a fixed rotation of the PAX frame; it is void if any fibre after the splitter, the detectors, the
   QWP/PBS or the gain changes. Re-calibration needs a PAX1000 + MPC320: see section 6.
3. Paths in the launcher are relative to the package; user logs go to `my_results/` (config.LOG_CSV is relative to the cwd).
4. Windows / PowerShell: `<` is reserved, so placeholders such as `<id>` or `S1,S2,S3` must be replaced by real values;
   `--pax-now=0.31,-0.52,0.79` needs the `=` and no spaces. Keep console output ASCII.
5. Close the PC-DSO software and old Python windows before running anything that opens the scope (COM/VISA "Access denied").
6. Do not claim handedness is validated: `config.S3_SIGN = +1` is commented "UNVALIDATED for the rev 2 arm arrangement".

## 3. The physics and the algorithm (so you do not re-derive it wrongly)

- The fiberbench measures only s1 and s3 (and S0). **s2 is not measurable.** For fully polarised light (|u| = 1) two
  states, mirror images in S2, fit the same (s1, s3).
- After the splitter each fibre is a fixed lossless rotation on the Poincare sphere. So the fiberbench is **not** "the PAX plus a
  constant offset": s1_fb = alpha . u + c1, s3_fb = beta . u + c3, with u the PAX unit Stokes vector. alpha and beta are
  fixed vectors (gain about 1.01), c1, c3 small offsets. Subtracting c1, c3 alone leaves the rotation (median 74 deg error).
- Inversion: u = u0 +/- sqrt(1 - |u0|^2) * g, g = alpha x beta (unit), u0 = A^T (A A^T)^-1 [s1 - c1, s3 - c3]. The quadratic model adds
  features [u1 u2 u3 1 u1^2 u2^2 u1u2 u1u3 u2u3]; cross-validated median error 0.42 deg versus 0.68 deg for linear.
- Error amplification: the component along g comes from a square root of a noisy number, so the error is large where the PAX
  vector lies near the alpha-beta plane (|u.g| small), and the error vector is parallel to g. Measured: |u.g| < 0.1 -> median 3.97 deg,
  max 6.23 deg (5 of 40 states); |u.g| >= 0.6 -> median 0.29 deg, max 0.61 deg. Correlation of error with |u.g| r = -0.63.
  No correlation with paddle move size/direction or in-state drift: it is NOT hysteresis (MPC320 hysteresis acts before the splitter and
  is common to both instruments).
- Branch policies (`--branch`): `nearest` (default; one reading per ENTER, picks the candidate nearest the previously shown one),
  `track` (alpha-beta velocity filter, only for a continuous closely spaced stream: wrong for ENTER-per-reading), `+`, `-`.
  Prompt commands: `f` flips side, `s` re-seeds from the PAX values. The side shown was right for 72 % of states in the real
  40-state verify run (states ~28 deg apart). **Always compare the PAX's current value with BOTH the shown and the mirror candidate.**
- "Verdict" numbers use the better of the two candidates (tests s1, s3 and |S2|, independent of the side).

## 4. Calibration state (as shipped)

- `pax_match_cal.json`: source `cmp_20261117_152519_steps.csv`, 161 states, 1310 nm, created 2026-11-17T16:09:45.
  Linear: alpha ~ (0.6028, -0.5254, 0.6192), beta ~ (0.1370, -0.6121, -0.7861), c1 -0.0062, c3 +0.0103, gains 1.011 / 1.006,
  angle(alpha, beta) 94.7 deg; residual rms 0.0070 / 0.0095 (linear), 0.0034 / 0.0038 (quad).
- Verification (`_engine/verify runs/verify_20261117_171150_*`, 40 sphere-even states, quad, anchored once from the PAX):
  best-of-two median 0.50 deg, 95th pct 4.02 deg, max 6.23 deg; within 1/2/5 deg: 70 / 90 / 97.5 %; verdict PASS. Forward-check
  residual rms 0.0045 (s1), 0.0050 (s3).
- An earlier sweep (`cmp_20261116_174056`) gave very different alpha, beta (alpha ~ (0.82, 0.59, 0.12)): the fibre rotation changed
  between the two sweeps. The cause (a moved fibre or similar) was not established. This is why the manual stresses taping the fibres.

## 5. Timing facts (measured on this bench)

- PAX1000, mode H512: scans 16-17 ms apart (about 59 Hz); the revolution counter advances by 1 per scan. The timestamp unit is
  assumed to be ms (UNVERIFIED). Higher rates (driver notes: 50-400 Hz with the DS15 supply) were not tried; the scripts never request one.
- Fiberbench via `:MEASure:VAVG?` polling: about 165 ms per 4-channel frame in the sweeps (fast reader in `detector calibration/cal_common.py`);
  `cli.get_voltage` (what the interactive program uses) is slower (scope.settle 0.25 s after every write, >1.3 s per frame). The limit is the
  scope's one-channel-at-a-time measurement engine, not the 100 MHz / 11 MHz analogue bandwidths. Waveform fetch or deep-memory burst capture
  could be much faster (UNVERIFIED, untried).

## 6. Typical tasks

All commands from `_engine/` (PowerShell), with the scope/PAX/MPC320 free. Replace `<id>` with a real run name such as `20261117_152519`.

| task | command |
|---|---|
| check install / maths | `python check_install.py`;  `python pax_match.py --selftest` |
| run the polarimeter | `python pax_match.py run --model quad --pax-now=0.31,-0.52,0.79` |
| dry run of the sweep tools (no hardware) | `cd "pax comparison"; python cmp_acquire.py --simulate` |
| re-calibrate vs PAX | `cd "pax comparison"; python cmp_acquire.py --wavelength 1310 --steps 150`, then `cd ..; python pax_match.py fit "pax comparison\runs\cmp_<id>_steps.csv"; python pax_match.py check` |
| verify vs PAX | `python pax_match_verify.py --wavelength 1310 --states 40` (needs a fresh fit; output in `verify runs/`) |
| view a verify run | `python sphere_viewer.py [file] [--trace]`; `python sphere_viewer_error.py [file] [--vmax 5] [--trace]` |
| detector calibration | see `detector calibration/README.md` (re-do if the detectors, gain or alignment change) |

Full step list with pass criteria: `_engine/docs/QUICK_REFERENCE_pax_vs_fiberbench.md` (written for the development folder; paths in it
are relative to the folder that now corresponds to `_engine/`).

Sweep pass criteria: gain |alpha|, |beta| 1 +- 0.03; offset <= 0.02; residual rms <= 0.02; analyser axes |a.b| <= 0.10; stability <= 2 deg.

## 7. Known issues, history of bugs, open items

- **Fixed:** `Paddles._move` in `pax comparison/cmp_acquire.py` used the position in MPC320 MOVE_COMPLETED, which is the position BEFORE the move,
  so the bookkeeping lagged one move (and a needed move could be skipped when a target repeated a position from two moves earlier). Now it uses the
  commanded (snapped) value. Test: `test_paddle_bookkeeping_ignores_stale_move_completed`. Runs made between that change and the fix
  (`cmp_20261117_152519`, `verify_20261117_171150`) have wrong logged "actual" paddle angles (cosmetic: PAX and fiberbench still measured the same
  physical state). One state of `cmp_20261117_152519` (step 145) had a skipped move: the likely cause of its 32 deg anchor-revisit outlier.
  The calibration fit is unaffected because it uses PAX-versus-fiberbench pairs only.
- MPC320 comms: `MOT_REQ_USTATUSUPDATE` timeouts occurred during long pre-scans; the scripts now avoid status requests after normal moves and recover with
  flush / re-probe / COM re-open (`--pool-pause`, `--velocity` help).
- main.py's one-reading-per-ENTER interactive use makes the S2 side unreliable (section 3). The launcher cannot fix this; it is the S2 ambiguity.
- Opening the MPC320 in hold mode is unnecessary (an unanswered idea: make hold mode skip the MPC320 connection).
- The session dark scan is followed immediately by measurement 1: an unblock delay corrupts reading 1 only.
- The sphere in the polarimeter GUI draws (s1, +/-y, s3) and may use a different axis convention from the PAX GUI (UNVERIFIED).
- PAX1000 accuracy figure not retrieved from the datasheet (about 0.25 deg is a recollection; UNVERIFIED).
- `pax1000.py` / `mpc320.py` drivers: the PAX once returned MMISSING/no data (motor/power fault). The remedy suggested then was: `Polarimeter.diagnose()`, power-cycle (DS15 first, then USB), check the light level; whether that cured it was not reported back.
- Ideas not done: waveform-fetch fast reader; error map/figure (error versus |u.g|); a `--pax-rate` option; a calibration that rotates the fibres to move the weak band.

## 8. How to help the user well

- The user works on Windows with PowerShell, in a corporate environment; give commands they can paste, with real values filled in.
- Explain the S2 ambiguity whenever the PAX and the fiberbench disagree: check the mirror candidate before suspecting calibration.
- Quote only numbers present in this package; say when something is UNVERIFIED. Prefer the verify-run statistics in section 4.
- Do not modify `_engine/` files unless asked; if you must change a script, keep its layout and re-run `python pax_match.py --selftest`
  and (for `pax comparison/`) `python test_cmp_simulated.py` (13 tests, need numpy and matplotlib; no hardware).
- Package self-test performed at build time: `check_install.py` PASS except pyvisa (not present in the build sandbox); `pax_match.py --selftest` OK;
  an end-to-end `pax_match run --model quad --pax-now=...` against a fake scope ran, logged to the cwd and answered `f`.
  The `.bat` launchers were reviewed but could not be executed in the Linux build sandbox: if one misbehaves on Windows, fix it
  (cmd quirks: avoid parentheses inside `if` blocks, keep CRLF line endings).
