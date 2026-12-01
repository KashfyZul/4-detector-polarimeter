# Quick reference: re-validating the fiberbench polarimeter against the PAX1000

Bench: DFB laser -> MPC320 -> 50:50 splitter -> { fiberbench (4 detectors, scope, `main.py`) , PAX1000 }.

Folders (relative to `...\detector test\pax vs fiberbench calib`):
- root: `main.py`, `config.py`, `mpc320.py`, `pax1000.py`, `pax_match.py`, `validate.py`
- `pax comparison\`: `cmp_acquire.py`, `cmp_analyze.py`, `runs\` (results)

Replace placeholders with real values: `<id>` = run name such as `20261116_174056`; `1310` = your true laser wavelength in nm (do not type `<nm>`, PowerShell rejects `<`).

---

## 0. Before you start (physical)

- Close Kinesis, the PAX GUI and PC-DSO. Kill stale python processes (they hold COM4 / the scope: "Access is denied").
- Warm the PAX up 15 min (DS15 supply connected).
- Light at the PAX between -40 and +3 dBm.
- Tape down every fibre after the splitter. A moved fibre voids the old calibration (most likely cause of a mismatch).
- Never move the paddles by hand during a run.

## 1. Dry run (about 1 min, no hardware)

```
cd "...\pax vs fiberbench calib\pax comparison"
python cmp_acquire.py --simulate
```
Confirms the tools work on this PC.

## 2. Check each instrument alone

```
python ..\mpc320.py --move
python ..\pax1000.py --wavelength 1310
```
Paddles must move. The PAX must print 5 scans with a power in dBm, DOP near 1.0 and no warnings. Both drivers are untested on real hardware.

If the PAX shows `MMISSING`, "no power", odd DOP, or the demo crashes with `NoneType.__format__`, the PAX is not returning valid data:
```
python -c "import sys; sys.path.insert(0,'..'); from pax1000 import Polarimeter as P; p=P.connect(); p.wavelength_nm=1310; p.diagnose(spin_up=5); p.stop(); p.close()"
```
Fixes in order: (1) power-cycle: unplug USB and DS15, wait 10 s, DS15 first, then USB; (2) check the Thorlabs GUI (close python first); if it also shows no data the unit needs service; (3) check light level and fibre connection (-81 dBm = almost no light). Do not continue until the PAX gives valid scans.

## 3. Validate the fiberbench by itself

- If `config.py` changed (v_max/v_min, darks, `S3_SIGN`) or you recalibrated the detectors, run the detector calibration first, or the comparison measures the old calibration.
- From the root folder run `python main.py` and press `v` (validate signs) with a known circular state. The comparison cannot detect a flipped s3 or s1 (the fitted rotation absorbs it); this is the only check that does.

## 4. Hold test (5 min)

```
python cmp_acquire.py --wavelength 1310 --mode hold --minutes 5
```
Measures noise floor and how fast the fibres wander with paddles still. If the PAX SOP drifts several degrees in 5 min, fix the fibre mounting before the sweep. (Hold mode still opens the MPC320 COM port.)

## 5. Sweep (the real test, about 16 min with pre-scan)

```
python cmp_acquire.py --wavelength 1310 --steps 150
```
First a PAX-only pre-scan (about 450 paddle states, 7-8 min) finds where the paddles put the SOP, then the sweep measures the 150 states most evenly spread on the sphere (total about 16 min). Use `--pool-factor 1` to skip the pre-scan (paddle-space sweep, about 8 min). Accept the beam-blocked dark scan. Analysis runs automatically; read `runs\cmp_<id>_report.md`. Check:

| check | good |
|---|---|
| gain \|alpha\|, \|beta\| | 1 +- 0.03 |
| zero offset | \|c0\| <= 0.02 |
| residual rms | <= 0.02 (about 1.1 deg) |
| analyser axes orthogonal | \|a.b\| <= 0.10 |
| stability (time blocks) | <= 2 deg beyond noise |
| usable steps / detector range / coverage | within limits |

Ctrl+C stops and analyses what was recorded. Re-score old data with `python cmp_analyze.py <steps.csv> --calib current`.

If the pre-scan prints `no reply to MOT_REQ_USTATUSUPDATE`: the MPC320 stopped answering. The script now flushes and
re-probes, then closes and re-opens the COM port by itself, and no longer asks the controller for a status after a
normal move. If it still happens: raise `--pool-pause 1.0` or lower `--velocity 50`; use a short USB cable directly on the PC
(not a hub); disable USB selective suspend (Windows power plan); make sure Kinesis is closed.

## 6. Rebuild the mapping from the new sweep

```
cd ..
python pax_match.py fit "pax comparison\runs\cmp_<id>_steps.csv"
python pax_match.py check
```
Pass the sweep file explicitly: with no path `fit` takes the newest `cmp_*_steps.csv`, which could be a hold run. The `check` row "frame mapping, correct branch" should be about 1 deg median (last run: 0.63 deg median, 4.5 deg 95th percentile). The two rows above it (raw, offsets only) will be far worse: that is expected.

## 7. Run main.py through the correction

Read the PAX GUI's S1, S2, S3 with light and paddles still, then:
```
python pax_match.py run --pax-now=0.31,-0.52,0.79
```
`0.31,-0.52,0.79` is an example: type your own three PAX values (no spaces, keep the `=`). They only select the starting S2 branch. Without them the script starts on `+` (a coin flip).

Compare the printed "SOP in the PAX1000 frame" block with the PAX GUI.
- Each report prints the chosen S1/S2/S3 AND a "mirror candidate". Always compare the PAX's CURRENT values with both. The two are the same fiberbench reading seen from the two sides of the S2 ambiguity, so the mirror can match an earlier PAX value by coincidence: compare only against the PAX reading taken at the same moment.
- PAX matches the mirror candidate: type `f` at the `[ENTER] next` prompt to flip to it (later readings follow that side). `s` re-seeds from the PAX's S1,S2,S3 (type them as `0.31,-0.52,0.79`).
- PAX matches neither: the calibration frame is wrong (a fibre moved since the sweep): redo steps 5-6.
- The default `--branch nearest` shows the candidate closest to the previous reading. It goes wrong when the SOP crosses the alpha-beta plane or changes a lot between ENTER presses (about 20 % of readings wrong at 8 deg per reading in simulation). `--branch track` is only for a continuous stream, not for main.py's one-reading-per-ENTER use.
- `--model quad` uses the second-order model (lower error in cross-validation; `python pax_match.py check` prints both). Default is `linear`. Re-run `fit` first: older calibration files have no quadratic part.
- Other options: `--mode offset` = literal zero-offset-only (stays in the fiberbench frame, will NOT match the PAX).

Plain `python main.py` is never corrected; only the `pax_match.py run` launch is.

---

## 8. Verify pax_match against the PAX on a set of states (optional)

```
python pax_match_verify.py --wavelength 1310 --states 40                              # even over the sphere
python pax_match_verify.py --wavelength 1310 --spread input --states-file my_states.csv   # your own states
```
Run from the root folder after step 6 (needs `pax_match_cal.json`). Defaults to `--model quad`. Even mode first runs a PAX-only
pre-scan to find where the paddles put the SOP, then keeps the states most evenly spread on the sphere. Input mode takes a CSV with
header `p1,p2,p3` (paddle degrees), `s1,s2,s3` (target Stokes) or `az,el` (degrees); with no file it prompts (`p 10 20 30`, `s 0.3 -0.5 0.8`,
`e 35 -10`). Target SOPs are matched to the nearest reachable pre-scanned state. The PAX picks the starting S2 side ONCE, at the first usable state (the anchor; `--anchor each` re-anchors at every state, which makes the S2 side circular). After that pax_match picks the side itself (nearest to the previously shown SOP), and both candidates of every state are logged against the PAX. The verdict uses the better of the two candidates (a calibration check that does not depend on the side); the report separately says how often the side shown was right. With states far apart on the sphere the shown side is often wrong (about half of the states in simulation): that is the S2 ambiguity, not a calibration fault. Output in `verify runs\`:
`verify_<id>_compare.csv` (s1, s2, s3, azimuth, ellipticity for PAX and both candidates, differences, forward check), `_report.md`,
`_plot.png`, plus the raw `_steps/_pax_scans/_fb_frames` files. PASS = 95 % of states within `--tol-deg` (default 5) of the PAX.
Test the plumbing without hardware with `--simulate`.

### Interactive sphere of a verify run

```
python sphere_viewer.py                      # newest verify runs\*_compare_with_arc.csv
python sphere_viewer.py "verify runs\verify_<id>_compare_with_arc.csv"
```
Blue circles = PAX, red diamonds = closest fiberbench vector. Hover a point to highlight it and its partner and print S1, S2, S3, azimuth,
ellipticity of both below the sphere. Left-drag rotates, `f` freezes the selection, arrow keys step through states, `q` quits.
`t` switches trace mode on/off (or start with `--trace`): the path through all states from step 1 to the last step, PAX in blue and
fiberbench in red, as great-circle arcs on the sphere, pale at the start and darker towards the end (square = first state, star = last).
`n` toggles the step numbers.

### Error map: PAX points coloured by the fiberbench error

```
python sphere_viewer_error.py                    # newest verify runs\*_compare_with_arc.csv
python sphere_viewer_error.py "verify runs\verify_<id>_compare_with_arc.csv" --vmax 5
```
Only the PAX points are drawn. Colour = angle to the closest fiberbench vector (blue = smallest, red = largest, colour bar in degrees).
Hover a point for S1, S2, S3, azimuth, ellipticity of PAX and fiberbench, their difference and the angle. Same keys as `sphere_viewer.py`.
`t` (or `--trace`) draws the PAX path from step 1 to the last step as grey arcs, light to dark (square = first, star = last); `n` toggles step numbers.
`--vmin/--vmax` fix the colour scale (a few bad states otherwise compress everything else into blue); `--cmap` changes the colour map.

## Why offset-only correction cannot match the PAX

After the splitter each fibre acts as a fixed rotation on the Poincare sphere, so `s_fb = alpha.u_pax + c1`, `s3_fb = beta.u_pax + c3`. Subtracting c1, c3 leaves the rotation (about 74 deg median error in the last run). `pax_match.py` inverts the full model (offsets, gains, rotation). The fiberbench measures only s1 and s3, so S2 has two mirror candidates; the default `nearest` mode keeps the side closest to the previous reading and `f` / `s` let you correct it by hand; it cannot be resolved from the fiberbench data alone.

## Limits to remember

- The mapping is valid only while the fibres after the splitter and `config.py`'s calibration are unchanged (`run` warns if config.py differs). Otherwise repeat steps 5-6.
- Handedness flips are invisible to this method: use `validate.py` / key `v`.
- The sphere in main.py's GUI still draws both +/-s2 points and may use a different axis convention than the PAX GUI (not verified). Use the printed S1/S2/S3 for comparison.
- The PAX1000 is a reference, not ground truth (accuracy figure unverified; about 0.25 deg is a recollection).

## If it still does not match

Note which step gave the unexpected result and keep `runs\cmp_<id>_report.md`. Most likely causes: moved fibre, wrong S2 branch, detector calibration changed since the fit.

## Command cheat sheet

| purpose | command |
|---|---|
| dry run | `python cmp_acquire.py --simulate` |
| MPC320 test | `python ..\mpc320.py --move` |
| PAX test | `python ..\pax1000.py --wavelength 1310` |
| hold | `python cmp_acquire.py --wavelength 1310 --mode hold --minutes 5` |
| sweep | `python cmp_acquire.py --wavelength 1310 --steps 150` |
| fit | `python pax_match.py fit "pax comparison\runs\cmp_<id>_steps.csv"` |
| check | `python pax_match.py check` |
| corrected main.py | `python pax_match.py run --pax-now=S1,S2,S3` (real numbers); add `--model quad` for the quadratic model |
| offline maths test | `python pax_match.py --selftest` |
| verify vs PAX | `python pax_match_verify.py --wavelength 1310 --states 40` |
