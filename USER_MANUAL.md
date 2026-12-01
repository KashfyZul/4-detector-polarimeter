# Fiberbench Polarimeter: User Manual

For a new user. You do not need to read or edit any code. Everything you need is in this file and in the
three double-click launchers next to it.

Package contents:

| item | what it is |
|---|---|
| `USER_MANUAL.md` | this manual |
| `START_POLARIMETER.bat` | **starts the polarimeter** (the pax_match version, see section 1) |
| `CHECK_INSTALL.bat` | checks that this PC has everything installed (no instrument needed) |
| `CHECK_SCOPE_CONNECTION.bat` | lists the USB instruments the PC can see, to find the oscilloscope |
| `my_results\` | your measurement logs (CSV) appear here |
| `CLAUDE.md` | background for an AI assistant (Claude) that is opened in this folder; you can ignore it |
| `_engine\` | all scripts, calibration and data. **No need to open or edit anything in it.** |

---

## At a glance (the normal session)

1. Make sure nothing after the 50:50 splitter has been moved, the laser is on and stable, and the PC-DSO
   oscilloscope software is closed.
2. Double-click `START_POLARIMETER.bat`.
3. If you know the current polarisation (S1,S2,S3 from a PAX1000 GUI), type it as `0.31,-0.52,0.79` (commas, no
   spaces). Otherwise press ENTER.
4. At the dark scan: **block the beam, press ENTER, and unblock the beam as soon as the table appears**
   (measurement 1 starts straight after the scan).
5. Press ENTER for each new reading. Read the block headed `SOP in the PAX1000 frame`. Type `q` to finish.

Read section 5 before you trust the sign of S2.

---

## 1. What this instrument measures

The fiberbench is a four-detector (division-of-amplitude) polarimeter:

```
laser --> 50:50 non-polarising splitter --+--> [PBS]        --> detectors Right (A_H), Bottom (A_V)   arm A, no QWP
                                           +--> [QWP] [PBS]  --> detectors Top (B_H), Left (B_V)       arm B
```

Four amplified photodetectors (PDA20CS2) feed four oscilloscope channels (Right = CH1, Bottom = CH2, Top = CH3,
Left = CH4). The program reads the four DC voltages and turns them into normalised Stokes parameters.

- It measures **S0** (total power), **s1** (horizontal versus vertical) and **s3** (right versus left circular).
- It **cannot measure s2** (45 deg versus 135 deg linear). Given s1 and s3, fully polarised light has two
  possible states that differ only in the sign of s2. This is the single most important limitation of the
  instrument. Section 5 explains how it is handled.

### What "pax_match" means

`START_POLARIMETER.bat` runs the **pax_match** version of the program. It is the normal polarimeter program plus
a correction that was calibrated against a Thorlabs PAX1000 polarimeter. The correction exists because the
fibres in front of the fiberbench and in front of the PAX1000 turn the polarisation by a fixed, different amount.
Plain s1 and s3 from the fiberbench therefore do not equal the PAX1000's S1 and S3. pax_match undoes that turn
and shows the result **as the PAX1000 would have displayed it** ("the PAX1000 frame"), and it also gives S2.

The correction is only valid while the fibres after the splitter and the detector settings are exactly as they
were at calibration (section 8).

---

## 2. What you need

Hardware, as built on the bench:

- DFB laser, whatever sets the polarisation states you want to measure (on the calibration bench: an MPC320 paddle controller),
  and a 50:50 splitter, with a fibre collimator delivering the beam to the fiberbench input.
- The fiberbench (NPBS, QWP, two PBS, four PDA20CS2 detectors). The gain switch setting the calibration was made at is
  `GAIN = 20` (see `_engine\config.py`). Do not change the detector gain: the calibration is valid only at that setting.
- Multicomp Pro MP720681 oscilloscope, connected to the PC by USB.
- Optionally a PAX1000 on the other splitter output. It is used only to tell the program which S2 side to start
  on, and to re-calibrate. It is not needed to run the polarimeter.

Software on the PC (already installed on the bench PC):

- Python 3 (python.org; tick **Add python.exe to PATH** in the installer).
- Packages: `pip install numpy matplotlib pyvisa`.
- A VISA backend for USB instruments: NI-VISA, or `pip install pyvisa-py pyusb`.

**Check the PC first:** double-click `CHECK_INSTALL.bat`. It prints PASS, FAIL or WARN for each requirement and
says how to fix each FAIL. It never touches the scope.

**Find or confirm the scope:** double-click `CHECK_SCOPE_CONNECTION.bat` (close the PC-DSO software first). The
line marked `THIS IS THE SCOPE` must equal `SCOPE_RESOURCE` in `_engine\config.py` (currently
`USB0::0x5345::0x1235::25480073::INSTR`, pinned to this scope's serial number). Only change it if you use a
different scope, and ask the bench owner first.

Safety: follow your laboratory's laser-safety rules whenever the fibres are open or the beam is blocked and unblocked.

---

## 3. Before every session

- [ ] Every fibre after the splitter is taped down and has not moved since the calibration (the PAX frame correction
      is void if one has moved).
- [ ] Laser on and stable; allow it to settle as per your normal practice.
- [ ] PC-DSO (oscilloscope PC software) and every other program that uses the scope are **closed**. A second
      program holding the scope causes "Access is denied" or `RSRC_LOCKED` errors.
- [ ] Room lighting as it will be during the measurement (the dark scan records the room).
- [ ] Scope switched on and connected by USB.
- [ ] If you have a PAX1000, read its S1, S2, S3 (normalised) now, with the light and fibres still.

---

## 4. Running a session, screen by screen

Double-click `START_POLARIMETER.bat`. A console window opens (it stays open at the end so you can read any error).

**Screen 1: start values.** The launcher asks for the PAX S1,S2,S3. Type them with commas and no spaces
(`0.31,-0.52,0.79`) or press ENTER to skip. This only decides which of the two S2 candidates is shown first.

**Screen 2: header.** You will see `pax_match: SOP in the PAX1000 frame`, the calibration file used, the model
(`quadratic`), and the S2 selection rule (`nearest`).

> If a line says **WARNING: config.py differs from the calibration the fit used**, stop. Someone changed
> `config.py` after the calibration was made, and the PAX-frame numbers are not valid. Restore the original
> `config.py` from the package, or re-calibrate (section 8).

**Screen 3: calibration table.** The four detectors, their calibrated full-scale (`Vmax`), null (`Vmin`) and extinction ratios.
Informational.

**Screen 4: connection.** `connected: ...MP720681...`. If the scope cannot be opened you get a `SCOPE ERROR` and the
program ends (section 9).

**Screen 5: session dark scan** (about 10 seconds). The zero level of the amplifiers drifts by a few millivolts
between sessions; this scan measures it and corrects for it during this session only.

1. **Block the beam.** Leave the detectors uncapped and the room lighting as it will be.
2. Press ENTER to scan (`s` skips it, and then only the stored calibration is used).
3. A table shows each detector's stored dark, the measured dark and the correction.
4. **Unblock the beam straight away.** Measurement 1 starts immediately after "Applied". If you were late, ignore
   measurement 1.

If the scan says light is reaching a detector, the beam is not blocked or the room is brighter than at calibration:
press ENTER to rescan. Use `a` (accept anyway) only if you understand why.

A Poincare-sphere window opens beside the console. Do not close it until you quit.

**Screen 6: measurements.** Each reading takes about one to two seconds (the four channels are read one after
another). Then the report is printed and the program waits:

```
[ENTER] next   [r] raw   [c] calib   [v] validate   [q] quit >
```

| key | action |
|---|---|
| ENTER | take the next reading |
| `r` | show the four raw channel voltages, no Stokes maths (diagnostic) |
| `c` | show the calibration table again |
| `v` | sign validation (a bench-commissioning tool: you type voltages for known injected states; not for routine use) |
| `f` | **flip** the last reading to the other S2 side; later readings follow that side (section 5) |
| `s` | **re-seed** from a PAX1000: you type its S1,S2,S3 and the program switches to the matching side |
| `q` | quit cleanly (logs closed, scope released) |

Ctrl+C also ends the program cleanly.

---

## 5. Reading the result, and the sign of S2

Each reading prints several blocks. The one to use is at the bottom:

```
--- pax_match: SOP in the PAX1000 frame (branch nearest) ---
 S1 = -0.1375   S2 = -0.9312   S3 = +0.3375      azimuth -49.20 deg   ellipticity +9.86 deg
 mirror candidate (if S2 sign is wrong): +0.9891  -0.1187  -0.0876
 raw fiberbench: s1 = +0.6000  s3 = +0.3000
```

(The numbers above are an example from a simulated test, not a real measurement.)

- **S1, S2, S3, azimuth, ellipticity**: the state in the PAX1000 frame, normalised so that S1^2 + S2^2 + S3^2 = 1.
- **mirror candidate**: the only other state consistent with the same four voltages. It is the same reading seen
  from the other side of the S2 ambiguity.
- **raw fiberbench s1 and s3**: what the polarimeter measured before the PAX-frame correction. These are
  reliable whatever happens to the S2 sign.

The blocks above it are the standard polarimeter report:

| block | meaning |
|---|---|
| Normalised port fractions | each detector's reading scaled 0..1 between its calibrated null and full scale; arm totals should be about equal |
| Total power S0 | 1.000 = the source is at its calibration power. Only a power indicator: s1 and s3 are ratios and do not depend on it |
| Polarization state | s1, s3 (s2 shown as n/a). In this program they are already the corrected values |
| Derived | DOP lower bound, ellipticity, azimuth (sign unknown), likely state |
| WARNINGS | red lines, explained in section 9 |

### Which S2 side is shown, and how much to trust it

The fiberbench has no way to tell which of the two candidates is the true state. The program therefore:

- starts on the candidate closest to the PAX values you typed at the start (or the "+" side if you typed none), and
- for each later reading shows the candidate **closest to the previous one shown** (`nearest`).

That works while the polarisation changes by a small amount between readings. It fails when the state crosses
the plane of the two analyser axes, or changes a lot between readings: the display then jumps to the mirror image
and stays there. In the real 40-state verification run (states about 28 degrees apart), the side shown was right
for 72 % of the states. In simulation with 8-degree steps about 20 % of readings were on the wrong side. So:

1. **S1 and S3 (and the raw s1 and s3) are always trustworthy; the sign of S2 is a guess unless you anchored it.**
2. If you have a PAX1000 beside you, compare its current S1,S2,S3 with **both** the main candidate and the mirror
   candidate. If it matches the mirror, type `f`. After a large change, type `s` and enter the PAX values.
3. Compare only against the PAX reading taken at the same moment. The mirror candidate can match an earlier PAX
   value by coincidence.
4. Without a PAX, change the polarisation in small steps, and treat the sign of S2 as undetermined (the
   mirror candidate is equally likely). The magnitude |S2| is determined.
5. The log file keeps the first choice for each reading; pressing `f` is not recorded in the CSV. Note flips in
   your own lab book.

### Accuracy, from the verification run

40 states spread evenly over the sphere were compared with the PAX1000 (quadratic model, best of the two candidates):

| quantity | value |
|---|---|
| median angle to the PAX vector | 0.50 degrees |
| 95th percentile | 4.0 degrees |
| maximum | 6.2 degrees |
| states within 1 / 2 / 5 degrees | 70 % / 90 % / 97.5 % |

The error depends on where the state is on the sphere. It is largest (up to about 6 degrees) for states close to the great
circle perpendicular to the direction g = (0.78, 0.55, -0.29) in PAX coordinates (about 10 % of the sphere). Close to that
circle the third component is computed from a small noisy number. Away from it the median error is about 0.3
degrees and the maximum about 0.6 degrees. This is geometry and noise, not drift or hysteresis. Do not read
more accuracy into the S2 value than this.

The PAX1000 is itself a reference with its own uncertainty, not an exact truth.

---

## 6. The plot window

- Left, the **Poincare sphere**: the red arc is every state consistent with the measured s1 and s3. Its ends (red
  dots) are the two fully polarised candidates, the green cross is the S2 = 0 point, and grey dots are previous
  readings (a drift trail). Both S2 signs are always drawn.
- Right, the **s1-s3 plane**, which is what the instrument actually measures. The radius is a lower bound for the
  degree of polarisation.
- Drag with the left mouse button to rotate the sphere.

Whether the sphere's axes use the same orientation convention as the PAX1000 GUI has not been verified. Use the
printed S1, S2, S3 for any comparison.

---

## 7. Your data

Each reading is appended to `my_results\polarimeter_log.csv`; each dark scan to `my_results\session_dark_log.csv`.
Both are created on first use and keep growing. Rename or move them when you start a new experiment.

| column | meaning |
|---|---|
| `timestamp` | local time, ISO format |
| `V_Right, V_Bottom, V_Top, V_Left` | **raw detector voltages**, unprocessed (nothing is lost if the calibration is changed later) |
| `n_A_H ... n_B_V` | the four normalised port fractions |
| `S0` | total power in calibration units |
| `s1, s3` | corrected values (PAX frame) |
| `DOP_min, s2_max, arc_deg, chi_deg, psi_deg` | derived values from the corrected s1 and s3: DOP lower bound, largest |s2|, locus half-angle, ellipticity, azimuth |

If the log was written under a different detector mapping, the program warns you at the first reading: archive the old file.

---

## 8. When the calibration is no longer valid

The pax_match correction (`_engine\pax_match_cal.json`) was fitted on 2026-11-17 from 161 states, against a PAX1000,
at 1310 nm. It stops being valid if any of these happens:

- a fibre after the splitter is moved, re-seated, or re-routed;
- the detectors, the QWP, a PBS or the alignment are changed, or the detector gain is changed;
- `_engine\config.py` is edited (the program warns at start-up);
- the wavelength is changed substantially (calibrated at 1310 nm; not tested elsewhere).

Symptoms: the numbers no longer agree with a PAX1000 even for the correct S2 side; errors of many degrees everywhere,
not just near one circle; the start-up warning above.

Re-calibration needs a PAX1000, the MPC320 paddle controller and the engine scripts. It is not a routine user task.
The steps are in `_engine\docs\QUICK_REFERENCE_pax_vs_fiberbench.md` (steps 5 and 6) and in the
`_engine\pax comparison\README.md`. Ask the bench owner, or open this folder with Claude, which has the background
in `CLAUDE.md`.

Separately, the detector calibration (`Vmax`, `Vmin`, darks in `config.py`) comes from `_engine\detector calibration\`; see the
README in that folder. Do not edit those numbers by hand.

---

## 9. Troubleshooting

| what you see | cause and fix |
|---|---|
| `Python was not found` | install Python 3 and tick Add python.exe to PATH; re-run |
| `ModuleNotFoundError` / `No module named ...` | `pip install numpy matplotlib pyvisa`; run `CHECK_INSTALL.bat` |
| `SCOPE ERROR: Could not open the scope` | scope off or USB unplugged; close PC-DSO and any other program using it; run `CHECK_SCOPE_CONNECTION.bat`; unplug and replug the USB cable |
| `VISA refused the instrument (RSRC_LOCKED)` or `Access is denied` | another program (PC-DSO, an old Python window) holds the scope: close it; or the wrong USB device was opened: pin `SCOPE_RESOURCE` (section 2) |
| `Connected to the WRONG INSTRUMENT` | `SCOPE_RESOURCE` points at a different device; fix it with the line from `CHECK_SCOPE_CONNECTION.bat` |
| `no valid reading on CHn after 5 attempts` / `measurement not calculable` | no signal on that channel, wrong cable, or scope not running; use `r` to see the raw voltages |
| `signal exceeds the measurement window` | a channel is clipping: too much light, or the gain was changed |
| dark scan says light is reaching a detector | beam not blocked, or room lighting differs from calibration; rescan |
| WARNING `s1^2 + s3^2 > 1 -- UNPHYSICAL` | stale calibration or a gain/power change since calibration |
| WARNING `Arm totals differ by ...%` | misalignment, clipping, or a stale full-scale/null; the two arms should carry equal power |
| WARNING `... outside [0,1]` | that detector reads beyond its calibrated range |
| WARNING `Mean arm power is ... of calibration` | the source power drifted. s1 and s3 stay valid (they are ratios) |
| S1, S3 do not match the PAX but a mirror candidate does | S2 side wrong: press `f` (section 5) |
| nothing matches the PAX, even the mirror | a fibre moved or `config.py` changed: section 8 |
| no plot window | matplotlib is missing: text report only; `pip install matplotlib` |
| the console closes immediately | it should not (the launcher pauses); if it does, open `cmd`, `cd` to this folder and run `START_POLARIMETER.bat` to read the message |

---

## 10. Limits to remember

- Only s1, s3 and S0 are measured. S2 comes from the full-polarisation assumption (`|S| = 1`): it needs light of
  high degree of polarisation, such as the DFB laser. For partially polarised light the S2 value is not meaningful.
- The sign of S2 is not measurable (section 5).
- A flipped handedness (sign of s3) cannot be detected by the PAX comparison. `config.py` records `S3_SIGN = +1`,
  which its own comment calls unvalidated for the present arm arrangement. The `v` command (or `_engine\validate.py`) with a
  known circular state checks it.
- The accuracy figures in section 5 apply to the calibration conditions. They have been measured once.
- Speed: one reading takes about 1-2 s with this program, and you press ENTER for each. The PAX1000, by comparison,
  produces a scan every 17 ms.

## 11. Using Claude with this package

Open the package folder (the one containing this manual) in Claude. It reads `CLAUDE.md` automatically, which holds
the full background: what every script does, how the calibration was made, what is verified and what is not, and the
history of the decisions and bugs. `_engine\docs\PROJECT_HISTORY.md` has the detail.
