_engine  --  you do not need to open or edit anything in this folder.

It holds every script the fiberbench polarimeter is built from. The launchers in the folder above
(START_POLARIMETER.bat, CHECK_INSTALL.bat, CHECK_SCOPE_CONNECTION.bat) call these scripts for you.
The folder layout inside it is the original development layout; do not move or rename files, the scripts
find each other by relative path.

  pax_match.py            the program that START_POLARIMETER.bat runs (main.py + PAX1000-frame correction)
  pax_match_cal.json      the calibration the correction uses (fitted against a PAX1000)
  config.py               bench constants: detector calibration, scope connection (the only file meant to be edited,
                          and only by whoever recalibrates the bench)
  main.py, cli.py, ...    the original uncorrected polarimeter program and its parts
  mp720681.py             oscilloscope driver          mpc320.py / pax1000.py   instrument drivers (re-calibration only)
  pax comparison\         scripts + data of the PAX-versus-fiberbench comparison (used to re-fit the correction)
  detector calibration\   scripts + data of the detector calibration
  verify runs\            the 40-state verification run of the correction against the PAX
  docs\                   quick reference for re-calibration, measured-specification sheet
  check_install.py        used by CHECK_INSTALL.bat

For the full background (what was built, why, what is verified and what is not) read ..\CLAUDE.md and
docs\PROJECT_HISTORY.md. Claude (or another assistant) opened in the package folder reads CLAUDE.md first.
