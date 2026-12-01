@echo off
rem ---------------------------------------------------------------------------
rem  START_POLARIMETER.bat  --  starts the fiberbench polarimeter (pax_match version)
rem  Double-click it.  Results (CSV logs) are written to the folder  my_results.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0"

set "PY=python"
where python >nul 2>nul
if errorlevel 1 (
    where py >nul 2>nul
    if errorlevel 1 (
        echo.
        echo   Python was not found on this PC.  Install Python 3 from python.org
        echo   and tick "Add python.exe to PATH" in the installer.  See the manual, section 2.
        echo.
        pause
        exit /b 1
    )
    set "PY=py -3"
)

if not exist "my_results" mkdir "my_results"
cd /d "%~dp0my_results"

echo.
echo   ================================================================
echo     Fiberbench polarimeter  (corrected to the PAX1000 frame)
echo   ================================================================
echo.
echo   Before you go on:  close the PC-DSO oscilloscope software and any
echo   other program that uses the scope.  The laser must be on and the
echo   fibres after the splitter must not have been moved since calibration.
echo.
echo   The fiberbench cannot measure the sign of S2.  If you know the
echo   polarisation right now (the S1,S2,S3 shown by the PAX1000 GUI), type
echo   it so the program starts on the right S2 side.  Use commas and no
echo   spaces, for example   0.31,-0.52,0.79
echo   If you do not know it, just press ENTER.
echo.
set "START="
set /p START=  PAX S1,S2,S3 now (or ENTER to skip):
echo.

if "%START%"=="" (
    %PY% "%~dp0_engine\pax_match.py" run --model quad
) else (
    %PY% "%~dp0_engine\pax_match.py" run --model quad "--pax-now=%START%"
)

echo.
echo   The program has ended.  Logs are in the folder my_results.
pause
endlocal
