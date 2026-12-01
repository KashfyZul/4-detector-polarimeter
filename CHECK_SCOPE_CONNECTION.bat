@echo off
rem  CHECK_SCOPE_CONNECTION.bat -- lists every instrument PyVISA can see and marks the oscilloscope.
rem  Close the PC-DSO software first.  The line marked THIS IS THE SCOPE must equal SCOPE_RESOURCE in
rem  _engine\config.py (section 0b).
setlocal
cd /d "%~dp0"
set "PY=python"
where python >nul 2>nul
if errorlevel 1 (
    where py >nul 2>nul
    if errorlevel 1 (
        echo.
        echo   Python was not found on this PC.  See the manual, section 2.
        echo.
        pause
        exit /b 1
    )
    set "PY=py -3"
)
%PY% "%~dp0_engine\list_instruments.py"
echo.
pause
endlocal
