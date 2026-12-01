@echo off
rem  CHECK_INSTALL.bat -- is this PC ready?  (needs no instrument)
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
%PY% "%~dp0_engine\check_install.py"
echo.
pause
endlocal
