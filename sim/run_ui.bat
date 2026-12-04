@echo off
rem ---------------------------------------------------------------------
rem  UWB TDOA simulator - Web UI launcher (double-click to run)
rem ---------------------------------------------------------------------
setlocal
cd /d "%~dp0"

set "PY="
where python >nul 2>nul && set "PY=python"
if not defined PY where py >nul 2>nul && set "PY=py -3"
if not defined PY where python3 >nul 2>nul && set "PY=python3"

if not defined PY (
    echo [ERROR] No Python interpreter found on PATH.
    echo         Install Python 3.8+ and make sure 'python' is on PATH,
    echo         or set PY yourself before running this script, e.g.
    echo             set PY=C:\Python312\python.exe
    echo             run_ui.bat
    pause
    exit /b 1
)

echo [INFO] python: %PY%
echo [INFO] UI:     http://127.0.0.1:8765/
echo [INFO] close this window to stop the server.
%PY% ui_server.py --port 8765
endlocal
