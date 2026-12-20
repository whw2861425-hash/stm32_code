@echo off
setlocal
cd /d "%~dp0"
set "MILEAGE_PY=%USERPROFILE%\.codex\skills\stm32-autodebug\.venv\Scripts\pythonw.exe"
if exist "%MILEAGE_PY%" (
    start "" "%MILEAGE_PY%" "%~dp0tools\mileage_monitor.py"
    exit /b
)
py -3 "%~dp0tools\mileage_monitor.py"
if errorlevel 1 pause
