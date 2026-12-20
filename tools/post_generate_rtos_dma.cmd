@echo off
if exist "C:\Users\whw\.agents\skills\stm32-autodebug\.venv\Scripts\python.exe" (
  "C:\Users\whw\.agents\skills\stm32-autodebug\.venv\Scripts\python.exe" "%~dp0integrate_freertos.py" "%~dp0.."
) else if exist "C:\Users\whw\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" (
  "C:\Users\whw\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" "%~dp0integrate_freertos.py" "%~dp0.."
) else (
  python "%~dp0integrate_freertos.py" "%~dp0.."
)
exit /b %errorlevel%
