@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo .venv is missing. Run setup first.
  exit /b 1
)
".venv\Scripts\python.exe" simulator.py %*
