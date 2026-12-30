@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  python -c "import sys; assert sys.version_info[:3]==(3,10,11)" >nul 2>&1
  if errorlevel 1 (
    py -3.10 -m venv .venv || exit /b 1
  ) else (
    python -m venv .venv || exit /b 1
  )
)
set "PY=.venv\Scripts\python.exe"
"%PY%" -c "import sys; assert sys.version_info[:3]==(3,10,11), 'Install Python 3.10.11'" || exit /b 1
"%PY%" -m pip install pip==24.0 setuptools==65.5.0 wheel==0.38.4 || exit /b 1
"%PY%" -m pip install --no-build-isolation -r requirements.txt || exit /b 1
"%PY%" -m pip check || exit /b 1
"%PY%" -c "import f110_gym; print(f110_gym.__file__)"
