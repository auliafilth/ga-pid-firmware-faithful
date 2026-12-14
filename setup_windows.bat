@echo off
REM ---- One-time setup: creates .venv and installs the Python packages ----
cd /d "%~dp0"
where python >nul 2>nul || (echo Python not found. Install Python 3.10-3.12 from python.org and tick "Add python.exe to PATH". & pause & exit /b 1)
if not exist .venv python -m venv .venv
call .venv\Scripts\activate.bat
python -m pip install --upgrade pip
pip install -r requirements.txt
python selftest.py
echo.
echo Setup finished. Next: double-click run_simulation.bat (rehearsal) or run_hardware.bat (real experiment).
pause
