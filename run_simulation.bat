@echo off
REM ---- Full rehearsal with a virtual motor (no hardware needed, about 2-5 minutes) ----
cd /d "%~dp0"
call .venv\Scripts\activate.bat
python run_experiment.py --simulate --yes %*
echo.
echo Done. Open the newest folder in campaigns\SIM_... and read REPORT.md
pause
