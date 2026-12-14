@echo off
REM ---- Re-run only the analysis of a campaign. Usage: analyze_only.bat HW_20261215_0930 ----
cd /d "%~dp0"
call .venv\Scripts\activate.bat
if "%1"=="" ( dir /b campaigns & set /p CAMP=Campaign folder name: ) else ( set CAMP=%1 )
python run_experiment.py --resume %CAMP% --only analyze --copy-to-paper
pause
