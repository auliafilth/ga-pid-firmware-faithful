@echo off
REM ---- Real experiment. Usage: double-click, or from a terminal: run_hardware.bat COM5 ----
cd /d "%~dp0"
call .venv\Scripts\activate.bat
set PORT=%1
if "%PORT%"=="" (
  python -c "from serial.tools import list_ports; [print(' ', p.device, '-', p.description) for p in list_ports.comports()]"
  set /p PORT=Type the Arduino port shown above ^(e.g. COM5^) and press Enter: 
)
python run_experiment.py --port %PORT% --copy-to-paper %2 %3 %4 %5 %6
echo.
echo If the run was interrupted, continue with:  run_experiment.py --port %PORT% --resume HW_yyyymmdd_hhmm
pause
