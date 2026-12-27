@echo off
setlocal
cd /d "%~dp0"
set "TEMP=%CD%\.cache"
set "TMP=%TEMP%"
set "MPLCONFIGDIR=%TEMP%\mpl"
set "OPENBLAS_NUM_THREADS=1"
set "PY=C:\Users\NSPIRA\Documents\Robotics_Studio\.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" -B -m rl_training.demo_gate3_modes %*
if errorlevel 1 (pause & exit /b 1)
