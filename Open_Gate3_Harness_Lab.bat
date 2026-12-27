@echo off
setlocal
cd /d "%~dp0"
set "TEMP=%CD%\.cache"
set "TMP=%TEMP%"
set "MPLCONFIGDIR=%TEMP%\mpl"
set "OPENBLAS_NUM_THREADS=1"
set "PY=C:\Users\NSPIRA\Documents\Robotics_Studio\.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" -B firmware\build_gate3_dashboard.py
if errorlevel 1 (pause & exit /b 1)
if /i not "%~1"=="--no-open" start "" "firmware\exports\Gate3_Interactive_Harness_Dashboard.html"
