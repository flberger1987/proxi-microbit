@echo off
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Run setup.ps1 first.
  pause
  exit /b 1
)
if "%~1"=="" (
  ".venv\Scripts\python.exe" tools\telemetry_receiver.py --gui --welcome
) else (
  ".venv\Scripts\python.exe" tools\telemetry_receiver.py --gui %*
)
if errorlevel 1 pause
