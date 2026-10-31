@echo off
REM ---- RobStride RS01 Motor Rotation Utility Launcher ----
where python >nul 2>nul
if errorlevel 1 (
  echo Python not found on PATH.
  pause & exit /b 1
)
python rotate_motor.py
if errorlevel 1 pause
