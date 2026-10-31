@echo off
REM ---- Single Motor Drive with Zero-Torque Passive Follower ----
where python >nul 2>nul
if errorlevel 1 (
  echo Python not found on PATH.
  pause & exit /b 1
)
python rotate_single_motor.py %*
if errorlevel 1 pause
