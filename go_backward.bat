@echo off
REM ---- RobStride 5-Bar Robot Safe Backward Transition Launcher ----
where python >nul 2>nul
if errorlevel 1 (
  echo Python not found on PATH.
  pause & exit /b 1
)
python go_backward.py %*
if errorlevel 1 pause
