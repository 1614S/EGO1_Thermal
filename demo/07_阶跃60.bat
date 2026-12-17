@echo off
rem demo helper: step die setpoint to 60.0 (pre 2 s, post 60 s) + telemetry 1 Hz
rem (COM3 is hard-coded; edit this file to change the port)
cd /d "%~dp0.."
call scripts\board_step.bat -Port COM3 -StepTo 60.0 -PreSeconds 2 -PostSeconds 60 -Csv results\board_step_60.csv
echo.
pause
