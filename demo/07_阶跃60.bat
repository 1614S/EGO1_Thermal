@echo off
rem demo helper: step die setpoint to 60.0 (pre 2 s, post 60 s) + telemetry 1 Hz
rem (COM4 is hard-coded; edit this file to change the port)
cd /d "%~dp0.."
call scripts\board_step.bat -Port COM4 -StepTo 60.0 -PreSeconds 2 -PostSeconds 60
echo.
pause
