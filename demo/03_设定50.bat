@echo off
rem demo helper: set die setpoint S=50.0
rem (COM4 is hard-coded; edit this file to change the port)
cd /d "%~dp0.."
call scripts\serial_cmd.bat "S=50.0" -Port COM4
echo.
pause
