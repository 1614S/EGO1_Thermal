@echo off
rem demo helper: set die setpoint S=40.0
rem (COM3 is hard-coded; edit this file to change the port)
cd /d "%~dp0.."
call scripts\serial_cmd.bat "S=40.0" -Port COM3
echo.
pause
