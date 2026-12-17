@echo off
rem demo helper: query board status (?)
rem (COM3 is hard-coded; edit this file to change the port)
cd /d "%~dp0.."
call scripts\serial_cmd.bat "?" -Port COM3
echo.
pause
