@echo off
rem demo helper: query board status (?)
rem (COM4 is hard-coded; edit this file to change the port)
cd /d "%~dp0.."
call scripts\serial_cmd.bat "?" -Port COM4
echo.
pause
