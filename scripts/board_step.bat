@echo off
rem ============================================================
rem board_step.bat -- cmd entry for the setpoint-step test
rem
rem Usage (from repo root):
rem   scripts\board_step.bat -Port COM3 -StepTo 36.0 -PreSeconds 15 -PostSeconds 70
rem   scripts\board_step.bat -Port COM3 -StepTo 55.0 -Target text -PreSeconds 15 -PostSeconds 300
rem
rem -Target tj   (default) -> sends S=<val>  and measures the die temperature (tj_c)
rem -Target text            -> sends SE=<val> and measures the AM2302 ambient (text_c)
rem
rem While running, a decoded telemetry line is printed every 10 frames (~1 s),
rem same layout as capture.bat, e.g.
rem   frame 120  T= 50.04C  Tset=50.0  TEXT=24.83  RH=45.0%  duty=230  SE=40.0  Hduty= 456  gear=2  f=75.0MHz  P=380mW  state=0
rem (pass -NoPrint to suppress the live print and only write the CSV)
rem
rem Picks PowerShell 7 (pwsh) if available, else Windows PowerShell 5.1.
rem ============================================================
setlocal
set "HERE=%~dp0"

where pwsh >nul 2>nul
if %errorlevel%==0 (
    pwsh -NoProfile -ExecutionPolicy Bypass -File "%HERE%board_step_test.ps1" %*
    exit /b %errorlevel%
)

powershell -NoProfile -ExecutionPolicy Bypass -File "%HERE%board_step_test.ps1" %*
exit /b %errorlevel%
