@echo off
setlocal
call "%~dp0launch.cmd" ablation --workers 1
set "RUNSTATUS=%ERRORLEVEL%"
if not "%RUNSTATUS%"=="0" echo The command stopped. Read the message above before trying again.
if "%RUNSTATUS%"=="0" echo Completed successfully.
pause
exit /b %RUNSTATUS%
