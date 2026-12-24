@echo off
setlocal EnableExtensions
pushd "%~dp0" || exit /b 1
set "SELECTED="
py -3.11 -c "import sys,struct; sys.exit(struct.calcsize('P')!=8)" >nul 2>&1
if not errorlevel 1 set "SELECTED=py -3.11"
if defined SELECTED goto :execute
python -c "import sys,struct; sys.exit(sys.version_info[:2] not in ((3,10),(3,11)) or struct.calcsize('P')!=8)" >nul 2>&1
if not errorlevel 1 set "SELECTED=python"
if defined SELECTED goto :execute
py -3.10 -c "import sys,struct; sys.exit(struct.calcsize('P')!=8)" >nul 2>&1
if not errorlevel 1 set "SELECTED=py -3.10"
if defined SELECTED goto :execute
echo Install 64-bit Python 3.11 for Windows with pip and the py launcher.
echo https://www.python.org/downloads/windows/
popd
exit /b 1
:execute
echo Starting %SELECTED% local.py %*
%SELECTED% -u local.py %*
set "RUNSTATUS=%ERRORLEVEL%"
popd
exit /b %RUNSTATUS%
