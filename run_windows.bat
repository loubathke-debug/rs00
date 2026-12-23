@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"

set "PYCMD="
py -3 -c "import sys" >nul 2>&1
if not errorlevel 1 set "PYCMD=py -3"
if defined PYCMD goto :LAUNCH

python -c "import sys" >nul 2>&1
if not errorlevel 1 set "PYCMD=python"
if defined PYCMD goto :LAUNCH

echo [ERROR] Python 3 not found on this Windows PC.
echo Please install Python 3.11 64-bit and check "Add Python to PATH":
echo   China Mirror: https://registry.npmmirror.com/-/binary/python/3.11.9/python-3.11.9-amd64.exe
echo   Official URL: https://www.python.org/downloads/windows/
echo.
pause
exit /b 1

:LAUNCH
%PYCMD% win_launcher.py run
set "RC=%errorlevel%"
echo.
pause
exit /b %RC%
