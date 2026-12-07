@echo off
setlocal
chcp 65001 >nul
set PYTHONUTF8=1
set PYTHONIOENCODING=utf-8
"%~dp0..\..\..\kit\python\python.exe" "%~dp0tools\launch_explorer_nsight.py" %*
if errorlevel 1 if "%EXPLORER_NO_PAUSE%"=="" pause
