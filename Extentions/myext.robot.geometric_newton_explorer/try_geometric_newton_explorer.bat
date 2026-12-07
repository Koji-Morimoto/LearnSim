@echo off
setlocal
chcp 65001 >nul
set PYTHONUTF8=1
set PYTHONIOENCODING=utf-8
call "%~dp0..\..\..\tools\myext\run_sim.bat" "%~dp0tools\launch_explorer.py" %*
