@echo off
chcp 65001 >nul
set PYTHONUTF8=1
set PYTHONIOENCODING=utf-8
"%~dp0kit\python\python.exe" "%~dp0tools\myext\nsight_capture_runner.py" %*
if errorlevel 1 pause
