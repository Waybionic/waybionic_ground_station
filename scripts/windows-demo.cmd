@echo off
rem Starts the self-running teleop demo on Windows. Double-click this file, or run it from a terminal.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0windows-demo.ps1"
rem Not "if errorlevel 1": a program that crashes exits with a negative code.
if not %errorlevel%==0 pause
