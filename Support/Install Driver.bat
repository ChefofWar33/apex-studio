@echo off
setlocal
cd /d "%~dp0.."
title APEX AI - Gamepad Driver
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Install Driver.ps1"
echo.
pause
