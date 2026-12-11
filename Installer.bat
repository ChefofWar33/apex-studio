@echo off
setlocal
cd /d "%~dp0"
if not exist ".runtime\setup.complete" goto install
if not exist ".venv\Scripts\pythonw.exe" goto setup
start "" ".venv\Scripts\pythonw.exe" "apex_ai\studio_native.py"
exit /b 0
:install
if not exist ".runtime\bundled-python\python.exe" goto setup
if exist "data-location.txt" goto setup
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Support\Install Apex Studio.ps1"
if errorlevel 1 goto failed
exit /b 0
:setup
title APEX AI - Setup
color 0B
echo.
echo ==============================================
echo         APEX AI INSTALLER
echo ==============================================
echo.
echo Setup creates an Apex Studio shortcut on your Desktop.
if exist ".runtime\bundled-python\python.exe" (
    echo Python and Apex dependencies are included.
) else (
    echo First setup requires an internet connection.
)
echo The optional controller driver may use the internet and request Windows approval.
echo.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Support\Setup.ps1"
if errorlevel 1 goto failed
if not exist ".runtime\setup.complete" goto failed
if not exist ".venv\Scripts\pythonw.exe" goto failed
start "" ".venv\Scripts\pythonw.exe" "apex_ai\studio_native.py"
exit /b 0
:failed
echo.
echo Setup could not complete. Review data\setup.log for details.
echo Verify that the entire ZIP is extracted and run Installer again.
pause
exit /b 1
