@echo off
rem  Launcher: drag a folder onto this file, or double-click and type a path.
rem  All the work happens in push-to-github.ps1 (Unicode safe).
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0push-to-github.ps1" %*
endlocal
