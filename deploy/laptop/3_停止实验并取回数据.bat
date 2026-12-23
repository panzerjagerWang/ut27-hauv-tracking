@echo off
rem UT27: stop and copy the run
set "PS1=%~dp0ut27_experiment.ps1"
if not exist "%PS1%" for /d %%A in ("%USERPROFILE%\Desktop\paper_writting_project\*") do for /d %%B in ("%%~A\*") do if exist "%%~B\ut27\deploy\ut27_jetson\laptop\ut27_experiment.ps1" set "PS1=%%~B\ut27\deploy\ut27_jetson\laptop\ut27_experiment.ps1"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%PS1%" -Action stop
echo.
pause
