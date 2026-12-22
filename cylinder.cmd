@echo off
setlocal
cd /d "%~dp0"
julia --startup-file=no run.jl cylinder
set "result=%errorlevel%"
echo Exit code %result%
pause
exit /b %result%
