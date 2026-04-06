@echo off
REM Same as run_tdcr.bat but uses GLFW UI instead of default ImGui (if viewport stays black).
set ROOT=%~dp0..
cd /d "%ROOT%"
start "" "%ROOT%\bin\runSofa.exe" -g glfw "%~dp0tdcr.py"
