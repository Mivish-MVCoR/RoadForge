@echo off
setlocal
cd /d "%~dp0"

set "CARGO_HOME=%~dp0.rust\cargo"
set "RUSTUP_HOME=%~dp0.rust\rustup"
set "PATH=%CARGO_HOME%\bin;%PATH%"

"%CARGO_HOME%\bin\cargo.exe" run

if errorlevel 1 (
    echo.
    echo RoadForge could not start.
    pause
)
