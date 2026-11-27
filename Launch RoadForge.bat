@echo off
setlocal
cd /d "%~dp0"

set "RUST_TOOLCHAIN_HOME=%~dp0..\LangCode\.rust"
set "CARGO_HOME=%RUST_TOOLCHAIN_HOME%\cargo"
set "RUSTUP_HOME=%RUST_TOOLCHAIN_HOME%\rustup"
set "PATH=%CARGO_HOME%\bin;%PATH%"

"%CARGO_HOME%\bin\cargo.exe" run

if errorlevel 1 (
    echo.
    echo RoadForge could not start.
    pause
)
